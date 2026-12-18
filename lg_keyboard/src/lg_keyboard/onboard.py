"""
lg_onboard ROS node implementation.

"""


from configparser import ConfigParser
from math import ceil
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from xml.dom import minidom
import xml.etree.ElementTree as ET

import rospy

from lg_common import ManagedApplication
from lg_common import ManagedWindow
from lg_msg_defs.msg import ApplicationState
from lg_msg_defs.msg import WindowGeometry


ROS_NODE_NAME = "lg_onboard"
from lg_common.helpers import get_package_path
from lg_common.logger import get_logger
logger = get_logger(ROS_NODE_NAME)


class OnboardViewportException(Exception):
    pass


def _get_monitor_at_point(x, y):
    try:
        import gi
        gi.require_version('Gdk', '3.0')
        from gi.repository import Gdk
    except (ImportError, ValueError):
        return None

    display = Gdk.Display.get_default()
    if display is not None:
        return display.get_monitor_at_point(x, y)
    return None


def _native_keyboard_minimum(viewport):
    x = viewport.x + viewport.width // 2
    y = viewport.y + viewport.height // 2
    monitor = _get_monitor_at_point(x, y)
    if monitor is not None:
        geometry = monitor.get_geometry()
        width_mm = monitor.get_width_mm()
        height_mm = monitor.get_height_mm()
        # GDK can return a nearby monitor for a point outside every monitor.
        if (geometry.x <= x < geometry.x + geometry.width
                and geometry.y <= y < geometry.y + geometry.height
                and width_mm > 0 and height_mm > 0):
            # Noble Onboard sets a 50 mm by 20 mm minimum in GDK logical pixels.
            return ceil(50 * geometry.width / width_mm), ceil(20 * geometry.height / height_mm)
    return 150, 100


class OnboardLauncher(object):

    def __init__(self, config_path, viewport, system_wide=False, pin_to_viewport=False):
        self.config_path = config_path
        self.viewport = viewport
        self.selected = False
        self.system_wide = system_wide
        self.session_config = None

        viewport_geometry = ManagedWindow.lookup_viewport_geometry(self.viewport)
        cmd = ['/usr/bin/onboard']
        if not system_wide:
            cmd.append('-m')

        onboard_width = int(viewport_geometry.width)
        viewport_height = int(viewport_geometry.height)
        onboard_height = int(viewport_height / 6)
        if system_wide and pin_to_viewport:
            min_width, min_height = _native_keyboard_minimum(viewport_geometry)
            preferred_height = min(ceil(onboard_width / 4), viewport_height // 2)
            onboard_height = max(onboard_height, preferred_height, min_height)
            if onboard_width < min_width or onboard_height > viewport_height:
                raise OnboardViewportException(
                    f"Pinned Onboard cannot fit in viewport '{viewport}' "
                    f"({onboard_width}x{viewport_height}). "
                    f"The monitor requires at least {min_width}x{min_height}."
                )

        onboard_x = int(viewport_geometry.x)
        onboard_y = int(viewport_geometry.y + (viewport_height - onboard_height))

        onboard_geometry = WindowGeometry(x=onboard_x,
                                          y=onboard_y,
                                          width=onboard_width,
                                          height=onboard_height)

        config = OnboardConfig(config_path=config_path)
        self.config = config.get_config()

        window = None
        env = None
        if system_wide:
            self.session_config = TemporaryDirectory(prefix='onboard-settings-')
            config_home = Path(self.session_config.name)
            config.write_session_settings(config_home, viewport_geometry, pin_to_viewport=pin_to_viewport)
            # Keep the display session bus shared while isolating GSettings from host dconf.
            env = dict(os.environ, GSETTINGS_BACKEND='keyfile', XDG_CONFIG_HOME=str(config_home))
        else:
            window = ManagedWindow(w_class='Onboard',
                                   geometry=onboard_geometry,
                                   layer=ManagedWindow.LAYER_TOUCH,
                                   visible=False)
        cmd.extend(list(map(str, [
            '-x',
            onboard_x,
            '-y',
            onboard_y,
            '-s',
            '{}x{}'.format(onboard_width, onboard_height)
        ])))
        self.app = ManagedApplication(cmd, window=window, env=env)

    def start(self):
        """Keep Onboard running so its accessibility listener can show the keyboard."""
        try:
            for setting in ('IsEnabled', 'ScreenReaderEnabled'):
                subprocess.run(
                    ['/usr/bin/gdbus', 'call', '--session', '--dest', 'org.a11y.Bus',
                     '--object-path', '/org/a11y/bus', '--method',
                     'org.freedesktop.DBus.Properties.Set', 'org.a11y.Status', setting, '<true>'],
                    check=True,
                    timeout=5,
                    stdout=subprocess.DEVNULL,
                )
        except (OSError, subprocess.SubprocessError):
            logger.warning("Could not enable the display session's accessibility service", exc_info=True)
        self.app.set_state(ApplicationState.VISIBLE)

    def handle_activate(self, message):
        """
        Call show_keyboard to idempotently show kayboard
        if is self.viewport was emitted on the list of
        viewports in the incoming message.

        Call hide_keyboard to idempotently close keyboard
        if self.viewport was not emitted on the incoming list

        """
        if self.viewport in message.strings:
            self.show_onboard()
        else:
            self.hide_onboard()

    def show_onboard(self):
        """
        Idempotently shows onboard window.

        """
        logger.debug("Using config => %s" % self.config)
        dconf = subprocess.Popen(['/usr/bin/dconf', 'load', '/org/onboard/'],
                                 stdin=subprocess.PIPE,
                                 close_fds=True)
        dconf.communicate(input=self.config.encode())
        self.app.set_state(ApplicationState.VISIBLE)

    def hide_onboard(self):
        """
        Idempotently hides onboard window.

        """
        self.app.set_state(ApplicationState.STOPPED)

    def on_shutdown(self):
        logger.debug("Received shutdown request.")
        if self.system_wide:
            self.app.set_state(ApplicationState.STOPPED)
            self.session_config.cleanup()


class OnboardConfig(object):
    def __init__(self, config_path=None):
        self.config_path = config_path
        self.config_dir = Path(get_package_path('lg_keyboard')) / "config"
        self.config = self._read_onboard_config(str(self.config_dir))

    def _read_onboard_config(self, config_path):
        default_config_file = config_path + "/onboard-default.dconf"
        with open(default_config_file, 'rb') as cf:
            config = cf.read().decode('utf-8')
        config = config.replace('{config_path}', config_path)
        return config

    def get_config(self):
        logger.debug("Returning onboard config: %s" % self.config)
        return self.config

    def write_session_settings(self, config_home, viewport_geometry, pin_to_viewport=False):
        """Stage Onboard's session settings for the GSettings keyfile backend."""
        profile = ConfigParser(interpolation=None)
        profile.read_string(self.config)
        settings = ConfigParser(interpolation=None)
        for section in profile.sections():
            # dconf dump groups are relative to /org/onboard/; keyfile groups are absolute.
            group = '/'.join(part for part in ('org/onboard', section.strip('/')) if part)
            settings[group] = dict(profile[section])

        settings['org/onboard']['layout'] = repr(str(self._write_session_layout(config_home)))

        settings['org/onboard/auto-show'] = {
            'enabled': 'true',
            'hide-on-key-press': 'false',
        }
        if pin_to_viewport:
            settings['org/onboard/auto-show']['reposition-method-floating'] = "'none'"
        settings['org/onboard/window']['force-to-top'] = 'true'
        settings['org/onboard/icon-palette']['in-use'] = 'true'
        settings['org/onboard/icon-palette']['window-handles'] = "''"
        settings['org/onboard/lockdown'] = {
            'disable-preferences': 'true',
            'disable-quit': 'true',
            'disable-touch-handles': 'true',
        }
        settings['org/gnome/desktop/interface'] = {'toolkit-accessibility': 'true'}

        icon_size = 64
        icon_margin = 16
        icon_position = {
            'x': str(viewport_geometry.x + max(0, viewport_geometry.width - icon_size - icon_margin)),
            'y': str(viewport_geometry.y + max(0, viewport_geometry.height - icon_size - icon_margin)),
            'width': str(icon_size),
            'height': str(icon_size),
        }
        for orientation in ('landscape', 'portrait'):
            settings[f'org/onboard/icon-palette/{orientation}'] = icon_position

        keyfile = config_home / 'glib-2.0' / 'settings' / 'keyfile'
        keyfile.parent.mkdir(parents=True)
        with keyfile.open('w', encoding='utf-8') as output:
            settings.write(output, space_around_delimiters=False)

    def _write_session_layout(self, config_home):
        """Allow users to dismiss a manually opened keyboard in the native session."""
        layouts = self.config_dir / 'onboard_layouts'
        layout_name = 'Kiosk_en.onboard'
        svg_name = 'Compact-Alpha.svg'

        layout = ET.parse(layouts / layout_name)
        for layer in ('alpha', 'numbers'):
            panel = layout.find(f".//panel[@layer='{layer}']")
            ET.SubElement(panel, 'key', {'group': 'bottomrow', 'id': 'hide'})
        layout_path = config_home / layout_name
        layout.write(layout_path, encoding='utf-8', xml_declaration=True)

        # Keep the arrow keys and use part of the wide Space bar for Hide.
        # Onboard's SVG reader expects unprefixed element names.
        with minidom.parse(str(layouts / svg_name)) as drawing:
            keys = {rect.getAttribute('id'): rect for rect in drawing.getElementsByTagName('rect')}
            space = keys['SPCE']
            hide = space.cloneNode(deep=False)
            hide_width = keys['RGHT'].getAttribute('width')
            space_width = float(space.getAttribute('width')) - float(hide_width)
            hide.setAttribute('id', 'hide')
            hide.setAttribute('x', str(float(space.getAttribute('x')) + space_width))
            hide.setAttribute('width', hide_width)
            space.setAttribute('width', str(space_width))
            space.parentNode.insertBefore(hide, space.nextSibling)
            with (config_home / svg_name).open('w', encoding='utf-8') as output:
                drawing.writexml(output, encoding='utf-8')

        return layout_path
