import json
import os
import socket
import rospy
import subprocess
import threading
import time
import re

from lg_msg_defs.msg import WindowGeometry

from lg_common.logger import get_logger
logger = get_logger('managed_window')

WM_TIMEOUT = 2.0
OFF_SCREEN = -20000
OFF_SCREEN_TIMEOUT = 0.25
OFF_SCREEN_SETTLE = 0.04


class ManagedWindow(object):
    LAYER_BELOW = 'below'
    LAYER_NORMAL = 'normal'
    LAYER_ABOVE = 'above'
    LAYER_TOUCH = 'touch'  # touch things are always on top

    _x_display = None
    _x_lock = threading.Lock()

    def __init__(self, w_name=None, w_class=None, w_instance=None,
                 geometry=None, visible=True, chrome_kiosk_workaround=False,
                 layer=LAYER_NORMAL):
        self.w_name = w_name
        self.w_class = w_class
        self.w_instance = w_instance
        self.geometry = geometry
        self.is_visible = visible
        self.layer = layer
        self.parked = False

        self.lock = threading.Lock()

        if geometry is not None and ManagedWindow._x_display is None:
            threading.Thread(target=self._open_x, daemon=True).start()

    @classmethod
    def _open_x(cls):
        """
        Opens the X connection ahead of its first use, which would wait for it otherwise.
        """
        try:
            with cls._x_lock:
                cls._x_root()
        except Exception:
            logger.exception('no X connection to follow windows with')

    def __str__(self):
        return 'name={name}, class={cls}, instance={inst}, {w}x{h} {x},{y}'.format(
            name=self.w_name,
            cls=self.w_class,
            inst=self.w_instance,
            w=self.geometry.width if self.geometry is not None else None,
            h=self.geometry.height if self.geometry is not None else None,
            x=self.geometry.x if self.geometry is not None else None,
            y=self.geometry.y if self.geometry is not None else None,
        )

    @staticmethod
    def parse_geometry(geometry):
        """
        Parses Xorg window geometry in the form WxH[+-]X[+-]Y

        Raises ValueError if the geometry string is invalid.
        """
        m = re.match(r'^(\d+)x(\d+)([+-]\d+)([+-]\d+)$', geometry)

        if m is None:
            raise ValueError(
                'Invalid window geometry: {}'.format(geometry))

        dims = list(map(int, m.groups()))
        return WindowGeometry(width=dims[0], height=dims[1],
                              x=dims[2], y=dims[3])

    @staticmethod
    def format_geometry(geometry):
        """
        Formats WindowGeometry as a string.
        """
        return "{}x{}{:+}{:+}".format(geometry.width, geometry.height,
                                      geometry.x, geometry.y)

    @staticmethod
    def lookup_viewport_geometry(viewport_key):
        """
        Looks up geometry for the given viewport name.

        Raises KeyError if the viewport is not configured.
        """
        param_name = '/viewport/{}'.format(viewport_key)

        if not rospy.has_param(param_name):
            raise KeyError(
                'Viewport parameter not set: {}'.format(param_name))

        viewport_value = rospy.get_param(param_name)
        return ManagedWindow.parse_geometry(viewport_value)

    @staticmethod
    def get_viewport_geometry():
        """
        Returns WindowGeometry if the private '~viewport' param is set.

        Returns None if the private '~viewport' param is not set.
        """
        if rospy.has_param('~viewport'):
            viewport = rospy.get_param('~viewport')
            geometry = ManagedWindow.lookup_viewport_geometry(viewport)
        else:
            geometry = None

        return geometry

    def _get_command(self, off_screen=False):
        msg = {
            'op': 'converge',
            'data': {}
        }

        if self.w_name:
            msg['data']['wm_name'] = self.w_name
        if self.w_instance:
            msg['data']['wm_instance'] = self.w_instance
        if self.w_class:
            msg['data']['wm_class'] = self.w_class

        if self.geometry:
            msg['data']['rectangle'] = ManagedWindow.format_geometry(self.geometry)

        if self.layer:
            msg['data']['layer'] = self.layer

        msg['data']['hidden'] = not self.is_visible

        # A compositor fades a window that is unmapped, and holds its last picture on the
        # screen meanwhile. A window that is moved is gone from the screen with the next frame.
        if (off_screen or self.parked) and self.geometry:
            msg['data']['rectangle'] = '{}x{}{:+}{:+}'.format(
                self.geometry.width, self.geometry.height, OFF_SCREEN, OFF_SCREEN)
            msg['data']['hidden'] = False

        return ['lg_wm_send', json.dumps(msg, ensure_ascii=False)]

    def set_visibility(self, visible):
        with self.lock:
            self.is_visible = visible

    def set_parked(self, parked):
        """
        A parked window is mapped, but kept off the screen until it is wanted.
        """
        with self.lock:
            self.parked = parked

    def set_geometry(self, geometry):
        with self.lock:
            self.geometry = geometry

    @staticmethod
    def _send(message):
        """
        Hands a request to lg_wm on its socket and waits until it was applied.
        """
        path = os.path.join(os.environ['XDG_RUNTIME_DIR'], 'lg_wm.sock')
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(WM_TIMEOUT)
            sock.connect(path)
            sock.sendall(message.encode('utf-8'))
            while sock.recv(1024):
                pass

    @classmethod
    def _x_root(cls):
        if cls._x_display is None:
            from Xlib import display
            cls._x_display = display.Display()
        return cls._x_display.screen().root

    def _matches(self, window):
        """
        Whether an X window is the one this ManagedWindow describes.
        """
        if self.w_name and window.get_wm_name() != self.w_name:
            return False
        if self.w_instance or self.w_class:
            instance, klass = window.get_wm_class() or ('', '')
            if self.w_instance and instance != self.w_instance:
                return False
            if self.w_class and klass != self.w_class:
                return False
        return bool(self.w_name or self.w_instance or self.w_class)

    def _wait_off_screen(self):
        """
        Returns once lg_wm has moved the window off the screen, or the window
        is gone, or OFF_SCREEN_TIMEOUT has passed.
        """
        from Xlib import X, error
        deadline = time.monotonic() + OFF_SCREEN_TIMEOUT
        waiting = []
        for window in self._x_root().query_tree().children:
            try:
                # an application's helper windows are never mapped, and lg_wm leaves them alone
                if window.get_attributes().map_state == X.IsViewable and self._matches(window):
                    waiting.append(window)
            except error.XError:
                pass
        while waiting and time.monotonic() < deadline:
            for window in list(waiting):
                try:
                    if window.get_geometry().x <= OFF_SCREEN:
                        waiting.remove(window)
                except error.XError:
                    waiting.remove(window)
            if waiting:
                time.sleep(0.001)

    def converge(self, off_screen=False):
        """
        Asks lg_wm to give the window its geometry, layer and visibility.

        off_screen: move the window out of sight in place of hiding it, and
        return when it is there. For a window that is about to go away for good.
        """
        with self.lock:
            cmd = self._get_command(off_screen)
            logger.debug('running: {}'.format(cmd))

            try:
                self._send(cmd[1])
            except Exception:
                try:
                    subprocess.check_call(cmd, close_fds=True)
                except Exception:
                    logger.exception('failed to run {}'.format(cmd))

            if off_screen and self.geometry:
                try:
                    # one X connection for the process, used by one thread at a time
                    with ManagedWindow._x_lock:
                        self._wait_off_screen()
                except Exception:
                    logger.exception('could not follow the window off the screen')
                # The compositor takes a window's new place into account when it next draws. A window
                # destroyed before that is faded out where it was.
                time.sleep(OFF_SCREEN_SETTLE)

# vim: tabstop=8 expandtab shiftwidth=4 softtabstop=4
