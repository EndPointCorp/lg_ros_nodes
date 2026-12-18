#!/usr/bin/env python3

"""
test_onboard - unit tests for onboard.py

offline tests - not requiring the ROS node itself to run.

"""


from configparser import ConfigParser
import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from xml.dom import minidom
import xml.etree.ElementTree as ET

import pytest
import rospkg

from lg_keyboard import OnboardConfig, OnboardLauncher
from lg_keyboard import onboard


class TestOnboardConfig(object):

    def test_onboard_config_basic(self):
        """
        Walks over everything in the class ...

        """
        config = OnboardConfig()
        assert "docking-enabled=false" in config.get_config()



def test_system_wide_launcher_uses_native_visibility(monkeypatch):
    viewport = onboard.WindowGeometry(x=100, y=200, width=1024, height=768)
    managed_window = Mock()
    managed_window.lookup_viewport_geometry.return_value = viewport
    managed_app = Mock()
    monkeypatch.setattr(onboard, 'ManagedWindow', managed_window)
    monkeypatch.setattr(onboard, 'ManagedApplication', managed_app)
    enable_accessibility = Mock()
    monkeypatch.setattr(onboard.subprocess, 'run', enable_accessibility)
    monkeypatch.setenv('DBUS_SESSION_BUS_ADDRESS', 'unix:path=/run/user/1000/bus')

    launcher = OnboardLauncher(None, 'wall_a', system_wide=True)
    args, kwargs = managed_app.call_args
    config_home = Path(kwargs['env']['XDG_CONFIG_HOME'])
    try:
        assert args[0] == ['/usr/bin/onboard', '-x', '100', '-y', '840', '-s', '1024x128']
        assert kwargs['window'] is None
        managed_window.assert_not_called()
        assert kwargs['env']['DBUS_SESSION_BUS_ADDRESS'] == 'unix:path=/run/user/1000/bus'
        assert kwargs['env']['GSETTINGS_BACKEND'] == 'keyfile'

        settings = ConfigParser(interpolation=None)
        keyfile = config_home / 'glib-2.0' / 'settings' / 'keyfile'
        with keyfile.open(encoding='utf-8') as profile:
            settings.read_file(profile)
        assert settings['org/onboard/auto-show'].getboolean('enabled')
        assert not settings['org/onboard/auto-show'].getboolean('hide-on-key-press')
        assert 'reposition-method-floating' not in settings['org/onboard/auto-show']
        assert settings['org/onboard/window'].getboolean('force-to-top')
        assert settings['org/onboard/icon-palette'].getboolean('in-use')
        assert settings['org/onboard/icon-palette']['window-handles'] == "''"
        assert settings['org/onboard/lockdown'].getboolean('disable-quit')
        assert settings['org/onboard/icon-palette/landscape'].getint('x') == 1044
        assert settings['org/onboard/icon-palette/landscape'].getint('y') == 888
        assert settings['org/gnome/desktop/interface'].getboolean('toolkit-accessibility')

        layout = ET.parse(config_home / 'Kiosk_en.onboard')
        for layer in ('alpha', 'numbers'):
            panel = layout.find(f".//panel[@layer='{layer}']")
            assert panel.find("key[@id='hide']") is not None
            assert panel.find("key[@id='SPCE']") is not None
            assert panel.find("key[@id='RGHT']") is not None
        with minidom.parse(str(config_home / 'Compact-Alpha.svg')) as svg:
            keys = {rect.getAttribute('id'): rect for rect in svg.getElementsByTagName('rect')}
            assert float(keys['hide'].getAttribute('x')) > float(keys['SPCE'].getAttribute('x'))

        launcher.start()
        assert [call.args[0][-2:] for call in enable_accessibility.call_args_list] == [
            ['IsEnabled', '<true>'],
            ['ScreenReaderEnabled', '<true>'],
        ]
        managed_app.return_value.set_state.assert_called_once_with(onboard.ApplicationState.VISIBLE)
    finally:
        launcher.on_shutdown()
    managed_app.return_value.set_state.assert_called_with(onboard.ApplicationState.STOPPED)
    assert not config_home.exists()



def test_native_profile_can_pin_to_viewport(tmp_path):
    viewport = onboard.WindowGeometry(x=512, y=0, width=512, height=768)
    OnboardConfig().write_session_settings(tmp_path, viewport, pin_to_viewport=True)

    settings = ConfigParser(interpolation=None)
    keyfile = tmp_path / 'glib-2.0' / 'settings' / 'keyfile'
    with keyfile.open(encoding='utf-8') as profile:
        settings.read_file(profile)

    assert settings['org/onboard/auto-show']['reposition-method-floating'] == "'none'"
    assert settings['org/onboard/icon-palette/landscape'].getint('x') == 944



def test_pinned_launcher_reserves_monitor_minimum(monkeypatch):
    viewport = onboard.WindowGeometry(x=2840, y=1240, width=960, height=540)
    managed_window = Mock()
    managed_window.lookup_viewport_geometry.return_value = viewport
    managed_app = Mock()
    monitor = Mock()
    monitor.get_geometry.return_value = SimpleNamespace(x=0, y=0, width=3840, height=2160)
    monitor.get_width_mm.return_value = 344
    monitor_at_point = Mock(return_value=monitor)
    monkeypatch.setattr(onboard, 'ManagedWindow', managed_window)
    monkeypatch.setattr(onboard, 'ManagedApplication', managed_app)
    monkeypatch.setattr(onboard, '_get_monitor_at_point', monitor_at_point)

    for height_mm, height, y in ((195, 240, 1540), (150, 288, 1492)):
        monitor.get_height_mm.return_value = height_mm
        launcher = OnboardLauncher(None, 'touchscreen', system_wide=True, pin_to_viewport=True)
        try:
            assert managed_app.call_args.args[0] == [
                '/usr/bin/onboard', '-x', '2840', '-y', str(y), '-s', f'960x{height}',
            ]
        finally:
            launcher.on_shutdown()
    assert monitor_at_point.call_count == 2
    monitor_at_point.assert_called_with(3320, 1510)

    monitor.get_height_mm.return_value = 60
    managed_app.reset_mock()
    with pytest.raises(onboard.OnboardViewportException, match="cannot fit in viewport 'touchscreen'"):
        OnboardLauncher(None, 'touchscreen', system_wide=True, pin_to_viewport=True)
    managed_app.assert_not_called()

    monitor.get_height_mm.return_value = 195
    monitor.get_width_mm.return_value = 180
    with pytest.raises(onboard.OnboardViewportException, match="requires at least 1067x222"):
        OnboardLauncher(None, 'touchscreen', system_wide=True, pin_to_viewport=True)
    managed_app.assert_not_called()


def test_native_keyboard_minimum_falls_back_without_monitor_metadata(monkeypatch):
    viewport = onboard.WindowGeometry(x=0, y=0, width=400, height=180)
    monkeypatch.setattr(onboard, '_get_monitor_at_point', lambda x, y: None)
    assert onboard._native_keyboard_minimum(viewport) == (150, 100)


if __name__ == "__main__":
    test_pkg = "lg_keyboard"
    test_name = "test_onboard"
    test_dir = os.path.join(rospkg.get_test_results_dir(env=None), test_pkg)
    pytest_result_path = os.path.join(test_dir, "rosunit-%s.xml" % test_name)
    # run only itself
    test_path = os.path.abspath(os.path.abspath(__file__))
    pytest.main("-vv -rfsX -s --junit-xml=%s %s" % (pytest_result_path, test_path))
