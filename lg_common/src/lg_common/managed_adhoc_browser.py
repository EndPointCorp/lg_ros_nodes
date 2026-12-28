#!/usr/bin/env python3

import rospy
import time
import json

from lg_common import ManagedBrowser, ManagedWindow
from lg_msg_defs.msg import WindowGeometry
from lg_msg_defs.msg import ApplicationState
from lg_msg_defs.msg import ApplicationState
from lg_msg_defs.msg import AdhocBrowser, AdhocBrowsers

from lg_common.logger import get_logger
logger = get_logger('managed_adhoc_browser')


class ManagedAdhocBrowser(ManagedBrowser):
    def __init__(self, geometry=None, log_level=0, command_line_args=[],
                 default_args_removal=[],
                 extensions=[], binary='/usr/bin/google-chrome',
                 user_agent=None, slug=None, url=None, uid=None,
                 scene_slug=None, preload=False,
                 user_data_dir=None, kiosk=True, reload_aw_snap=False,
                 layer=ManagedWindow.LAYER_NORMAL):

        self.scene_slug = scene_slug
        self.slug = slug
        self.id = uid
        self.url = url
        self.geometry = geometry
        self.preload = preload
        self.log_level = log_level
        self.user_agent = user_agent
        self.binary = binary
        self.command_line_args = command_line_args
        self.default_args_removal = default_args_removal
        self.extensions = extensions
        self.timestamp = int(time.time())

        # we're pass up only the stuff that matters during browser launch
        super(ManagedAdhocBrowser, self).__init__(
            slug=slug,
            url=url,
            geometry=geometry,
            user_agent=user_agent,
            command_line_args=command_line_args,
            default_args_removal=default_args_removal,
            extensions=extensions,
            binary=binary,
            log_level=log_level,
            user_data_dir=user_data_dir,
            reload_aw_snap=reload_aw_snap,
            kiosk=kiosk,
            layer=layer)

    def __str__(self):
        return json.dumps({
            "slug": self.slug,
            "url": self.url,
            "uid": self.id,
            "x_offset": self.geometry.x,
            "y_offset": self.geometry.y,
            "width": self.geometry.width,
            "height": self.geometry.height,
            "extensions": self.extensions,
            "binary": self.binary,
            "user_agent": self.user_agent,
            "command_line_args": self.command_line_args,
            "default_args_removal": self.default_args_removal,
            "timestamp": self.timestamp
        })

    def __repr__(self):
        return self.__str__()

    def park(self):
        """
        Starts the browser with its window kept off the screen, for show() to bring on later.
        """
        self.window.set_parked(True)
        self.set_state(ApplicationState.VISIBLE)

    def is_warm(self):
        """
        Whether a parked browser is up and can take a page.
        """
        try:
            return bool(self.debug_pages())
        except Exception:
            return False

    def show(self, uid, url, geometry, scene_slug=None):
        """
        Turns a parked browser into the one a scene asked for: opens the scene's page in it
        and brings its window to the scene's place.
        """
        self.id = uid
        self.url = url
        self.scene_slug = scene_slug
        self.geometry = geometry
        self.timestamp = int(time.time())
        self.window.set_geometry(geometry)
        self.window.set_parked(False)
        self.window.converge()
        self.open_url(url)

    def close(self, delay=None):
        self.set_state(ApplicationState.STOPPED)
        self.clear_tmp_dir()
        self.close_log_files()
