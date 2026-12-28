#!/usr/bin/env python3

import rospy

from lg_msg_defs.msg import StringArray
from lg_keyboard import ROS_NODE_NAME
from lg_keyboard import OnboardLauncher
from lg_keyboard import OnboardViewportException
from lg_common.helpers import run_with_influx_exception_handler
from lg_common.logger import get_logger
logger = get_logger('onboard')


def main():
    rospy.init_node(ROS_NODE_NAME)
    viewport = rospy.get_param("~viewport", None)
    config_path = rospy.get_param("~config_path", None)
    system_wide = rospy.get_param("~system_wide", False)
    pin_to_viewport = rospy.get_param("~pin_to_viewport", False)

    if not viewport:
        message = "No viewport set for OnboardManager - dying"
        logger.error(message)
        raise OnboardViewportException(message)

    onboard_launcher = OnboardLauncher(
        config_path, viewport, system_wide=system_wide, pin_to_viewport=pin_to_viewport
    )
    rospy.on_shutdown(onboard_launcher.on_shutdown)
    if system_wide:
        onboard_launcher.start()
    else:
        onboard_activate_subscriber = rospy.Subscriber("/lg_onboard/activate",
                                                       StringArray,
                                                       onboard_launcher.handle_activate)
    logger.debug("Started, spinning %s ..." % ROS_NODE_NAME)
    rospy.spin()


if __name__ == "__main__":
    run_with_influx_exception_handler(main, ROS_NODE_NAME)
