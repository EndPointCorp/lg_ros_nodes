#!/usr/bin/env python3

PKG = 'lg_common'
NAME = 'test_adhoc_browser_uscs_initial_state'

import rospy
import unittest
import json

from lg_common import InteractiveSpacesMessagesFactory
from lg_common.test_helpers import wait_for_assert_equal
from lg_msg_defs.srv import BrowserPool
from interactivespaces_msgs.msg import GenericMessage


class TestAdhocBrowser(unittest.TestCase):
    def setUp(self):
        rospy.wait_for_service('/browser_service/touchscreen', 10)
        self.touchscreen_browser_service = rospy.ServiceProxy('/browser_service/touchscreen', BrowserPool, persistent=False)
        self.message_factory = InteractiveSpacesMessagesFactory()
        # director scene publisher
        self.director_publisher = rospy.Publisher(
            '/director/scene',
            GenericMessage,
            queue_size=3
        )
        rospy.init_node("uscs_initial_state_testing", anonymous=True)
        rospy.sleep(3)

    def touchscreen_browsers(self):
        return json.loads(self.touchscreen_browser_service('{}').state)

    def test_1_adhoc_browser_pool_pulled_initial_state_from_uscs_service(self):
        # The pool only gets the initial state once the USCS service and the
        # web server serving it are up, which can take a while on a busy
        # machine, so wait for it instead of sleeping a fixed time.
        wait_for_assert_equal(lambda: len(self.touchscreen_browsers()), 1, 30)

        for browser_id, browser_data in list(self.touchscreen_browsers().items()):
            self.assertEqual(browser_data['binary'], '/usr/bin/google-chrome-stable')

        #cleanup
        self.director_publisher.publish(self.message_factory._get_message('test_no_browsers_msg'))

        # make sure browsers went away
        wait_for_assert_equal(lambda: len(self.touchscreen_browsers()), 0, 10)


if __name__ == '__main__':
    import rostest
    rostest.rosrun(PKG, NAME, TestAdhocBrowser)
