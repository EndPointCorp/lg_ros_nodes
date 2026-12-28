"""The Street View server stops flooding its pov topic.

It ticks at 180/s. An unchanged pov should only be republished about once a
second, and nothing at all while the viewer is hidden; becoming visible again
should republish promptly.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _util import Collector, Node, run, wait_until  # noqa: E402

import visionport.vpros as rospy  # noqa: E402
from visionport.vpros.models.geometry_msgs.msg import Quaternion  # noqa: E402
from visionport.vpros.models.lg_msg_defs.msg import ApplicationState  # noqa: E402

TYPE = 'harnesssv'  # own topic namespace, so nothing else talks to it


def test():
    rospy.init_node('harness_test_sv')
    pov = Collector('/%s/pov' % TYPE, Quaternion)
    state = rospy.Publisher('/%s/state' % TYPE, ApplicationState, queue_size=1)

    with Node('lg_sv.scripts.server', 'harness_sv_server', server_type=TYPE) as sv:
        assert wait_until(lambda: pov.count() > 0, 30), 'server never published a pov:\n' + sv.log()
        time.sleep(1)
        pov.clear()
        time.sleep(4)
        n = pov.count()
        assert 2 <= n <= 8, 'idle and visible: expected about 1 pov/s over 4s, got %d' % n

        state.publish(ApplicationState(state='HIDDEN'))
        time.sleep(1)
        pov.clear()
        time.sleep(3)
        assert pov.count() == 0, 'hidden: expected no pov, got %d in 3s' % pov.count()

        state.publish(ApplicationState(state='VISIBLE'))
        assert wait_until(lambda: pov.count() > 0, 3), 'no pov within 3s of becoming visible again'
        assert sv.alive(), 'server died:\n' + sv.log()


run(test)
