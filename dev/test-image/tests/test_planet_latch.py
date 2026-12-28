"""viewsync_relay publishes /earth/planet once per change, latched.

Every Earth viewsync datagram carries the planet. The relay should publish it
only when it changes, and latch it, so a subscriber that joins later (say a
restarted kmlsync) still learns the current planet.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _util import Collector, Node, late_subscribe, run, udp_ports, udp_socket, wait_until  # noqa: E402

import visionport.vpros as rospy  # noqa: E402
from visionport.vpros.models.std_msgs.msg import String  # noqa: E402


def test():
    rospy.init_node('harness_test_planet')
    sink = udp_socket()  # absorbs what the relay repeats
    tx = udp_socket()
    early = Collector('/earth/planet', String)

    with Node('lg_earth.scripts.viewsync_relay', 'harness_viewsync_relay',
              repeat_host='127.0.0.1', repeat_port=sink.getsockname()[1]) as relay:
        ports = wait_until(lambda: relay.alive() and udp_ports(relay.pid), 20)
        assert ports, 'relay never bound its listen socket:\n' + relay.log()
        port = min(ports)

        def send(planet, n):
            for _ in range(n):
                tx.sendto(('1,37.77,-122.41,1500,10,20,0,0,0,%s' % planet).encode(), ('127.0.0.1', port))
                time.sleep(0.02)

        send('earth', 30)
        assert wait_until(lambda: early.count() >= 1, 5), 'no /earth/planet at all:\n' + relay.log()
        time.sleep(1)
        assert early.values() == ['earth'], \
            '30 identical datagrams should give one planet message, got %r' % early.values()

        late = late_subscribe('/earth/planet', 'std_msgs', 'String')
        assert late[:1] == ['earth'], 'a late subscriber did not get the latched planet: %r' % late

        send('moon', 10)
        wait_until(lambda: early.count() >= 2, 5)
        time.sleep(0.5)
        assert early.values() == ['earth', 'moon'], \
            'a planet change should give exactly one new message, got %r' % early.values()
        assert relay.alive(), 'relay died:\n' + relay.log()


run(test)
