"""kmlalive's /proc socket check, run where it really runs (the image's kernel view and Python)."""
import os
import socket
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _util import run  # noqa: E402

import visionport.vpros as rospy  # noqa: E402

CLIENT = 'import socket, sys, time; s = socket.socket(%d); s.connect((sys.argv[1], int(sys.argv[2]))); time.sleep(30)'


def test():
    rospy.init_node('harness_test_kmlalive')
    from lg_earth.kmlalive import has_localhost_connection

    assert has_localhost_connection(os.getpid(), 1) is False, 'no sockets should mean False'
    for family, host in ((socket.AF_INET, '127.0.0.1'), (socket.AF_INET6, '::1')):
        srv = socket.socket(family)
        try:
            srv.bind((host, 0))
        except OSError:
            if family == socket.AF_INET6:
                continue  # no IPv6 loopback in this container
            raise
        srv.listen()
        port = srv.getsockname()[1]
        child = subprocess.Popen([sys.executable, '-c', CLIENT % int(family), host, str(port)])
        try:
            time.sleep(1)
            assert has_localhost_connection(child.pid, port), '%s: connected client not seen' % host
            assert not has_localhost_connection(child.pid, port + 1), '%s: wrong port matched' % host
        finally:
            child.kill()
            child.wait()
            srv.close()


run(test)
