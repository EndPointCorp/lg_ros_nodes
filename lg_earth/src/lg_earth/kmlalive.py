import os
import socket
import struct

import rospy
from lg_common.logger import get_logger
logger = get_logger('kmlalive')

KMLSYNC_PORT = 8765


def _proc_net_addr(family, host, port):
    """Format an address the way /proc/net/tcp{,6} prints it."""
    packed = socket.inet_pton(family, host)
    words = struct.unpack('={}I'.format(len(packed) // 4), packed)
    return '{}:{:04X}'.format(''.join('{:08X}'.format(w) for w in words), port)


def has_localhost_connection(pid, port=KMLSYNC_PORT):
    """
    True if process `pid` has a TCP socket with localhost:`port` at either
    end. Same answer as `lsof -Pn -p <pid> -a -i @localhost:<port>`, without
    forking a process that walks every mount and /proc entry.
    """
    wanted = {
        _proc_net_addr(socket.AF_INET, '127.0.0.1', port),
        _proc_net_addr(socket.AF_INET6, '::1', port),
        _proc_net_addr(socket.AF_INET6, '::ffff:127.0.0.1', port),
    }
    fd_dir = '/proc/{}/fd'.format(pid)
    inodes = set()
    for fd in os.listdir(fd_dir):
        try:
            target = os.readlink(os.path.join(fd_dir, fd))
        except OSError:
            continue  # closed since listdir
        if target.startswith('socket:['):
            inodes.add(target[8:-1])
    if not inodes:
        return False
    for table in ('tcp', 'tcp6'):
        try:
            with open('/proc/{}/net/{}'.format(pid, table)) as f:
                next(f)  # header
                for line in f:
                    fields = line.split()
                    if fields[9] in inodes and (fields[1] in wanted or fields[2] in wanted):
                        return True
        except FileNotFoundError:
            continue  # no IPv6 in this namespace
    return False


class KmlAlive:
    def __init__(self, earth_proc):
        self.earth_proc = earth_proc
        logger.debug("starting KMLALIVE process")
        self.timeout_period = rospy.get_param('~timeout_period', 5)
        self.initial_timeout = rospy.get_param('~initial_timeout', 60)
        rospy.Timer(rospy.Duration(10), self.keep_alive, oneshot=True)
        # only restart when worked is true, otherwise
        # it may have never worked
        self.worked = False

    def keep_alive(self, *args, **kwargs):
        logger.debug("just in first keep_alive")
        loop_timeout = 1
        counter = 0
        rospy.sleep(1)
        while not rospy.is_shutdown():
            try:
                pid = self.earth_proc.proc.watcher.proc.pid
            except AttributeError as e:
                counter = 0
                logger.warning("Earth proc doesn't exist {}".format(e))
                rospy.sleep(loop_timeout)
                continue
            try:
                connected = has_localhost_connection(pid)
            except OSError as e:
                logger.warning("Could not inspect sockets of {}: {}".format(pid, e))
                connected = False
            if connected:
                self.worked = True
                counter = 0
            else:
                counter += 1
                logger.info("found non zero value for {} counter at {}".format(pid, counter))
                if (counter > self.timeout_period and self.worked) or counter > self.initial_timeout:
                    logger.info("RELAUNCHING worked: {}  counter: {}".format(self.worked, counter))
                    self.earth_proc.handle_soft_relaunch()
                    counter = 0
                    self.worked = False
            rospy.sleep(loop_timeout)
