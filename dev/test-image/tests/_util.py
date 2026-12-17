"""Helpers for behaviour tests run in the harness's "new" container.

Tests are plain scripts in the vpros dialect (they run against the installed,
converted code, not the ROS sources). Exit 0 = pass, 1 = fail, 77 = skip.
MQ_HOST points at the run's private broker; DISPLAY at its Xvfb.
"""
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import traceback


class Skip(Exception):
    pass


def run(test):
    """Run test(); turn its outcome into the harness's exit codes."""
    try:
        test()
    except Skip as e:
        print('skip: %s' % e)
        sys.exit(77)
    except AssertionError as e:
        print('FAIL: %s' % e)
        sys.exit(1)
    except Exception:
        traceback.print_exc()
        sys.exit(1)
    print('ok')
    os._exit(0)  # vpros client threads are not daemons


def wait_until(pred, timeout, step=0.1):
    end = time.time() + timeout
    while time.time() < end:
        v = pred()
        if v:
            return v
        time.sleep(step)
    return pred()


class Node:
    """A node started like vplaunch does: python3 -m <module> __name:=<name> _param:=value."""

    def __init__(self, module, name, **params):
        self.dir = tempfile.mkdtemp(prefix=name + '_')
        self.log_path = os.path.join(self.dir, 'output.log')
        args = [sys.executable, '-m', module, '__name:=' + name]
        args += ['_%s:=%s' % kv for kv in params.items()]
        with open(self.log_path, 'w') as out:
            self.proc = subprocess.Popen(args, cwd=self.dir, stdout=out, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True,
                                         env=dict(os.environ, PYTHONUNBUFFERED='1'))

    @property
    def pid(self):
        return self.proc.pid

    def alive(self):
        return self.proc.poll() is None

    def log(self, lines=15):
        with open(self.log_path, errors='replace') as f:
            return ''.join(f.readlines()[-lines:])

    def stop(self):
        for sig, wait in ((signal.SIGTERM, 5), (signal.SIGKILL, 5)):
            try:
                os.killpg(self.proc.pid, sig)
            except ProcessLookupError:
                return
            try:
                self.proc.wait(timeout=wait)
                return
            except subprocess.TimeoutExpired:
                pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.stop()


class Collector:
    """Subscribe in this process and record what arrives."""

    def __init__(self, topic, msg_type):
        import visionport.vpros as rospy
        self.lock = threading.Lock()
        self.msgs = []
        rospy.Subscriber(topic, msg_type, self._cb)

    def _cb(self, msg):
        with self.lock:
            self.msgs.append(msg)

    def clear(self):
        with self.lock:
            self.msgs.clear()

    def count(self):
        with self.lock:
            return len(self.msgs)

    def values(self, attr='data'):
        with self.lock:
            return [getattr(m, attr) for m in self.msgs]


_LATE = r'''
import json, sys, time
import visionport.vpros as rospy
mod = __import__('visionport.vpros.models.%s.msg' % sys.argv[2], fromlist=[sys.argv[3]])
got = []
rospy.init_node('harness_late_subscriber', anonymous=True)
rospy.Subscriber(sys.argv[1], getattr(mod, sys.argv[3]), lambda m: got.append(m.data))
time.sleep(float(sys.argv[4]))
print(json.dumps(got), flush=True)
import os; os._exit(0)
'''


def late_subscribe(topic, pkg, type_name, secs=3.0):
    """Subscribe from a brand-new process (a late joiner) and return the .data it got."""
    out = subprocess.run([sys.executable, '-c', _LATE, topic, pkg, type_name, str(secs)],
                         capture_output=True, text=True, timeout=secs + 30)
    lines = [line for line in out.stdout.splitlines() if line.startswith('[')]
    if not lines:
        raise AssertionError('late subscriber failed: %s' % out.stderr[-500:])
    return json.loads(lines[-1])


def udp_ports(pid):
    """Local ports of the bound UDP sockets process `pid` holds."""
    inodes = set()
    fd_dir = '/proc/%d/fd' % pid
    for fd in os.listdir(fd_dir):
        try:
            target = os.readlink(os.path.join(fd_dir, fd))
        except OSError:
            continue
        if target.startswith('socket:['):
            inodes.add(target[8:-1])
    ports = set()
    for table in ('udp', 'udp6'):
        try:
            with open('/proc/%d/net/%s' % (pid, table)) as f:
                next(f)
                for line in f:
                    fields = line.split()
                    if fields[9] in inodes:
                        port = int(fields[1].rsplit(':', 1)[1], 16)
                        if port:
                            ports.add(port)
        except FileNotFoundError:
            pass
    return ports


def udp_socket():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    return s
