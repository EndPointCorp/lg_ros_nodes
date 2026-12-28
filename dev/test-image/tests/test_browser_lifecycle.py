"""ManagedBrowser / ManagedAdhocBrowser resource handling.

- close() closes the browser.log / browser_error.log handles (both classes);
- the aw-snap watchdog is one daemon thread, not a new non-daemon Timer every second;
- one shutdown hook for all browsers, and a closed browser is not kept alive by it.

No browser process is started: the classes are built and closed, which is
where the file handles and hooks are created and released.
"""
import gc
import os
import sys
import threading
import time
import weakref

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _util import run  # noqa: E402

import visionport.vpros as rospy  # noqa: E402


def open_logs(tmp_dir):
    found = []
    for fd in os.listdir('/proc/self/fd'):
        try:
            target = os.readlink('/proc/self/fd/' + fd)
        except OSError:
            continue
        if target.startswith(tmp_dir) and target.endswith('.log'):
            found.append(target)
    return sorted(found)


def non_daemon_threads():
    return {t for t in threading.enumerate() if not t.daemon and t is not threading.main_thread()}


def test():
    rospy.init_node('harness_test_browser')
    from lg_common import managed_browser
    from lg_common.managed_browser import ManagedBrowser
    from lg_common.managed_adhoc_browser import ManagedAdhocBrowser
    import visionport.vpros.core as core

    hooks_before = list(core._shutdown_handlers)
    threads_before = non_daemon_threads()

    for cls, slug in ((ManagedBrowser, 'harness_mb'), (ManagedAdhocBrowser, 'harness_mab')):
        b = cls(url='about:blank', slug=slug, binary='/bin/true')
        logs = open_logs(b.tmp_dir)
        assert len(logs) == 2, '%s: expected browser.log and browser_error.log open, got %r' % (cls.__name__, logs)
        b.close()
        assert open_logs(b.tmp_dir) == [], '%s.close() left log files open' % cls.__name__
        ref = weakref.ref(b)
        del b
        gc.collect()
        assert ref() is None, '%s: a closed browser is still referenced (shutdown hook?)' % cls.__name__

    w = ManagedBrowser(url='about:blank', slug='harness_awsnap', binary='/bin/true', reload_aw_snap=True)
    time.sleep(3.5)  # a few watchdog intervals
    added = non_daemon_threads() - threads_before
    assert not added, 'aw-snap watchdog left non-daemon threads: %r' % added

    hooks = [h for h in core._shutdown_handlers if h not in hooks_before]
    ours = [h for h in hooks if getattr(h, '__module__', '') == managed_browser.__name__]
    assert len(ours) == 1, 'expected one browser shutdown hook for 3 browsers, got %d' % len(ours)
    w.close()


run(test)
