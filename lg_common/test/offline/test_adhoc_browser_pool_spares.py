#!/usr/bin/env python3

PKG = 'lg_common'
NAME = 'test_adhoc_browser_pool_spares'

import unittest

from unittest.mock import patch

from lg_common import adhoc_browser_pool
from lg_common.adhoc_browser_pool import AdhocBrowserPool
from lg_msg_defs.msg import AdhocBrowser, ApplicationState


class FakeBrowser(object):
    """
    Stands in for ManagedAdhocBrowser: starts no Chrome, records what the pool does with it.
    """
    made = []

    def __init__(self, geometry=None, binary=None, extensions=None, url=None, uid=None, **kwargs):
        self.geometry = geometry
        self.binary = binary
        self.extensions = extensions
        self.url = url
        self.id = uid
        self.parked = False
        self.shown = False
        self.closed = False
        self.warm = True
        self.fail_show = False
        self.state = None
        FakeBrowser.made.append(self)

    def park(self):
        self.parked = True

    def is_warm(self):
        return self.warm

    def show(self, uid, url, geometry, scene_slug=None):
        if self.fail_show:
            raise IOError('the browser is gone')
        self.id = uid
        self.url = url
        self.geometry = geometry
        self.shown = True

    def set_state(self, state):
        self.state = state

    def close(self):
        self.closed = True


def scene_browser(url='http://example.com/', width=800, height=600, **attrs):
    browser = AdhocBrowser()
    browser.url = url
    browser.version = 'stable'
    browser.kiosk = True
    browser.geometry.width = width
    browser.geometry.height = height
    for name, value in attrs.items():
        setattr(browser, name, value)
    return browser


class TestAdhocBrowserPoolSpares(unittest.TestCase):
    shutdown = False

    def make_pool(self, spares):
        """
        A pool with its spare browsers started, as it is some seconds after its node came up.
        """
        params = {'~spare_browsers': spares}
        patches = [
            patch.object(adhoc_browser_pool.rospy, 'get_param',
                         side_effect=lambda name, default=None: params.get(name, default)),
            patch.object(adhoc_browser_pool.rospy, 'is_shutdown', side_effect=lambda: self.shutdown),
            patch.object(adhoc_browser_pool.rospy, 'on_shutdown'),
            patch.object(adhoc_browser_pool, 'ManagedAdhocBrowser', FakeBrowser),
            patch.object(AdhocBrowserPool, '_init_service'),
            # the pool refills on a timer: the tests do it when they mean to
            patch.object(AdhocBrowserPool, '_prepare_spares'),
        ]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        FakeBrowser.made = []
        pool = AdhocBrowserPool('center', '/nonexistent/', 0, 0)
        pool._fill_spares()
        return pool

    def create(self, pool, browsers):
        incoming = {'browser{}'.format(n): browser for n, browser in enumerate(browsers)}
        pool._create_browsers(list(incoming), incoming)

    def test_spares_are_started_parked(self):
        pool = self.make_pool(2)
        self.assertEqual(2, len(pool.spares))
        self.assertEqual(2, len(FakeBrowser.made))
        self.assertTrue(all(spare.parked for spare in pool.spares))

    def test_scene_browser_is_shown_in_a_spare(self):
        pool = self.make_pool(1)
        spare = pool.spares[0]
        self.create(pool, [scene_browser()])
        self.assertIs(spare, pool.browsers['browser0'])
        self.assertTrue(spare.shown)
        self.assertEqual([], pool.spares)
        self.assertEqual(1, len(FakeBrowser.made))

    def test_more_browsers_than_spares_start_the_rest(self):
        pool = self.make_pool(2)
        spares = list(pool.spares)
        self.create(pool, [scene_browser(), scene_browser(), scene_browser()])

        shown = [browser for browser in pool.browsers.values() if browser.shown]
        started = [browser for browser in pool.browsers.values() if not browser.shown]
        self.assertEqual(3, len(pool.browsers))
        self.assertCountEqual(spares, shown)
        self.assertEqual(1, len(started))
        self.assertFalse(started[0].parked)
        self.assertEqual(ApplicationState.VISIBLE, started[0].state)
        self.assertEqual([], pool.spares)

    def test_scene_browsers_are_removed_together(self):
        pool = self.make_pool(2)
        self.create(pool, [scene_browser(), scene_browser(), scene_browser()])
        browsers = list(pool.browsers.values())
        pool._destroy_browsers_ids(list(pool.browsers))
        self.assertTrue(all(browser.closed for browser in browsers))
        self.assertEqual({}, pool.browsers)
        self.assertEqual({}, pool.browsers_info)

    def test_one_browser_failing_to_start_leaves_the_others(self):
        pool = self.make_pool(0)
        calls = []

        def start(uid, browser, initial_state=None):
            calls.append(uid)
            if uid == 'browser1':
                raise IOError('no such binary')

        with patch.object(pool, '_create_browser', new=start):
            self.create(pool, [scene_browser(), scene_browser(), scene_browser()])
        self.assertCountEqual(['browser0', 'browser1', 'browser2'], calls)

    def test_spares_come_back_after_a_scene_used_them(self):
        pool = self.make_pool(2)
        self.create(pool, [scene_browser(), scene_browser(), scene_browser()])
        pool._fill_spares()
        self.assertEqual(2, len(pool.spares))
        self.assertTrue(all(spare.parked and not spare.shown for spare in pool.spares))
        self.assertEqual(3, len(pool.browsers))

    def test_no_spare_is_started_once_the_node_shuts_down(self):
        pool = self.make_pool(2)
        spares = list(pool.spares)
        self.shutdown = True
        pool._close_spares()
        self.assertTrue(all(spare.closed for spare in spares))
        pool._fill_spares()
        self.assertEqual([], pool.spares)
        self.assertEqual(2, len(FakeBrowser.made))

    def test_spares_of_two_pools_on_a_viewport_have_their_own_names(self):
        pool = self.make_pool(1)
        with patch.object(adhoc_browser_pool.os, 'getpid', return_value=adhoc_browser_pool.os.getpid() + 1):
            pool.spares = []
            pool.spares_started = 0
            pool._fill_spares()
        self.assertEqual(2, len(set(browser.id for browser in FakeBrowser.made)))

    def test_no_spares_starts_every_browser(self):
        pool = self.make_pool(0)
        self.assertEqual([], pool.spares)
        self.create(pool, [scene_browser()])
        browser = pool.browsers['browser0']
        self.assertFalse(browser.shown)
        self.assertEqual(ApplicationState.VISIBLE, browser.state)

    def test_browser_with_special_settings_leaves_the_spare(self):
        pool = self.make_pool(1)
        spare = pool.spares[0]
        self.create(pool, [scene_browser(user_agent='test agent')])
        self.assertIsNot(spare, pool.browsers['browser0'])
        self.assertEqual([spare], pool.spares)

    def test_preloaded_browser_leaves_the_spare(self):
        pool = self.make_pool(1)
        spare = pool.spares[0]
        self.create(pool, [scene_browser(preload=True)])
        self.assertIsNot(spare, pool.browsers['browser0'])
        self.assertEqual(ApplicationState.STARTED, pool.browsers['browser0'].state)
        self.assertEqual([spare], pool.spares)

    def test_spare_that_is_not_up_is_not_used(self):
        pool = self.make_pool(1)
        spare = pool.spares[0]
        spare.warm = False
        self.create(pool, [scene_browser()])
        self.assertIsNot(spare, pool.browsers['browser0'])
        self.assertEqual(ApplicationState.VISIBLE, pool.browsers['browser0'].state)

    def test_spare_that_fails_to_show_is_replaced_by_a_started_browser(self):
        pool = self.make_pool(1)
        spare = pool.spares[0]
        spare.fail_show = True
        self.create(pool, [scene_browser()])
        self.assertTrue(spare.closed)
        self.assertIsNot(spare, pool.browsers['browser0'])
        self.assertEqual(ApplicationState.VISIBLE, pool.browsers['browser0'].state)

    def test_spare_of_the_asked_size_is_preferred(self):
        pool = self.make_pool(2)
        first, second = pool.spares
        second.geometry.width, second.geometry.height = 640, 480
        self.create(pool, [scene_browser(width=640, height=480)])
        self.assertIs(second, pool.browsers['browser0'])
        self.assertEqual([first], pool.spares)


if __name__ == '__main__':
    import rostest
    rostest.rosrun(PKG, NAME, TestAdhocBrowserPoolSpares)
