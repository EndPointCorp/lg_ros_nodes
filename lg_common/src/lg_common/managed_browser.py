import sys
import rospy
import socket
import shutil
import os
from pathlib import Path
import requests
import threading
import time
import weakref
import base64
import json
import struct
from urllib.parse import urlparse

from lg_common import ManagedApplication, ManagedWindow
from lg_common.tcp_relay import TCPRelay
from lg_msg_defs.msg import ApplicationState
from tornado.websocket import websocket_connect
from filelock import FileLock

from lg_common.logger import get_logger
logger = get_logger('managed_browser')

DEFAULT_BINARY = '/usr/bin/google-chrome'
DEBUG_TIMEOUT = 2
DEBUG_REPLY_WAIT = 0.1
DEFAULT_ARGS = [
    '--no-first-run',
    '--no-sandbox',
    '--test-type',  # only needed to ignore --no-sandbox's warning message
    '--allow-file-access-from-files',
    '--allow-running-insecure-content',
    '--disable-default-apps',
    '--disable-java',
    '--disable-session-storage',
    '--disable-translate',
    '--touch-events=enabled',
    '--disable-touch-editing',
    '--disable-pinch',
    '--overscroll-history-navigation=0',
    '--v=1',
    '--autoplay-policy=no-user-gesture-required',
    '--check-for-update-interval=1209600',
    '--simulate-outdated-no-au=\'Tue, 31 Dec 2099 23:59:59 GMT\'',
    '--ignore-gpu-blacklist',
    '--ignore-gpu-blocklist',
    '--enable-gpu-rasterization',
    '--enable-features=VaapiVideoDecoder,VaapiVideoEncoder,CanvasOopRasterization',
    '--disable-gpu-driver-bug-workarounds',
    '--disable-features=UseChromeOSDirectVideoDecoder',
]


def set_interval(func, sec):
    """Call func every sec seconds on a single daemon thread."""
    def loop():
        while not rospy.is_shutdown():
            time.sleep(sec)
            try:
                func()
            except Exception as e:
                logger.warning("Interval callback %s failed: %s" % (func, e))
    t = threading.Thread(target=loop, daemon=True)
    t.start()
    return t


# Browsers still alive at shutdown get their tmp dirs purged. Held weakly so
# the shutdown hook itself doesn't keep closed browsers alive. A pool creates
# its browsers from several threads, so both are only touched under the lock.
_live_browsers_lock = threading.Lock()
_live_browsers = weakref.WeakSet()
_shutdown_hook_registered = False


def _clear_live_tmp_dirs():
    with _live_browsers_lock:
        browsers = list(_live_browsers)
    for browser in browsers:
        browser.clear_tmp_dir()


class ManagedBrowser(ManagedApplication):
    def __init__(
        self,
        url=None,
        slug=None,
        kiosk=True,
        user_data_dir=None,
        geometry=None,
        binary=DEFAULT_BINARY,
        remote_debugging_port=None,
        app=False,
        reload_aw_snap=False,
        shell=True,
        command_line_args=[],
        default_args_removal=[],
        disk_cache_size=314572800,
        log_level=0,
        extensions=[],
        log_stderr=False,
        user_agent='',
        pepper_flash_dir='/home/lg/inc/PepperFlash',
        pnacl_dir='/home/lg/inc/pnacl',
        layer=ManagedWindow.LAYER_NORMAL,
        **kwargs
    ):

        # If no slug provided, attempt to use the node name.
        if slug is None:
            try:
                slug = rospy.get_name().lstrip('/')
            except Exception as e:
                sys.stderr.write('Could not resolve slug for this browser!')
                sys.stderr.write(' * Has your node been initialized?')
                raise e

        cmd = [binary]

        if user_agent:
            cmd.append('--user-agent={}'.format(user_agent))

        # If no debug port provided, pick one.
        if remote_debugging_port is None:
            remote_debugging_port = ManagedBrowser.get_os_port()
        self.debug_port = ManagedBrowser.get_os_port()

        self.relay = TCPRelay(self.debug_port, remote_debugging_port)

        if log_stderr:
            cmd.append('--enable-logging=stderr')
        else:
            cmd.append('--enable-logging')
        cmd.append('--remote-debugging-port={}'.format(self.debug_port))
        cmd.append('--log-level={}'.format(log_level))

        self.USER_DATA_DIR_PREFIX = '/tmp/user_data_dirs/'
        if user_data_dir:
            self.user_data_dir = self.USER_DATA_DIR_PREFIX + user_data_dir
        else:
            self.user_data_dir = None

        self.tmp_dir = '/tmp/lg_browser_{}'.format(slug)
        logger.debug(f'user_data_dir is {self.user_data_dir} and tmp is {self.tmp_dir}')
        logger.debug('clearing tmp dir {}'.format(self.tmp_dir))
        self.clear_tmp_dir()
        self.pepper_flash_dir = pepper_flash_dir
        self.pnacl_dir = pnacl_dir
        self.init_tmp_dir()

        cmd.append('--user-data-dir={}'.format(self.tmp_dir))
        cmd.append('--disk-cache-dir={}'.format(self.tmp_dir))
        cmd.append('--crash-dumps-dir={}/crashes'.format(self.tmp_dir))

        if extensions:
            for extension in extensions:
                if not os.path.isdir(extension):
                    extensions.remove(extension)
                    logger.warning("Could not load extension from %s because dir does not exist" % extension)
            if extensions:
                cmd.append('--load-extension={}'.format(','.join(extensions)))

        global DEFAULT_ARGS
        remove_default_args = str(rospy.get_param('~remove_default_args', rospy.get_param('/remove_default_args', "false"))).lower() == "true"
        if remove_default_args:
            DEFAULT_ARGS = ['--no-first-run']
        for _cmd in default_args_removal:
            if _cmd in DEFAULT_ARGS:
                DEFAULT_ARGS.remove(_cmd)

        cmd.extend(DEFAULT_ARGS)
        logger.debug(f"cmd is {cmd} and default args is {remove_default_args}")
        if command_line_args != []:
            cmd.extend(command_line_args)

        # All remaining kwargs are mapped to command line args.
        # _ is replaced with -.
        def consume_kwarg(item):
            key, value = item
            arg = '--{}'.format(key.replace('_', '-'))
            if value is None:
                return arg

            if isinstance(value, bool):
                arg += '=' + str(value).lower()
            else:
                arg += '=' + str(value)
            return arg

        args = list(map(consume_kwarg, iter(kwargs.items())))
        cmd.extend(args)

        url = self.with_api_token(url)

        if app:
            cmd.append('--app={}'.format(url))
        else:
            if kiosk:
                cmd.append('--kiosk')
                pass
            if url is not None:
                cmd.append(url)

        # finishing command line and piping output to logger
        logger.debug("Starting cmd: %s" % cmd)

        # Different versions of Chrome use different window instance names.
        # Matching the tmp_dir should work for all of them.
        w_instance = 'google-chrome ({})'.format(self.tmp_dir)
        window = ManagedWindow(
            w_instance=w_instance,
            geometry=geometry,
            chrome_kiosk_workaround=kiosk,
            layer=layer,
        )

        logger.debug("Command {}".format(cmd))

        if (reload_aw_snap):
            self.set_aw_snap_timer()

        # clean up after thyself
        global _shutdown_hook_registered
        with _live_browsers_lock:
            _live_browsers.add(self)
            if not _shutdown_hook_registered:
                rospy.on_shutdown(_clear_live_tmp_dirs)
                _shutdown_hook_registered = True

        self.log_files = (
            open('/{}/browser.log'.format(self.tmp_dir), 'w'),
            open('/{}/browser_error.log'.format(self.tmp_dir), 'w'),
        )
        super(ManagedBrowser, self).__init__(cmd=cmd, window=window, stdout=self.log_files[0], stderr=self.log_files[1])

    def close(self):
        super(ManagedBrowser, self).close()
        self.close_log_files()

    def close_log_files(self):
        for f in self.log_files:
            f.close()

    @staticmethod
    def with_api_token(url):
        """
        Returns the url with the token of its API added, for the sites the head node lists.
        """
        try:
            headers_response = requests.get('http://lg-head/lg/api_headers.html', timeout=5)
            headers_response.raise_for_status()
            api_configs = headers_response.json()
            if not isinstance(api_configs, list):
                api_configs = [api_configs]
            for api_config in api_configs:
                match_pattern = api_config.get('match', '')
                api_url = api_config.get('api_url', '')
                api_headers = api_config.get('headers', {})
                if match_pattern and api_url and match_pattern in url:
                    response = requests.get(api_url, headers=api_headers, timeout=5, verify=False)
                    response.raise_for_status()
                    api_token = response.json()['token']
                    if api_token:
                        separator = '&' if '?' in url else '?'
                        url = f'{url}{separator}token={api_token}'
                    else:
                        logger.warning(f"Empty token from api_url {api_url}")
                    break
        except Exception as e:
            logger.info(f"API headers check: {e}")
        return url

    def debug_pages(self):
        """
        The pages of the running browser, as its debugging port lists them.
        """
        targets = requests.get('http://localhost:{}/json/list'.format(self.debug_port), timeout=DEBUG_TIMEOUT).json()
        return [t for t in targets if t.get('type') == 'page']

    def open_url(self, url):
        """
        Shows url in the page the running browser has open.
        """
        page = self.debug_pages()[0]
        self._debug_command(page['webSocketDebuggerUrl'], 'Page.navigate', {'url': self.with_api_token(url)})

    @staticmethod
    def _debug_command(ws_url, method, params):
        """
        Sends one command to a page of the browser over its debugging websocket.
        """
        target = urlparse(ws_url)
        payload = json.dumps({'id': 1, 'method': method, 'params': params}).encode('utf-8')
        if len(payload) < 126:
            head = bytes([0x81, 0x80 | len(payload)])
        elif len(payload) < 65536:
            head = bytes([0x81, 0x80 | 126]) + struct.pack('!H', len(payload))
        else:
            head = bytes([0x81, 0x80 | 127]) + struct.pack('!Q', len(payload))
        mask = os.urandom(4)
        frame = head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        with socket.create_connection((target.hostname, target.port), timeout=DEBUG_TIMEOUT) as sock:
            sock.sendall((
                'GET {} HTTP/1.1\r\nHost: {}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                'Sec-WebSocket-Key: {}\r\nSec-WebSocket-Version: 13\r\n\r\n'
            ).format(target.path, target.netloc, base64.b64encode(os.urandom(16)).decode()).encode())
            reply = b''
            while b'\r\n\r\n' not in reply:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                reply += chunk
            if b' 101 ' not in reply.split(b'\r\n', 1)[0]:
                raise IOError('the browser refused the debugging connection')
            sock.sendall(frame)
            # The browser answers once the page's server has: that is not waited for.
            sock.settimeout(DEBUG_REPLY_WAIT)
            try:
                sock.recv(4096)
            except socket.timeout:
                pass

    def post_init(self):
        super(ManagedBrowser, self).post_init()

        if self.user_data_dir:
            #self.add_respawn_handler(self.clear_link)
            pass
        else:
            self.add_respawn_handler(self.clear_tmp_dir)
        self.add_respawn_handler(self.init_tmp_dir)
        self.add_state_handler(self.control_relay)

    def init_tmp_dir(self):
        """
        Creates the tmp dir
        then links in the path to Chrome components like PepperFlash
        then replaces the path in the latest-copmponent-updated-flash file
        """

        if os.path.exists(self.tmp_dir):
            if self.user_data_dir:
                return  # this is fine
            else:
                logger.debug("Temp dir exists for chrome already")
        try:
            if self.user_data_dir:
                # just in case make the user_data_dir directory
                logger.debug(f"ZZZ making user_data_dir {self.user_data_dir}")
                os.makedirs(self.user_data_dir, exist_ok=True)

                # lockfile so different processes don't try to use the same user_data_dir
                lock = FileLock(self.user_data_dir + '.lock', timeout=3)
                with lock:
                    logger.debug(f"Starting lock")
                    if not os.path.exists(self.user_data_dir):
                        logger.debug(f'user_data_dir does not exists')
                        os.makedirs(self.user_data_dir, exist_ok=True)
                        self.tmp_dir = self.user_data_dir
                    elif not os.path.lexists(self.user_data_dir + '/SingletonCookie') and not os.path.lexists(self.user_data_dir + '/SingletonSocket') and not os.path.lexists(self.user_data_dir + '/in_use'):
                        # user data dir exists, but has no singleton files
                        logger.debug(f'user data dir does exist and no singletons found')
                        with open(self.user_data_dir + '/in_use', 'w') as f:
                            f.write('why am I like this')
                        self.tmp_dir = self.user_data_dir
                    else:
                        logger.debug(f'user_data_dir exists {self.user_data_dir}, copying to tmp_dir {self.tmp_dir} contains {os.listdir(self.user_data_dir)}')
                        shutil.copytree(self.user_data_dir, self.tmp_dir, dirs_exist_ok=True, symlinks=True)

                        self.actually_clear_links()
                        logger.debug(f'copy finished, tmp_dir {self.tmp_dir} now contains {os.listdir(self.tmp_dir)}')
                    logger.debug(f"ending lock")
            else:
                os.makedirs(self.tmp_dir, exist_ok=True)
        except Exception:
            logger.exception("Error trying to make the tmp dir, could exist already")

    def actually_clear_links(self):
        if os.path.lexists(self.tmp_dir + '/SingletonCookie'):
            os.remove(self.tmp_dir + '/SingletonCookie')
        if os.path.lexists(self.tmp_dir + '/SingletonSocket'):
            os.remove(self.tmp_dir + '/SingletonSocket')
        if os.path.lexists(self.tmp_dir + '/SingletonLock'):
            os.remove(self.tmp_dir + '/SingletonLock')
        if os.path.lexists(self.tmp_dir + '/in_use'):
            os.remove(self.tmp_dir + '/in_use')
        return

    def clear_link(self):
        logger.debug(f"about to clear link for {self.user_data_dir} with {self.tmp_dir}")
        if self.user_data_dir == self.tmp_dir or self.tmp_dir.startswith(self.USER_DATA_DIR_PREFIX):
            logger.debug("Not clearing link because user_data_dir is the same as tmp_dir, saving data")
            self.actually_clear_links()
            return
        logger.debug(f"clearing link because {self.user_data_dir} is not the same as {self.tmp_dir}")
        shutil.rmtree(self.tmp_dir, ignore_errors=True)

    def clear_tmp_dir(self):
        """
        Clears out all temporary files and disk cache for this instance.
        """
        if self.user_data_dir:
            logger.debug(f'clear_tmp_dir calling clear link fo {self.tmp_dir}')
            self.clear_link()
            return
        try:
            logger.debug("Purging ManagedBrowser directory: %s" % self.tmp_dir)
            shutil.rmtree(self.tmp_dir)
        except OSError as e:
            logger.debug("Could not purge the %s directory because %s" % (self.tmp_dir, e))

    @staticmethod
    def get_os_port():
        """
        Lets the OS assign a port number.
        """
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.bind(('', 0))
        port = sock.getsockname()[1]
        sock.close()
        return port

    def list_pages_available_for_debug(self):
        debug_url = 'http://localhost:{}/json/list'.format(self.debug_port)
        return requests.get(debug_url, timeout=2).json()

    def set_aw_snap_timer(self):
        self.aw_snap_interval = set_interval(self.check_alive_and_reload, 1)

    def check_alive_and_reload(self):
        if not self.check_alive():
            logger.error("Browser is probably dead")
            self.reload_page()

    def reload_page(self):
        pid = self.proc.get_pid()
        if pid:
            cmd = "DISPLAY=:0 xdotool search --onlyvisible --all --pid {} --class Chrome windowfocus key F5".format(pid)
            os.system(cmd)

    def check_alive(self):
        return len(self.list_pages_available_for_debug()) > 0

    def send_debug_sock_msg(self, msg):
        """
        Writes a string to the browser's debug web socket.
        """
        logger.warning(
            'ManagedBrowser.send_debug_sock_msg() probably not yet working'
        )
        ws_url = 'ws://localhost:{}'.format(self.debug_port)
        conn = yield websocket_connect(ws_url, connect_timeout=1)
        conn.write_message(msg)
        conn.close()

    def control_relay(self, state):
        if state == ApplicationState.STOPPED:
            self.relay.stop()

        elif state == ApplicationState.SUSPENDED:
            self.relay.start()

        elif state == ApplicationState.HIDDEN:
            self.relay.start()

        elif state == ApplicationState.VISIBLE:
            self.relay.start()

# vim: tabstop=8 expandtab shiftwidth=4 softtabstop=4
