#!/usr/bin/env python3
"""Start every node script of some packages and see which stay up.

Each `<pkg>.scripts.<name>` is started the way vplaunch starts a node
(`python3 -m <module> __name:=<node>`), with default params, in its own
process group and working dir. After --secs it is either still running
("alive"), exited cleanly ("exit0"), or crashed. Run in two containers and
diffed by compare.py, so nodes that need params or hardware they don't have
fail the same way in both and are not reported.

Nodes are started --jobs at a time (starting one takes about a CPU second),
and each is watched for --secs after it has started, so all of them run side by
side and the whole step takes little longer than one node.

usage: smoke_nodes.py --site DIR --modules FILE --out FILE [--secs N] [--jobs N]
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

ERR_LINE = re.compile(r'^[A-Za-z_][\w.]*(Error|Exception|Exit|Interrupt)\b')


def signal_group(pid, sig):
    try:
        os.killpg(pid, sig)
    except (ProcessLookupError, PermissionError):
        pass


def summarize(log_path):
    try:
        with open(log_path, errors='replace') as f:
            lines = [line.rstrip() for line in f]
    except OSError:
        lines = []
    tb = any(line.startswith('Traceback (most recent call last)') for line in lines)
    err = next((line for line in reversed(lines) if ERR_LINE.match(line)), '')
    if not err:
        err = next((line for line in reversed(lines) if line.strip()), '')
    return tb, err[:300], lines[-12:]


def cpu_seconds(pid):
    try:
        with open('/proc/%d/stat' % pid) as f:
            fields = f.read().rsplit(')', 1)[1].split()
        return (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK')
    except (OSError, IndexError):
        return None


def start(mod, site, workdir):
    node = 'smoke_' + mod.replace('.scripts.', '_').replace('.', '_')
    cwd = tempfile.mkdtemp(dir=workdir)
    log = os.path.join(cwd, 'output.log')
    env = dict(os.environ, PYTHONPATH=site, PYTHONUNBUFFERED='1', PYTHONDONTWRITEBYTECODE='1')
    with open(log, 'w') as out:
        p = subprocess.Popen([sys.executable, '-m', mod, '__name:=' + node],
                             cwd=cwd, env=env, stdout=out, stderr=subprocess.STDOUT,
                             stdin=subprocess.DEVNULL, start_new_session=True)
    return p, log


def run_all(mods, site, secs, jobs, workdir):
    """--secs count from when a node has finished starting, so a busy machine does not make a node
    that would still crash look alive."""
    todo, running, results = list(mods), {}, {}
    while todo or running:
        now = time.time()
        for r in running.values():
            # started: it used no CPU for a moment after its imports (or it never rests)
            if r['started'] is None:
                used = cpu_seconds(r['proc'].pid)
                if used is not None:
                    if used - r['cpu'] >= 0.02 or used < 0.2:
                        r['cpu'], r['busy'] = used, now
                    if now - r['busy'] > 0.4 or now - r['since'] > 20:
                        r['started'] = now
        while todo and sum(r['started'] is None and r['proc'].poll() is None for r in running.values()) < jobs:
            mod = todo.pop(0)
            p, log = start(mod, site, workdir)
            running[mod] = {'proc': p, 'log': log, 'since': now, 'busy': now, 'cpu': 0, 'started': None}
        for mod, r in list(running.items()):
            p, rc = r['proc'], r['proc'].poll()
            if rc is None:
                if r['started'] is None or now - r['started'] < secs:
                    continue
                # a node whose main thread died takes a while to come down
                if now - r['started'] < secs + 15 and summarize(r['log'])[0]:
                    continue
            tb, err, tail = summarize(r['log'])
            results[mod] = {'status': 'alive' if rc is None else 'exit0' if rc == 0 else 'crash', 'rc': rc,
                            'traceback': tb, 'error': err, 'tail': tail}
            signal_group(p.pid, signal.SIGKILL)  # the node and anything it spawned
            p.wait()
            del running[mod]
        time.sleep(0.1)
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--site', required=True)
    ap.add_argument('--modules', required=True, help='file with the node modules to start, one per line')
    ap.add_argument('--out', required=True)
    ap.add_argument('--secs', type=float, default=8)
    ap.add_argument('--jobs', type=int, default=4)
    a = ap.parse_args()

    with open(a.modules) as f:
        mods = f.read().split()
    results = run_all(mods, a.site, a.secs, a.jobs, tempfile.mkdtemp(prefix='smoke_'))
    with open(a.out, 'w') as f:
        json.dump(results, f, indent=1, sort_keys=True)
    counts = {}
    for r in results.values():
        counts[r['status']] = counts.get(r['status'], 0) + 1
    print('%d node scripts: %s' % (len(results), ', '.join('%s %d' % kv for kv in sorted(counts.items()))))


if __name__ == '__main__':
    main()
