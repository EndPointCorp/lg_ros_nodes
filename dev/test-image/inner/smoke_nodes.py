#!/usr/bin/env python3
"""Start every node script of some packages and see which stay up.

Each `<pkg>.scripts.<name>` is started the way vplaunch starts a node
(`python3 -m <module> __name:=<node>`), with default params, in its own
process group and working dir. After --secs it is either still running
("alive"), exited cleanly ("exit0"), or crashed. Run in two containers and
diffed by compare.py, so nodes that need params or hardware they don't have
fail the same way in both and are not reported.

usage: smoke_nodes.py --site DIR --only a,b --out FILE [--secs N] [--jobs N]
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


def scripts(site, only):
    mods = []
    for top in sorted(only):
        d = os.path.join(site, top, 'scripts')
        if not os.path.isdir(d):
            continue
        for f in sorted(os.listdir(d)):
            stem = f[:-3]
            if f.endswith('.py') and stem.isidentifier() and stem != '__init__':
                mods.append('%s.scripts.%s' % (top, stem))
    return mods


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


def run_batch(mods, site, secs, workdir):
    procs = {}
    for mod in mods:
        node = 'smoke_' + mod.replace('.scripts.', '_').replace('.', '_')
        cwd = tempfile.mkdtemp(dir=workdir)
        log = os.path.join(cwd, 'output.log')
        env = dict(os.environ, PYTHONPATH=site, PYTHONUNBUFFERED='1', PYTHONDONTWRITEBYTECODE='1')
        with open(log, 'w') as out:
            p = subprocess.Popen([sys.executable, '-m', mod, '__name:=' + node],
                                 cwd=cwd, env=env, stdout=out, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, start_new_session=True)
        procs[mod] = (p, log)
    deadline = time.time() + secs
    while time.time() < deadline and any(p.poll() is None for p, _ in procs.values()):
        time.sleep(0.5)
    results = {}
    for mod, (p, log) in procs.items():
        rc = p.poll()
        if rc is None:
            status = 'alive'
            signal_group(p.pid, signal.SIGTERM)
        else:
            status = 'exit0' if rc == 0 else 'crash'
        tb, err, tail = summarize(log)
        results[mod] = {'status': status, 'rc': rc, 'traceback': tb, 'error': err, 'tail': tail}
    time.sleep(2)
    for p, _ in procs.values():
        signal_group(p.pid, signal.SIGKILL)  # stragglers and anything they spawned
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--site', required=True)
    ap.add_argument('--only', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--secs', type=float, default=12)
    ap.add_argument('--jobs', type=int, default=4)
    a = ap.parse_args()

    mods = scripts(a.site, {x for x in a.only.split(',') if x})
    workdir = tempfile.mkdtemp(prefix='smoke_')
    results = {}
    batch = max(1, a.jobs * 2)  # nodes mostly idle; start a few more than cores
    for i in range(0, len(mods), batch):
        results.update(run_batch(mods[i:i + batch], a.site, a.secs, workdir))
    with open(a.out, 'w') as f:
        json.dump(results, f, indent=1, sort_keys=True)
    counts = {}
    for r in results.values():
        counts[r['status']] = counts.get(r['status'], 0) + 1
    print('%d node scripts: %s' % (len(results), ', '.join('%s %d' % kv for kv in sorted(counts.items()))))


if __name__ == '__main__':
    main()
