#!/usr/bin/env python3
"""Import every module of an install space, each in a fresh interpreter.

Importing alone never runs function bodies, so this also resolves every
`from X import name` found anywhere in a module (inside functions too) when X
lives in the install space. A helper removed from lg_common then shows up
even if only a function body of another package still imports it.
`from X import name` guarded by `except ImportError` (or broader) is skipped:
it is meant to be optional.

usage: import_check.py --site DIR --out FILE [--only a,b] [--jobs N] [--timeout S]
Writes {module: {"status": ok|error|exit|timeout|died, "error": ..., "missing": [...]}}.
"""
import argparse
import ast
import concurrent.futures as cf
import importlib
import importlib.util
import json
import os
import signal
import subprocess
import sys
import tempfile

SKIP_DIRS = {'__pycache__', 'config', 'extensions', 'templates', 'webapps', 'test', 'tests'}
MARK = '@@IMPORT_CHECK@@'
OPTIONAL_HANDLERS = {'ImportError', 'ModuleNotFoundError', 'Exception', 'BaseException'}


def list_modules(site, only):
    mods = []
    for top in sorted(os.listdir(site)):
        path = os.path.join(site, top)
        if not os.path.isdir(path) or not top.isidentifier():
            continue
        if only and top not in only:
            continue
        for root, dirs, files in os.walk(path):
            dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS and d.isidentifier())
            rel = os.path.relpath(root, site).split(os.sep)
            for f in sorted(files):
                stem = f[:-3]
                if not f.endswith('.py') or not stem.isidentifier():
                    continue
                mods.append('.'.join(rel if stem == '__init__' else rel + [stem]))
    return mods


# --- child: check one module ---------------------------------------------------

def in_site(name, site):
    try:
        spec = importlib.util.find_spec(name.split('.')[0])
    except BaseException:
        return False
    if spec is None:
        return False
    locs = list(spec.submodule_search_locations or [])
    if spec.origin:
        locs.append(spec.origin)
    root = os.path.realpath(site) + os.sep
    return any(os.path.realpath(loc).startswith(root) for loc in locs)


def guarded(handlers):
    for h in handlers:
        if h.type is None:
            return True
        names = h.type.elts if isinstance(h.type, ast.Tuple) else [h.type]
        if any(isinstance(n, ast.Name) and n.id in OPTIONAL_HANDLERS for n in names):
            return True
    return False


def from_imports(tree):
    """ImportFrom nodes that are not inside an optional-import try block."""
    found = []

    def visit(node, optional):
        if isinstance(node, ast.Try):
            inner = optional or guarded(node.handlers)
            for n in node.body:
                visit(n, inner)
            for n in node.handlers + node.orelse + node.finalbody:
                visit(n, optional)
            return
        if isinstance(node, ast.ImportFrom) and not optional:
            found.append(node)
        for child in ast.iter_child_nodes(node):
            visit(child, optional)

    visit(tree, False)
    return found


def unresolved(mod, site):
    path = getattr(mod, '__file__', None)
    if not path or not path.endswith('.py'):
        return []
    try:
        with open(path, encoding='utf-8') as f:
            tree = ast.parse(f.read())
    except (SyntaxError, UnicodeDecodeError, OSError):
        return []
    pkg = (mod.__package__ or '').split('.') if mod.__package__ else []
    missing = []
    for node in from_imports(tree):
        if node.level:
            base = pkg[:len(pkg) - (node.level - 1)] if node.level > 1 else pkg
            target = '.'.join(base + ([node.module] if node.module else []))
        else:
            target = node.module
        if not target or not in_site(target, site):
            continue
        try:
            t = importlib.import_module(target)
        except BaseException as e:
            missing.append('%s (%s)' % (target, type(e).__name__))
            continue
        for alias in node.names:
            if alias.name == '*' or hasattr(t, alias.name):
                continue
            try:
                importlib.import_module('%s.%s' % (target, alias.name))
            except BaseException:
                missing.append('%s.%s' % (target, alias.name))
    return sorted(set(missing))


def child(name, site):
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path[:] = [p for p in sys.path if os.path.abspath(p or '.') != here]
    try:
        mod = importlib.import_module(name)
    except SystemExit as e:
        res = {'status': 'exit', 'error': 'SystemExit: %s' % (e.code,)}
    except BaseException as e:
        msg = ('%s: %s' % (type(e).__name__, e)).splitlines()[0][:300]
        res = {'status': 'error', 'error': msg}
    else:
        res = {'status': 'ok'}
        missing = unresolved(mod, site)
        if missing:
            res['missing'] = missing
    sys.stdout.write('\n' + MARK + json.dumps(res) + '\n')
    sys.stdout.flush()
    os._exit(0)  # don't wait on threads the module may have started


# --- parent ----------------------------------------------------------------------

def kill_group(pid):
    try:
        os.killpg(pid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        pass


def check(name, site, timeout):
    env = dict(os.environ, PYTHONPATH=site, PYTHONDONTWRITEBYTECODE='1')
    with tempfile.TemporaryDirectory() as cwd:
        p = subprocess.Popen(
            [sys.executable, os.path.abspath(__file__), '--child', name, '--site', site],
            cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            stdin=subprocess.DEVNULL, start_new_session=True, text=True, errors='replace')
        try:
            out, err = p.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            kill_group(p.pid)
            p.communicate()
            return {'status': 'timeout', 'error': 'import did not finish in %ss' % timeout}
        kill_group(p.pid)  # anything the module spawned
    for line in reversed(out.splitlines()):
        if line.startswith(MARK):
            return json.loads(line[len(MARK):])
    last = next((line for line in reversed(err.splitlines()) if line.strip()), '')
    return {'status': 'died', 'error': 'rc=%s %s' % (p.returncode, last[:300])}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--site', required=True)
    ap.add_argument('--out')
    ap.add_argument('--only', default='')
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--timeout', type=int, default=30)
    ap.add_argument('--child')
    a = ap.parse_args()
    if a.child:
        child(a.child, a.site)
        return

    only = {x for x in a.only.split(',') if x}
    mods = list_modules(a.site, only)
    results = {}
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        for name, res in zip(mods, ex.map(lambda m: check(m, a.site, a.timeout), mods)):
            results[name] = res
    # a timeout under load is not a verdict: retry those alone, with more time
    for name in [m for m, r in results.items() if r['status'] == 'timeout']:
        results[name] = check(name, a.site, a.timeout * 3)

    with open(a.out, 'w') as f:
        json.dump(results, f, indent=1, sort_keys=True)
    bad = sum(1 for r in results.values() if r['status'] != 'ok' or r.get('missing'))
    print('%d modules, %d not clean' % (len(results), bad))


if __name__ == '__main__':
    main()
