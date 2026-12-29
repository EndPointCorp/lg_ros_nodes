#!/usr/bin/env python3
"""Keep results of the imports and nodes steps, so that only what a change can affect is run again.

usage:
  results.py todo  KIND KEYS.json STORE.json PKGS     print the modules without a kept result, one per line
  results.py merge KIND KEYS.json STORE.json PKGS NEW.json OUT.json BASE.json
                   OUT = kept results plus the new ones; keep the new ones that passed, or that
                   fail just as in the base image
  results.py base  KIND BASE.json PKGS OUT.json       the base image's results this checkout is compared with
  results.py regressed KIND BASE.json NEW.json        print the modules that got worse
  results.py update INTO.json FROM.json               put the results of FROM over those of INTO

KIND is imports or nodes; PKGS the comma separated packages whose scripts the nodes step starts (* for all).
"""
import json
import os
import sys

import compare

MAX_KEPT = 6000


def load(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        if default is None:
            raise
        return default


def write(path, value):
    tmp = '%s.%d' % (path, os.getpid())
    with open(tmp, 'w') as f:
        json.dump(value, f, indent=1, sort_keys=True)
    os.replace(tmp, path)


def show(modules):
    sys.stdout.write(''.join(m + '\n' for m in modules))


def wanted(kind, keys, pkgs):
    if kind == 'imports':
        return sorted(keys)
    return sorted(m for m in keys if m.count('.') == 2 and m.split('.')[1] == 'scripts' and m.split('.')[2] != '__init__'
                  and (pkgs == '*' or m.split('.')[0] in pkgs.split(',')))


def main():
    command, args = sys.argv[1], sys.argv[2:]
    if command == 'todo':
        kind, keys, store, pkgs = args
        keys, store = load(keys), load(store, {})
        show(m for m in wanted(kind, keys, pkgs) if '%s %s' % (m, keys[m]) not in store)
    elif command == 'merge':
        kind, keys, store_path, pkgs, new, out, base = args
        keys, store, new, base = load(keys), load(store_path, {}), load(new, {}), load(base)
        ok, why = ((compare.import_ok, compare.import_why) if kind == 'imports' else
                   (compare.node_ok, compare.node_why))
        merged = {}
        for m in wanted(kind, keys, pkgs):
            key = '%s %s' % (m, keys[m])
            if m in new:
                merged[m] = new[m]
                store.pop(key, None)
                b = base.get(m, {})
                if ok(new[m]) and not new[m].get('traceback') or b and not (ok(b) and not ok(new[m])) and why(b) == why(new[m]):
                    store[key] = new[m]
            elif key in store:
                merged[m] = store[key]
        write(store_path, dict(list(store.items())[-MAX_KEPT:]))
        write(out, merged)
    elif command == 'base':
        kind, base, pkgs, out = args
        base = load(base)
        write(out, {m: base[m] for m in wanted(kind, base, pkgs)})
    elif command == 'regressed':
        kind, base, new = args
        base, new = load(base), load(new)
        ok = compare.import_ok if kind == 'imports' else compare.node_ok
        show(m for m, r in sorted(new.items()) if not ok(r) and (m not in base or ok(base[m])))
    elif command == 'update':
        into, new = args
        write(into, dict(load(into), **load(new)))
    else:
        sys.exit('unknown command ' + command)


if __name__ == '__main__':
    main()
