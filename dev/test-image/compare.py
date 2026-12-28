#!/usr/bin/env python3
"""Diff a step's results from the base container against the new one.

usage: compare.py imports|nodes BASE.json NEW.json
Exits 1 if the new container regressed: something that worked in the base
no longer does, or something new does not work. Failures both containers
share are counted, not listed: they are the image's, not this checkout's.
"""
import json
import re
import sys

# lg_common.logger prefixes "[time] p<pid> name - {file:line}": none of that
# says whether two failures are the same failure
_NOISE = [(re.compile(r'^\[[^\]]*\] p\d+ '), ''), (re.compile(r'(\.py):\d+\}'), r'\1}'),
          (re.compile(r'\bp\d+\b'), 'p<pid>')]


def norm(text):
    for rx, repl in _NOISE:
        text = rx.sub(repl, text)
    return text


def import_ok(r):
    return r['status'] == 'ok' and not r.get('missing')


def import_why(r):
    bits = [r['status']]
    if r.get('error'):
        bits.append(norm(r['error']))
    if r.get('missing'):
        bits.append('unresolved: ' + ', '.join(r['missing']))
    return ' | '.join(bits)


def node_ok(r):
    return r['status'] in ('alive', 'exit0')


def node_why(r):
    s = r['status'] + ('' if r['rc'] is None else ' rc=%s' % r['rc'])
    if r.get('error'):
        s += ' | ' + norm(r['error'])
    return s


def compare(kind, base, new):
    ok, why = (import_ok, import_why) if kind == 'imports' else (node_ok, node_why)
    regressed, fixed, changed, removed, added, shared = [], [], [], [], [], 0
    for name in sorted(set(base) | set(new)):
        b, n = base.get(name), new.get(name)
        if n is None:
            removed.append(name)
        elif b is None:
            (added if ok(n) else regressed).append((name, n))
        elif ok(b) and not ok(n):
            regressed.append((name, n))
        elif not ok(b) and ok(n):
            fixed.append((name, b))
        elif not ok(b) and not ok(n):
            shared += 1
            newly_missing = set(n.get('missing', [])) - set(b.get('missing', []))
            if newly_missing:
                regressed.append((name, dict(n, missing=sorted(newly_missing))))
            elif why(b) != why(n):
                changed.append((name, b, n))
        elif kind == 'nodes' and n.get('traceback') and not b.get('traceback'):
            changed.append((name, b, n))

    print('  %d in base, %d in new: %d regressed, %d fixed, %d removed, %d added, '
          '%d failing in both' % (len(base), len(new), len(regressed), len(fixed),
                                  len(removed), len(added), shared))
    for name, r in regressed:
        print('  REGRESSED  %s: %s' % (name, why(r)))
        if kind == 'nodes':
            for line in r.get('tail', [])[-6:]:
                print('               ' + line)
    for name, b, n in changed:
        print('  changed    %s\n               base: %s\n               new:  %s' % (name, why(b), why(n)))
    for name, b in fixed:
        print('  fixed      %s (base: %s)' % (name, why(b)))
    if removed:
        print('  removed    ' + ', '.join(removed))
    for name, _ in added:
        print('  added      ' + name)
    return 1 if regressed else 0


def main():
    kind, base_path, new_path = sys.argv[1:4]
    with open(base_path) as f:
        base = json.load(f)
    with open(new_path) as f:
        new = json.load(f)
    sys.exit(compare(kind, base, new))


if __name__ == '__main__':
    main()
