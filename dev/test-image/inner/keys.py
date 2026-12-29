#!/usr/bin/env python3
"""A key per installed module that changes whenever its test result could change.

The key covers the module, every install space module it imports (directly or
not), the other files of those modules' packages (configs, webapps, ...), and
--env, which stands for the rest of the container (image, sys.deps, harness).
The harness reuses a passed result while its key is the same.

usage: keys.py --site DIR --env STRING --out FILE     writes {module: key}
"""
import argparse
import ast
import hashlib
import json
import os

from import_check import list_modules


def digest(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def module_file(site, name):
    base = os.path.join(site, *name.split('.'))
    return next((p for p in (base + '.py', os.path.join(base, '__init__.py')) if os.path.isfile(p)), None)


def imports(path, name, is_pkg):
    """Dotted names a file imports, anywhere in it; for `from a import b` both a and a.b."""
    with open(path, encoding='utf-8', errors='replace') as f:
        try:
            tree = ast.parse(f.read())
        except SyntaxError:
            return set()
    here = name.split('.') if is_pkg else name.split('.')[:-1]
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            out.update(a.name for a in node.names)
        elif isinstance(node, ast.ImportFrom):
            base = here[:len(here) - node.level + 1] if node.level else []
            mod = '.'.join(base + ([node.module] if node.module else []))
            out.add(mod)
            out.update('%s.%s' % (mod, a.name) for a in node.names)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str) and node.value.count('.') >= 1 \
                and all(part.isidentifier() for part in node.value.split('.')):
            out.add(node.value)  # a module started or loaded by name
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--site', required=True)
    ap.add_argument('--env', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()

    direct, code = {}, {}

    def load(name):
        if name in direct:
            return
        path = module_file(a.site, name)
        direct[name] = set()
        code[name] = digest(path) if path else ''
        if not path:
            return
        for dep in imports(path, name, path.endswith('__init__.py')) | {name}:
            parts = dep.split('.')
            for i in range(1, len(parts) + 1):  # importing a.b also runs a
                part = '.'.join(parts[:i])
                if part != name and module_file(a.site, part):
                    direct[name].add(part)
        for dep in direct[name]:
            load(dep)

    data = {}

    def package_data(top):
        if top not in data:
            h = hashlib.sha256()
            for root, dirs, files in os.walk(os.path.join(a.site, top)):
                dirs[:] = sorted(d for d in dirs if d != '__pycache__')
                for f in sorted(files):
                    path = os.path.join(root, f)
                    if not f.endswith(('.py', '.pyc')) and os.path.isfile(path):
                        h.update(('%s %s\n' % (os.path.relpath(path, a.site), digest(path))).encode())
            data[top] = h.hexdigest()
        return data[top]

    keys = {}
    for name in list_modules(a.site, None):
        load(name)
        seen, todo = set(), [name]
        while todo:
            n = todo.pop()
            if n not in seen:
                seen.add(n)
                todo.extend(direct[n])
        h = hashlib.sha256(a.env.encode())
        for n in sorted(seen):
            h.update(('%s %s\n' % (n, code[n])).encode())
        for top in sorted({n.split('.')[0] for n in seen}):
            h.update(('%s %s\n' % (top, package_data(top))).encode())
        keys[name] = h.hexdigest()
    with open(a.out, 'w') as f:
        json.dump(keys, f, indent=1, sort_keys=True)
    print('%d modules' % len(keys))


if __name__ == '__main__':
    main()
