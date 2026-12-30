#!/usr/bin/env python3
"""Convert this repo's ROS packages to vpros and install them, in one process.

Does what the image build (lg_version docker/Dockerfile.*) does with three
`python3 -m visionport.vpros.scripts.<step> <pkg>` calls per package: it runs
the same three steps from the same visionport package, but starts Python once
instead of about a hundred times, and writes only the files that differ from
what is installed already, so an image layer holds just the change.

A file or package directory that is gone from the checkout is removed from
the install space too, as in a full image build.

usage: convert.py --src DIR [--catkin /catkin/src] [--site SITE] [--out DIR]

  --src     the packages of the checkout, one directory each (only read)
  --catkin  where the image keeps package sources; holds the converted sources
  --site    the install space
  --out     write pkg_names.txt, site.diff, sysdeps.base and sysdeps.new here
"""
import argparse
import contextlib
import filecmp
import glob
import multiprocessing
import os
import shutil
import tempfile
from pathlib import Path

from visionport.vpros.scripts import rospy_to_vpros, roslib_to_vpbridge, transform_ros_pkg

SITE = '/opt/visionport/lib/python3/site-packages'
IGNORE = shutil.ignore_patterns('__pycache__', '*.pyc')


def packages(src):
    """Directories with a package.xml, plus lg_ros_nodes_base, which the image ships without one."""
    return sorted(d for d in os.listdir(src)
                  if os.path.isfile(os.path.join(src, d, 'package.xml')) or d == 'lg_ros_nodes_base')


def owned(pkg_dir):
    """Top-level install space directories that transform_ros_pkg writes for a package source dir."""
    if not os.path.isfile(os.path.join(pkg_dir, 'package.xml')):
        return set()
    mods = {os.path.basename(d.rstrip('/')) for d in glob.glob(os.path.join(pkg_dir, 'src', '*', ''))}
    return mods | {transform_ros_pkg.get_pkg_name(Path(pkg_dir)).strip()}


def sysdeps(catkin):
    deps = set()
    for f in glob.glob(os.path.join(catkin, '*', 'sys.deps')):
        with open(f) as fh:
            deps.update(fh.read().split())
    return sorted(deps)


def same(a, b):
    if os.path.islink(a) or os.path.islink(b):
        return os.path.islink(a) and os.path.islink(b) and os.readlink(a) == os.readlink(b)
    if not os.path.isfile(b) or os.stat(a).st_mode != os.stat(b).st_mode:
        return False
    return filecmp.cmp(a, b, shallow=False)


def remove(path):
    if os.path.isdir(path) and not os.path.islink(path):
        shutil.rmtree(path)
    else:
        os.remove(path)


def sync(new, old, changes):
    """Make directory old equal to directory new, touching only what differs."""
    if os.path.lexists(old) and (os.path.islink(old) or not os.path.isdir(old)):
        remove(old)
    if not os.path.isdir(old):
        os.makedirs(old)
        shutil.copystat(new, old)
    names = set(os.listdir(new))
    for name in sorted(set(os.listdir(old)) - names):
        path = os.path.join(old, name)
        if name != '__pycache__':
            changes.append(('removed', path))
        remove(path)
    for name in sorted(names):
        a, b = os.path.join(new, name), os.path.join(old, name)
        if os.path.isdir(a) and not os.path.islink(a):
            sync(a, b, changes)
        elif not os.path.lexists(b):
            changes.append(('added', b))
            shutil.copy2(a, b, follow_symlinks=False)
        elif not same(a, b):
            changes.append(('changed', b))
            remove(b)
            shutil.copy2(a, b, follow_symlinks=False)


def convert(job):
    """Run the three steps on one package. Returns (its name or None, the directories it installs into)."""
    source, work, site, catkin = job
    shutil.copytree(source, work, symlinks=True, ignore=IGNORE)
    with open(os.devnull, 'w') as null, contextlib.redirect_stdout(null):
        rospy_to_vpros.main(work)
        roslib_to_vpbridge.main(work)
        name = None
        if os.path.isfile(os.path.join(work, 'package.xml')):
            name = transform_ros_pkg.get_pkg_name(Path(work)).strip()
            transform_ros_pkg.main(Path(work), Path(site))
    return name, owned(catkin) | owned(work)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', required=True)
    ap.add_argument('--catkin', default='/catkin/src')
    ap.add_argument('--site', default=SITE)
    ap.add_argument('--out')
    a = ap.parse_args()

    pkgs = packages(a.src)
    if not pkgs:
        raise SystemExit('no ROS packages in %s' % a.src)
    before = sysdeps(a.catkin)
    changes, src_changes = [], []
    with tempfile.TemporaryDirectory(prefix='convert_') as tmp:
        work, site = os.path.join(tmp, 'src'), os.path.join(tmp, 'site')
        os.makedirs(site)
        jobs = [(os.path.join(a.src, p), os.path.join(work, p), site, os.path.join(a.catkin, p)) for p in pkgs]
        with multiprocessing.Pool(min(8, os.cpu_count() or 1)) as pool:
            done = pool.map(convert, jobs, chunksize=1)
        names = [name for name, _ in done if name]
        dirs = set().union(*(d for _, d in done))
        for d in sorted(dirs):
            new, old = os.path.join(site, d), os.path.join(a.site, d)
            if os.path.isdir(new):
                sync(new, old, changes)
            elif os.path.isdir(old):
                changes.append(('removed', old))
                shutil.rmtree(old)
        for p in pkgs:
            sync(os.path.join(work, p), os.path.join(a.catkin, p), src_changes)

    if a.out:
        os.makedirs(a.out, exist_ok=True)
        for name, lines in (('pkg_names.txt', names), ('sysdeps.base', before), ('sysdeps.new', sysdeps(a.catkin)),
                            ('site.diff', ['%s %s' % c for c in changes])):
            with open(os.path.join(a.out, name), 'w') as f:
                f.writelines(line + '\n' for line in lines)
    n = {k: sum(1 for c in changes if c[0] == k) for k in ('changed', 'added', 'removed')}
    print('install space vs base: %(changed)d changed, %(added)d added, %(removed)d removed' % n)
    print('converted %d ROS packages into %s' % (len(names), a.site))


if __name__ == '__main__':
    main()
