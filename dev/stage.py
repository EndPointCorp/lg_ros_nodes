#!/usr/bin/env python3
"""Transpile changed lg_ros_nodes files to the vpros dialect and lay them out in
an install-space mirror tree, ready to bind-mount into the live lg-ros container.

The live display image is NOT raw ROS: its install space
(/opt/visionport/lib/python3/site-packages) is transpiled to the visionport
`vpros` shim. This uses the authoritative transpiler
(visionport/vpros/scripts/rospy_to_vpros.py) so arbitrary ROS imports are
rewritten exactly the way the image build does.

Usage: stage.py <repo_root> <stage_dir> <repo-relative-file.py> [...]
Prints one install-space path per successfully staged file (stderr gets skips).
"""
import importlib.util
import os
import sys

INSTALL = "/opt/visionport/lib/python3/site-packages"
VISIONPORT = os.environ.get("VISIONPORT_REPO", "/home/galadmin/src/visionport")
TRANSPILER = os.path.join(VISIONPORT, "visionport/vpros/scripts/rospy_to_vpros.py")


def load_transpiler(path=TRANSPILER):
    # Load by file path so we don't trigger visionport package __init__ side
    # effects (the shim's runtime deps may be absent on the headnode).
    spec = importlib.util.spec_from_file_location("rospy_to_vpros", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.rospy_to_vpros


def install_path(rel):
    """Map a repo-relative .py path to its install-space path, or None if it is
    not a deployable python module (tests, launch files, msg defs, etc.)."""
    parts = rel.split("/")
    if not rel.endswith(".py") or len(parts) < 3:
        return None
    pkg = parts[0]
    if parts[1] == "scripts":                       # <pkg>/scripts/..  -> <pkg>/scripts/..
        return "%s/%s/%s" % (INSTALL, pkg, "/".join(parts[1:]))
    if parts[1] == "src" and len(parts) >= 4 and parts[2] == pkg:  # <pkg>/src/<pkg>/.. -> <pkg>/..
        return "%s/%s/%s" % (INSTALL, pkg, "/".join(parts[3:]))
    return None


def main():
    if len(sys.argv) < 4:
        sys.exit("usage: stage.py <repo_root> <stage_dir> <file.py> [...]")
    repo, stage, files = sys.argv[1], sys.argv[2], sys.argv[3:]
    transpile = load_transpiler()
    tree = os.path.join(stage, "tree")
    for rel in files:
        ip = install_path(rel)
        if ip is None:
            print("skip (not a deployable module): %s" % rel, file=sys.stderr)
            continue
        src = os.path.join(repo, rel)
        if not os.path.isfile(src):
            print("skip (missing on disk): %s" % rel, file=sys.stderr)
            continue
        with open(src) as f:
            out = transpile(f.read())
        dest = tree + ip  # ip is absolute (/opt/...), so this nests under tree/
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        with open(dest, "w") as f:
            f.write(out)
        print(ip)


if __name__ == "__main__":
    main()
