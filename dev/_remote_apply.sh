#!/usr/bin/env bash
# Runs ON the display node (root). Updates the managed dev-mount block in the
# lg-ros compose file from /tmp/lg_ros_dev/mounts.block, then restarts lg-ros.
# Not meant to be run directly -- deploy-42a.sh scp's and invokes it.
#
#   $1  merge (default) -- add these mounts to whatever is already mounted
#       replace         -- the block becomes exactly these mounts
#                          (revert-42a.sh uses replace with an empty block)
set -euo pipefail

COMPOSE="/etc/lg-ros/docker-compose.yml"
BLOCK="/tmp/lg_ros_dev/mounts.block"   # empty file + replace => clear the block
BEGIN="# >>> lg-ros-dev (managed by dev/deploy-42a.sh) >>>"
END="# <<< lg-ros-dev <<<"
MODE="${1:-merge}"

[ -f "${COMPOSE}.pre-lg-ros-dev.bak" ] || cp "$COMPOSE" "${COMPOSE}.pre-lg-ros-dev.bak"

python3 - "$COMPOSE" "$BEGIN" "$END" "$BLOCK" "$MODE" <<'PY'
import re
import sys
compose, begin, end, blockf, mode = sys.argv[1:6]

MOUNT_RE = re.compile(r'^\s*-\s*"?[^:"]+:(?P<dest>[^:"]+)')


def dest(line):
    """Container-side path of a compose mount line, its identity for merging."""
    m = MOUNT_RE.match(line)
    return m.group('dest') if m else line.strip()


lines = open(compose).read().split("\n")
try:
    block = [l for l in open(blockf).read().split("\n") if l.strip()]
except FileNotFoundError:
    block = []
# drop any existing managed block (marker lines inclusive), keeping its mounts
out, skip, existing = [], False, []
for l in lines:
    s = l.strip()
    if s == begin.strip():
        skip = True; continue
    if s == end.strip():
        skip = False; continue
    if skip:
        if s:
            existing.append(l)
    else:
        out.append(l)

if mode == "merge":
    # Key on the container-side path so re-deploying a file replaces its mount
    # rather than duplicating it, and everything else stays put.
    incoming = {dest(l) for l in block}
    carried = [l for l in existing if dest(l) not in incoming]
    print("compose: %d new/updated, %d carried over" % (len(block), len(carried)))
    block = sorted(carried + block, key=dest)
# reinsert (if any mounts) right after the first top-level 'volumes:' key
if block:
    res, done = [], False
    for l in out:
        res.append(l)
        if not done and l.strip() == "volumes:":
            res.append("      " + begin)
            res.extend(block)
            res.append("      " + end)
            done = True
    if not done:
        sys.exit("no 'volumes:' key found in %s" % compose)
    out = res
open(compose, "w").write("\n".join(out))
print("compose: %d dev mount(s) active" % len(block))
PY

echo "restarting lg-ros ..."
systemctl restart lg-ros
for i in $(seq 1 30); do
    docker ps --format '{{.Names}}' | grep -q '^lg-ros$' && break
    sleep 2
done
sleep 6
echo "container: $(docker ps -f name=lg-ros --format '{{.Status}}')"
# surface any node import/crash tracebacks from the last minute
if docker logs --since=50s lg-ros 2>&1 | grep -qiE "Traceback|ModuleNotFound|ImportError"; then
    echo "!! tracebacks seen in node logs:"
    docker logs --since=50s lg-ros 2>&1 | grep -iE "Traceback|ModuleNotFound|ImportError|scripts\.[a-z_]+" | tail -12
else
    echo "no import/crash tracebacks in recent logs"
fi
