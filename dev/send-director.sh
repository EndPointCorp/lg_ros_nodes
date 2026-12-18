#!/usr/bin/env bash
#
# Publish a director scene from inside the lg-ros container on a display node.
#
#   dev/send-director.sh scene.json
#   dev/send-director.sh --url http://lg-head:8088/roscoe_assets/nps-biho-qr.png \
#                        --viewport center --delay 2 --duration 3
#   LG_NODE=42-b dev/send-director.sh ...
#
# There is no ROS master on the headnode, so the publisher has to run in the
# container. This transpiles dev/send_director.py to the vpros dialect, copies
# it (and any scene .json) in, and runs it via docker exec. Every argument is
# passed straight through -- see `dev/send-director.sh --help`.
#
# Note: the attract loop republishes its own scenes on a timer and will replace
# whatever you send. `--scene-duration 666` (the default for synthesized scenes)
# asks it not to advance, but it is not a hard freeze -- for a clean read of the
# timing, watch the logs rather than the screen:
#   ssh root@42-a "docker logs -f --since=10s lg-ros" | grep -iE 'delay|duration'
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NODE="${LG_NODE:-42-a}"
CONTAINER="lg-ros"
HOSTDIR="/tmp/lg_ros_dev"
STAGE="${REPO}/dev/.stage"
SSH=(ssh -o BatchMode=yes "root@${NODE}")

# transpile the publisher to the vpros dialect (same transpiler the image uses)
mkdir -p "$STAGE"
python3 - "$REPO" "$STAGE" <<'PY'
import importlib.util, os, sys
repo, stage = sys.argv[1], sys.argv[2]
spec = importlib.util.spec_from_file_location(
    "rospy_to_vpros",
    os.path.join(os.environ.get("VISIONPORT_REPO", "/home/galadmin/src/visionport"),
                 "visionport/vpros/scripts/rospy_to_vpros.py"))
mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
with open(os.path.join(repo, "dev/send_director.py")) as f:
    out = mod.rospy_to_vpros(f.read())
with open(os.path.join(stage, "send_director_vp.py"), "w") as f:
    f.write(out)
PY

# any argument that is an existing local file gets shipped along, and its path
# rewritten to where it lands in the container
ARGS=(); TOSEND=("${STAGE}/send_director_vp.py")
for a in "$@"; do
    if [[ -f "$a" ]]; then
        TOSEND+=("$a"); ARGS+=("/tmp/$(basename "$a")")
    else
        ARGS+=("$a")
    fi
done

"${SSH[@]}" "mkdir -p ${HOSTDIR}"
scp -q "${TOSEND[@]}" "root@${NODE}:${HOSTDIR}/"
for f in "${TOSEND[@]}"; do
    "${SSH[@]}" "docker cp ${HOSTDIR}/$(basename "$f") ${CONTAINER}:/tmp/$(basename "$f")"
done

printf -v QUOTED '%q ' "${ARGS[@]+"${ARGS[@]}"}"
"${SSH[@]}" "docker exec ${CONTAINER} python3 /tmp/send_director_vp.py ${QUOTED}"
