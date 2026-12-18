#!/usr/bin/env bash
#
# Push a locally-built lg_ros_nonfree image to the head registry and run a
# display node on it.
#
#   dev/deploy-image.sh -i lg_ros_nonfree:durdel-c51b56583   # private tag, roll 42-a
#   dev/deploy-image.sh -i <image> -n 42-b                   # another node
#   dev/deploy-image.sh -i <image> -L                        # promote to the :lg tag
#   dev/deploy-image.sh -r                                   # undo the private-tag edit
#
# Two modes, and the difference is what survives a reboot of the display node.
# That node boots from a live ISO: its whole rootfs is a RAM overlay on /cow and
# /tmp is tmpfs, so ANY file written on the node -- including
# /etc/lg-ros/docker-compose.yml -- is restored from the squashfs at boot.
# (There is no chef-client on a display node; the ISO is what resets it.) Only
# /mnt/docker, the docker image store, is a real disk.
#
#   default   pushes <image> under its own tag and rewrites that one node's
#             compose `image:` line. Confined to one node, but the compose edit
#             is on the RAM overlay: the image survives a reboot, the pointer to
#             it does not, so the node comes back on :lg.
#
#   -L        hands <image> to ~/bin/lg-docker-manage, which retags it as
#             lg-head:5000/lg_ros_nonfree:lg -- the tag every node pulls via the
#             lg-ros unit's `ExecStartPre=docker compose pull`. Nothing has to
#             persist on the node, so this DOES survive a reboot. It is also
#             fleet-wide, and the head's pull-docker.timer will overwrite :lg
#             within 5 minutes unless liquid_galaxy.lg_ros_nonfree.
#             docker_pull_ignore is "true" for this head in lg_chef.
#
# Neither is reproducible from git. To ship for real, add a manifest under
# lg_version/releases/lg-ros-nonfree/ and go through Jenkins.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NODE="${LG_NODE:-42-a}"
REGISTRY="${LG_REGISTRY:-lg-head:5000}"
IMAGE=""
REVERT=0
PROMOTE=0

while getopts ":i:n:rLh" opt; do
    case "$opt" in
        i) IMAGE="$OPTARG" ;;
        n) NODE="$OPTARG" ;;
        r) REVERT=1 ;;
        L) PROMOTE=1 ;;
        h) sed -n '2,31p' "${BASH_SOURCE[0]}"; exit 0 ;;
        *) echo "unknown option -$OPTARG" >&2; exit 1 ;;
    esac
done
SSH=(ssh -o BatchMode=yes "root@${NODE}")
BAK="/etc/lg-ros/docker-compose.yml.pre-lg-ros-image.bak"

if [[ $REVERT -eq 1 ]]; then
    "${SSH[@]}" "if [ -f ${BAK} ]; then cp ${BAK} /etc/lg-ros/docker-compose.yml && rm -f ${BAK} && echo 'compose restored'; else echo 'no backup, nothing to revert'; fi \
        && systemctl restart lg-ros"
    echo "reverted ${NODE} to the image its compose file names (normally :lg)."
    exit 0
fi

[[ -n "$IMAGE" ]] || { echo "need -i <image>  (see dev/build-image.sh)" >&2; exit 1; }
docker image inspect "$IMAGE" >/dev/null || exit 1

# A leftover dev bind-mount block shadows the install-space files with copies
# from /tmp, so the node would keep running those and not the new image.
if "${SSH[@]}" "grep -q 'lg-ros-dev' /etc/lg-ros/docker-compose.yml" 2>/dev/null; then
    echo "refusing: ${NODE} still has dev bind-mounts, which would shadow this image." >&2
    echo "  run dev/revert-42a.sh first (LG_NODE=${NODE} dev/revert-42a.sh)" >&2
    exit 1
fi

if [[ $PROMOTE -eq 1 ]]; then
    MANAGE="${LG_DOCKER_MANAGE:-$HOME/bin/lg-docker-manage}"
    [[ -x "$MANAGE" ]] || { echo "cannot find lg-docker-manage at ${MANAGE}" >&2; exit 1; }
    echo "promoting ${IMAGE} to ${REGISTRY}/lg_ros_nonfree:lg via ${MANAGE}"
    "$MANAGE" "$IMAGE"
    echo "restarting lg-ros on ${NODE} (its ExecStartPre pulls :lg)"
    "${SSH[@]}" "systemctl restart lg-ros"
    cat <<EOF

${NODE} is on :lg == ${IMAGE}. This survives a reboot of the node.

heads up: the head's pull-docker.timer runs 'lg-docker-manage --auto' every 5
minutes and will overwrite :lg with endpoint/lg_ros_nonfree:\$DOCKER_VERSION
($(grep -s '^DOCKER_VERSION=' "$HOME/etc/docker.conf" | cut -d= -f2)). To hold this build, set
liquid_galaxy.lg_ros_nonfree.docker_pull_ignore to "true" for this head in
lg_chef and converge. Other nodes pick this up on their next lg-ros restart.
EOF
    exit 0
fi

REMOTE="${REGISTRY}/lg_ros_nonfree:${IMAGE##*:}"
echo "pushing ${IMAGE} -> ${REMOTE}"
docker tag "$IMAGE" "$REMOTE"
docker push "$REMOTE"

echo "pointing ${NODE} at ${REMOTE}"
"${SSH[@]}" "set -e
    cd /etc/lg-ros
    [ -f ${BAK} ] || cp docker-compose.yml ${BAK}
    sed -i -E 's|^(\s*image:\s*).*|\1${REMOTE}|' docker-compose.yml
    grep -n 'image:' docker-compose.yml
    docker pull ${REMOTE}
    systemctl restart lg-ros"

echo
echo "rolled ${NODE} onto ${REMOTE}"
echo "logs:   ${SSH[*]} 'docker logs --since=1m lg-ros'"
echo "revert: dev/deploy-image.sh -r -n ${NODE}"
