#!/usr/bin/env bash
#
# Deploy local lg_ros_nodes changes straight into the RUNNING lg-ros container
# on a display node -- no image rebuild, no container recreate, no compose edit.
#
#   dev/hotpatch-42a.sh                            # all uncommitted .py changes
#   dev/hotpatch-42a.sh lg_media/scripts/image_viewer.py
#   dev/hotpatch-42a.sh -a <files>                 # respawn every vplaunch node
#   dev/hotpatch-42a.sh -N <files>                 # copy only, respawn nothing
#   LG_NODE=42-b dev/hotpatch-42a.sh               # target a different node
#
# It transpiles each file to the vpros dialect (authoritative visionport
# transpiler), `docker cp`s it over the install-space copy inside the live
# container, then SIGTERMs only the vplaunch nodes that run that module.
# vplaunch has respawn=true for them, so they come back ~3s later on the new
# code. Nothing else on the display is touched.
#
# Compared to the sibling scripts:
#   hotpatch-42a.sh  container layer   ~5s   only the patched nodes blink
#   deploy-42a.sh    compose bind-mount ~20s whole container recreates (display blanks)
#   build-image.sh   real image        ~60s  a genuine artifact you can push
#
# This is the MOST ephemeral tier: the edit lives in the container's writable
# layer, so `systemctl restart lg-ros` (compose down/up --force-recreate),
# chef-client or a reboot all wipe it. Use it to prove a change on the live
# display, then promote it.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NODE="${LG_NODE:-42-a}"
HOSTDIR="/tmp/lg_ros_dev"
STAGE="${REPO}/dev/.stage"
MODE="auto"

while getopts ":aNh" opt; do
    case "$opt" in
        a) MODE="all" ;;
        N) MODE="none" ;;
        h) sed -n '2,20p' "${BASH_SOURCE[0]}"; exit 0 ;;
        *) echo "unknown option -$OPTARG" >&2; exit 1 ;;
    esac
done
shift $((OPTIND - 1))
SSH=(ssh -o BatchMode=yes "root@${NODE}")

# 1) resolve the file list: explicit args, or git-detected changes
if [[ $# -gt 0 ]]; then
    FILES=("$@")
else
    mapfile -t FILES < <(git -C "$REPO" status --porcelain --untracked-files=all \
                         | awk '{print $NF}' | grep -E '\.py$' || true)
fi
if [[ ${#FILES[@]} -eq 0 ]]; then
    echo "no .py changes to deploy (pass files explicitly to override)"; exit 0
fi

# 2) transpile + stage into an install-space mirror tree
rm -rf "$STAGE"; mkdir -p "$STAGE"
mapfile -t INSTALLPATHS < <(python3 "${REPO}/dev/stage.py" "$REPO" "$STAGE" "${FILES[@]}")
if [[ ${#INSTALLPATHS[@]} -eq 0 ]]; then
    echo "nothing deployable among: ${FILES[*]}"; exit 0
fi
echo "hot-patching ${#INSTALLPATHS[@]} file(s) into the running container on ${NODE}:"
printf '  %s\n' "${INSTALLPATHS[@]}"
printf '%s\n' "${INSTALLPATHS[@]}" > "${STAGE}/install.paths"

# 3) push and apply
"${SSH[@]}" "mkdir -p ${HOSTDIR}/tree"
rsync -a -e "ssh -o BatchMode=yes" "${STAGE}/tree/" "root@${NODE}:${HOSTDIR}/tree/"
scp -q "${STAGE}/install.paths" "${REPO}/dev/_remote_hotpatch.sh" "root@${NODE}:${HOSTDIR}/"
"${SSH[@]}" "bash ${HOSTDIR}/_remote_hotpatch.sh ${MODE}"

cat <<EOF

hot-patched. re-run after each edit -- it is idempotent.
logs:   ${SSH[*]} 'docker logs --since=1m lg-ros'
undo:   ${SSH[*]} 'systemctl restart lg-ros'   # recreates the container from the image
EOF
