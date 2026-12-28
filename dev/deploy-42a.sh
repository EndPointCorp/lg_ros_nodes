#!/usr/bin/env bash
#
# Deploy local lg_ros_nodes changes to the live lg-ros container on a display
# node, for fast iteration WITHOUT a full image rebuild.
#
#   dev/deploy-42a.sh                 # deploy all uncommitted .py changes (git)
#   dev/deploy-42a.sh lg_media/scripts/image_viewer.py lg_sv/src/lg_sv/server.py
#   dev/deploy-42a.sh -r <files>      # replace: these become the ONLY dev mounts
#   LG_NODE=42-b dev/deploy-42a.sh    # target a different node
#
# Deploys are ADDITIVE: files already mounted stay mounted, and re-deploying a
# file updates it in place. Use -r for a clean set, or dev/revert-42a.sh to drop
# everything. (Already-mounted files keep the content they were last deployed
# with -- re-pass them to refresh.)
#
# What it does: transpiles each changed ROS file to the vpros dialect (via the
# authoritative visionport transpiler), bind-mounts it over the install-space
# copy in the container, and restarts lg-ros. This is EPHEMERAL (Chef/reboot
# reverts it). The real change still ships via lg_version image build.
#
# Only *.py under <pkg>/scripts/ or <pkg>/src/<pkg>/ are deployable. Changing a
# .msg/.srv needs vpros model regeneration (convert_lg_ros.py) -- out of scope.
set -euo pipefail

MODE=merge
while getopts ":rh" opt; do
    case "$opt" in
        r) MODE=replace ;;
        h) sed -n '2,20p' "${BASH_SOURCE[0]}"; exit 0 ;;
        *) echo "unknown option -$OPTARG" >&2; exit 1 ;;
    esac
done
shift $((OPTIND - 1))

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NODE="${LG_NODE:-42-a}"
SSH=(ssh -o BatchMode=yes "root@${NODE}")
HOSTDIR="/tmp/lg_ros_dev"
STAGE="${REPO}/dev/.stage"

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
echo "deploying ${#INSTALLPATHS[@]} file(s) to ${NODE}:"
printf '  %s\n' "${INSTALLPATHS[@]}"

# 3) build the compose mount block (6-space indent to sit inside 'volumes:')
: > "${STAGE}/mounts.block"
for ip in "${INSTALLPATHS[@]}"; do
    printf '      - "%s/tree%s:%s:ro"\n' "$HOSTDIR" "$ip" "$ip" >> "${STAGE}/mounts.block"
done

# 4) push staged tree + block + remote applier, then apply
"${SSH[@]}" "mkdir -p ${HOSTDIR}/tree"
rsync -a -e "ssh -o BatchMode=yes" "${STAGE}/tree/" "root@${NODE}:${HOSTDIR}/tree/"
scp -q "${STAGE}/mounts.block" "${REPO}/dev/_remote_apply.sh" "root@${NODE}:${HOSTDIR}/"
"${SSH[@]}" "bash ${HOSTDIR}/_remote_apply.sh ${MODE}"

echo
echo "deployed. iterate by editing + re-running this script."
echo "logs:   ${SSH[*]} 'docker logs --since=1m lg-ros'"
echo "revert: dev/revert-42a.sh"
