#!/usr/bin/env bash
#
# Remove all dev bind-mounts from the lg-ros compose file on a display node and
# restart, returning it to the stock (Chef-managed) image code.
#
#   dev/revert-42a.sh            # revert 42-a
#   LG_NODE=42-b dev/revert-42a.sh
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NODE="${LG_NODE:-42-a}"
SSH=(ssh -o BatchMode=yes "root@${NODE}")
HOSTDIR="/tmp/lg_ros_dev"

# empty block + replace => _remote_apply.sh clears the managed section
"${SSH[@]}" "mkdir -p ${HOSTDIR} && : > ${HOSTDIR}/mounts.block"
scp -q "${REPO}/dev/_remote_apply.sh" "root@${NODE}:${HOSTDIR}/"
"${SSH[@]}" "bash ${HOSTDIR}/_remote_apply.sh replace"
echo "reverted ${NODE} to stock image code."
