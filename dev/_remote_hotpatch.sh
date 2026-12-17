#!/usr/bin/env bash
#
# Runs ON a display node. Copies staged (already-transpiled) files into the
# RUNNING lg-ros container and respawns just the vplaunch nodes that use them.
# Driven by dev/hotpatch-42a.sh -- not meant to be run by hand.
#
#   $1  restart mode: auto | all | none
set -euo pipefail

HOSTDIR="/tmp/lg_ros_dev"
CONTAINER="lg-ros"
TOML="/lg/vplaunch.toml"
INSTALL="/opt/visionport/lib/python3/site-packages"
MODE="${1:-auto}"

mapfile -t PATHS < "${HOSTDIR}/install.paths"
[[ ${#PATHS[@]} -gt 0 ]] || { echo "no install paths given"; exit 1; }

docker inspect -f '{{.State.Running}}' "$CONTAINER" | grep -q true \
    || { echo "container ${CONTAINER} is not running -- start it first"; exit 1; }

# --- 1. copy into the live container ---------------------------------------
for ip in "${PATHS[@]}"; do
    docker exec "$CONTAINER" test -f "$ip" \
        || echo "  note: ${ip} did not exist in the image (new file)"
    docker cp "${HOSTDIR}/tree${ip}" "${CONTAINER}:${ip}"
    echo "  copied ${ip}"
done

if [[ "$MODE" == "none" ]]; then
    echo "restart mode 'none' -- files are in place, nothing respawned."
    exit 0
fi

# --- 2. work out which vplaunch nodes to respawn ----------------------------
# A node entry looks like:   [nodes.image_viewer_one_42_a]
#                            path = "lg_media.scripts.image_viewer"
# A file that is a node's module respawns exactly that node; a library file
# respawns every node in the same package (nothing else can be pinned down).
mapfile -t TARGETS < <(python3 - "$MODE" "${PATHS[@]}" <<'PY'
import re, sys

mode, paths = sys.argv[1], sys.argv[2:]
INSTALL = "/opt/visionport/lib/python3/site-packages"

nodes, cur = [], None
for line in open("/lg/vplaunch.toml"):
    m = re.match(r'\s*\[([^\]]+)\]\s*$', line)
    if m:
        key = m.group(1)
        rest = key[len("nodes."):] if key.startswith("nodes.") else ""
        cur = rest if rest and "." not in rest else None
        continue
    m = re.match(r'\s*path\s*=\s*"([^"]+)"', line)
    if m and cur:
        nodes.append((cur, m.group(1)))

want = set()
for p in paths:
    mod = p[len(INSTALL) + 1:].removesuffix(".py").replace("/", ".")
    hits = [(n, m) for n, m in nodes if m == mod]
    if hits:
        want.update(hits)
    else:
        pkg = mod.split(".")[0]
        sibs = [(n, m) for n, m in nodes if m.startswith(pkg + ".")]
        want.update(sibs)
        print(f"  {mod} is not a node module -- respawning all {len(sibs)} "
              f"{pkg} node(s); other packages importing it keep the old code",
              file=sys.stderr)

if mode == "all":
    want = set(nodes)
for n, m in sorted(want):
    print(f"{n}\t{m}")
PY
)

if [[ ${#TARGETS[@]} -eq 0 ]]; then
    echo "no vplaunch nodes matched -- files copied, but nothing to respawn."
    exit 0
fi

# --- 3. respawn them (vplaunch has respawn=true, so a kill is a restart) ----
# NB: the pkill pattern is built here, from variables, on purpose. If you ever
# inline it into an ssh one-liner instead, `pkill -f` matches that command's own
# cmdline and kills the invoking shell.
echo "respawning ${#TARGETS[@]} node(s):"
declare -A OLDPID
for t in "${TARGETS[@]}"; do
    name="${t%%$'\t'*}"; mod="${t##*$'\t'}"
    pat="-m ${mod} __name:=${name}"
    OLDPID[$name]="$(pgrep -f -- "$pat" | tr '\n' ' ' || true)"
    if [[ -z "${OLDPID[$name]// }" ]]; then
        echo "  ${name}: not running (vplaunch will not respawn it) -- skipped"
        continue
    fi
    pkill -f -- "$pat" || true
    echo "  ${name}: killed ${OLDPID[$name]}"
done

# Wait for the respawns. respawn_delay is 3s, but vplaunch only respawns after
# it finishes draining the old process's stdio -- and a node that leaves child
# processes behind (image_viewer -> feh, browsers, players) holds those pipes
# open until the whole process group goes, which can take ~20s. So poll.
WAIT_SECS="${WAIT_SECS:-60}"
echo "waiting for respawn (up to ${WAIT_SECS}s)..."
fail=0
deadline=$((SECONDS + WAIT_SECS))
declare -A NEWPID
pending=()
for t in "${TARGETS[@]}"; do
    name="${t%%$'\t'*}"
    [[ -n "${OLDPID[$name]// }" ]] && pending+=("$t")
done
while [[ ${#pending[@]} -gt 0 && $SECONDS -lt $deadline ]]; do
    still=()
    for t in "${pending[@]}"; do
        name="${t%%$'\t'*}"; mod="${t##*$'\t'}"
        new="$(pgrep -f -- "-m ${mod} __name:=${name}" | tr '\n' ' ' || true)"
        if [[ -n "${new// }" && "$new" != "${OLDPID[$name]}" ]]; then
            NEWPID[$name]="$new"
            echo "  ${name}: up as ${new% } (${SECONDS}s)"
        else
            still+=("$t")
        fi
    done
    pending=("${still[@]}")
    if [[ ${#pending[@]} -gt 0 ]]; then sleep 2; fi
done
for t in "${pending[@]}"; do
    name="${t%%$'\t'*}"
    echo "  ${name}: DOWN after ${WAIT_SECS}s -- check 'docker logs lg-ros'"
    fail=1
done

echo "recent log check:"
if docker logs --since=2m "$CONTAINER" 2>&1 | grep -qE 'Traceback|ModuleNotFoundError|SyntaxError'; then
    echo "  TRACEBACKS in the last 30s:"
    docker logs --since=2m "$CONTAINER" 2>&1 | grep -E -A4 'Traceback|ModuleNotFoundError|SyntaxError' | head -30
    fail=1
else
    echo "  no import/crash tracebacks"
fi
exit $fail
