#!/usr/bin/env bash
#
# Test this checkout the way the lg_ros_nonfree image would run it, without
# building an image. See dev/test-image/README.md.
#
#   dev/test-image/run.sh                      # every step
#   dev/test-image/run.sh -s imports,tests     # only some steps (stage always runs)
#   dev/test-image/run.sh -T planet            # only tests whose file name matches
#   dev/test-image/run.sh -o /tmp/lgti-out     # keep results and logs there
#   dev/test-image/run.sh -b endpoint/lg_ros_nonfree:1.2.39-rc3   # another base
#   dev/test-image/run.sh clean                # remove leftovers of dead runs
#
# Steps: stage, sysdeps, imports, nodes, tests.
#
# Two containers are started from the base image: "base" stays pristine, "new"
# gets this checkout. Every check runs in both where that makes sense, and
# only the differences are reported, so failures the image already had do not
# drown out the ones this checkout adds.
#
# Everything the harness creates (containers, networks, volumes) carries the
# label com.visionport.lg-test-image.run=<run id>, and is removed by that label
# when the run ends, also on failure, Ctrl-C or SIGTERM. Nothing else on the
# host is touched: no prune, no pull (--pull never), no image is built. A run
# killed with SIGKILL leaves its objects behind; the next run (or `run.sh
# clean`) removes those, but only for runs whose run.sh process is gone.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "${HERE}/../.." && pwd)"

BASE="${BASE_IMAGE:-lg-head:5000/lg_ros_nonfree:lg}"
BROKER_IMAGE="${BROKER_IMAGE:-eclipse-mosquitto:2}"
STEPS="stage,sysdeps,imports,nodes,tests"
KEEP_DIR=""
JOBS=4           # parallel imports / node starts per container
NODE_SECS=12     # how long a node must stay up
TEST_FILTER=""
CPUS=2           # per container: this host also runs production services
MEM=4g

LABEL=com.visionport.lg-test-image
SCRATCH_ROOT="${TMPDIR:-/tmp}"
HOSTNAME_SHORT="$(hostname)"

usage() { sed -n '2,27p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

# --- cleanup ------------------------------------------------------------------

# ids of one kind of object carrying label KEY=VALUE
objs() {
    local kind=$1 filter=$2
    case "$kind" in
        container) docker ps -aq --filter "label=${filter}" ;;
        network)   docker network ls -q --filter "label=${filter}" ;;
        volume)    docker volume ls -q --filter "label=${filter}" ;;
        image)     docker images -q --filter "label=${filter}" ;;
    esac
}

# remove every object of one run; repeat in case a create raced the removal
remove_run() {
    local run=$1 pass ids left
    for pass in 1 2 3; do
        ids=$(objs container "${LABEL}.run=${run}"); [[ -n "$ids" ]] && docker rm -fv $ids >/dev/null 2>&1
        ids=$(objs network "${LABEL}.run=${run}");   [[ -n "$ids" ]] && docker network rm $ids >/dev/null 2>&1
        ids=$(objs volume "${LABEL}.run=${run}");    [[ -n "$ids" ]] && docker volume rm -f $ids >/dev/null 2>&1
        ids=$(objs image "${LABEL}.run=${run}");     [[ -n "$ids" ]] && docker rmi -f $ids >/dev/null 2>&1
        left=0
        for k in container network volume image; do
            [[ -n "$(objs "$k" "${LABEL}.run=${run}")" ]] && left=1
        done
        [[ $left -eq 0 ]] && return 0
        sleep 1
    done
    echo "WARNING: could not remove everything of run ${run}:" >&2
    for k in container network volume image; do
        ids=$(objs "$k" "${LABEL}.run=${run}"); [[ -n "$ids" ]] && echo "  ${k}: ${ids//$'\n'/ }" >&2
    done
    return 1
}

# is the run.sh that owns these objects still running on this host?
owner_alive() {
    local pid=$1 host=$2
    [[ "$host" == "$HOSTNAME_SHORT" && "$pid" =~ ^[0-9]+$ ]] || return 1
    [[ -r "/proc/${pid}/cmdline" ]] || return 1
    tr '\0' ' ' < "/proc/${pid}/cmdline" | grep -q 'test-image/run.sh'
}

# remove leftovers of harness runs whose run.sh is gone (e.g. SIGKILLed)
clean_stale() {
    local fmt="{{.Label \"${LABEL}.run\"}} {{.Label \"${LABEL}.pid\"}} {{.Label \"${LABEL}.host\"}}"
    local run pid host
    {
        docker ps -a --filter "label=${LABEL}" --format "$fmt"
        docker network ls --filter "label=${LABEL}" --format "$fmt"
        docker volume ls --filter "label=${LABEL}" --format "$fmt"
    } | sort -u | while read -r run pid host; do
        [[ -n "$run" ]] || continue
        [[ "$run" == "${RUN:-}" ]] && continue
        if owner_alive "$pid" "$host"; then
            echo "run ${run} is still in progress (pid ${pid}), leaving it"
        else
            echo "removing leftovers of run ${run}"
            remove_run "$run" || true
        fi
    done
    # host scratch dirs of dead runs (the run id ends in the run.sh pid)
    local d
    for d in "${SCRATCH_ROOT}"/lg-test-image.lgti-*; do
        [[ -d "$d" && -O "$d" ]] || continue
        run="${d##*/lg-test-image.}"
        [[ "$run" == "${RUN:-}" ]] && continue
        if ! owner_alive "${run##*-}" "$HOSTNAME_SHORT"; then
            echo "removing scratch dir of run ${run}"
            rm -rf "$d"
        fi
    done
    return 0
}

if [[ "${1:-}" == "clean" ]]; then
    clean_stale
    exit 0
fi

while getopts ":b:s:o:j:t:T:h" opt; do
    case "$opt" in
        b) BASE="$OPTARG" ;;
        s) STEPS="stage,$OPTARG" ;;
        o) KEEP_DIR="$OPTARG" ;;
        j) JOBS="$OPTARG" ;;
        t) NODE_SECS="$OPTARG" ;;
        T) TEST_FILTER="$OPTARG" ;;
        h) usage; exit 0 ;;
        *) echo "unknown option -$OPTARG" >&2; usage >&2; exit 2 ;;
    esac
done
want() { [[ ",${STEPS}," == *",$1,"* ]]; }

RUN="lgti-$(date +%Y%m%d-%H%M%S)-$$"
SCRATCH=""
LABELS=(--label "${LABEL}=1" --label "${LABEL}.run=${RUN}"
        --label "${LABEL}.pid=$$" --label "${LABEL}.host=${HOSTNAME_SHORT}")

cleanup() {
    local rc=$?
    trap '' INT TERM HUP
    trap - EXIT
    set +e
    # stop our own background docker clients first
    local bg; bg=$(jobs -p); [[ -n "$bg" ]] && kill $bg 2>/dev/null
    if [[ -n "$KEEP_DIR" && -n "$SCRATCH" && -d "$SCRATCH" ]]; then
        docker cp -q "${RUN}-new:/work/out" "${SCRATCH}/new-out" 2>/dev/null
        mkdir -p "$KEEP_DIR" && cp -a "$SCRATCH"/. "$KEEP_DIR"/ && echo "results kept in ${KEEP_DIR}"
    fi
    echo "cleaning up run ${RUN}..."
    remove_run "$RUN" && echo "removed all containers, networks and volumes of ${RUN}"
    [[ -n "$SCRATCH" ]] && rm -rf "$SCRATCH"
    exit $rc
}
trap cleanup EXIT
trap 'echo; echo "interrupted"; exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

clean_stale

for img in "$BASE" "$BROKER_IMAGE"; do
    if ! docker image inspect "$img" >/dev/null 2>&1; then
        echo "image ${img} is not present locally. The harness never pulls (so it" >&2
        echo "never leaves an image behind); pull it yourself if you want it." >&2
        exit 2
    fi
done

SCRATCH="${SCRATCH_ROOT}/lg-test-image.${RUN}"
mkdir -m 700 "$SCRATCH"
NET="${RUN}-net"
EGRESS="${RUN}-egress"
BASE_C="${RUN}-base"
NEW_C="${RUN}-new"

echo "run:    ${RUN}"
echo "base:   ${BASE} ($(docker image inspect -f '{{.Id}}' "$BASE" | cut -c8-19))"
echo "source: ${REPO} @ $(git -C "$REPO" rev-parse --abbrev-ref HEAD)@$(git -C "$REPO" rev-parse --short HEAD)$(git -C "$REPO" diff --quiet HEAD -- ':!dev' || echo ' (uncommitted changes)')"
echo "steps:  ${STEPS}"
if git -C "$REPO" rev-parse -q --verify origin/master >/dev/null; then
    behind=$(git -C "$REPO" rev-list --count HEAD..origin/master)
    [[ "$behind" -gt 0 ]] && echo "note:   checkout is ${behind} commits behind origin/master; if the base image" \
        "has them, they show up as differences (\"removed\") too"
fi

declare -A RESULT
ORDER=()
record() { RESULT[$1]=$2; ORDER+=("$1"); }
t_start() { T0=$(date +%s); }
t_took() { echo "$(( $(date +%s) - T0 ))s"; }

# --- infrastructure -----------------------------------------------------------

# internal: no route out, so nothing under test can reach production services
# on this host or the network. Name resolution of the brokers still works.
docker network create --internal "${LABELS[@]}" "$NET" >/dev/null

# Virtual displays for both node containers, in a container of their own (no
# network): the image under test may not have Xvfb (this checkout drops it),
# and the harness must not change what it is testing. :98 is base's, :99 new's.
docker volume create "${LABELS[@]}" "${RUN}-x11" >/dev/null
docker run -d --pull never --init --name "${RUN}-x" "${LABELS[@]}" \
    --network none --cpus 1 --memory 1g -v "${RUN}-x11:/tmp/.X11-unix" \
    -u 0 --entrypoint bash "$BASE" -c 'chmod 1777 /tmp/.X11-unix
        Xvfb :98 -ac -screen 0 1920x1080x24 -nolisten tcp &
        Xvfb :99 -ac -screen 0 1920x1080x24 -nolisten tcp &
        wait' >/dev/null

start_pair() {  # variant display
    local v=$1 display=$2
    docker volume create "${LABELS[@]}" "${RUN}-work-${v}" >/dev/null
    docker run -d --pull never --name "${RUN}-broker-${v}" "${LABELS[@]}" \
        --network "$NET" --cpus 0.5 --memory 256m \
        "$BROKER_IMAGE" mosquitto -c /mosquitto-no-auth.conf >/dev/null
    docker run -d --pull never --init --name "${RUN}-${v}" --hostname "lgti-${v}" "${LABELS[@]}" \
        --network "$NET" --cpus "$CPUS" --memory "$MEM" \
        --add-host lg-head:127.0.0.1 \
        -e "MQ_HOST=${RUN}-broker-${v}" -e MQ_PORT=1883 -e "DISPLAY=${display}" \
        -v "${RUN}-work-${v}:/work" -v "${RUN}-x11:/tmp/.X11-unix" \
        -v "${REPO}:/repo:ro" -v "${HERE}:/harness:ro" \
        -u 0 --entrypoint sleep "$BASE" infinity >/dev/null
    docker exec "${RUN}-${v}" bash -c 'mkdir -p /work/out /work/run && chown -R lg:lg /work'
}
start_pair base :98
start_pair new :99

# vpros gives up instead of retrying a refused connect, so wait for both brokers
for v in base new; do
    for _ in $(seq 40); do
        docker exec "${RUN}-broker-${v}" mosquitto_pub -h localhost -t _probe -m up >/dev/null 2>&1 && break
        sleep 0.25
    done
done

# --- stage --------------------------------------------------------------------

t_start
echo; echo "== stage: convert and install this checkout into the new container"
if docker exec "$NEW_C" bash /harness/inner/stage.sh > "${SCRATCH}/stage.log" 2>&1; then
    tail -n 6 "${SCRATCH}/stage.log"
    record stage "ok ($(t_took))"
else
    tail -n 30 "${SCRATCH}/stage.log"
    record stage "FAILED"
    echo "stage failed, nothing else can run"; exit 1
fi
PKGS="$(docker exec "$NEW_C" cat /work/out/pkg_names.txt | paste -sd, -)"

# --- sysdeps ------------------------------------------------------------------

if want sysdeps; then
    t_start
    echo; echo "== sysdeps: resolve the new sys.deps set and apply it to the new container"
    # apt is the only thing that gets a way out, and only for this step
    docker network create "${LABELS[@]}" "$EGRESS" >/dev/null
    docker network connect "$EGRESS" "$NEW_C"
    set +e
    docker exec "$NEW_C" bash /harness/inner/sysdeps.sh > "${SCRATCH}/sysdeps.log" 2>&1
    rc=$?
    set -e
    docker network disconnect "$EGRESS" "$NEW_C"
    docker network rm "$EGRESS" >/dev/null
    grep -E '^(sys\.deps|  [-+] |removed by apt|    |pip now|FAIL|E:|ok)' "${SCRATCH}/sysdeps.log" || true
    if [[ $rc -eq 0 ]]; then
        record sysdeps "ok ($(t_took))"
    else
        record sysdeps "FAILED"
        echo "sysdeps failed: the new container's packages are not what a build would give, stopping"
        exit 1
    fi
fi

# --- imports ------------------------------------------------------------------

run_both() {  # step-name, command... (run as lg in both containers, in parallel)
    local name=$1; shift
    docker exec -u lg "$BASE_C" "$@" > "${SCRATCH}/${name}-base.log" 2>&1 & local pb=$!
    docker exec -u lg "$NEW_C" "$@" > "${SCRATCH}/${name}-new.log" 2>&1 & local pn=$!
    local rb=0 rn=0
    wait $pb || rb=$?
    wait $pn || rn=$?
    if [[ $rb -ne 0 || $rn -ne 0 ]]; then
        echo "  ${name} runner failed (base rc=${rb}, new rc=${rn}):"
        tail -n 15 "${SCRATCH}/${name}-base.log" "${SCRATCH}/${name}-new.log"
        return 1
    fi
    docker cp -q "${BASE_C}:/work/out/${name}.json" "${SCRATCH}/${name}-base.json"
    docker cp -q "${NEW_C}:/work/out/${name}.json" "${SCRATCH}/${name}-new.json"
}

if want imports; then
    t_start
    echo; echo "== imports: import every installed module in both containers"
    if run_both imports python3 /harness/inner/import_check.py \
            --site /opt/visionport/lib/python3/site-packages \
            --out /work/out/imports.json --jobs "$JOBS"; then
        if python3 -I "${HERE}/compare.py" imports "${SCRATCH}/imports-base.json" "${SCRATCH}/imports-new.json" \
                | tee "${SCRATCH}/imports-report.txt"; then
            record imports "ok ($(t_took))"
        else
            record imports "FAILED"
        fi
    else
        record imports "FAILED (runner)"
    fi
fi

# --- nodes --------------------------------------------------------------------

if want nodes; then
    t_start
    echo; echo "== nodes: start every node script of this checkout's packages in both containers"
    if run_both nodes python3 /harness/inner/smoke_nodes.py \
            --site /opt/visionport/lib/python3/site-packages --only "$PKGS" \
            --out /work/out/nodes.json --secs "$NODE_SECS" --jobs "$JOBS"; then
        if python3 -I "${HERE}/compare.py" nodes "${SCRATCH}/nodes-base.json" "${SCRATCH}/nodes-new.json" \
                | tee "${SCRATCH}/nodes-report.txt"; then
            record nodes "ok ($(t_took))"
        else
            record nodes "FAILED"
        fi
    else
        record nodes "FAILED (runner)"
    fi
fi

# --- tests --------------------------------------------------------------------

if want tests; then
    t_start
    echo; echo "== tests: behaviour tests in the new container"
    failed=0 ran=0
    for t in "${HERE}"/tests/test_*.py; do
        name="$(basename "$t" .py)"
        [[ -n "$TEST_FILTER" && "$name" != *"$TEST_FILTER"* ]] && continue
        ran=$((ran + 1))
        set +e
        docker exec -u lg -w /tmp "$NEW_C" timeout 180 python3 "/harness/tests/${name}.py" \
            > "${SCRATCH}/${name}.log" 2>&1
        rc=$?
        set -e
        case $rc in
            0)  echo "  PASS  ${name}" ;;
            77) echo "  SKIP  ${name}: $(tail -n 1 "${SCRATCH}/${name}.log")" ;;
            *)  echo "  FAIL  ${name} (rc=${rc})"; sed 's/^/        /' "${SCRATCH}/${name}.log" | tail -n 25
                failed=$((failed + 1)) ;;
        esac
    done
    if [[ $failed -eq 0 ]]; then record tests "ok, ${ran} run ($(t_took))"; else record tests "FAILED (${failed} of ${ran})"; fi
fi

# --- summary ------------------------------------------------------------------

echo; echo "== summary (${RUN})"
status=0
for s in "${ORDER[@]}"; do
    printf '  %-8s %s\n' "$s" "${RESULT[$s]}"
    [[ "${RESULT[$s]}" == ok* ]] || status=1
done
exit $status
