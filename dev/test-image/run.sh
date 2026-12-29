#!/usr/bin/env bash
#
# Test this checkout the way the lg_ros_nonfree image would run it, without
# building an image. See dev/test-image/README.md.
#
#   dev/test-image/run.sh                      # every step
#   dev/test-image/run.sh -s imports,tests     # only some steps (stage always runs)
#   dev/test-image/run.sh -T planet            # only tests whose file name matches
#   dev/test-image/run.sh -o /tmp/lgti-out     # keep results and logs there
#   dev/test-image/run.sh -a                   # reuse no results of earlier runs
#   dev/test-image/run.sh -b endpoint/lg_ros_nonfree:1.2.39-rc3   # another base
#   dev/test-image/run.sh clean                # remove leftovers of dead runs
#   dev/test-image/run.sh clean-cache          # forget kept results
#
# Steps: stage, sysdeps, imports, nodes, tests.
#
# Two containers are started from the base image: "base" stays pristine, "new"
# gets this checkout. Every check runs in both where that makes sense, and
# only the differences are reported, so failures the image already had do not
# drown out the ones this checkout adds.
#
# The steps after sysdeps run side by side. Results are kept in
# ~/.cache/lg-test-image: those of the base image (it does not change), and
# those of modules that passed (or fail just as in the base), which are used
# again until the module, something it imports, its package's files, the image
# or sys.deps change (inner/keys.py).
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
JOBS=8           # parallel imports / node starts per container
NODE_SECS=8      # how long a node must stay up once it has started
TEST_FILTER=""
CPUS=6           # at most, per container; and with few shares, so that the
SHARES=128       # production services on this host always go first
MEM=8g
ALL=0
CACHE_ROOT="${XDG_CACHE_HOME:-$HOME/.cache}/lg-test-image"

LABEL=com.visionport.lg-test-image
SCRATCH_ROOT="${TMPDIR:-/tmp}"
HOSTNAME_SHORT="$(hostname)"

usage() { sed -n '2,34p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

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

if [[ "${1:-}" == "clean-cache" ]]; then
    rm -rf "${CACHE_ROOT:?}" && echo "removed ${CACHE_ROOT}"
    exit 0
fi

while getopts ":ab:s:o:j:t:T:h" opt; do
    case "$opt" in
        a) ALL=1 ;;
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

# --- kept results -------------------------------------------------------------

IMAGE_ID="$(docker image inspect -f '{{.Id}}' "$BASE")"
HARNESS="$(cat "${HERE}"/inner/{import_check,smoke_nodes,keys}.py | sha256sum | cut -c1-12)-${NODE_SECS}"
CACHE="${CACHE_ROOT}/$(echo "$IMAGE_ID" | cut -c8-19)"
mkdir -p "$CACHE"
touch "$CACHE"
# keep the four images used last
ls -1dt "${CACHE_ROOT}"/*/ | tail -n +5 | while read -r d; do rm -rf "$d"; done
STORE="${CACHE}/passed.json"
[[ $ALL -eq 1 ]] && STORE="${SCRATCH}/passed.json"
results() { python3 -I -c 'import sys; sys.path.insert(0, sys.argv.pop(1)); import results; results.main()' "$HERE" "$@"; }

# steps whose base results are not kept yet: they need the base container
BASE_TODO=()
for s in imports nodes; do
    want "$s" && [[ ! -s "${CACHE}/base-${s}-${HARNESS}.json" ]] && BASE_TODO+=("$s")
done

# --- infrastructure -----------------------------------------------------------

# internal: no route out, so nothing under test can reach production services
# on this host or the network. Name resolution of the brokers still works.
docker network create --internal "${LABELS[@]}" "$NET" >/dev/null

# Virtual displays for both node containers, in a container of their own (no
# network): the image under test may not have Xvfb (this checkout drops it),
# and the harness must not change what it is testing. :98 is base's, :99 new's.
docker volume create "${LABELS[@]}" "${RUN}-x11" >/dev/null
docker run -d --pull never --init --name "${RUN}-x" "${LABELS[@]}" \
    --network none --cpus 1 --cpu-shares "$SHARES" --memory 1g -v "${RUN}-x11:/tmp/.X11-unix" \
    -u 0 --entrypoint bash "$BASE" -c 'chmod 1777 /tmp/.X11-unix
        Xvfb :98 -ac -screen 0 1920x1080x24 -nolisten tcp &
        Xvfb :99 -ac -screen 0 1920x1080x24 -nolisten tcp &
        wait' >/dev/null &

start_broker() {
    docker run -d --pull never --name "${RUN}-broker-$1" "${LABELS[@]}" \
        --network "$NET" --cpus 0.5 --memory 256m --entrypoint /usr/sbin/mosquitto \
        "$BROKER_IMAGE" -c /mosquitto-no-auth.conf >/dev/null
    # vpros gives up instead of retrying a refused connect, so wait for the broker
    local _
    for _ in $(seq 40); do
        docker exec "${RUN}-broker-$1" mosquitto_pub -h localhost -t _probe -m up >/dev/null 2>&1 && break
        sleep 0.25
    done
}

start_node() {  # variant display
    local v=$1 display=$2
    docker volume create "${LABELS[@]}" "${RUN}-work-${v}" >/dev/null
    docker run -d --pull never --init --name "${RUN}-${v}" --hostname "lgti-${v}" "${LABELS[@]}" \
        --network "$NET" --cpus "$CPUS" --cpu-shares "$SHARES" --memory "$MEM" \
        --add-host lg-head:127.0.0.1 \
        -e "MQ_HOST=${RUN}-broker-${v}" -e MQ_PORT=1883 -e "DISPLAY=${display}" \
        -v "${RUN}-work-${v}:/work" -v "${RUN}-x11:/tmp/.X11-unix" \
        -v "${REPO}:/repo:ro" -v "${HERE}:/harness:ro" \
        -u 0 --entrypoint sleep "$BASE" infinity >/dev/null
    docker exec "${RUN}-${v}" bash -c 'mkdir -p /work/out /work/run && chown -R lg:lg /work'
}
start_broker new & BROKERS=($!)
want tests && { start_broker tests & BROKERS+=($!); }
if [[ ${#BASE_TODO[@]} -gt 0 ]]; then
    start_broker base & BROKERS+=($!)
    start_node base :98 & BASE_UP=$!
fi
start_node new :99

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
ENV_KEY="${IMAGE_ID} ${HARNESS}"

# --- sysdeps ------------------------------------------------------------------

# What the step changed is kept as a tar of new files and a list of removed
# ones, and replayed when the image and the sys.deps sets are the same.
save_sysdeps() {  # file prefix
    # not what this checkout, the harness or docker itself put there
    local own='^. /(opt/visionport|catkin|work|harness|repo|tmp|run|home|dev|proc|sys|\.dockerenv'
    own+='|usr/sbin/docker-init|etc/(hosts|hostname|resolv\.conf))(/|$)'
    docker diff "$NEW_C" | grep -vE "$own" > "${SCRATCH}/fsdiff"
    sed -n 's/^D //p' "${SCRATCH}/fsdiff" > "$1.removed.tmp"
    sed -n 's/^[AC] //p' "${SCRATCH}/fsdiff" \
        | docker exec -i "$NEW_C" tar -C / -cz --no-recursion --ignore-failed-read -T - > "$1.tgz.tmp" 2>/dev/null
    cp "${SCRATCH}/sysdeps.log" "$1.log"
    mv "$1.removed.tmp" "$1.removed"
    mv "$1.tgz.tmp" "$1.tgz"  # last: its presence means the rest is there
}

if want sysdeps; then
    t_start
    echo; echo "== sysdeps: resolve the new sys.deps set and apply it to the new container"
    SETS="$(docker exec "$NEW_C" cat /work/out/sysdeps.base /work/out/sysdeps.new "/harness/inner/sysdeps.sh" | sha256sum | cut -c1-12)"
    KEPT="${CACHE}/sysdeps-${SETS}"
    find "$CACHE" -name 'sysdeps-*' -mtime +7 -delete
    how=""
    if docker exec "$NEW_C" cmp -s /work/out/sysdeps.base /work/out/sysdeps.new; then
        echo "ok: sys.deps unchanged, nothing to apply" | tee "${SCRATCH}/sysdeps.log"
    elif [[ $ALL -eq 0 && -s "${KEPT}.tgz" ]]; then
        docker exec -i "$NEW_C" xargs -r -d '\n' rm -rf -- < "${KEPT}.removed"
        docker exec -i "$NEW_C" tar -C / -xz < "${KEPT}.tgz"
        cp "${KEPT}.log" "${SCRATCH}/sysdeps.log"
        ENV_KEY+=" ${SETS}"
        how=", replayed from $(date -r "${KEPT}.tgz" '+%Y-%m-%d %H:%M')"
        grep -E '^(sys\.deps|  [-+] |removed by apt|pip now)' "${SCRATCH}/sysdeps.log" || true
    else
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
        if [[ $rc -ne 0 ]]; then
            record sysdeps "FAILED"
            echo "sysdeps failed: the new container's packages are not what a build would give, stopping"
            exit 1
        fi
        save_sysdeps "$KEPT"
        ENV_KEY+=" ${SETS}"
    fi
    record sysdeps "ok ($(t_took)${how})"
else
    ENV_KEY+=" without sysdeps"
fi
wait "${BROKERS[@]}"
[[ -n "${BASE_UP:-}" ]] && wait "$BASE_UP"

# --- imports and nodes ----------------------------------------------------------

SITE=/opt/visionport/lib/python3/site-packages

inner() {  # container step modules-file out-file jobs: run one step's script as lg
    local c=$1 step=$2 mods=$3 out=$4 jobs=$5 script extra=()
    if [[ "$step" == imports ]]; then script=import_check.py; else script=smoke_nodes.py; extra=(--secs "$NODE_SECS"); fi
    docker exec -i -u lg "$c" sh -c "cat > /work/run/${step}.mods" < "$mods"
    docker exec -u lg "$c" python3 -B "/harness/inner/${script}" --site "$SITE" \
        --modules "/work/run/${step}.mods" --out "/work/run/${step}.json" --jobs "$jobs" ${extra[@]+"${extra[@]}"}
    docker cp -q "${c}:/work/run/${step}.json" "$out"
}

keys() {  # container env out-file
    docker exec -u lg "$1" python3 -B /harness/inner/keys.py --site "$SITE" --env "$2" --out /work/run/keys.json >/dev/null
    docker cp -q "$1:/work/run/keys.json" "$3"
}

base_step() {
    local step=$1 all="${SCRATCH}/base-$1"
    results todo "$step" "${SCRATCH}/keys-base.json" /nonexistent '*' > "${all}.mods"
    inner "$BASE_C" "$step" "${all}.mods" "${all}.json" "$JOBS"
    cp "${all}.json" "${CACHE}/base-${step}-${HARNESS}.json"
}

new_step() {
    local step=$1 f="${SCRATCH}/$1"
    results todo "$step" "${SCRATCH}/keys-new.json" "$STORE.$step" "$PKGS" > "${f}.mods"
    if [[ -s "${f}.mods" ]]; then
        inner "$NEW_C" "$step" "${f}.mods" "${f}-ran.json" "$JOBS"
    else
        echo '{}' > "${f}-ran.json"
    fi
    wc -l < "${f}.mods" > "${f}.count"
}

judge() {  # after base and new are done: compare, and give what got worse a second try on its own
    local step=$1 f="${SCRATCH}/$1" again rc=0
    results base "$step" "${CACHE}/base-${step}-${HARNESS}.json" "$PKGS" "${f}-base.json"
    results merge "$step" "${SCRATCH}/keys-new.json" "$STORE.$step" "$PKGS" "${f}-ran.json" "${f}-new.json" "${f}-base.json"
    results regressed "$step" "${f}-base.json" "${f}-new.json" > "${f}-again.mods"
    if [[ -s "${f}-again.mods" ]]; then
        # they shared the machine with everything else: only a failure on a quiet one counts
        inner "$NEW_C" "$step" "${f}-again.mods" "${f}-again.json" 2 >/dev/null
        results merge "$step" "${SCRATCH}/keys-new.json" "$STORE.$step" "$PKGS" "${f}-again.json" "${f}-second.json" "${f}-base.json"
        results update "${f}-new.json" "${f}-again.json"
    fi
    python3 -I "${HERE}/compare.py" "$step" "${f}-base.json" "${f}-new.json" > "${SCRATCH}/${step}-report.txt" || rc=$?
    return $rc
}

T_PAR=$(date +%s)
BG=()
if want imports || want nodes; then
    keys "$NEW_C" "$ENV_KEY" "${SCRATCH}/keys-new.json" & K1=$!
    if [[ ${#BASE_TODO[@]} -gt 0 ]]; then
        echo; echo "(first run on this image: also collecting the base image's own results)"
        keys "$BASE_C" "${IMAGE_ID} ${HARNESS}" "${SCRATCH}/keys-base.json"
        for s in "${BASE_TODO[@]}"; do base_step "$s" > "${SCRATCH}/${s}-base.log" 2>&1 || true; done
    fi
    wait $K1
    for s in imports nodes; do
        want "$s" && { new_step "$s" > "${SCRATCH}/${s}-new.log" 2>&1 & BG+=($!); }
    done
fi

# --- tests --------------------------------------------------------------------

run_test() {  # name: writes <name>.log and <name>.rc. A broker of its own keeps the nodes step out of it
    local rc=0
    docker exec -u lg -w /tmp -e "MQ_HOST=${RUN}-broker-tests" "$NEW_C" \
        timeout 180 python3 -B "/harness/tests/$1.py" > "${SCRATCH}/$1.log" 2>&1 || rc=$?
    echo $rc > "${SCRATCH}/$1.rc"
}

TESTS=()
if want tests; then
    for t in "${HERE}"/tests/test_*.py; do
        name="$(basename "$t" .py)"
        [[ -n "$TEST_FILTER" && "$name" != *"$TEST_FILTER"* ]] && continue
        TESTS+=("$name")
        run_test "$name" & BG+=($!)
    done
fi

for p in ${BG[@]+"${BG[@]}"}; do wait "$p" || true; done

for s in imports nodes; do
    want "$s" || continue
    echo
    if [[ "$s" == imports ]]; then echo "== imports: import every installed module"
    else echo "== nodes: start every node script of this checkout's packages"; fi
    if [[ ! -s "${CACHE}/base-${s}-${HARNESS}.json" || ! -s "${SCRATCH}/${s}-ran.json" ]]; then
        echo "  the ${s} runner failed:"; tail -n 15 "${SCRATCH}/${s}"-{base,new}.log 2>/dev/null
        record "$s" "FAILED (runner)"
        continue
    fi
    total=$(results todo "$s" "${SCRATCH}/keys-new.json" /nonexistent "$PKGS" | wc -l)
    if judge "$s"; then verdict=ok; else verdict=FAILED; fi
    cat "${SCRATCH}/${s}-report.txt"
    record "$s" "${verdict}, $(cat "${SCRATCH}/${s}.count") of ${total} run, the rest unchanged since they last ran"
done

if want tests; then
    echo; echo "== tests: behaviour tests in the new container"
    failed=0
    for name in ${TESTS[@]+"${TESTS[@]}"}; do
        note=""
        if [[ "$(cat "${SCRATCH}/${name}.rc")" != @(0|77) ]]; then
            # it shared the machine with everything else: only a failure on a quiet one counts
            run_test "$name"; note=" (on the second try, by itself)"
        fi
        rc=$(cat "${SCRATCH}/${name}.rc")
        case $rc in
            0)  echo "  PASS  ${name}${note}" ;;
            77) echo "  SKIP  ${name}: $(tail -n 1 "${SCRATCH}/${name}.log")" ;;
            *)  echo "  FAIL  ${name} (rc=${rc})"; sed 's/^/        /' "${SCRATCH}/${name}.log" | tail -n 25
                failed=$((failed + 1)) ;;
        esac
    done
    if [[ $failed -eq 0 ]]; then record tests "ok, ${#TESTS[@]} run"; else record tests "FAILED (${failed} of ${#TESTS[@]})"; fi
fi

# --- summary ------------------------------------------------------------------

echo; echo "== summary (${RUN}, $SECONDS s)"
status=0
for s in "${ORDER[@]}"; do
    printf '  %-8s %s\n' "$s" "${RESULT[$s]}"
    [[ "${RESULT[$s]}" == ok* ]] || status=1
done
exit $status
