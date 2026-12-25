#!/usr/bin/env bash
# Runs as root inside the "new" container, after stage.sh, with temporary
# network access (the only step that gets any).
#
# The image installs `apt-get install $(cat /catkin/src/*/sys.deps)`. To make
# the new container's package set what a fresh build from this checkout would
# give, this:
#   1. checks the whole new set still resolves on the base's distro;
#   2. installs packages the checkout added;
#   3. purges packages the checkout dropped, then autoremoves what only they
#      pulled in;
#   4. checks every package of the new set is still installed.
# Later steps (imports, nodes, tests) then run against that package set.
set -euo pipefail

# sysdeps.base and sysdeps.new were written by stage.sh. The harness keeps what
# this step did to the file system and replays that on later runs with the same
# image and set, so apt only runs when the set changes (or after a week).
OUT=/work/out
export LC_ALL=C
sort -u -o "$OUT/sysdeps.base" "$OUT/sysdeps.base"
sort -u -o "$OUT/sysdeps.new" "$OUT/sysdeps.new"
comm -23 "$OUT/sysdeps.base" "$OUT/sysdeps.new" > "$OUT/sysdeps.dropped"
comm -13 "$OUT/sysdeps.base" "$OUT/sysdeps.new" > "$OUT/sysdeps.added"

echo "sys.deps: $(wc -l < "$OUT/sysdeps.base") packages in the base, $(wc -l < "$OUT/sysdeps.new") with this checkout"
sed 's/^/  - /' "$OUT/sysdeps.dropped"
sed 's/^/  + /' "$OUT/sysdeps.added"
if [[ ! -s "$OUT/sysdeps.dropped" && ! -s "$OUT/sysdeps.added" ]]; then
    echo "ok: sys.deps unchanged, nothing to apply"
    exit 0
fi

export DEBIAN_FRONTEND=noninteractive
echo force-unsafe-io > /etc/dpkg/dpkg.cfg.d/harness  # a throwaway container needs no fsync
apt-get update -qq
if ! apt-get install -s --no-install-recommends $(cat "$OUT/sysdeps.new") > "$OUT/apt-resolve.log" 2>&1; then
    echo "FAIL: the new sys.deps set does not resolve:"
    grep -E '^E:' "$OUT/apt-resolve.log" || tail -n 20 "$OUT/apt-resolve.log"
    exit 1
fi

if [[ -s "$OUT/sysdeps.added" ]]; then
    apt-get install -y -q --no-install-recommends $(cat "$OUT/sysdeps.added") > "$OUT/apt-install.log" 2>&1
fi

installed() { [[ "$(dpkg-query -W -f='${db:Status-Status}' "$1" 2>/dev/null)" == installed ]]; }

pip_missing() {
    # pip check exits 1 when it finds anything; that is what we are asking
    { python3 -m pip check 2>/dev/null || true; } \
        | sed -nE 's/^.* requires ([^,]+), which is not installed\.$/\1/p' | sort -u
}
pip_missing > "$OUT/pip-missing.before"

purge=()
while read -r p; do installed "$p" && purge+=("$p"); done < "$OUT/sysdeps.dropped"
: > "$OUT/apt-removed.txt"
if [[ ${#purge[@]} -gt 0 ]]; then
    apt-get purge -y -q "${purge[@]}" > "$OUT/apt-purge.log" 2>&1
    apt-get autoremove --purge -y -q >> "$OUT/apt-purge.log" 2>&1
    grep -oE '^(Removing|Purging) [^ ]+' "$OUT/apt-purge.log" | awk '{print $2}' | sort -u > "$OUT/apt-removed.txt"
fi
echo "removed by apt (dropped packages and what only they needed): $(wc -l < "$OUT/apt-removed.txt")"
sed 's/^/    /' "$OUT/apt-removed.txt"

# The image pip-installs visionport and vpext after the apt step, and pip
# fills in any requirement apt no longer provides. Do the same here, from
# public PyPI (visionport itself stays as installed).
pip_missing | comm -13 "$OUT/pip-missing.before" - > "$OUT/pip-missing.after"
if [[ -s "$OUT/pip-missing.after" ]]; then
    echo "pip now has to install (apt used to provide them): $(paste -sd' ' "$OUT/pip-missing.after")"
    if ! python3 -m pip install -q --break-system-packages --no-cache-dir \
            $(cat "$OUT/pip-missing.after") > "$OUT/pip-install.log" 2>&1; then
        echo "FAIL: pip could not install them:"; tail -n 10 "$OUT/pip-install.log"
        exit 1
    fi
fi

rm -rf /var/lib/apt/lists/*

missing=()
while read -r p; do installed "$p" || missing+=("$p"); done < "$OUT/sysdeps.new"
if [[ ${#missing[@]} -gt 0 ]]; then
    echo "FAIL: packages of the new set are not installed after the purge: ${missing[*]}"
    exit 1
fi
echo "ok: container now has the package set a fresh build would install"
