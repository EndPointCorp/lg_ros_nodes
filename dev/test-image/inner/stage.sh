#!/usr/bin/env bash
# Runs as root inside the "new" container.
#
# Repeats the lg_ros_nodes steps of the image build (lg_version
# docker/Dockerfile.*, ros_conversion stage, and the runtime /catkin/src copy)
# against /repo, using the visionport converter already installed in the base:
#
#   1. copy each ROS package of the checkout (dirs with package.xml, plus
#      lg_ros_nodes_base) as untranspiled source;
#   2. rospy_to_vpros -> roslib_to_vpbridge -> transform_ros_pkg;
#   3. swap the result in as the install space, and the converted sources in
#      as /catkin/src/<pkg> (what sys.deps, python_scripts and package-data
#      lookups read).
#
# Unlike dev/build-image.sh it installs into a copy of the base install space
# from which everything the checkout's packages own was removed first, so a
# file deleted in the checkout is really gone, as in a full image build.
set -euo pipefail

SITE=/opt/visionport/lib/python3/site-packages
W=/work
OUT=$W/out
mkdir -p "$OUT"

# sys.deps of the base, before /catkin/src is touched (used by sysdeps.sh)
cat /catkin/src/*/sys.deps 2>/dev/null | tr -s ' \t' '\n' | sed '/^$/d' | sort -u > "$OUT/sysdeps.base"

pkgs=()
for x in /repo/*/package.xml; do pkgs+=("$(basename "$(dirname "$x")")"); done
[[ -d /repo/lg_ros_nodes_base ]] && pkgs+=(lg_ros_nodes_base)
echo "packages in checkout: ${#pkgs[@]}"

pkg_name() {
    python3 -c 'import sys, xml.etree.ElementTree as E; print(E.parse(sys.argv[1]).getroot().findtext("name").strip())' "$1/package.xml"
}

# install-space top-level dirs a package source dir installs into
# (transform_ros_pkg writes <name>/ for scripts and data, <mod>/ per src/<mod>)
owned() {
    local d=$1 m
    [[ -f "$d/package.xml" ]] || return 0
    pkg_name "$d"
    for m in "$d"/src/*/; do [[ -d "$m" ]] && basename "$m"; done
    return 0
}

rm -rf "$W/src" "$W/site"
mkdir -p "$W/src"
cp -a "$SITE" "$W/site"

: > "$OUT/pkg_names.txt"
for p in "${pkgs[@]}"; do
    cp -a "/repo/$p" "$W/src/$p"
    for o in $( { owned "/catkin/src/$p"; owned "$W/src/$p"; } | sort -u ); do
        rm -rf "${W:?}/site/${o:?}"
    done
    [[ -f "$W/src/$p/package.xml" ]] && pkg_name "$W/src/$p" >> "$OUT/pkg_names.txt"
done
find "$W/src" -name __pycache__ -prune -exec rm -rf {} +

cd "$W/src"
log="$OUT/convert.log"
: > "$log"
for d in */; do python3 -m visionport.vpros.scripts.rospy_to_vpros "$d" >> "$log" 2>&1; done
for d in */; do python3 -m visionport.vpros.scripts.roslib_to_vpbridge "$d" >> "$log" 2>&1; done
for d in */; do
    [[ -f "$d/package.xml" ]] || continue
    python3 -m visionport.vpros.scripts.transform_ros_pkg "$d" "$W/site" >> "$log" 2>&1
done

# what changed in the install space, relative to the base
diff -rq -x __pycache__ "$SITE" "$W/site" > "$OUT/site.diff" || true
echo "install space vs base: $(grep -c '^Files' "$OUT/site.diff") changed," \
     "$(grep -c "^Only in $W/site" "$OUT/site.diff") added," \
     "$(grep -c "^Only in $SITE" "$OUT/site.diff") removed (see site.diff)"

# swap in
rm -rf "$SITE"
cp -a "$W/site" "$SITE"
for p in "${pkgs[@]}"; do
    rm -rf "/catkin/src/${p:?}"
    cp -a "$W/src/$p" "/catkin/src/$p"
done
if [[ -n "$(ls -A /catkin/src/lg_earth/python_scripts 2>/dev/null)" ]]; then
    install -o lg -g lg -m 755 /catkin/src/lg_earth/python_scripts/* /home/lg/python_scripts/
fi

chown -R lg:lg "$W"
echo "staged $(wc -l < "$OUT/pkg_names.txt") ROS packages into $SITE"
