#!/usr/bin/env bash
#
# Build a new lg_ros_nonfree docker image locally from THIS checkout.
#
#   dev/build-image.sh                       # tag lg_ros_nonfree:<branch>-<sha>
#   dev/build-image.sh -t my_tag             # explicit tag
#   dev/build-image.sh -b endpoint/lg_ros_nonfree:1.2.36-rc2   # explicit base
#
# This is a *derived* build: it layers this checkout's lg_ros_nodes packages
# onto an existing lg_ros_nonfree image, re-running the same three visionport
# transforms the lg_version image build runs (see dev/Dockerfile.derived).
#
# Why not the full lg_version build (lg_version/lg_image_build.py)? That clones
# lg_cesium, lg_unity, lg_pannellum and lg-live-image -- all private -- and needs
# a GitLab CI_JOB_TOKEN to pip/npm install visionport, vpext and vpbridge. For a
# lg_ros_nodes-only change none of that content changes, so we inherit it. Use
# lg_image_build.py when you need to move any of those other versions.
#
# The result is a normal image; roll it onto a node with dev/deploy-image.sh.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CTX="${REPO}/dev/.build"
BASE="${BASE_IMAGE:-lg-head:5000/lg_ros_nonfree:lg}"
TAG=""

while getopts ":b:t:h" opt; do
    case "$opt" in
        b) BASE="$OPTARG" ;;
        t) TAG="$OPTARG" ;;
        h) sed -n '2,20p' "${BASH_SOURCE[0]}"; exit 0 ;;
        *) echo "unknown option -$OPTARG" >&2; exit 1 ;;
    esac
done

# default tag: lg_ros_nonfree:<branch>-<shortsha>[-dirty]
if [[ -z "$TAG" ]]; then
    branch="$(git -C "$REPO" rev-parse --abbrev-ref HEAD | tr '/' '_')"
    sha="$(git -C "$REPO" rev-parse --short HEAD)"
    dirty=""
    git -C "$REPO" diff --quiet HEAD -- ':!dev' || dirty="-dirty"
    TAG="lg_ros_nonfree:${branch}-${sha}${dirty}"
fi
REF="$(git -C "$REPO" rev-parse --abbrev-ref HEAD)@$(git -C "$REPO" rev-parse --short HEAD)"

if ! docker image inspect "$BASE" >/dev/null 2>&1; then
    echo "base image ${BASE} not present locally, pulling..."
    docker pull "$BASE"
fi
echo "base:   ${BASE} ($(docker image inspect -f '{{.Id}}' "$BASE" | cut -c1-19))"
echo "source: ${REPO} @ ${REF}"
echo "tag:    ${TAG}"

# --- assemble the build context: every ROS package in this repo -------------
rm -rf "$CTX"; mkdir -p "$CTX/src"
pkgs=()
while IFS= read -r p; do pkgs+=("$(dirname "$p")"); done \
    < <(cd "$REPO" && ls -d -- */package.xml 2>/dev/null | sort)
# lg_ros_nodes_base carries no package.xml but the upstream Dockerfile ships it
[[ -d "${REPO}/lg_ros_nodes_base" ]] && pkgs+=(lg_ros_nodes_base)
if [[ ${#pkgs[@]} -eq 0 ]]; then echo "no ROS packages found in ${REPO}" >&2; exit 1; fi
echo "packages: ${#pkgs[@]}"

(cd "$REPO" && rsync -a --exclude='__pycache__' --exclude='*.pyc' "${pkgs[@]}" "${CTX}/src/")
cp "${REPO}/dev/convert.py" "${CTX}/convert.py"
cp "${REPO}/dev/Dockerfile.derived" "${CTX}/Dockerfile"

# --- build ------------------------------------------------------------------
docker build \
    --build-arg "BASE=${BASE}" \
    --build-arg "LG_ROS_NODES_REF=${REF}" \
    -t "$TAG" \
    "$CTX"

echo
docker image inspect -f 'built {{index .RepoTags 0}}  {{.Id}}  {{.Created}}' "$TAG"
cat <<EOF

next:
  inspect:  docker run --rm --entrypoint bash ${TAG} -c 'grep -c vpros /opt/visionport/lib/python3/site-packages/lg_media/scripts/image_viewer.py'
  deploy:   dev/deploy-image.sh -i ${TAG}      # push to lg-head:5000 + roll a node
EOF
