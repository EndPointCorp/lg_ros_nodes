#!/usr/bin/env bash
# Runs as root inside the "new" container.
#
# Repeats the lg_ros_nodes steps of the image build (lg_version
# docker/Dockerfile.*, ros_conversion stage, and the runtime /catkin/src copy)
# against /repo with dev/convert.py, the converter dev/build-image.sh uses:
# rospy_to_vpros -> roslib_to_vpbridge -> transform_ros_pkg from the visionport
# in the base, swapped in as the install space and as /catkin/src/<pkg> (what
# sys.deps, python_scripts and package-data lookups read). A file deleted in
# the checkout is really gone, as in a full image build.
set -euo pipefail

SITE=/opt/visionport/lib/python3/site-packages
python3 -B /repo/dev/convert.py --src /repo --site "$SITE" --out /work/out
if [[ -n "$(ls -A /catkin/src/lg_earth/python_scripts 2>/dev/null)" ]]; then
    install -o lg -g lg -m 755 /catkin/src/lg_earth/python_scripts/* /home/lg/python_scripts/
fi
chown -R lg:lg /work
