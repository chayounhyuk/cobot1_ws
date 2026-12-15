#!/usr/bin/env bash
# Build only. Loading the overlay is a separate operator action.
set -eo pipefail
app=$(cd "$(dirname "$0")" && pwd)
project=$(cd "$app/../../../.." && pwd)  # cobot1_ws
workspace="${DSR_WORKSPACE:-$HOME/ws_cobot_pjt/ws_dsr}"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/local_setup.bash"
root="$project/frontend/.data/authority-overlay"
mkdir -p "$root/src"
cd "$root"
for package in dsr_hardware2 dsr_controller2; do
    cp -a "$workspace/src/doosan-robot2/$package" src/
done
ln -sfn "$workspace/src/doosan-robot2/dsr_common2" src/dsr_common2
patch --batch --fuzz=0 -d src -p1 < "$app/doosan-pc-authority.patch"
colcon build --paths src/dsr_hardware2 src/dsr_controller2 --executor sequential \
    --cmake-args -DBUILD_TESTING=OFF -DDRCF_VER=2
