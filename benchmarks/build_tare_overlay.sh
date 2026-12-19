#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
mkdir -p /workspace/tare_calibrated/src
test -e /workspace/tare_calibrated/src/tare_planner || ln -s /workspace/tare_overlay/tare_planner /workspace/tare_calibrated/src/tare_planner
cd /workspace/tare_calibrated
catkin_make -j2 -l2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF
