#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
set -u
mkdir -p /workspace/tare/src
test -e /workspace/tare/src/tare_planner || ln -s /upstream/TARE/src/tare_planner /workspace/tare/src/tare_planner
cd /workspace/tare
catkin_make -j2 -l2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF
