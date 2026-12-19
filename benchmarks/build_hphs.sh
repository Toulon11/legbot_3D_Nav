#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
mkdir -p /workspace/hphs/src
test -e /workspace/hphs/src/HPHS || ln -s /upstream/HPHS /workspace/hphs/src/HPHS
cd /workspace/hphs
catkin_make -j2 -l2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF
