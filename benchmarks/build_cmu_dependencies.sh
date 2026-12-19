#!/bin/bash
# Official TARE development-environment perception; no simulator or controller.
set -eo pipefail
source /opt/ros/noetic/setup.bash
mkdir -p /workspace/cmu_dependencies/src
for package in terrain_analysis terrain_analysis_ext sensor_scan_generation; do
    test -e "/workspace/cmu_dependencies/src/$package" || \
        ln -s "/upstream/CMU_ENV/src/$package" "/workspace/cmu_dependencies/src/$package"
done
cd /workspace/cmu_dependencies
catkin_make -j2 -l2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF
