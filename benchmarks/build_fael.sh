#!/bin/bash
# Run inside the isolated Noetic rootfs; upstream files remain read-only.
set -eo pipefail
source /opt/ros/noetic/setup.bash
set -u
mkdir -p /workspace/fael/src /workspace/files/exploration_data
cd /workspace/fael/src
for package in planner control_planner_interface exploration_manager visualization_tools; do
    test -e "$package" || ln -s "/upstream/FAEL/fael_planner/$package" "$package"
done
test -e traversability_analysis || ln -s /upstream/FAEL/fael_planner/robot_move/traversability_analysis traversability_analysis
test -e ufomap || ln -s /upstream/FAEL/3rdparty/ufomap/ufomap ufomap
for package in ufomap_ros ufomap_msgs ufomap_manager; do
    test -e "$package" || ln -s "/upstream/FAEL/3rdparty/ufomap/ufomap_ros/$package" "$package"
done
cd /workspace/fael
catkin_make -j2 -l2 \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCATKIN_ENABLE_TESTING=OFF
