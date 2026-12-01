#!/bin/bash
# Run only inside the project-local rootfs via run_noetic.py.
set -euo pipefail
test -d /integration
test -d /upstream
test "$(. /etc/os-release; echo "$VERSION_CODENAME")" = focal
mkdir -p /etc/apt/apt.conf.d
printf 'APT::Sandbox::User "root";\n' > /etc/apt/apt.conf.d/99benchmark-userns
# This optional example file cannot be unpacked in the user namespace here.
# No host sudo configuration is mounted, and sudo is not used to run the baseline.
printf 'path-exclude=/etc/sudoers.d/README\n' > /etc/dpkg/dpkg.cfg.d/benchmark-omit-sudo-readme
printf '#!/bin/sh\nexit 101\n' > /usr/sbin/policy-rc.d
chmod 755 /usr/sbin/policy-rc.d
apt-get update
apt-get install -y --no-install-recommends ca-certificates curl gnupg lsb-release
# A single-ID user namespace cannot chown files to service groups such as staff.
# fakeroot simulates those metadata operations only inside this rootfs.
mkdir -p /workspace/bootstrap
cd /workspace/bootstrap
apt-get download fakeroot libfakeroot
for deb in fakeroot_*.deb libfakeroot_*.deb; do dpkg-deb -x "$deb" /; done
curl --fail --location --retry 2 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
printf 'deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main\n' > /etc/apt/sources.list.d/ros1.list
apt-get update
FAKEROOTDONTTRYCHOWN=1 /usr/bin/fakeroot-sysv apt-get install -y --no-install-recommends \
    build-essential cmake pkg-config git python3-catkin-tools python3-pip \
    libgoogle-glog-dev libeigen3-dev liblz4-dev libtbb-dev \
    ros-noetic-ros-base ros-noetic-pcl-ros ros-noetic-tf \
    ros-noetic-tf2-sensor-msgs ros-noetic-laser-geometry \
    ros-noetic-move-base-msgs ros-noetic-rosbridge-server \
    ros-noetic-navigation ros-noetic-octomap-server
dpkg-query -W > /workspace/installed-packages.tsv
printf '\nROS Noetic dependencies installed inside the benchmark rootfs.\n'
