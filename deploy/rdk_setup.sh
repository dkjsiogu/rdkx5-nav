#!/usr/bin/env bash
# 在 RDK X5 (RDK OS 3.x = Ubuntu 22.04 + ROS2 Humble) 上装依赖。需要板子能上网, sudo 密码由操作人自己输。
# 没有在实机上跑过; 先在板子上 `cat /etc/version; lsb_release -a; ls /opt/tros /opt/ros` 确认版本。
set -euo pipefail

. /etc/os-release
if [ "$VERSION_ID" != "22.04" ]; then
  echo "这套包按 Ubuntu 22.04 + Humble 准备, 当前是 $PRETTY_NAME, 先停下确认" >&2
  exit 1
fi
if [ ! -d /opt/ros/humble ] && [ ! -d /opt/tros/humble ]; then
  echo "没找到 Humble (/opt/ros/humble 或 /opt/tros/humble)" >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y \
  ros-humble-navigation2 ros-humble-nav2-collision-monitor ros-humble-nav2-mppi-controller \
  ros-humble-slam-toolbox ros-humble-robot-localization ros-humble-imu-filter-madgwick \
  ros-humble-robot-state-publisher ros-humble-xacro ros-humble-tf2-eigen ros-humble-tf2-geometry-msgs \
  ros-humble-cv-bridge ros-humble-image-geometry ros-humble-camera-info-manager ros-humble-image-transport \
  ros-humble-image-publisher ros-humble-tf2-sensor-msgs \
  python3-colcon-common-extensions python3-numpy python3-yaml \
  build-essential cmake git pkg-config libeigen3-dev libgflags-dev libgoogle-glog-dev libusb-1.0-0-dev libudev-dev

root="$(cd "$(dirname "$0")/.." && pwd)"
sudo cp "$root/deploy/99-rdk-sensors.rules" /etc/udev/rules.d/
sudo udevadm control --reload
sudo udevadm trigger
sudo usermod -aG dialout,video "$USER"

echo
echo "接下来 (不需要 sudo 的部分):"
echo "  tools/fetch_third_party.sh"
echo "  PREFIX=/usr/local JOBS=4 tools/build_drivers.sh    # 装 libuvc / YDLidar-SDK 时会要 sudo"
echo "  source /opt/ros/humble/setup.bash"
echo "  MAKEFLAGS=-j3 colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release"
