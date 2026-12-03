#!/usr/bin/env bash
# 在 RDK X5 上装框架的编译依赖和 udev 规则 (不含 ROS2 / Nav2: 按板上现有的 ROS2 环境另装)。
# sudo 密码由操作人自己输。
# 没有在实机上跑过。另一种做法: 电脑上 tools/cross_arm64.sh 编好, cmake --install 后把目录拷上板子。
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
sudo apt-get update
sudo apt-get install -y build-essential cmake ninja-build libeigen3-dev git python3-yaml
sudo cp "$root/deploy/99-rdk-sensors.rules" /etc/udev/rules.d/
sudo udevadm control --reload
sudo udevadm trigger
sudo usermod -aG dialout,video "$USER"
echo
echo "接下来 (重新登录让用户组生效):"
echo "  tools/fetch_third_party.sh"
echo "  cmake -S . -B build/board -G Ninja && cmake --build build/board -j 4"
echo "  build/board/apps/rdk_check -c config/robot.ini lidar      # 一个一个点亮: lidar imu depth chassis"
echo "实机导航 (nav2 模块) 的编译和启动见 README.md"
