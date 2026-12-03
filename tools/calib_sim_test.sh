#!/usr/bin/env bash
# 标定脚本对答案 (在容器里, 工作区已 source): 仿真里注入已知的相机低头偏差和噪声, 看能不能量回来。
set -uo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
world="$(ros2 pkg prefix rdk_sim)/share/rdk_sim/worlds/calib.yaml"
setsid ros2 launch rdk_description description.launch.py sim:=true > /tmp/rsp.log 2>&1 &
a=$!
setsid ros2 run rdk_sim sim_node --ros-args -p world:="$world" > /tmp/sim.log 2>&1 &
b=$!
trap 'kill -INT -- -$a -$b 2>/dev/null; sleep 2; kill -KILL -- -$a -$b 2>/dev/null' EXIT
sleep 3
timeout 90 python3 "$root/tools/depth_noise_calib.py" --frames 40
