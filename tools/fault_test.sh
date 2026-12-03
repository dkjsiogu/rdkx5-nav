#!/usr/bin/env bash
# 故障注入 (在容器里, 工作区已 source): 导航途中杀掉低矮障碍物节点, 代价地图过期后车必须停下。
set -uo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$root/results"
worlds="$(ros2 pkg prefix rdk_sim)/share/rdk_sim/worlds"
setsid ros2 launch rdk_sim sim.launch.py world:=low_box.yaml > "$root/results/fault.log" 2>&1 &
stack=$!
trap 'kill -INT -- -$stack 2>/dev/null; sleep 3; kill -KILL -- -$stack 2>/dev/null' EXIT
ros2 run rdk_sim run_scenario --ros-args -p world:="$worlds/low_box.yaml" -p kill_perception_after:=5.0 -p label:=fault
code=$?
echo "故障注入退出码 $code"
exit $code
