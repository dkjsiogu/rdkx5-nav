#!/usr/bin/env bash
# 建图 -> 存图 -> 用存好的地图 (map_server + AMCL) 再导航一次 (在容器里, 工作区已 source)。
set -uo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$root/results"
worlds="$(ros2 pkg prefix rdk_sim)/share/rdk_sim/worlds"
world="${1:-mixed.yaml}"

run_stack() {  # $1 = 日志名, 其余是 launch 参数
  local log="$1"; shift
  setsid ros2 launch rdk_sim sim.launch.py world:="$world" "$@" > "$root/results/$log.log" 2>&1 &
  stack=$!
}
stop_stack() { kill -INT -- -$stack 2>/dev/null; sleep 4; kill -KILL -- -$stack 2>/dev/null; sleep 2; }

run_stack mapping mode:=slam_nav
ros2 run rdk_sim run_scenario --ros-args -p world:="$worlds/$world" -p label:=mapping_pass
echo "建图这一趟退出码 $?"
ros2 run nav2_map_server map_saver_cli -f "$root/results/site_map" --ros-args -p save_map_timeout:=10.0 2>&1 | tail -2
stop_stack

run_stack localization mode:=nav map:="$root/results/site_map.yaml"
ros2 run rdk_sim run_scenario --ros-args -p world:="$worlds/$world" -p label:=amcl_pass \
  -p out:="$root/results/amcl_nav.json" -p plot:="$root/results/amcl_nav.png"
code=$?
echo "定位导航这一趟退出码 $code"
stop_stack
exit $code
