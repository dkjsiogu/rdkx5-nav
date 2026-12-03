#!/usr/bin/env bash
# 在已经 source 过工作区的环境里: 起仿真 + 软件栈, 发目标, 打分, 收尾。
#   tools/run_scenario.sh <世界.yaml> <true|false|voxel> [rpp|mppi]
#     true = 本项目低矮障碍物层; false = 只用 2D 雷达; voxel = Nav2 自带 VoxelLayer 吃深度点云 (对照)
# 结果在 results/<世界>_<on|off|voxel>_<控制器>_s<种子>.{json,png,log}
set -uo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
world="${1:-low_box.yaml}"
low="${2:-true}"
controller="${3:-rpp}"
seed="${SEED:-1}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
case "$low" in
  true)  variant=on;    on=true;  baseline=false ;;
  false) variant=off;   on=false; baseline=false ;;
  voxel) variant=voxel; on=false; baseline=true ;;
  *) echo "第二个参数要是 true / false / voxel"; exit 1 ;;
esac
odom="${ODOM_SOURCE:-wheel}"
tag="${world%.yaml}_${variant}$([ "$odom" = wheel ] || echo -$odom)_${controller}_s${seed}"
mkdir -p "$root/results"
worlds="$(ros2 pkg prefix rdk_sim)/share/rdk_sim/worlds"

setsid ros2 launch rdk_sim sim.launch.py world:="$world" low_obstacle:="$on" baseline_voxel:="$baseline" controller:="$controller" seed:="$seed" odom_source:="$odom" \
  > "$root/results/$tag.log" 2>&1 &
stack=$!
trap 'kill -INT -- -$stack 2>/dev/null; sleep 3; kill -KILL -- -$stack 2>/dev/null' EXIT

ros2 run rdk_sim run_scenario --ros-args -p world:="$worlds/$world" -p out:="$root/results/$tag.json" \
  -p plot:="$root/results/$tag.png" -p need_low_obstacle:="$on" -p label:="$tag"
code=$?
# 各进程整个运行期间的平均 CPU (单核 = 100%) 和内存, 在拆栈之前记下来
ps -eo pcpu,rss,etimes,args --sort=-pcpu | head -20 | cut -c1-160 > "$root/results/$tag.cpu"
echo "场景 $tag 退出码 $code"
exit $code
