#!/usr/bin/env bash
# 在 Ubuntu 22.04 + ROS2 Humble 容器里跑命令 (和 RDK X5 同一发行版, 架构是 x86_64)。
#   tools/dev.sh image        # 构建镜像
#   tools/dev.sh build        # colcon 编译本项目
#   tools/dev.sh test         # 单元测试
#   tools/dev.sh sim [世界] [true|false|voxel] [rpp|mppi]   # 仿真跑一次导航并打分 (SEED=n 换随机种子)
#   tools/dev.sh shell        # 进容器
#   tools/dev.sh run '命令'
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
image="${IMAGE:-rdkx5-nav:humble}"
memory="${MEMORY:-3g}"

run() {
  podman run --rm ${TTY:-} --memory "$memory" --pids-limit 1024 -v "$root":/ws -w /ws \
    -e ROS_DOMAIN_ID=42 -e ROS_LOCALHOST_ONLY=1 --network none -e SEED="${SEED:-1}" -e ODOM_SOURCE="${ODOM_SOURCE:-wheel}" -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1 \
    "$image" bash -c "set -e; source /opt/ros/humble/setup.bash; $1"
}

case "${1:-}" in
  image) podman build -t "$image" "$root/docker" ;;
  build) run 'MAKEFLAGS=-j3 colcon build --base-paths src --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release' ;;
  test)  run 'colcon test --base-paths src --packages-select rdk_low_obstacle --event-handlers console_direct+ && colcon test-result --verbose' ;;
  sim)
    world="${2:-low_box.yaml}"; low="${3:-true}"; controller="${4:-rpp}"
    run "source install/setup.bash; tools/run_scenario.sh $world $low $controller" ;;
  shell) TTY=-it run 'source install/setup.bash 2>/dev/null || true; exec bash' ;;
  run)   run "$2" ;;
  *) sed -n 2,9p "$0"; exit 1 ;;
esac
