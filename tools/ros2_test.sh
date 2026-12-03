#!/usr/bin/env bash
# 本机没装 ROS2: 用 Ubuntu 22.04 + Humble 容器 (和 RDK X5 同一发行版) 编译并验证 adapters/ros2。
#   tools/ros2_test.sh image    # 构建镜像 (只要一次)
#   tools/ros2_test.sh [check builtin nav2 control localization backstop fault]
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
image="${IMAGE:-rdk-ros2-nav:humble}"
if [ "${1:-}" = image ]; then exec podman build -t "$image" "$root/docker"; fi
exec podman run --rm --memory "${MEMORY:-4g}" --pids-limit 2048 --network none -v "$root":/ws -w /ws \
  -e ROS_DOMAIN_ID=42 -e ROS_LOCALHOST_ONLY=1 "$image" bash adapters/ros2/test/run_bridge_test.sh "$@"
