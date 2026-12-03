#!/usr/bin/env bash
# 编译驱动: libuvc 和 YDLidar-SDK (装到 PREFIX), 再用 colcon 编 ydlidar_ros2_driver / astra_camera / rf2o。
# 内存吃紧时 (3 GB 容器里并行编会被杀): MAKEFLAGS=-j2 WORKERS=1
#   PREFIX=/usr/local tools/build_drivers.sh     # 板子上 (装系统目录需要 sudo, 脚本里只对 cmake --install 用)
#   PREFIX=$PWD/.deps tools/build_drivers.sh     # 容器里
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
prefix="${PREFIX:-$root/.deps}"
jobs="${JOBS:-4}"
sudo_if_needed=""
if [ ! -w "$(dirname "$prefix")" ] || { [ -d "$prefix" ] && [ ! -w "$prefix" ]; }; then sudo_if_needed="sudo"; fi

for lib in libuvc YDLidar-SDK; do
  cmake -S "$root/third_party/$lib" -B "$root/build_deps/$lib" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$prefix" -DBUILD_EXAMPLE=OFF -DBUILD_TEST=OFF > /dev/null
  cmake --build "$root/build_deps/$lib" -j "$jobs"
  $sudo_if_needed cmake --install "$root/build_deps/$lib" > /dev/null
done

set +u
source /opt/ros/humble/setup.bash
set -u
export CMAKE_PREFIX_PATH="$prefix:${CMAKE_PREFIX_PATH:-}"
export PKG_CONFIG_PATH="$prefix/lib/pkgconfig:${PKG_CONFIG_PATH:-}"
# ydlidar_ros2_driver 只按名字链接 ydlidar_sdk, 装在非系统目录时链接器要靠这个找到
export LIBRARY_PATH="$prefix/lib:${LIBRARY_PATH:-}"
export LD_LIBRARY_PATH="$prefix/lib:${LD_LIBRARY_PATH:-}"
cd "$root"
colcon build --base-paths third_party/ydlidar_ros2_driver third_party/ros2_astra_camera third_party/rf2o_laser_odometry \
  --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers "${WORKERS:-1}"
