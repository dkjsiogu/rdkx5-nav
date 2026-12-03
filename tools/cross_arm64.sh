#!/usr/bin/env bash
# 交叉编译全部目标到 arm64, 并用 qemu 跑测试 (CPU 耗时不代表 A55)。
#   tools/cross_arm64.sh [--no-test]
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
eigen="${EIGEN_INCLUDE:-/usr/include/eigen3}"   # Eigen 纯头文件, 直接用本机的
cmake -S "$root" -B "$root/build/arm64" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$root/cmake/toolchain-arm64.cmake" \
      -DRDK_EIGEN_INCLUDE="$eigen"
cmake --build "$root/build/arm64" -j "${JOBS:-6}"
[ "${1:-}" = "--no-test" ] || ctest --test-dir "$root/build/arm64" -j 3 --output-on-failure
