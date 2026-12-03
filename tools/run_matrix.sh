#!/usr/bin/env bash
# 对照实验矩阵 (在宿主机跑, 每次一个容器): 场景 x 方案 x 种子。
#   tools/run_matrix.sh "low_box slalom mixed" "true false voxel" "1 2 3" [rpp|mppi]
# 汇总: python3 tools/summarize.py
set -uo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
worlds="${1:-low_box slalom mixed}"
variants="${2:-true voxel}"
seeds="${3:-1 2 3}"
controller="${4:-rpp}"
for s in ${seeds}; do
  for w in ${worlds}; do
    for v in ${variants}; do
      out=$(SEED=$s timeout 200 "$root/tools/dev.sh" sim "$w.yaml" "$v" "$controller" 2>&1)
      echo "$out" | grep -E "^场景" || echo "场景 $w $v s$s: 超时或没跑起来"
    done
  done
done
