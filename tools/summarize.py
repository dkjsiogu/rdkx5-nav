#!/usr/bin/env python3
"""把 results/*.json 汇总成表: 按 (世界, 变体, 控制器) 统计到达次数、碰撞次数、用时。"""
import json
import statistics
import sys
from collections import defaultdict
from pathlib import Path

results = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / "results")
groups = defaultdict(list)
for f in sorted(results.glob("*.json")):
    world, variant, controller, seed = f.stem.rsplit("_", 3)
    groups[(world, variant, controller)].append(json.loads(f.read_text()))

names = {"on": "本项目低矮层", "off": "只用 2D 雷达", "voxel": "Nav2 VoxelLayer 吃深度点云"}
print("| 场景 | 方案 | 次数 | 到达且零碰撞 | 到达 | 碰撞事件合计 | 用时中位数 s | 定位误差最大 m | 靠近时盒子在代价地图里的最低占比 (中位数) |")
print("|---|---|---|---|---|---|---|---|---|")
for (world, variant, controller), runs in sorted(groups.items()):
    clean = sum(r["reached"] and not r["collisions"] for r in runs)
    reached = sum(r["reached"] for r in runs)
    hits = sum(len(r["collisions"]) for r in runs)
    duration = statistics.median(r["duration_s"] for r in runs)
    errors = [r["localization_error_max_m"] for r in runs if r.get("localization_error_max_m") == r.get("localization_error_max_m")]
    kept = [v["min_when_close"] for r in runs for v in r.get("low_box_in_costmap", {}).values()
            if v["min_when_close"] is not None]
    keep = f"{statistics.median(kept) * 100:.0f}%" if kept else "-"
    label = names.get(variant, variant) + ("" if controller == "rpp" else f" ({controller})")
    print(f"| {world} | {label} | {len(runs)} | {clean} | {reached} | {hits} | "
          f"{duration:.1f} | {max(errors, default=float('nan')):.3f} | {keep} |")
