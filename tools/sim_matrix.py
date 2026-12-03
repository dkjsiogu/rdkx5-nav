#!/usr/bin/env python3
"""批量跑仿真场景并汇总 (虚拟时间, 同样的种子结果一样)。

    tools/sim_matrix.py [--bin build/host/apps/rdk_sim_run] [--seeds 10] [--worlds low_box mixed slalom loop]
                        [--variants ours lidar stress] [--jobs 4]

variants: ours = 完整系统; lidar = 只用 2D 雷达 (对照); stress = 相机安装角偏 2 度、深度噪声翻倍、
里程计偏 5%, 看误差预算和地面拟合扛不扛得住。
"""
import argparse
import json
import subprocess
import sys
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
VARIANTS = {
    "ours": [],
    "lidar": ["--no-low"],
    "stress": ["--set", "sim.camera_pitch_error_deg=2.0", "--set", "sim.depth_sigma2=0.005",
               "--set", "sim.odom_scale_error=0.05"],
}


def run(binary, world, variant, seed):
    cmd = [str(binary), str(ROOT / "config" / "sim" / f"{world}.ini"), "--quiet", "--seed", str(seed),
           "--timeout", "300", *VARIANTS[variant]]
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    for line in out.stdout.splitlines():
        if line.startswith("RESULT "):
            return world, variant, seed, json.loads(line[7:])
    return world, variant, seed, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", default=ROOT / "build" / "host" / "apps" / "rdk_sim_run")
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--worlds", nargs="+", default=["low_box", "mixed", "slalom", "loop"])
    ap.add_argument("--variants", nargs="+", default=["ours", "stress", "lidar"])
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    jobs = [(args.bin, w, v, s) for w in args.worlds for v in args.variants for s in range(1, args.seeds + 1)]
    results = defaultdict(list)
    with ThreadPoolExecutor(args.jobs) as pool:
        for world, variant, seed, data in pool.map(lambda j: run(*j), jobs):
            results[(world, variant)].append((seed, data))
    print("| 场景 | 变体 | 次数 | 到达且零碰撞 | 碰撞次数 | 定位误差最大 m (各次中最大) | 终点误差中位数 m | 失败的种子 |")
    print("|---|---|---|---|---|---|---|---|")
    ok_all = True
    for (world, variant), runs in sorted(results.items()):
        good = [d for _, d in runs if d]
        clean = [s for s, d in runs if d and d["reached"] and not d["collisions"]]
        bad = [s for s, d in runs if s not in clean]
        hits = sum(d["collisions"] for d in good)
        worst = max((d["localization_error_max_m"] for d in good), default=float("nan"))
        ends = sorted(d["localization_error_end_m"] for d in good)
        median = ends[len(ends) // 2] if ends else float("nan")
        print(f"| {world} | {variant} | {len(runs)} | {len(clean)} | {hits} | {worst:.3f} | {median:.3f} | "
              f"{' '.join(map(str, bad)) if variant != 'lidar' else '-'} |")
        if variant == "ours" and bad:
            ok_all = False
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
