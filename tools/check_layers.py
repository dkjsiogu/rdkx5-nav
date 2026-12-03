#!/usr/bin/env python3
"""按 #include 检查分层: 算法模块不许碰驱动和硬件接口, 任何核心代码不许出现 ROS 和厂商 SDK。"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ALLOWED = {
    "modules/common": {"common"},
    "modules/hal": {"common", "hal"},
    "modules/diag": {"common", "hal", "diag"},
    "modules/nav_api": {"common", "nav"},
    "modules/scan": {"common", "scan"},
    "modules/safety": {"common", "safety"},
    "modules/perception": {"common", "perception"},
    "modules/estimation": {"common", "estimation"},
    # 自带导航模块内部
    "modules/mapping": {"common", "scan", "mapping"},
    "modules/planning": {"common", "planning"},
    "modules/control": {"common", "planning", "control"},
    "modules/navigation": {"common", "planning", "control", "nav", "navigation"},
    "modules/nav_builtin": {"common", "scan", "mapping", "planning", "control", "navigation", "nav", "nav_builtin"},
    # 框架: 只认接口, 看不到任何导航实现
    "modules/runtime": {"common", "hal", "nav", "perception", "estimation", "scan", "safety", "runtime"},
    "modules/telemetry": {"common", "nav", "runtime", "telemetry"},
    "drivers": {"common", "hal", "drivers"},
}
# 只允许出现在 adapters/ 和对应驱动里的外部头文件
ROS = re.compile(r"^(rclcpp|rcl|[a-z_]+_msgs|tf2|nav2|message_filters|ament)")
SDK = {"CYdLidar.h": "drivers/ydlidar", "OpenNI.h": "drivers/openni"}


def main():
    errors = []
    for path in list(ROOT.glob("modules/**/*.[ch]pp")) + list(ROOT.glob("drivers/**/*.[ch]pp")):
        rel = path.relative_to(ROOT).as_posix()
        key = next((k for k in ALLOWED if rel.startswith(k + "/")), None)
        if key is None:
            continue
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            m = re.match(r'\s*#include\s+[<"]([^>"]+)[>"]', line)
            if not m:
                continue
            header = m.group(1)
            if header.startswith("rdk/"):
                module = header.split("/")[1]
                if module not in ALLOWED[key]:
                    errors.append(f"{rel}:{number}: {key} 不许依赖 rdk/{module}")
            if ROS.match(header):
                errors.append(f"{rel}:{number}: 核心和驱动层不许依赖 ROS ({header})")
            owner = SDK.get(header.split("/")[-1])
            if owner and not rel.startswith(owner):
                errors.append(f"{rel}:{number}: {header} 只能出现在 {owner}")
    for e in errors:
        print(e)
    print(f"分层检查: {len(errors)} 处违规")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
