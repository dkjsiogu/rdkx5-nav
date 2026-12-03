"""合成场景: 平地 + 带偏航的长方体 (z0 > 0 的是悬空物, 例如桌面)。给仿真节点和测试用。"""
from dataclasses import dataclass
import math

import numpy as np
import yaml


@dataclass
class Box:
    name: str
    x: float
    y: float
    sx: float
    sy: float
    h: float
    z0: float = 0.0
    yaw: float = 0.0

    def local(self, points_xy):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        d = points_xy - np.array([self.x, self.y])
        return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]], axis=-1)

    def distance_xy(self, x, y):
        """点到盒子底面轮廓的水平距离 (里面为 0)"""
        p = self.local(np.array([x, y], float))
        dx = max(abs(p[0]) - self.sx / 2, 0.0)
        dy = max(abs(p[1]) - self.sy / 2, 0.0)
        return math.hypot(dx, dy)


class World:
    def __init__(self, spec):
        self.boxes = [Box(**b) for b in spec.get("boxes", [])]
        room = spec.get("room")
        if room:
            x0, x1, y0, y1, h = room["x0"], room["x1"], room["y0"], room["y1"], room.get("height", 0.8)
            t = 0.05
            cx, cy, w, d = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
            self.boxes += [
                Box("wall_s", cx, y0 - t / 2, w + 2 * t, t, h),
                Box("wall_n", cx, y1 + t / 2, w + 2 * t, t, h),
                Box("wall_w", x0 - t / 2, cy, t, d, h),
                Box("wall_e", x1 + t / 2, cy, t, d, h),
            ]
        self.start = spec.get("start", [0.0, 0.0, 0.0])
        self.goal = spec.get("goal", [3.0, 0.0, 0.0])

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8") as f:
            return cls(yaml.safe_load(f))

    def raycast(self, origin, directions, boxes=None, floor=True):
        """origin (3,), directions (N, 3) -> 每条光线的参数 t (没打到 = inf)。directions 不必归一化。"""
        n = len(directions)
        best = np.full(n, np.inf)
        d = np.asarray(directions, float)
        if floor:
            down = d[:, 2] < -1e-9
            best[down] = -origin[2] / d[down, 2]
        for b in self.boxes if boxes is None else boxes:
            c, s = math.cos(b.yaw), math.sin(b.yaw)
            ox, oy = origin[0] - b.x, origin[1] - b.y
            o = np.array([c * ox + s * oy, -s * ox + c * oy, origin[2]])
            dl = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], axis=1)
            dl = np.where(np.abs(dl) < 1e-12, 1e-12, dl)
            lo = np.array([-b.sx / 2, -b.sy / 2, b.z0])
            hi = np.array([b.sx / 2, b.sy / 2, b.z0 + b.h])
            ta = (lo - o) / dl
            tb = (hi - o) / dl
            t0 = np.minimum(ta, tb).max(axis=1)
            t1 = np.maximum(ta, tb).min(axis=1)
            hit = (t0 <= t1) & (t0 > 0)
            best = np.where(hit & (t0 < best), t0, best)
        return best

    def collision(self, x, y, radius, robot_height, ground_clearance):
        """机器人 (圆柱) 在 (x, y) 时碰到的第一个盒子, 没有返回 None"""
        for b in self.boxes:
            if b.z0 >= robot_height or b.z0 + b.h <= ground_clearance:
                continue
            if b.distance_xy(x, y) < radius:
                return b
        return None
