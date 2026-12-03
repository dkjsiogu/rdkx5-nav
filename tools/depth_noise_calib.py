#!/usr/bin/env python3
"""让车停在平整地面上, 相机前方 0.6~3 m 空着, 量出低矮障碍物节点需要的误差预算和相机安装角偏差。

    source install/setup.bash && python3 tools/depth_noise_calib.py [--frames 60]

输出:
  noise.sigma_z0 / noise.sigma_z2   深度噪声 sigma_z(z) = sigma_z0 + sigma_z2 * z^2
  相机俯仰 / 横滚 / 高度偏差         改 robot_dims.yaml 里的 camera 用
这和 jetson-vision 用棋盘格标侧视外参是同一个思路: 门限从量出来的误差推, 不手调。
地面不平、反光、阳光直射时结果不可用 (看打印的残差)。
"""
import argparse
import math
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Collector(Node):
    def __init__(self, frames, depth_topic, info_topic):
        super().__init__("depth_noise_calib")
        self.want = frames
        self.frames = []
        self.info = None
        self.frame_id = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, info_topic, lambda m: setattr(self, "info", m), qos_profile_sensor_data)
        self.create_subscription(Image, depth_topic, self.on_depth, qos_profile_sensor_data)

    def on_depth(self, m):
        if len(self.frames) >= self.want:
            return
        if m.encoding in ("16UC1", "mono16"):
            d = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.step // 2)[:, :m.width] * 0.001
        elif m.encoding == "32FC1":
            d = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.step // 4)[:, :m.width]
            d = np.nan_to_num(d)
        else:
            raise RuntimeError("不支持的深度编码 " + m.encoding)
        self.frames.append(d.astype(np.float32))
        self.frame_id = m.header.frame_id


def fit_quadratic_noise(z, s, weight):
    a = np.stack([np.ones_like(z), z * z], 1) * weight[:, None]
    coef, *_ = np.linalg.lstsq(a, s * weight, rcond=None)
    if coef[0] < 0:  # 常数项拟合成负数时只拟合平方项
        coef = np.array([0.0, float(np.sum(weight**2 * z * z * s) / np.sum(weight**2 * z**4))])
    return coef


def analyse(frames, k, rotation, translation):
    stack = np.stack(frames)
    valid = np.all(stack > 0, axis=0)
    mean = stack.mean(axis=0)
    std = stack.std(axis=0, ddof=1)
    h, w = mean.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    rays = np.stack([(u - k[2]) / k[0], (v - k[3]) / k[1], np.ones_like(u, float)], -1)
    dirs = rays @ rotation.T
    points = translation + dirs * mean[..., None]

    # 地面平面: z = a x + b y + c, Tukey 迭代
    ground = valid & (np.abs(points[..., 2]) < 0.08) & (mean < 3.0)
    p = points[ground]
    if len(p) < 500:
        raise RuntimeError("看到的地面点太少, 检查相机角度和 TF")
    coef = np.zeros(3)
    for gate in (0.08, 0.05, 0.03, 0.02, 0.015, 0.015):
        r = p[:, 2] - (p[:, 0] * coef[0] + p[:, 1] * coef[1] + coef[2])
        wgt = np.where(np.abs(r) < gate, (1 - (r / gate) ** 2) ** 2, 0)
        a = np.stack([p[:, 0], p[:, 1], np.ones(len(p))], 1) * np.sqrt(wgt)[:, None]
        coef = np.linalg.lstsq(a, p[:, 2] * np.sqrt(wgt), rcond=None)[0]
    residual_h = points[..., 2] - (points[..., 0] * coef[0] + points[..., 1] * coef[1] + coef[2])
    inlier = ground & (np.abs(residual_h) < 0.015)

    # 高度残差换回沿光轴的深度误差, 按距离分箱: 时间噪声和空间噪声取大的
    dhdz = dirs[..., 2] - coef[0] * dirs[..., 0] - coef[1] * dirs[..., 1]
    rows = []
    for lo in np.arange(0.6, 3.4, 0.2):
        sel = inlier & (mean >= lo) & (mean < lo + 0.2) & (np.abs(dhdz) > 0.05)
        if sel.sum() < 200:
            continue
        temporal = float(np.median(std[sel]))
        spatial = float(1.4826 * np.median(np.abs(residual_h[sel] / dhdz[sel])))
        rows.append((float(np.median(mean[sel])), temporal, spatial, int(sel.sum())))
    if len(rows) < 3:
        raise RuntimeError("距离覆盖不够 (少于 3 个距离段), 让相机看到更长一段地面")
    z = np.array([r[0] for r in rows])
    s = np.array([max(r[1], r[2]) for r in rows])
    weight = np.sqrt(np.array([r[3] for r in rows], float))
    sigma0, sigma2 = fit_quadratic_noise(z, s, weight)
    return {"rows": rows, "sigma_z0": float(sigma0), "sigma_z2": float(sigma2),
            "pitch_error": math.atan(coef[0]), "roll_error": -math.atan(coef[1]), "height_offset": float(coef[2]),
            "height_rms": float(np.sqrt(np.mean(residual_h[inlier] ** 2))),
            "valid_ratio": float(valid.mean())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--depth", default="/camera/depth/image_raw")
    ap.add_argument("--info", default="/camera/depth/camera_info")
    ap.add_argument("--base", default="base_footprint")
    args = ap.parse_args()
    rclpy.init()
    node = Collector(args.frames, args.depth, args.info)
    for _ in range(600):
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(node.frames) >= args.frames and node.info:
            break
    if len(node.frames) < 10 or not node.info:
        print("收不到深度图或内参", file=sys.stderr)
        return 1
    try:
        t = None
        for _ in range(50):
            try:
                t = node.tf.lookup_transform(args.base, node.frame_id, rclpy.time.Time())
                break
            except TransformException:
                rclpy.spin_once(node, timeout_sec=0.1)
        if t is None:
            print(f"TF {args.base} <- {node.frame_id} 查不到", file=sys.stderr)
            return 1
        k = node.info.k
        trans = t.transform.translation
        res = analyse(node.frames, (k[0], k[4], k[2], k[5]), quat_matrix(t.transform.rotation),
                      np.array([trans.x, trans.y, trans.z]))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(f"帧数 {len(node.frames)}, 有效像素 {res['valid_ratio'] * 100:.0f}%, 地面残差 rms {res['height_rms'] * 1000:.1f} mm")
    print("距离 m | 时间噪声 mm | 固定图样噪声 mm (多帧平均后) | 点数")
    for z, temporal, spatial, n in res["rows"]:
        print(f"  {z:4.2f} | {temporal * 1000:7.2f} | {spatial * 1000:7.2f} | {n}")
    print(f"noise.sigma_z0: {res['sigma_z0']:.5f}")
    print(f"noise.sigma_z2: {res['sigma_z2']:.5f}")
    print(f"相机俯仰偏差 {math.degrees(res['pitch_error']):+.2f} 度 (robot_dims camera.pitch 加上它), "
          f"横滚偏差 {math.degrees(res['roll_error']):+.2f} 度, 地面高度偏差 {res['height_offset'] * 1000:+.1f} mm "
          f"(camera.height 减去它)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
