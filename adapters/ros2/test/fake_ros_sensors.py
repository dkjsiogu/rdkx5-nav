#!/usr/bin/env python3
"""扮演公司样机上的 ROS2 传感器和底盘: 按仿真场景 ini 发 /scan、深度图、IMU、轮式里程计, 订 /cmd_vel。

    python3 fake_ros_sensors.py <场景.ini> [秒数]
退出时打印 RESULT: 终点离目标距离和碰撞次数。只用来验证 ROS2 适配层。
环境变量 STAMP_OFFSET (秒) 故意把消息时间戳挪开, 用来试时间戳不对时的提示。
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan


def read_ini(path, data=None):
    data = {} if data is None else data
    section = ""
    for line in open(path, encoding="utf-8"):
        line = line.split("#")[0].strip()
        if not line:
            continue
        if line.startswith("["):
            section = line[1:-1]
            data.setdefault(section, {})
            continue
        key, value = (s.strip() for s in line.split("=", 1))
        if key == "include" and not section:
            read_ini(os.path.join(os.path.dirname(path), value), data)
            continue
        data.setdefault(section, {})[key] = value
    return data


def numbers(text):
    return [float(v) for v in text.split()]


class Fake(Node):
    def __init__(self, cfg):
        super().__init__("fake_sensors")
        w = cfg["world"]
        self.goal = numbers(w.get("goal", "3 0"))[:2]
        self.boxes = []
        for name, s in cfg.items():
            if name.startswith("box."):
                x, y = numbers(s["pos"])
                sx, sy = numbers(s["size"])
                self.boxes.append((name[4:], x, y, sx, sy, float(s.get("height", 0.5)), float(s.get("z0", 0))))
        x0, x1, y0, y1, h = numbers(w["room"])
        for name, cx, cy, sx, sy in (("wall_s", (x0 + x1) / 2, y0 - 0.025, x1 - x0 + 0.1, 0.05),
                                     ("wall_n", (x0 + x1) / 2, y1 + 0.025, x1 - x0 + 0.1, 0.05),
                                     ("wall_w", x0 - 0.025, (y0 + y1) / 2, 0.05, y1 - y0),
                                     ("wall_e", x1 + 0.025, (y0 + y1) / 2, 0.05, y1 - y0)):
            self.boxes.append((name, cx, cy, sx, sy, h, 0.0))
        self.lidar = numbers(cfg["lidar"]["mount"])
        self.camera = numbers(cfg["depth"]["mount"])
        self.pose = [0.0, 0.0, 0.0]
        self.v = self.w = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_time = 0.0
        self.last = time.monotonic()
        self.collisions = 0
        self.touching = False
        self.commands = 0
        self.rng = np.random.default_rng(1)
        self.width, self.height = 320, 240
        self.fx = self.width / 2 / math.tan(math.radians(58.4) / 2)
        self.fy = self.height / 2 / math.tan(math.radians(45.5) / 2)
        self.cx, self.cy = (self.width - 1) / 2, (self.height - 1) / 2
        u, v = np.meshgrid(np.arange(self.width), np.arange(self.height))
        optical = np.stack([(u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones(u.shape)], -1).reshape(-1, 3)
        p = math.radians(self.camera[4])
        r = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)  # 光学系 -> 相机机身
        pitch = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        self.rays = optical @ (pitch @ r).T
        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/depth/camera_info", qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, "/imu/data_raw", qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, "/wheel/odom", qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_timer(0.01, self.step)
        self.create_timer(0.1, self.scan)
        self.create_timer(0.1, self.depth)
        self.create_timer(0.1, self.trace)

    def stamp(self):
        return (self.get_clock().now() + Duration(seconds=float(os.environ.get("STAMP_OFFSET", 0)))).to_msg()

    def trace(self):
        self.advance()
        print(f"STATE {time.time():.3f} {self.pose[0]:.3f} {self.pose[1]:.3f} {self.v:.3f}", flush=True)

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)
        self.cmd_time = time.monotonic()
        self.commands += 1

    def hit(self, x, y):
        for _, bx, by, sx, sy, h, z0 in self.boxes:
            if z0 >= 0.4 or z0 + h <= 0.012:
                continue
            if math.hypot(max(abs(x - bx) - sx / 2, 0), max(abs(y - by) - sy / 2, 0)) < 0.18:
                return True
        return False

    def advance(self):
        now = time.monotonic()
        total = min(now - self.last, 0.25)
        self.last = now
        steps = max(1, int(total / 0.005) + 1)
        dt = total / steps
        for _ in range(steps):
            v, w = self.cmd if now - self.cmd_time < 0.3 else (0.0, 0.0)
            self.v += max(-0.8 * dt, min(0.8 * dt, v - self.v))
            self.w += max(-2.5 * dt, min(2.5 * dt, w - self.w))
            th = self.pose[2] + self.w * dt
            x = self.pose[0] + self.v * math.cos(th) * dt
            y = self.pose[1] + self.v * math.sin(th) * dt
            if self.hit(x, y):
                if not self.touching:
                    self.collisions += 1
                    self.touching = True
                self.v = 0.0
            else:
                if self.v:
                    self.touching = False
                self.pose[0], self.pose[1] = x, y
            self.pose[2] = th

    def step(self):
        self.advance()
        stamp = self.stamp()
        imu = Imu()
        imu.header.stamp = stamp
        imu.angular_velocity.z = self.w + 0.008 + float(self.rng.normal(0, 0.004))
        imu.linear_acceleration.z = 9.81
        self.imu_pub.publish(imu)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.twist.twist.linear.x = self.v * 1.02
        odom.twist.twist.angular.z = self.w * 1.02
        self.odom_pub.publish(odom)

    def cast(self, origin, directions, floor):
        best = np.full(len(directions), np.inf)
        if floor:
            down = directions[:, 2] < -1e-9
            best[down] = -origin[2] / directions[down, 2]
        d = np.where(np.abs(directions) < 1e-12, 1e-12, directions)
        for _, bx, by, sx, sy, h, z0 in self.boxes:
            lo = (np.array([bx - sx / 2, by - sy / 2, z0]) - origin) / d
            hi = (np.array([bx + sx / 2, by + sy / 2, z0 + h]) - origin) / d
            t0 = np.minimum(lo, hi).max(1)
            t1 = np.maximum(lo, hi).min(1)
            best = np.where((t0 <= t1) & (t0 > 0) & (t0 < best), t0, best)
        return best

    def world_from_base(self):
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.array([self.pose[0], self.pose[1], 0])

    def scan(self):
        self.advance()
        rot, t = self.world_from_base()
        origin = rot @ np.array(self.lidar[:3]) + t
        a = -math.pi + np.arange(400) * (2 * math.pi / 400)
        dirs = np.stack([np.cos(a), np.sin(a), np.zeros(400)], 1) @ rot.T
        r = self.cast(origin, dirs, False) + self.rng.normal(0, 0.01, 400)
        m = LaserScan()
        m.header.stamp = self.stamp()
        m.angle_min, m.angle_increment = -math.pi, 2 * math.pi / 400
        m.angle_max = m.angle_min + 399 * m.angle_increment
        m.range_min, m.range_max = 0.05, 12.0
        m.ranges = np.where(np.isfinite(r), r, 0).astype(np.float32).tolist()
        self.scan_pub.publish(m)

    def depth(self):
        self.advance()
        rot, t = self.world_from_base()
        origin = rot @ np.array(self.camera[:3]) + t
        z = self.cast(origin, self.rays @ rot.T, True)
        ok = np.isfinite(z) & (z >= 0.6) & (z <= 8)
        zz = np.where(ok, z, 0)
        zz = np.where(ok, zz + self.rng.normal(0, 1, z.shape) * (0.001 + 0.0025 * zz * zz), 0)
        m = Image()
        m.header.stamp = self.stamp()
        m.width, m.height, m.encoding, m.step = self.width, self.height, "16UC1", self.width * 2
        m.data = np.clip(np.round(zz * 1000), 0, 65535).astype(np.uint16).tobytes()
        info = CameraInfo()
        info.header = m.header
        info.width, info.height = self.width, self.height
        info.k = [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]
        self.info_pub.publish(info)
        self.depth_pub.publish(m)


def main():
    rclpy.init()
    node = Fake(read_ini(sys.argv[1]))
    end = time.monotonic() + float(sys.argv[2] if len(sys.argv) > 2 else 60)
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    error = math.hypot(node.pose[0] - node.goal[0], node.pose[1] - node.goal[1])
    print(f"RESULT goal_error_m={error:.3f} collisions={node.collisions} cmd_vel_msgs={node.commands}", flush=True)
    sys.exit(0 if error < 0.35 and node.collisions == 0 else 3)


if __name__ == "__main__":
    main()
