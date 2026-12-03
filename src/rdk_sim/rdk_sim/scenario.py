"""跑一个导航场景并打分: 发一个 NavigateToPose 目标, 按仿真真值记录轨迹、碰撞、离每个盒子的最近距离。

    ros2 run rdk_sim run_scenario --ros-args -p world:=... -p out:=result.json -p plot:=result.png

退出码: 0 = 到达且没碰撞, 2 = 到达但碰过, 3 = 没到达, 4 = 栈没起来
"""
import json
import math
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from rdk_sim.world import World


class Scenario(Node):
    def __init__(self):
        super().__init__("run_scenario")
        self.world = World.load(self.declare_parameter("world", "").value)
        self.out = self.declare_parameter("out", "").value
        self.plot = self.declare_parameter("plot", "").value
        self.timeout = self.declare_parameter("timeout", 120.0).value
        self.startup_timeout = self.declare_parameter("startup_timeout", 90.0).value
        self.need_grid = self.declare_parameter("need_low_obstacle", True).value
        self.label = self.declare_parameter("label", "").value
        # 故障注入: 发目标后这么多秒杀掉低矮障碍物节点, 看车停不停 (0 = 不注入)
        self.kill_after = self.declare_parameter("kill_perception_after", 0.0).value
        self.killed_at = None
        self.after_kill = []  # (距杀进程的秒数, x, y, v)
        self.truth = []
        self.collisions = []
        self.grid_seen = False
        self.last_grid = None
        self.create_subscription(Odometry, "/sim/ground_truth", self.on_truth, 20)
        self.create_subscription(String, "/sim/collision", lambda m: self.collisions.append(m.data), 20)
        self.create_subscription(OccupancyGrid, "/low_obstacle/grid", self.on_grid, 1)
        # 机理指标: 雷达看不见的低矮盒子, 车靠近时在局部代价地图里还剩多少 (致命格占盒子底面的比例)
        self.low_boxes = [b for b in self.world.boxes if b.z0 == 0 and b.h < 0.18]
        self.coverage = {b.name: {"max": 0.0, "min_when_close": None} for b in self.low_boxes}
        self.series = []  # (盒子, 车到盒子距离, 占比) 按时间顺序
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self.on_costmap, 5)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.state = self.create_client(GetState, "/bt_navigator/get_state")
        self.recording = False
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pending = []
        # map: |定位估计 - 真值|; odom: |odom 系位置 - 真值| (里程计 + 滤波漂移); corr: SLAM/AMCL 修正量 |map->odom|
        self.errors = {"map": [], "odom": [], "corr": []}

    def on_truth(self, m):
        if not self.recording:
            return
        p = m.pose.pose.position
        self.truth.append((p.x, p.y, m.twist.twist.linear.x))
        if self.killed_at is not None:
            self.after_kill.append((time.monotonic() - self.killed_at, p.x, p.y, m.twist.twist.linear.x))
        if len(self.truth) % 10 == 0:
            self.pending.append((rclpy.time.Time.from_msg(m.header.stamp), p.x, p.y))
        # 用真值同一时刻的 TF 比较 (晚 0.5 s 查, 等 TF 到齐), 避免把回调延迟算成定位误差
        now = self.get_clock().now()
        while self.pending and (now - self.pending[0][0]).nanoseconds > 5e8:
            stamp, x, y = self.pending.pop(0)
            for key, target, source in (("map", "map", "base_footprint"), ("odom", "odom", "base_footprint"),
                                        ("corr", "map", "odom")):
                try:
                    t = self.tf.lookup_transform(target, source, stamp).transform.translation
                except TransformException:
                    continue
                value = math.hypot(t.x, t.y) if key == "corr" else math.hypot(t.x - x, t.y - y)
                self.errors[key].append(value)

    def on_costmap(self, m):
        if not self.recording or not self.truth:
            return
        try:
            t = self.tf.lookup_transform(m.header.frame_id, "map", rclpy.time.Time()).transform
        except TransformException:
            return
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        c, s = math.cos(yaw), math.sin(yaw)
        rx, ry, _ = self.truth[-1]
        info = m.info
        for b in self.low_boxes:
            inside = []
            for i in range(int(b.sx / 0.05) + 1):
                for j in range(int(b.sy / 0.05) + 1):
                    lx = -b.sx / 2 + min(i * 0.05 + 0.025, b.sx - 0.01)
                    ly = -b.sy / 2 + min(j * 0.05 + 0.025, b.sy - 0.01)
                    wx = b.x + math.cos(b.yaw) * lx - math.sin(b.yaw) * ly
                    wy = b.y + math.sin(b.yaw) * lx + math.cos(b.yaw) * ly
                    ox, oy = t.translation.x + c * wx - s * wy, t.translation.y + s * wx + c * wy
                    gx = int((ox - info.origin.position.x) / info.resolution)
                    gy = int((oy - info.origin.position.y) / info.resolution)
                    if 1 <= gx < info.width - 1 and 1 <= gy < info.height - 1:
                        # 3x3 邻域里有致命格就算 "还在": 定位误差 1~2 cm 不应该让盒子边缘忽有忽无
                        inside.append(any(m.data[(gy + dy) * info.width + gx + dx] >= 100
                                          for dy in (-1, 0, 1) for dx in (-1, 0, 1)))
            if not inside:
                continue
            fraction = sum(inside) / len(inside)
            record = self.coverage[b.name]
            record["max"] = max(record["max"], fraction)
            self.series.append((b.name, round(b.distance_xy(rx, ry), 2), round(fraction, 2)))
            if b.distance_xy(rx, ry) < 0.55:
                previous = record["min_when_close"]
                record["min_when_close"] = fraction if previous is None else min(previous, fraction)

    def on_grid(self, m):
        self.grid_seen = True
        self.last_grid = m

    def spin_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if condition():
                return True
        return False

    def active(self):
        if not self.state.service_is_ready():
            return False
        f = self.state.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, f, timeout_sec=2.0)
        return f.done() and f.result().current_state.label == "active"

    def run(self):
        if not (self.spin_until(self.client.server_is_ready, self.startup_timeout)
                and self.spin_until(self.active, self.startup_timeout)):
            self.get_logger().error("Nav2 没有起来")
            return 4
        if self.need_grid and not self.spin_until(lambda: self.grid_seen, 30):
            self.get_logger().error("低矮障碍物节点没有输出")
            return 4
        self.spin_until(lambda: False, 5.0)  # 等 slam 出第一张地图、代价地图稳定

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = float(self.world.goal[0])
        goal.pose.pose.position.y = float(self.world.goal[1])
        goal.pose.pose.orientation.z = math.sin(self.world.goal[2] / 2)
        goal.pose.pose.orientation.w = math.cos(self.world.goal[2] / 2)
        self.recording = True
        start = time.monotonic()
        sending = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sending, timeout_sec=10)
        handle = sending.result() if sending.done() else None
        status = None
        if handle and handle.accepted:
            result = handle.get_result_async()
            if self.kill_after > 0:
                self.spin_until(result.done, self.kill_after)
                subprocess.run(["pkill", "-INT", "-f", "lib/rdk_low_obstacle/low_obstacle_node"], check=False)
                self.killed_at = time.monotonic()
                self.spin_until(lambda: False, 8.0)
                handle.cancel_goal_async()
                self.spin_until(lambda: False, 1.0)
                return self.report_fault()
            if self.spin_until(result.done, self.timeout):
                status = result.result().status
            else:
                handle.cancel_goal_async()
        else:
            self.get_logger().error("目标被拒绝")
        duration = time.monotonic() - start
        self.spin_until(lambda: False, 1.0)
        return self.report(status, duration)

    def report_fault(self):
        moving = [t for t, _, _, v in self.after_kill if abs(v) > 0.02]
        stopped = max(moving, default=0.0)
        start = self.after_kill[0] if self.after_kill else None
        travelled = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(self.after_kill, self.after_kill[1:]))
        before = max((abs(v) for _, _, v in self.truth[-len(self.after_kill) - 50:-len(self.after_kill)]), default=0)
        data = {"label": self.label, "fault": "kill low_obstacle", "speed_before_mps": round(before, 3),
                "last_motion_s_after_kill": round(stopped, 2), "distance_after_kill_m": round(travelled, 3),
                "observed_s": round(self.after_kill[-1][0], 1) if start else 0, "collisions": self.collisions}
        print("RESULT " + json.dumps(data, ensure_ascii=False), flush=True)
        if self.out:
            with open(self.out.replace(".json", "_fault.json"), "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=1)
        ok = start and data["observed_s"] > 6 and stopped < 3.0
        return 0 if ok else 5

    def report(self, status, duration):
        last = self.truth[-1] if self.truth else (math.nan, math.nan, 0)
        error = math.hypot(last[0] - self.world.goal[0], last[1] - self.world.goal[1])
        reached = status == GoalStatus.STATUS_SUCCEEDED and error < 0.35
        length = sum(math.dist(a[:2], b[:2]) for a, b in zip(self.truth, self.truth[1:]))
        clearance = {b.name: round(min((b.distance_xy(x, y) for x, y, _ in self.truth), default=math.nan), 3)
                     for b in self.world.boxes}
        data = {"label": self.label, "reached": reached, "nav_status": status, "goal_error_m": round(error, 3),
                "duration_s": round(duration, 1), "path_length_m": round(length, 2),
                "collisions": self.collisions, "min_center_distance_m": clearance,
                "low_box_in_costmap": {k: {n: (None if v is None else round(v, 2)) for n, v in r.items()}
                                       for k, r in self.coverage.items()},
                "localization_error_max_m": round(max(self.errors["map"], default=math.nan), 3),
                "localization_error_end_m": round(self.errors["map"][-1] if self.errors["map"] else math.nan, 3),
                "odom_drift_max_m": round(max(self.errors["odom"], default=math.nan), 3),
                "map_odom_correction_max_m": round(max(self.errors["corr"], default=math.nan), 3),
                "trajectory": [[round(x, 3), round(y, 3)] for x, y, _ in self.truth[::5]],
                "low_box_series": self.series}
        brief = {k: v for k, v in data.items() if k not in ("trajectory", "low_box_series")}
        print("RESULT " + json.dumps(brief, ensure_ascii=False), flush=True)
        if self.out:
            with open(self.out, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=1)
        if self.plot:
            self.draw(data)
        if not reached:
            return 3
        return 2 if self.collisions else 0

    def draw(self, data):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
        from matplotlib.transforms import Affine2D

        fig, ax = plt.subplots(figsize=(10, 6), dpi=100)
        for b in self.world.boxes:
            low = b.z0 + b.h < 0.18
            overhang = b.z0 > 0
            color = "tab:orange" if low else ("tab:purple" if overhang else "0.35")
            r = Rectangle((b.x - b.sx / 2, b.y - b.sy / 2), b.sx, b.sy, color=color, alpha=0.7)
            r.set_transform(Affine2D().rotate_around(b.x, b.y, b.yaw) + ax.transData)
            ax.add_patch(r)
            if not b.name.startswith("wall"):
                ax.annotate(b.name, (b.x, b.y + b.sy / 2 + 0.05), ha="center", fontsize=8)
        g = self.last_grid
        if g is not None:
            res = g.info.resolution
            xs, ys = [], []
            for k, v in enumerate(g.data):
                if v >= 50:
                    xs.append(g.info.origin.position.x + (k % g.info.width + 0.5) * res)
                    ys.append(g.info.origin.position.y + (k // g.info.width + 0.5) * res)
            ax.plot(xs, ys, "r.", ms=2, label="low obstacle memory (odom frame)")
        if self.truth:
            ax.plot([p[0] for p in self.truth], [p[1] for p in self.truth], "b-", lw=1.5, label="ground truth path")
        ax.plot(*self.world.start[:2], "go", label="start")
        ax.plot(*self.world.goal[:2], "g*", ms=14, label="goal")
        ax.set_aspect("equal")
        ax.set_title(f"{data['label']}  reached={data['reached']}  collisions={len(data['collisions'])}"
                     "   (orange: below lidar plane, purple: overhang)")
        ax.legend(loc="lower right", fontsize=8)
        ax.autoscale_view()
        fig.tight_layout()
        fig.savefig(self.plot)


def main():
    rclpy.init()
    node = Scenario()
    code = node.run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
