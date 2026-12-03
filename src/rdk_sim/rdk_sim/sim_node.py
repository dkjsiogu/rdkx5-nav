"""轻量仿真: 差速底盘 + 2D 雷达 + 结构光深度相机 + 陀螺 + 轮式里程计。不需要 GPU / Gazebo。

传感器位置从 TF (URDF) 读, 所以仿真和实机用同一份描述。故意带上的毛病:
  深度: 0.6 m 以内测不到, 噪声按 z^2 长大, 随机缺点; 相机实际安装角可以和 URDF 差一点; 车身随加速点头
  里程计: 比例误差 + 噪声;  陀螺: 零偏 + 噪声
不模拟: 打滑、结构光在阳光/黑色表面上的失效、运动模糊、时间戳偏差、雷达玻璃
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from rdk_sim.world import World


def matrix(t):
    q, p = t.transform.rotation, t.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    m[:3, 3] = [p.x, p.y, p.z]
    return m


def rot_y(a):
    m = np.eye(4)
    m[0, 0] = m[2, 2] = math.cos(a)
    m[0, 2] = math.sin(a)
    m[2, 0] = -math.sin(a)
    return m


class SimNode(Node):
    def __init__(self):
        super().__init__("rdk_sim")
        p = self.declare_parameter
        self.world = World.load(p("world", "").value)
        self.radius = p("robot_radius", 0.18).value
        self.robot_height = p("robot_height", 0.40).value
        self.clearance = p("ground_clearance", 0.012).value
        self.mount_pitch_error = math.radians(p("camera_mount_pitch_error_deg", 0.6).value)
        self.pitch_per_accel = math.radians(p("pitch_deg_per_mps2", 0.8).value)
        self.depth_noise0 = p("depth_sigma0", 0.001).value
        self.depth_noise2 = p("depth_sigma2", 0.0025).value
        self.depth_dropout = p("depth_dropout", 0.01).value
        self.odom_scale = p("odom_scale_error", 0.02).value
        self.gyro_bias = p("gyro_bias", 0.008).value
        width = p("depth_width", 320).value
        height = p("depth_height", 240).value
        depth_rate = p("depth_rate", 10.0).value
        self.rng = np.random.default_rng(p("seed", 1).value)

        self.x, self.y, self.yaw = self.world.start
        self.v = self.w = self.accel = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_time = self.get_clock().now()
        self.odom_pose = [0.0, 0.0, 0.0]
        self.collisions = 0
        self.in_collision = None

        # Astra Pro 深度视场 58.4 x 45.5 度
        self.width, self.height = width, height
        self.fx = width / 2 / math.tan(math.radians(58.4) / 2)
        self.fy = height / 2 / math.tan(math.radians(45.5) / 2)
        self.cx, self.cy = (width - 1) / 2, (height - 1) / 2
        u, v = np.meshgrid(np.arange(width), np.arange(height))
        self.rays = np.stack([(u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones_like(u, float)], -1).reshape(-1, 3)

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.camera = None  # base_footprint <- camera_depth_optical_frame
        self.laser = None

        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/depth/camera_info", qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, "/imu/data_raw", qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, "/wheel/odom", 20)
        self.truth_pub = self.create_publisher(Odometry, "/sim/ground_truth", 20)
        self.collision_pub = self.create_publisher(String, "/sim/collision", 20)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.ticks = 0
        self.last_step = self.get_clock().now()
        self.create_timer(0.01, self.step)
        self.create_timer(0.1, self.publish_scan)
        self.create_timer(1.0 / depth_rate, self.publish_depth)

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_time = self.get_clock().now()

    def advance(self):
        """把真值状态积分到当前时刻。按真实流逝时间分小步积分: 定时器被渲染拖慢时, 真值和里程计仍然一致。"""
        now = self.get_clock().now()
        elapsed = min((now - self.last_step).nanoseconds * 1e-9, 0.25)
        self.last_step = now
        if elapsed <= 0:
            return now
        steps = max(1, int(math.ceil(elapsed / 0.005)))
        dt = elapsed / steps
        for _ in range(steps):
            self.integrate(now, dt)
        return now

    def integrate(self, now, dt):
        v_cmd, w_cmd = self.cmd
        if (now - self.cmd_time).nanoseconds > 0.5e9:  # 底盘看门狗
            v_cmd = w_cmd = 0.0
        dv = np.clip(v_cmd - self.v, -0.8 * dt, 0.8 * dt)
        self.accel += min(1.0, dt / 0.1) * (dv / dt - self.accel)
        self.v += dv
        self.w += np.clip(w_cmd - self.w, -2.5 * dt, 2.5 * dt)

        yaw = self.yaw + self.w * dt
        x = self.x + self.v * math.cos(yaw) * dt
        y = self.y + self.v * math.sin(yaw) * dt
        hit = self.world.collision(x, y, self.radius, self.robot_height, self.clearance)
        if hit is None:
            self.x, self.y = x, y
            if self.v:
                self.in_collision = None
        else:
            if self.in_collision != hit.name:
                self.collisions += 1
                self.get_logger().error(f"碰撞: {hit.name} (第 {self.collisions} 次)")
                self.collision_pub.publish(String(data=hit.name))
                self.in_collision = hit.name
            self.v = 0.0
        self.yaw = yaw

        ov = self.v * (1 + self.odom_scale)
        ow = self.w * (1 + self.odom_scale)
        self.odom_pose[2] += ow * dt
        self.odom_pose[0] += ov * math.cos(self.odom_pose[2]) * dt
        self.odom_pose[1] += ov * math.sin(self.odom_pose[2]) * dt

    def step(self):
        stamp = self.advance().to_msg()
        ov = self.v * (1 + self.odom_scale) + (self.rng.normal(0, 0.003) if self.v else 0.0)
        ow = self.w * (1 + self.odom_scale) + (self.rng.normal(0, 0.01) if self.w else 0.0)
        self.ticks += 1

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "imu_link"
        imu.angular_velocity.z = self.w + self.gyro_bias + float(self.rng.normal(0, 0.004))
        imu.angular_velocity.x = float(self.rng.normal(0, 0.004))
        imu.angular_velocity.y = float(self.rng.normal(0, 0.004))
        imu.linear_acceleration.x = self.accel + float(self.rng.normal(0, 0.05))
        imu.linear_acceleration.z = 9.81 + float(self.rng.normal(0, 0.05))
        self.imu_pub.publish(imu)

        if self.ticks % 2 == 0:
            self.odom_pub.publish(self.odometry(stamp, "odom", "base_footprint", self.odom_pose, ov, ow, True))
            self.truth_pub.publish(self.odometry(stamp, "sim_world", "base_footprint",
                                                 (self.x, self.y, self.yaw), self.v, self.w, False))

    @staticmethod
    def odometry(stamp, frame, child, pose, v, w, with_cov):
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = frame
        m.child_frame_id = child
        m.pose.pose.position.x, m.pose.pose.position.y = float(pose[0]), float(pose[1])
        m.pose.pose.orientation.z = math.sin(pose[2] / 2)
        m.pose.pose.orientation.w = math.cos(pose[2] / 2)
        m.twist.twist.linear.x = float(v)
        m.twist.twist.angular.z = float(w)
        if with_cov:
            m.pose.covariance[0] = m.pose.covariance[7] = 0.01
            m.pose.covariance[35] = 0.02
            m.twist.covariance[0] = 0.001
            m.twist.covariance[7] = 0.001
            m.twist.covariance[35] = 0.01
        return m

    def sensor_pose(self, frame):
        try:
            return matrix(self.tf.lookup_transform("base_footprint", frame, rclpy.time.Time()))
        except TransformException:
            return None

    def base_pose(self):
        m = np.eye(4)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        m[:2, :2] = [[c, -s], [s, c]]
        m[0, 3], m[1, 3] = self.x, self.y
        return m

    def publish_scan(self):
        if self.laser is None:
            self.laser = self.sensor_pose("laser_frame")
            if self.laser is None:
                return
        stamp = self.advance().to_msg()
        world = self.base_pose() @ self.laser
        n = 400  # T-mini Plus: 4000 点/s, 10 Hz
        angles = -math.pi + np.arange(n) * (2 * math.pi / n)
        local = np.stack([np.cos(angles), np.sin(angles), np.zeros(n)], 1)
        dirs = local @ world[:3, :3].T
        r = self.world.raycast(world[:3, 3], dirs, floor=False)
        r = r + self.rng.normal(0, 0.01, n)
        r = np.where(np.isfinite(r) & (r >= 0.05) & (r <= 12.0), r, 0.0)
        m = LaserScan()
        m.header.stamp = stamp
        m.header.frame_id = "laser_frame"
        m.angle_min = -math.pi
        m.angle_increment = 2 * math.pi / n
        m.angle_max = m.angle_min + (n - 1) * m.angle_increment
        m.scan_time = 0.1
        m.range_min, m.range_max = 0.05, 12.0
        m.ranges = r.astype(np.float32).tolist()
        self.scan_pub.publish(m)

    def publish_depth(self):
        if self.camera is None:
            self.camera = self.sensor_pose("camera_depth_optical_frame")
            if self.camera is None:
                return
        stamp = self.advance().to_msg()
        # 实际安装角和车身点头: 绕相机位置的俯仰扰动 (base 系, 正 = 低头)
        pitch = self.mount_pitch_error - self.pitch_per_accel * self.accel
        real = self.camera.copy()
        real[:3, :3] = rot_y(pitch)[:3, :3] @ real[:3, :3]
        world = self.base_pose() @ real
        dirs = self.rays @ world[:3, :3].T
        z = self.world.raycast(world[:3, 3], dirs)  # 光线 z 分量为 1, t 就是深度
        valid = np.isfinite(z) & (z >= 0.6) & (z <= 8.0)
        valid &= self.rng.random(z.shape) >= self.depth_dropout
        zz = np.where(valid, z, 0.0)
        zz = np.where(valid, zz + self.rng.normal(0, 1, z.shape) * (self.depth_noise0 + self.depth_noise2 * zz * zz), 0.0)
        mm = np.clip(np.round(zz * 1000), 0, 65535).astype(np.uint16)

        img = Image()
        img.header.stamp = stamp
        img.header.frame_id = "camera_depth_optical_frame"
        img.width, img.height = self.width, self.height
        img.encoding = "16UC1"
        img.step = self.width * 2
        img.data = mm.tobytes()
        info = CameraInfo()
        info.header = img.header
        info.width, info.height = self.width, self.height
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [self.fx, 0.0, self.cx, 0.0, 0.0, self.fy, self.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(info)
        self.depth_pub.publish(img)


def main():
    rclpy.init()
    node = SimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
