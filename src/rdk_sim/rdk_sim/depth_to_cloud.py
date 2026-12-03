"""只给对照实验用: 深度图原样转成点云 (相机光学系, 含地面点), 喂给 Nav2 自带的 VoxelLayer。"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


class DepthToCloud(Node):
    def __init__(self):
        super().__init__("depth_to_cloud")
        self.stride = self.declare_parameter("stride", 4).value
        self.info = None
        self.pub = self.create_publisher(PointCloud2, "/baseline/points", qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera/depth/camera_info", lambda m: setattr(self, "info", m),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/depth/image_raw", self.on_depth, qos_profile_sensor_data)

    def on_depth(self, m):
        if self.info is None:
            return
        s = self.stride
        d = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width)[::s, ::s] * 0.001
        v, u = np.mgrid[0:m.height:s, 0:m.width:s]
        k = self.info.k
        ok = d > 0
        z = d[ok]
        pts = np.stack([(u[ok] - k[2]) / k[0] * z, (v[ok] - k[5]) / k[4] * z, z], 1).astype(np.float32)
        out = PointCloud2()
        out.header = m.header
        out.height, out.width = 1, len(pts)
        out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
        out.point_step, out.row_step = 12, 12 * len(pts)
        out.data = pts.tobytes()
        out.is_dense = True
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(DepthToCloud())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
