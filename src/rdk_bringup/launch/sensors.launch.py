"""实机传感器: T-mini Plus 雷达 + Astra Pro 深度相机 + IMU (型号待定)。仿真时不启动。

astra_camera / ydlidar_ros2_driver 不在 apt 里, 要先从源码编 (见 tools/fetch_third_party.sh)。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("rdk_bringup")
    imu_launch = LaunchConfiguration("imu_launch")
    no_imu = PythonExpression(["'", imu_launch, "' == ''"])
    return LaunchDescription([
        DeclareLaunchArgument("lidar_params",
                              default_value=PathJoinSubstitution([share, "config", "ydlidar_tmini_plus.yaml"])),
        # IMU 型号未知: 给出它的 ROS2 驱动 launch 文件路径; 要求发布 /imu/data_raw, frame_id imu_link
        DeclareLaunchArgument("imu_launch", default_value=""),
        DeclareLaunchArgument("enable_color", default_value="true"),

        Node(package="ydlidar_ros2_driver", executable="ydlidar_ros2_driver_node", name="ydlidar_ros2_driver_node",
             output="screen", parameters=[LaunchConfiguration("lidar_params")],
             respawn=True, respawn_delay=3.0),  # 串口打不开时驱动直接退出

        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("astra_camera"), "launch", "astra_pro.launch.xml"])),
            launch_arguments={
                "camera_name": "camera",
                "depth_width": "640", "depth_height": "480", "depth_fps": "30",
                "enable_color": LaunchConfiguration("enable_color"),
                "color_width": "640", "color_height": "480", "color_fps": "15",
                "enable_ir": "false",
                "enable_point_cloud": "false",      # 低矮障碍物节点直接吃深度图, 省 CPU 和 USB
                "depth_registration": "false",      # 单目填补时改 true (深度对齐到彩色)
                "publish_tf": "true",               # camera_link 以下的 TF 由驱动发
                "oni_log_level": "none",
            }.items()),

        IncludeLaunchDescription(AnyLaunchDescriptionSource(imu_launch), condition=UnlessCondition(no_imu)),
        LogInfo(msg="[sensors] 没给 imu_launch: 请手动启动 IMU 驱动 (话题 /imu/data_raw, frame imu_link)",
                condition=IfCondition(no_imu)),
    ])
