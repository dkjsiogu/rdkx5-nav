"""IMU 整理 + (可选) 激光里程计 + EKF -> /odometry/filtered, TF odom -> base_footprint。

odom_source:=wheel  底盘发 /wheel/odom (推荐)
odom_source:=laser  底盘没有里程计: rf2o 激光里程计 (需源码编译)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("rdk_bringup")
    source = LaunchConfiguration("odom_source")
    use_laser = PythonExpression(["'", source, "' == 'laser'"])
    odom_topic = PythonExpression(["'/laser/odom' if '", source, "' == 'laser' else '/wheel/odom'"])
    return LaunchDescription([
        DeclareLaunchArgument("odom_source", default_value="wheel"),
        Node(package="rdk_low_obstacle", executable="imu_conditioner_node", name="imu_conditioner", output="screen",
             parameters=[{"imu_topic": "/imu/data_raw", "output_topic": "/imu/data", "odom_topic": odom_topic}]),
        Node(package="rf2o_laser_odometry", executable="rf2o_laser_odometry_node", name="rf2o_laser_odometry",
             condition=IfCondition(use_laser), output="log",
             parameters=[{"laser_scan_topic": "/scan", "odom_topic": "/laser/odom", "publish_tf": False,
                          "base_frame_id": "base_footprint", "odom_frame_id": "odom",
                          "init_pose_from_topic": "", "freq": 10.0}]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[PathJoinSubstitution(
                 [share, "config", PythonExpression(["'ekf_' + '", source, "' + '.yaml'"])])]),
    ])
