"""slam_toolbox 在线异步建图 (发布 /map 和 map -> odom)。

保存: ros2 run nav2_map_server map_saver_cli -f ~/maps/site
"""
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare("rdk_bringup"), "config", "slam_mapping.yaml"])
    return LaunchDescription([
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", output="screen",
             parameters=[params]),
    ])
