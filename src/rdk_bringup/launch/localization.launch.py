"""已有地图上的定位: map_server + AMCL。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare("rdk_bringup"), "config", "nav2.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("map"),
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[params, {"yaml_filename": LaunchConfiguration("map")}]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen", parameters=[params]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_localization",
             output="screen", parameters=[{"autostart": True, "node_names": ["map_server", "amcl"]}]),
    ])
