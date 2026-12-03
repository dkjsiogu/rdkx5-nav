"""总入口。

  mode:=mapping    只建图 (手柄/遥控开车, 同时看低矮障碍物输出)
  mode:=slam_nav   边建图边导航
  mode:=nav        用保存的地图定位 + 导航 (map:=/path/site.yaml)
  sim:=true        不启动实机传感器 (由 rdk_sim 提供话题)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def include(package, name, arguments=None, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", name])),
        launch_arguments=(arguments or {}).items(), condition=condition)


def generate_launch_description():
    mode = LaunchConfiguration("mode")
    sim = LaunchConfiguration("sim")
    with_slam = IfCondition(PythonExpression(["'", mode, "' in ('mapping', 'slam_nav')"]))
    with_map = IfCondition(PythonExpression(["'", mode, "' == 'nav'"]))
    with_nav = IfCondition(PythonExpression(["'", mode, "' in ('nav', 'slam_nav')"]))
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="slam_nav"),
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("odom_source", default_value="wheel"),
        DeclareLaunchArgument("low_obstacle", default_value="true"),
        DeclareLaunchArgument("mono", default_value="false"),
        DeclareLaunchArgument("controller", default_value="rpp"),
        DeclareLaunchArgument("imu_launch", default_value=""),
        DeclareLaunchArgument("nav_extra_params", default_value=""),
        DeclareLaunchArgument("dims_file", default_value=PathJoinSubstitution(
            [FindPackageShare("rdk_description"), "config", "robot_dims.yaml"])),

        include("rdk_description", "description.launch.py",
                {"sim": sim, "dims_file": LaunchConfiguration("dims_file")}),
        include("rdk_bringup", "sensors.launch.py", {"imu_launch": LaunchConfiguration("imu_launch")},
                UnlessCondition(sim)),
        include("rdk_bringup", "odometry.launch.py", {"odom_source": LaunchConfiguration("odom_source")}),
        include("rdk_bringup", "perception.launch.py", {"mono": LaunchConfiguration("mono")},
                IfCondition(LaunchConfiguration("low_obstacle"))),
        include("rdk_bringup", "slam.launch.py", condition=with_slam),
        include("rdk_bringup", "localization.launch.py", {"map": LaunchConfiguration("map")}, with_map),
        include("rdk_bringup", "navigation.launch.py",
                {"low_obstacle": LaunchConfiguration("low_obstacle"), "controller": LaunchConfiguration("controller"),
                 "extra_params": LaunchConfiguration("nav_extra_params")},
                with_nav),
    ])
