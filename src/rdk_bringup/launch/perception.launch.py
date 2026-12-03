"""低矮/悬空障碍物节点; mono:=true 时加单目深度填补 (需要 BPU 推理节点发 /mono_depth/relative)。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mono = LaunchConfiguration("mono")
    aux = PythonExpression(["'/mono_depth_fill/depth' if '", mono, "' == 'true' else ''"])
    aux_info = PythonExpression(["'/mono_depth_fill/camera_info' if '", mono, "' == 'true' else ''"])
    return LaunchDescription([
        DeclareLaunchArgument("mono", default_value="false"),
        DeclareLaunchArgument("params", default_value=PathJoinSubstitution(
            [FindPackageShare("rdk_bringup"), "config", "low_obstacle.yaml"])),
        Node(package="rdk_low_obstacle", executable="low_obstacle_node", name="low_obstacle", output="screen",
             parameters=[LaunchConfiguration("params"), {"aux_depth_topic": aux, "aux_info_topic": aux_info}]),
        Node(package="rdk_low_obstacle", executable="mono_depth_fill_node", name="mono_depth_fill", output="screen",
             condition=IfCondition(mono)),
    ])
