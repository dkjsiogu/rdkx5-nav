from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("rdk_description")
    model = ParameterValue(
        Command(["xacro ", PathJoinSubstitution([share, "urdf", "rdk_robot.urdf.xacro"]),
                 " sim:=", LaunchConfiguration("sim"),
                 " dims_file:=", LaunchConfiguration("dims_file")]),
        value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("dims_file", default_value=PathJoinSubstitution([share, "config", "robot_dims.yaml"])),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": model}], output="screen"),
    ])
