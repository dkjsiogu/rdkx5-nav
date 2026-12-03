"""仿真 + 整套软件栈。

  ros2 launch rdk_sim sim.launch.py world:=low_box.yaml low_obstacle:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# numpy 的 BLAS 默认按核数开线程并忙等: 实测仿真节点一个进程占满 ~14 个核, 把 TF 饿到过期
ONE_THREAD = {"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"}


def generate_launch_description():
    world = PathJoinSubstitution([FindPackageShare("rdk_sim"), "worlds", LaunchConfiguration("world")])
    baseline = LaunchConfiguration("baseline_voxel")
    baseline_params = PythonExpression(["'", PathJoinSubstitution([FindPackageShare("rdk_sim"), "config", "baseline_voxel.yaml"]),
                                        "' if '", baseline, "' == 'true' else ''"])
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="low_box.yaml"),
        DeclareLaunchArgument("mode", default_value="slam_nav"),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("low_obstacle", default_value="true"),
        DeclareLaunchArgument("controller", default_value="rpp"),
        DeclareLaunchArgument("seed", default_value="1"),
        DeclareLaunchArgument("odom_source", default_value="wheel"),
        DeclareLaunchArgument("baseline_voxel", default_value="false"),
        Node(package="rdk_sim", executable="depth_to_cloud", name="depth_to_cloud", condition=IfCondition(baseline),
             additional_env=ONE_THREAD),
        Node(package="rdk_sim", executable="sim_node", name="rdk_sim", output="screen", additional_env=ONE_THREAD,
             parameters=[{"world": world, "seed": LaunchConfiguration("seed")}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("rdk_bringup"), "launch", "robot.launch.py"])),
            launch_arguments={"sim": "true", "mode": LaunchConfiguration("mode"), "map": LaunchConfiguration("map"),
                              "low_obstacle": LaunchConfiguration("low_obstacle"),
                              "controller": LaunchConfiguration("controller"),
                              "nav_extra_params": baseline_params,
                              "odom_source": LaunchConfiguration("odom_source")}.items()),
    ])
