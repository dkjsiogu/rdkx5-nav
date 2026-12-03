"""Nav2 服务器。速度链:
  controller_server / behavior_server -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
  -> collision_monitor -> cmd_vel (底盘)

low_obstacle:=false 关掉低矮障碍物层 (对照用)。controller:=mppi 换局部控制器。extra_params 再叠一个参数文件。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

SERVERS = ["controller_server", "smoother_server", "planner_server", "behavior_server", "bt_navigator",
           "waypoint_follower", "velocity_smoother", "collision_monitor"]


def setup(context):
    share = FindPackageShare("rdk_bringup").perform(context)
    params = [f"{share}/config/nav2.yaml"]
    if LaunchConfiguration("controller").perform(context) == "mppi":
        params.append(f"{share}/config/nav2_mppi.yaml")
    if LaunchConfiguration("low_obstacle").perform(context) != "true":
        params.append(f"{share}/config/nav2_no_low_obstacle.yaml")
    extra = LaunchConfiguration("extra_params").perform(context)
    if extra:
        params.append(extra)

    def node(package, executable, name, remappings=()):
        return Node(package=package, executable=executable, name=name, output="screen", parameters=params,
                    remappings=list(remappings))

    to_nav = [("cmd_vel", "cmd_vel_nav")]
    return [
        node("nav2_controller", "controller_server", "controller_server", to_nav),
        node("nav2_smoother", "smoother_server", "smoother_server"),
        node("nav2_planner", "planner_server", "planner_server"),
        node("nav2_behaviors", "behavior_server", "behavior_server", to_nav),
        node("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        node("nav2_waypoint_follower", "waypoint_follower", "waypoint_follower"),
        node("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother", to_nav),
        node("nav2_collision_monitor", "collision_monitor", "collision_monitor"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen", parameters=[{"autostart": True, "node_names": SERVERS}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("low_obstacle", default_value="true"),
        DeclareLaunchArgument("controller", default_value="rpp"),
        DeclareLaunchArgument("extra_params", default_value=""),
        OpaqueFunction(function=setup),
    ])
