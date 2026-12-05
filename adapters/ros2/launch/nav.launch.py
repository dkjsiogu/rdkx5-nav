"""整套起法: Nav2 导航模块要的 ROS 节点 + 框架主程序。

    ros2 launch rdk_ros2_bridge nav.launch.py config:=/路径/robot.ini slam:=cartographer  # Google Cartographer 实时活地图
    ros2 launch rdk_ros2_bridge nav.launch.py config:=/路径/robot.ini                      # slam_toolbox 在线建图 + 导航
    ros2 launch rdk_ros2_bridge nav.launch.py config:=... mode:=localization map:=/路径/site.yaml

参数:
  config          框架配置 ini。留空则只起 ROS 节点, 主程序自己另开:
                  ros2 run rdk_ros2_bridge rdk_robot_ros2 -c <配置>
  mode            slam | localization (map_server + AMCL)
  slam            slam_toolbox (默认) | cartographer (Google Cartographer 实时裁剪活地图)
  map             localization 模式的地图 yaml
  obstacle_layer  false = 代价地图不吃框架给的低矮障碍 (对照)
  extra_params    再叠一个参数文件
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

SERVERS = ["controller_server", "smoother_server", "planner_server", "behavior_server", "bt_navigator",
           "waypoint_follower", "velocity_smoother"]


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = FindPackageShare("rdk_ros2_bridge").perform(context)
    params = [f"{share}/config/nav2.yaml"]
    if arg("obstacle_layer") != "true":
        params.append(f"{share}/config/no_obstacle_layer.yaml")
    if arg("extra_params"):
        params.append(arg("extra_params"))

    def node(package, executable, name, remappings=(), parameters=None):
        return Node(package=package, executable=executable, name=name, output="screen",
                    parameters=params if parameters is None else parameters, remappings=list(remappings))

    def manager(name, nodes):
        return node("nav2_lifecycle_manager", "lifecycle_manager", name,
                    parameters=[{"autostart": True, "node_names": nodes}])

    to_nav = [("cmd_vel", "cmd_vel_nav")]
    actions = [
        node("nav2_controller", "controller_server", "controller_server", to_nav),
        node("nav2_smoother", "smoother_server", "smoother_server"),
        node("nav2_planner", "planner_server", "planner_server"),
        node("nav2_behaviors", "behavior_server", "behavior_server", to_nav),
        node("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        node("nav2_waypoint_follower", "waypoint_follower", "waypoint_follower"),
        node("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother",
             to_nav + [("cmd_vel_smoothed", "/rdk/nav/cmd_vel")]),
        manager("lifecycle_manager_navigation", SERVERS),
    ]

    mode = arg("mode")
    slam = arg("slam")
    if mode == "slam":
        if slam == "cartographer":
            actions += [
                Node(package="cartographer_ros", executable="cartographer_node", name="cartographer_node",
                     output="screen",
                     arguments=["-configuration_directory", f"{share}/config",
                                "-configuration_basename", "cartographer_2d.lua"],
                     remappings=[("scan", "/rdk/scan"), ("odom", "/rdk/odom")]),
                Node(package="cartographer_ros", executable="cartographer_occupancy_grid_node",
                     name="cartographer_occupancy_grid_node", output="screen",
                     arguments=["-resolution", "0.05", "-publish_period_sec", "0.5"]),
            ]
        elif slam == "slam_toolbox":
            actions.append(node("slam_toolbox", "async_slam_toolbox_node", "slam_toolbox",
                                parameters=[f"{share}/config/slam.yaml"]))
        else:
            raise RuntimeError("slam 只能是 cartographer 或 slam_toolbox")
    elif mode == "localization":
        if not arg("map"):
            raise RuntimeError("mode:=localization 要给 map:=<地图.yaml>")
        actions += [
            node("nav2_map_server", "map_server", "map_server", parameters=params + [{"yaml_filename": arg("map")}]),
            node("nav2_amcl", "amcl", "amcl"),
            manager("lifecycle_manager_localization", ["map_server", "amcl"]),
        ]
    else:
        raise RuntimeError("mode 只能是 slam 或 localization")

    if arg("config"):
        # 不指定节点名: 主程序里的节点叫 rdk_bridge
        actions.append(Node(package="rdk_ros2_bridge", executable="rdk_robot_ros2", output="screen",
                            arguments=["-c", arg("config"), "--set", "navigation.module=nav2",
                                       "--set", f"robot.mode={mode}"]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=""),
        DeclareLaunchArgument("mode", default_value="slam"),
        DeclareLaunchArgument("slam", default_value="slam_toolbox"),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("obstacle_layer", default_value="true"),
        DeclareLaunchArgument("extra_params", default_value=""),
        OpaqueFunction(function=setup),
    ])
