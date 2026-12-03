# rdkx5_nav

RDK X5 (8G) 样机: ROS2 Humble, Astra Pro 深度相机 + T-mini Plus 雷达 + 九轴 IMU。
多传感器融合建图导航, 以及 **2D 雷达扫描面以下 (和悬空) 障碍物的识别与绕行**。

设计、选型理由、联调步骤、要向公司确认的事项: [docs/设计文档.md](docs/设计文档.md)。
**只在电脑上 (x86_64 容器 + 仿真) 验证过, 没接过实机。**

## 目录

```
src/rdk_description/       占位 URDF + 安装尺寸 (config/robot_dims.yaml)
src/rdk_low_obstacle/      低矮障碍物节点 (C++)、单目深度填补、IMU 整理、单元测试
src/rdk_costmap_plugins/   Nav2 代价地图插件 LowObstacleLayer
src/rdk_bringup/           launch 和全部参数
src/rdk_sim/               无 GPU 仿真和导航场景打分
tools/                     dev.sh (容器里编译/测试/仿真), 标定、对照实验、拉第三方源码
deploy/                    板子上装依赖的脚本、udev 规则 (没在实机跑过)
docker/                    本机开发镜像 (ros:humble)
third_party.repos          源码依赖的固定版本 (雷达、相机、激光里程计)
```

## 在电脑上 (需要 podman)

```bash
tools/dev.sh image
```

```bash
tools/dev.sh build
```

```bash
tools/dev.sh test
```

```bash
tools/dev.sh sim mixed.yaml true
```

`sim` 的第二个参数: `true` 本项目低矮层 / `false` 只用雷达 / `voxel` Nav2 VoxelLayer 对照。结果图和 JSON 在 `results/`。
对照矩阵: `tools/run_matrix.sh "low_box slalom mixed" "true voxel" "1 2 3"`, 然后 `python3 tools/summarize.py`。
其它自检 (用 `tools/dev.sh run 'source install/setup.bash; <脚本>'`): `tools/fault_test.sh` (杀感知节点后停车),
`tools/map_nav_test.sh` (存图后 AMCL 导航), `tools/calib_sim_test.sh` (标定脚本对答案)。
编第三方驱动: `tools/fetch_third_party.sh`, 再 `tools/dev.sh run 'MAKEFLAGS=-j2 JOBS=3 PREFIX=/ws/.deps tools/build_drivers.sh'`;
激光里程计场景加环境变量 `ODOM_SOURCE=laser`。仿真对主机内存敏感, swap 吃紧时结果不可信。

容器镜像约 3 GB; 不用了可以 `podman rmi rdkx5-nav:humble docker.io/library/ros:humble-ros-base-jammy`。

## 在板子上

见设计文档第 6 节。简要: `deploy/rdk_setup.sh` → `tools/fetch_third_party.sh` → `tools/build_drivers.sh` → `colcon build --base-paths src` →
`ros2 launch rdk_bringup robot.launch.py mode:=mapping imu_launch:=<IMU 驱动的 launch>`。
