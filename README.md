# rdkx5_nav

RDK X5 (8G) 样机: 2D 雷达 + 深度相机 + 九轴 + 差速底盘的建图、定位、导航和避障, 含
**2D 雷达扫描面以下 (和悬空) 障碍物的识别与绕行**。

经典分层, 框架自己的模块之间全是 C++ 接口, **不走 ROS** (只要 C++17、CMake、Eigen)。有两个插槽,
都是改配置里的一行: 硬件 `[lidar] driver = ...`, 导航 `[navigation] module = ...`。

```
应用层     apps/            rdk_robot (主程序+监控页) / rdk_sensor_check / rdk_depth_calib / rdk_sim_run
           modules/runtime  只认下面两个接口; 低矮障碍识别、里程计、安全层、监控页在框架里
接口层     modules/hal      硬件接口                      modules/nav_api   导航接口
实现层     drivers/…        ydlidar openni witmotion      nav2     slam_toolbox / AMCL + Nav2 (实机默认)
                            serial_chassis sim replay     builtin  自带纯 C++ 导航 (仿真测试、无 ROS 环境)
           adapters/ros2    可选的 ROS2 部分: driver = ros2 (接现成的传感器节点) 和 module = nav2
```

文档: [架构、怎么加传感器和换导航](docs/架构.md) · [设计、选型、联调步骤、要向公司确认的事项](docs/设计文档.md) ·
[底盘串口协议](docs/底盘串口协议.md)

**只在电脑上验证过 (仿真、qemu、容器), 没有接过任何实机硬件。**

## 在电脑上

需要 CMake、C++17 编译器、Eigen3、Python3。拉厂商 SDK (T-mini 和 Astra 驱动要用; 不拉也能编, 只是少这两个驱动):

```bash
tools/fetch_third_party.sh
```

```bash
cmake -S . -B build/host -G Ninja && cmake --build build/host
```

```bash
ctest --test-dir build/host
```

在仿真里跑, 浏览器打开 http://127.0.0.1:8080 点地图下目标:

```bash
build/host/apps/rdk_robot -c config/sim/mixed.ini
```

确定性场景测试 (虚拟时间, 比实时快; `--no-low` 是只用雷达的对照):

```bash
tools/sim_matrix.py --seeds 10
```

交叉编译到 arm64 (clang + 一份 Ubuntu 22.04 arm64 sysroot, 测试用 qemu 跑):

```bash
tools/cross_arm64.sh
```

编译并验证 ROS2 部分, 含 nav2 导航模块 (本机没装 ROS, 用 podman 起 Humble 容器, 全部跑完约 7 分钟):

```bash
tools/ros2_test.sh image
```

```bash
tools/ros2_test.sh
```

## 在板子上 (还没做过)

装编译依赖 (`deploy/rdk_setup.sh`), 另外要有 ROS2 Humble、Nav2、slam_toolbox。装好后自检传感器 (不需要 ROS):

```bash
cmake -S . -B build/board && cmake --build build/board -j 4
```

```bash
build/board/apps/rdk_sensor_check -c config/robot.ini
```

自检全过, 按 [联调步骤](docs/设计文档.md) 往下走。实机导航用 ROS2 版主程序 (在仓库根目录):

```bash
colcon build --base-paths adapters/ros2 --build-base build/ros2 --install-base build/ros2-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

```bash
source build/ros2-install/setup.bash && ros2 launch rdk_ros2_bridge nav.launch.py config:=$PWD/config/robot.ini
```

定位模式加 `mode:=localization map:=<地图.yaml>`。监控页在板子的 127.0.0.1:8080 (ssh 端口转发)。

不用 ROS 时 (自带导航):

```bash
build/board/apps/rdk_robot -c config/robot.ini --set navigation.module=builtin
```

## 更早的版本

整套都是 ROS2 节点的第一版在提交 `48645dd`。
