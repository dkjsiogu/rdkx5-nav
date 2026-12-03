# rdkx5_nav

RDK X5 (8G) 样机: 2D 雷达 + 深度相机 + 九轴 + 差速底盘的建图、定位、导航和避障, 含
**2D 雷达扫描面以下 (和悬空) 障碍物的识别与绕行**。

经典分层, 框架自己的模块之间全是 C++ 接口, **不走 ROS** (只要 C++17、CMake、Eigen)。有两个插槽,
都是改配置里的一行: 硬件 `[lidar] driver = ...`, 导航 `[navigation] module = ...`。

```
应用层     apps/            rdk_robot (主程序+监控页) / rdk_check / rdk_depth_calib / rdk_sim_run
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

换一台 Ubuntu 电脑从零开始。仓库是私有的, 先自己登录好 GitHub; 默认分支还是旧版本时带上 `-b`:

```bash
git clone -b layered-nav-module https://github.com/dkjsiogu/rdkx5-nav.git
```

依赖只有 CMake、C++17 编译器、Eigen3、Python3、git (下面命令里还用了 Ninja):

```bash
sudo apt-get install -y cmake g++ ninja-build libeigen3-dev python3 git
```

拉厂商 SDK (T-mini 和 Astra 驱动要用; 不拉也能编, 只是少这两个驱动):

```bash
tools/fetch_third_party.sh
```

板子不能联网时: 在电脑上 clone 并跑完上面这步, 把整个目录 (不含 `build/`) 拷到板子上再编。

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

## 点亮驱动: 一块一块加

每个驱动都能单独跑: `rdk_check` 只起你点名的驱动 (不起运行时和导航), 看数据有没有源源不断进来、
格式合不合接口约定, 每秒刷新一次, Ctrl+C 结束:

```
设备  驱动          结论      频率
雷达  sim           ✓ 正常    10.0 Hz
IMU   witmotion     ✗ 错误      --

雷达  仿真雷达
  ✓ 频率 10.0 Hz (要 >= 5)
  ✓ 时间戳正常, 延迟 2 ms
  ✓ 400 束, 覆盖 360 度
  ✓ 有效读数 100%
  前 6.55  左 2.02  后 1.01  右 2.02 m (挡一边看哪个数变)

IMU   WitMotion 九轴 @ /dev/ttyUSB9
  ✗ 6 s 没有任何数据: 打不开 /dev/ttyUSB9: No such file or directory
```

电脑上先拿仿真看一眼长什么样:

```bash
build/host/apps/rdk_check -c config/sim/mixed.ini
```

板子上一个一个来。不用配置文件直接试一个驱动 (`名字=驱动`, `名字.键=值`):

```bash
build/board/apps/rdk_check lidar=ydlidar lidar.port=/dev/ttyUSB0
```

按配置点亮一个, 或几个一起 (不写名字 = 配置里的全部):

```bash
build/board/apps/rdk_check -c config/robot.ini imu
```

```bash
build/board/apps/rdk_check -c config/robot.ini lidar imu depth chassis
```

接公司现成的 ROS2 传感器节点时用 ROS2 版 (编法见下一节), 话题名错、类型错、缺相机内参会直接说出来:

```bash
ros2 run rdk_ros2_bridge rdk_check_ros2 lidar=ros2 lidar.topic=/scan
```

底盘默认只听里程计。要试指令得加 `--drive` (**轮子会转: 先架空, 手边有急停**; 会要求输入 yes), 它发一小段前进和左转,
对照里程计判断方向:

```bash
build/board/apps/rdk_check -c config/robot.ini chassis --drive
```

| 设备 | 查什么 (车停平地不动时看) |
|---|---|
| 通用 | 有没有数据、频率、断流、时间戳时基和倒退; 没数据时给出驱动自己报的原因 |
| `lidar` | 束数和角度单位、量程字段、距离单位、有效读数比例; 打印前后左右的距离 |
| `depth` / `depth_aux` | 尺寸、内参是否可信、深度单位、有效比例; 打印画面中央距离 |
| `imu` | 加速度单位、按 `mount` 换到车体后重力是否朝上、角速度单位和零偏、数值卡死 |
| `chassis` | 里程计频率和数值范围; `--drive` 时指令和里程计的方向、大小 |

结论分 `✓ 正常`、`! 注意` (能用但有可疑)、`✗ 错误`、`… 等待`。`--seconds 8` 看 8 秒给结论就退出 (退出码 0 = 没有错误),
`--list` 列出能用的驱动, `--verbose` 把厂商 SDK 自己打的日志也显示出来 (默认丢掉)。不加 `--drive` 不发运动指令 (串口底盘退出时补发一次停车; ROS2 底盘什么都不发)。

## 在板子上 (还没做过)

装编译依赖 (`deploy/rdk_setup.sh`) 后编译 (这一步不需要 ROS):

```bash
cmake -S . -B build/board && cmake --build build/board -j 4
```

然后按下一节把驱动一个一个点亮, 全部 ✓ 再按 [联调步骤](docs/设计文档.md) 往下走。导航另外要有 ROS2 Humble、
Nav2、slam_toolbox, 用 ROS2 版主程序 (在仓库根目录):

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
