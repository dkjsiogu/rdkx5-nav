# 本机开发/验证镜像: Ubuntu 22.04 + ROS2 Humble, 和 RDK X5 的 RDK OS 3.x 同一套发行版。
# 差别: 这里是 x86_64, 板子是 arm64; 这里没有 BPU / TogetheROS。
#
#   podman build -t rdkx5-nav:humble docker/
#
# 国内网络访问 packages.ros.org 不通, 默认换清华镜像; 在别处构建可以 --build-arg MIRROR=0
FROM docker.io/library/ros:humble-ros-base-jammy

ARG MIRROR=1
RUN if [ "$MIRROR" = "1" ]; then \
      grep -rl 'packages.ros.org\|archive.ubuntu.com\|security.ubuntu.com' /etc/apt/ 2>/dev/null | xargs -r sed -i \
        -e 's#http://packages.ros.org/ros2/ubuntu#https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu#g' \
        -e 's#http://archive.ubuntu.com/ubuntu#http://mirrors.tuna.tsinghua.edu.cn/ubuntu#g' \
        -e 's#http://security.ubuntu.com/ubuntu#http://mirrors.tuna.tsinghua.edu.cn/ubuntu#g'; \
    fi

# 和 deploy/rdk_setup.sh 里板子上要装的包保持一致 (nav2_bringup 除外: 本项目用自己的 launch)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-navigation2 \
    ros-humble-nav2-collision-monitor \
    ros-humble-nav2-mppi-controller \
    ros-humble-slam-toolbox \
    ros-humble-robot-localization \
    ros-humble-imu-filter-madgwick \
    ros-humble-robot-state-publisher \
    ros-humble-xacro \
    ros-humble-tf2-ros \
    ros-humble-tf2-eigen \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf2-sensor-msgs \
    ros-humble-image-geometry \
    ros-humble-camera-info-manager \
    ros-humble-image-transport \
    ros-humble-image-publisher \
    ros-humble-diagnostic-msgs \
    ros-humble-launch-testing-ament-cmake \
    ros-humble-ament-cmake-gtest \
    python3-colcon-common-extensions python3-numpy python3-yaml python3-matplotlib \
    build-essential cmake git libeigen3-dev libgflags-dev libgoogle-glog-dev libusb-1.0-0-dev libudev-dev \
  && rm -rf /var/lib/apt/lists/*

# astra_camera (原版 Astra Pro 驱动) 还要 cv_bridge; nav2_bringup 只用来对照官方默认参数。
# libuvc 和 YDLidar-SDK 是源码依赖, 在容器里用 tools/build_drivers.sh 编到工作区的 .deps/
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-cv-bridge \
    ros-humble-nav2-bringup \
    pkg-config libopencv-dev \
  && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
RUN echo 'source /opt/ros/humble/setup.bash' >> /etc/bash.bashrc
