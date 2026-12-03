# 只给可选的 ROS2 部分用: Ubuntu 22.04 + ROS2 Humble (和 RDK X5 同一发行版) + Nav2 + slam_toolbox。
# 核心工程不需要它。
#   tools/ros2_test.sh image
FROM docker.io/library/ros:humble-ros-base-jammy

ARG MIRROR=1
RUN if [ "$MIRROR" = "1" ]; then \
      grep -rl 'packages.ros.org\|archive.ubuntu.com\|security.ubuntu.com' /etc/apt/ 2>/dev/null | xargs -r sed -i \
        -e 's#http://packages.ros.org/ros2/ubuntu#https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu#g' \
        -e 's#http://archive.ubuntu.com/ubuntu#http://mirrors.tuna.tsinghua.edu.cn/ubuntu#g' \
        -e 's#http://security.ubuntu.com/ubuntu#http://mirrors.tuna.tsinghua.edu.cn/ubuntu#g'; \
    fi

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake libeigen3-dev python3-numpy python3-colcon-common-extensions \
    ros-humble-navigation2 ros-humble-slam-toolbox \
  && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
