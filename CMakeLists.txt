cmake_minimum_required(VERSION 3.16)
project(rdk VERSION 0.2.0 LANGUAGES C CXX)

# 整个工程不依赖 ROS: 只要 C++17、CMake、Eigen3 (头文件库) 和 pthread。
# ROS2 只在可选的 adapters/ros2 里出现。

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

option(RDK_BUILD_APPS "编译应用程序" ON)
option(RDK_BUILD_TESTS "编译测试" ON)
option(RDK_WITH_YDLIDAR "T-mini Plus 雷达驱动 (需要 YDLidar-SDK)" ON)
option(RDK_WITH_OPENNI "Astra Pro 深度驱动 (需要 Orbbec OpenNI2)" ON)

# Eigen 是纯头文件: 交叉编译时可以直接指到本机的头文件
set(RDK_EIGEN_INCLUDE "" CACHE PATH "Eigen 头文件目录 (空 = find_package)")
add_library(rdk_eigen INTERFACE)
if(RDK_EIGEN_INCLUDE)
  target_include_directories(rdk_eigen SYSTEM INTERFACE ${RDK_EIGEN_INCLUDE})
else()
  find_package(Eigen3 REQUIRED NO_MODULE)
  target_link_libraries(rdk_eigen INTERFACE Eigen3::Eigen)
endif()
find_package(Threads REQUIRED)

# rdk_module(名字 SOURCES ... DEPS ...): modules/<名字> 下的一个静态库, 只能依赖 DEPS 里列的
function(rdk_module name)
  cmake_parse_arguments(M "" "" "SOURCES;DEPS" ${ARGN})
  if(M_SOURCES)
    add_library(rdk_${name} STATIC ${M_SOURCES})
    target_include_directories(rdk_${name} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(rdk_${name} PUBLIC ${M_DEPS})
  else()
    add_library(rdk_${name} INTERFACE)
    target_include_directories(rdk_${name} INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(rdk_${name} INTERFACE ${M_DEPS})
  endif()
endfunction()

# 依赖只朝一个方向 (tools/check_layers.py 按 #include 再查一遍):
#   common <- hal <- drivers                    硬件抽象和驱动
#   hal <- diag <- apps/check                   单独点亮一个驱动, 不碰运行时
#   common <- nav_api <- 导航模块实现            导航整个是一个可替换模块
#       自带实现 nav_builtin = mapping + planning <- control <- navigation
#       nav2 实现在 adapters/ros2 (内部用 ROS)
#   hal + nav_api + perception/estimation/scan/safety <- runtime <- telemetry <- apps
add_subdirectory(modules/common)
add_subdirectory(modules/hal)
add_subdirectory(modules/diag)
add_subdirectory(modules/nav_api)
add_subdirectory(modules/scan)
add_subdirectory(modules/safety)
add_subdirectory(modules/perception)
add_subdirectory(modules/estimation)
add_subdirectory(modules/mapping)
add_subdirectory(modules/planning)
add_subdirectory(modules/control)
add_subdirectory(modules/navigation)
add_subdirectory(modules/nav_builtin)
add_subdirectory(modules/runtime)
add_subdirectory(modules/telemetry)
add_subdirectory(drivers)
if(RDK_BUILD_APPS)
  add_subdirectory(apps)
endif()
if(RDK_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
