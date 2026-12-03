cmake_minimum_required(VERSION 3.16)
project(rdk_low_obstacle CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)

# 算法本体不依赖 ROS, 单元测试直接链接它
add_library(${PROJECT_NAME}_core src/ground_plane.cpp src/detector.cpp src/mono_align.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_core Eigen3::Eigen)

add_executable(low_obstacle_node src/low_obstacle_node.cpp)
target_link_libraries(low_obstacle_node ${PROJECT_NAME}_core)
ament_target_dependencies(low_obstacle_node rclcpp sensor_msgs nav_msgs std_srvs diagnostic_msgs tf2_ros tf2_eigen)

add_executable(mono_depth_fill_node src/mono_depth_fill_node.cpp)
target_link_libraries(mono_depth_fill_node ${PROJECT_NAME}_core)
ament_target_dependencies(mono_depth_fill_node rclcpp sensor_msgs message_filters)

add_executable(imu_conditioner_node src/imu_conditioner_node.cpp)
ament_target_dependencies(imu_conditioner_node rclcpp sensor_msgs nav_msgs)

install(TARGETS ${PROJECT_NAME}_core ARCHIVE DESTINATION lib)
install(TARGETS low_obstacle_node mono_depth_fill_node imu_conditioner_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_detector test/test_detector.cpp)
  target_link_libraries(test_detector ${PROJECT_NAME}_core)
  ament_add_gtest(test_mono_align test/test_mono_align.cpp)
  target_link_libraries(test_mono_align ${PROJECT_NAME}_core)
endif()

ament_package()
