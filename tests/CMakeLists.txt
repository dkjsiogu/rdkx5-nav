function(rdk_test name)
  cmake_parse_arguments(T "" "" "DEPS" ${ARGN})
  add_executable(${name} ${name}.cpp)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(${name} PRIVATE ${T_DEPS})
  add_test(NAME ${name} COMMAND ${name})
endfunction()

rdk_test(test_core DEPS rdk_hal rdk_estimation)
rdk_test(test_perception DEPS rdk_perception)
rdk_test(test_navigation DEPS rdk_mapping rdk_navigation rdk_safety)
rdk_test(test_diag DEPS rdk_diag)
rdk_test(test_drivers DEPS rdk_driver_sim rdk_driver_replay rdk_driver_witmotion rdk_driver_serial_chassis rdk_telemetry rdk_nav_builtin)

find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_FOUND AND NOT CMAKE_CROSSCOMPILING)  # 交叉编译时 ctest 会拿 qemu 去跑本机 python
  add_test(NAME check_layers COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/check_layers.py)
endif()
if(RDK_BUILD_APPS)
  if(NOT CMAKE_CROSSCOMPILING)  # 按真实时间判频率和延迟, qemu 模拟的速度跟不上
    add_test(NAME check_drivers COMMAND rdk_check -c ${PROJECT_SOURCE_DIR}/config/sim/mixed.ini --seconds 3)
  endif()
  foreach(world low_box mixed slalom)
    add_test(NAME scenario_${world} COMMAND rdk_sim_run ${PROJECT_SOURCE_DIR}/config/sim/${world}.ini --quiet)
  endforeach()
  add_test(NAME scenario_loop COMMAND rdk_sim_run ${PROJECT_SOURCE_DIR}/config/sim/loop.ini --quiet --timeout 300)
  add_test(NAME scenario_laser_odometry
           COMMAND rdk_sim_run ${PROJECT_SOURCE_DIR}/config/sim/mixed.ini --quiet --set sim.wheel_odometry=false)
  add_test(NAME scenario_depth_failure
           COMMAND rdk_sim_run ${PROJECT_SOURCE_DIR}/config/sim/low_box.ini --quiet --kill-depth-after 5)
  add_test(NAME scenario_depth_zero_failure
           COMMAND rdk_sim_run ${PROJECT_SOURCE_DIR}/config/sim/low_box.ini --quiet --zero-depth-after 5)
  add_test(NAME scenario_depth_zero_from_start
           COMMAND rdk_sim_run ${PROJECT_SOURCE_DIR}/config/sim/low_box.ini --quiet
                   --set sim.depth_dropout=1 --expect-depth-unavailable --timeout 4)
endif()
