# 驱动层: 每个驱动一个静态库, 只依赖 rdk_hal; 厂商 SDK 只在对应驱动的源文件里出现。
# 加新驱动: 建 drivers/<名字>/, 在这里加一个库, 在 register_all.cpp 里登记。

add_library(rdk_driver_common STATIC common/src/serial.cpp)
target_include_directories(rdk_driver_common PUBLIC common/include)
target_link_libraries(rdk_driver_common PUBLIC rdk_hal)

function(rdk_driver name)
  add_library(rdk_driver_${name} STATIC ${ARGN})
  target_include_directories(rdk_driver_${name} PUBLIC ${name}/include)
  target_link_libraries(rdk_driver_${name} PUBLIC rdk_hal rdk_driver_common)
endfunction()

rdk_driver(sim sim/src/world.cpp sim/src/devices.cpp)
rdk_driver(replay replay/src/replay.cpp)
rdk_driver(witmotion witmotion/src/witmotion.cpp)
rdk_driver(serial_chassis serial_chassis/src/serial_chassis.cpp)

add_library(rdk_drivers STATIC register_all.cpp)
target_include_directories(rdk_drivers PUBLIC include)
target_link_libraries(rdk_drivers PUBLIC rdk_driver_sim rdk_driver_replay rdk_driver_witmotion
                      rdk_driver_serial_chassis)

# ---- T-mini Plus: 官方 YDLidar-SDK。它自带的 CMake 太旧 (新版 CMake 拒绝), 这里直接编它的源码 ----
set(RDK_YDLIDAR_SOURCE "${PROJECT_SOURCE_DIR}/third_party/YDLidar-SDK" CACHE PATH "YDLidar-SDK 源码")
if(RDK_WITH_YDLIDAR AND EXISTS "${RDK_YDLIDAR_SOURCE}/src/CYdLidar.cpp")
  set(_sdk "${RDK_YDLIDAR_SOURCE}")
  file(GLOB _sdk_sources ${_sdk}/core/base/*.cpp ${_sdk}/core/common/*.cpp ${_sdk}/core/json/*.c
       ${_sdk}/core/network/*.cpp ${_sdk}/core/serial/*.cpp ${_sdk}/core/serial/impl/unix/*.cpp
       ${_sdk}/core/serial/impl/unix/*.c ${_sdk}/src/*.cpp ${_sdk}/src/filters/*.cpp)
  set(YDLIDAR_SDK_VERSION 1.2.20)
  configure_file(${_sdk}/ydlidar_config.h.in ${CMAKE_CURRENT_BINARY_DIR}/ydlidar/ydlidar_config.h @ONLY)
  add_library(rdk_ydlidar_sdk STATIC ${_sdk_sources})
  target_include_directories(rdk_ydlidar_sdk SYSTEM PUBLIC ${_sdk} ${_sdk}/src ${_sdk}/core ${CMAKE_CURRENT_BINARY_DIR}/ydlidar)
  target_compile_options(rdk_ydlidar_sdk PRIVATE -w)  # 厂商代码的警告不看
  target_link_libraries(rdk_ydlidar_sdk PUBLIC Threads::Threads rt)
  rdk_driver(ydlidar ydlidar/src/ydlidar.cpp)
  target_link_libraries(rdk_driver_ydlidar PRIVATE rdk_ydlidar_sdk)
  target_link_libraries(rdk_drivers PUBLIC rdk_driver_ydlidar)
  target_compile_definitions(rdk_drivers PRIVATE RDK_HAVE_YDLIDAR)
  message(STATUS "雷达驱动 ydlidar: 开")
else()
  message(STATUS "雷达驱动 ydlidar: 关 (没有 ${RDK_YDLIDAR_SOURCE}; 先跑 tools/fetch_third_party.sh)")
endif()

# ---- Astra Pro 深度: 奥比中光 OpenNI2 (取自 orbbec/ros2_astra_camera 仓库里的 SDK 文件, 不用它的 ROS 代码) ----
set(RDK_OPENNI_ROOT "${PROJECT_SOURCE_DIR}/third_party/ros2_astra_camera/astra_camera" CACHE PATH "奥比中光 OpenNI2")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(_openni_arch arm64)
else()
  set(_openni_arch x64)
endif()
set(_openni_lib "${RDK_OPENNI_ROOT}/openni2_redist/${_openni_arch}")
if(RDK_WITH_OPENNI AND EXISTS "${_openni_lib}/libOpenNI2.so")
  rdk_driver(openni openni/src/openni_depth.cpp)
  target_include_directories(rdk_driver_openni SYSTEM PRIVATE ${RDK_OPENNI_ROOT}/include/openni2)
  target_link_libraries(rdk_driver_openni PRIVATE ${_openni_lib}/libOpenNI2.so)
  target_link_libraries(rdk_drivers PUBLIC rdk_driver_openni)
  target_compile_definitions(rdk_drivers PRIVATE RDK_HAVE_OPENNI)
  # OpenNI2 按它自己所在目录找 OpenNI2/Drivers, 运行时直接从 SDK 目录加载
  set(RDK_RUNTIME_RPATH "${_openni_lib}" CACHE INTERNAL "")
  message(STATUS "深度驱动 openni: 开 (${_openni_lib})")
else()
  set(RDK_RUNTIME_RPATH "" CACHE INTERNAL "")
  message(STATUS "深度驱动 openni: 关 (没有 ${_openni_lib}/libOpenNI2.so; 先跑 tools/fetch_third_party.sh)")
endif()
