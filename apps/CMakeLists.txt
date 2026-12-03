# 应用程序: 只在这里把 "用哪些驱动" 和应用层拼起来
function(rdk_app name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE rdk_runtime rdk_drivers)
  if(RDK_RUNTIME_RPATH)
    set_target_properties(${name} PROPERTIES BUILD_RPATH "${RDK_RUNTIME_RPATH}" INSTALL_RPATH "${RDK_RUNTIME_RPATH}")
  endif()
endfunction()

add_executable(rdk_sim_run sim_runner/main.cpp)
target_link_libraries(rdk_sim_run PRIVATE rdk_runtime rdk_driver_sim rdk_nav_builtin)

rdk_app(rdk_robot robot/main.cpp robot/app.cpp)
target_link_libraries(rdk_robot PRIVATE rdk_telemetry rdk_nav_builtin)
rdk_app(rdk_sensor_check sensor_check/main.cpp)
rdk_app(rdk_depth_calib depth_calib/main.cpp)

# cmake --install <构建目录> --prefix <目录>: bin/ + config/ + lib/openni/, 整个目录拷到板子上就能跑
set(_apps rdk_robot rdk_sensor_check rdk_depth_calib rdk_sim_run)
if(RDK_RUNTIME_RPATH)
  set_target_properties(rdk_robot rdk_sensor_check rdk_depth_calib PROPERTIES INSTALL_RPATH "$ORIGIN/../lib/openni")
  install(DIRECTORY ${RDK_RUNTIME_RPATH}/ DESTINATION lib/openni USE_SOURCE_PERMISSIONS)
endif()
install(TARGETS ${_apps} RUNTIME DESTINATION bin)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/config/ DESTINATION config)
