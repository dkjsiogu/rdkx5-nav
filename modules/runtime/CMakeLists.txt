# 运行时只认接口 (hal、nav_api) 和框架自己的算法, 不认任何具体导航实现
rdk_module(runtime SOURCES src/robot.cpp src/explorer.cpp DEPS rdk_hal rdk_nav_api rdk_estimation rdk_perception rdk_scan rdk_safety)
