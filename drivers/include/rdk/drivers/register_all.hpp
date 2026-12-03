#pragma once

namespace rdk::drivers {

/// 把编译进来的所有驱动登记到注册表, 应用程序在读配置之前调用一次
void register_all();

}  // namespace rdk::drivers
