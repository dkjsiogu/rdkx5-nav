#pragma once

// 按名字造实现: 配置里写名字, 注册表给对象。硬件驱动和导航模块都用它。
//
// 不靠静态初始化自动注册 (静态库里会被链接器丢掉), 每个实现库提供一个 register_xxx(),
// 由应用程序在 main 里调用。

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rdk/common/config.hpp"

namespace rdk {

template <typename Interface>
class Registry {
 public:
  /// section: 自己的配置小节; config: 整个配置
  using Factory = std::function<std::unique_ptr<Interface>(const Section& section, const Config& config)>;

  static Registry& instance() {
    static Registry registry;
    return registry;
  }
  void add(const std::string& name, Factory factory) { factories_[name] = std::move(factory); }
  std::unique_ptr<Interface> create(const std::string& name, const Section& section, const Config& config) const {
    const auto it = factories_.find(name);
    if (it == factories_.end()) {
      std::string known;
      for (const auto& [key, value] : factories_) known += (known.empty() ? "" : ", ") + key;
      throw ConfigError("[" + section.name() + "] 没有叫 \"" + name + "\" 的实现 (可用: " +
                        (known.empty() ? "无" : known) + ")");
    }
    return it->second(section, config);
  }
  std::vector<std::string> names() const {
    std::vector<std::string> out;
    for (const auto& [key, value] : factories_) out.push_back(key);
    return out;
  }

 private:
  std::map<std::string, Factory> factories_;
};

}  // namespace rdk
