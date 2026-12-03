#pragma once

// 配置文件: 很小的 INI 格式, 不引入第三方库。
//
//   # 注释 (整行或行尾)
//   [section]
//   key = value
//   list = 1.0 2.0 3.0
//
// 一个文件可以 include 另一个文件 (相对路径按当前文件所在目录): include = base.ini
// 后读到的值覆盖先读到的。命令行可以用 section.key=value 覆盖。

#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace rdk {

class ConfigError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

class Config;

/// 一个小节的只读视图
class Section {
 public:
  Section(const Config& config, std::string name) : config_(config), name_(std::move(name)) {}
  const std::string& name() const { return name_; }
  bool has(const std::string& key) const;
  std::string str(const std::string& key, const std::string& fallback = "") const;
  double num(const std::string& key, double fallback) const;
  int integer(const std::string& key, int fallback) const;
  bool flag(const std::string& key, bool fallback) const;
  std::vector<double> list(const std::string& key, const std::vector<double>& fallback = {}) const;

 private:
  const Config& config_;
  std::string name_;
};

class Config {
 public:
  static Config load(const std::string& path);
  static Config parse(const std::string& text, const std::string& directory = ".");

  Section section(const std::string& name) const { return Section(*this, name); }
  /// 名字以 prefix 开头的所有小节 (按名字排序), 例如 "box." 开头的盒子
  std::vector<std::string> sections(const std::string& prefix = "") const;

  /// "section.key=value"
  void override_value(const std::string& assignment);
  void set(const std::string& section, const std::string& key, const std::string& value);

  /// 查找原始字符串; 记录读过的键
  const std::string* find(const std::string& section, const std::string& key) const;
  /// 写了但从来没人读的键 (多半是拼错了)
  std::vector<std::string> unused() const;

 private:
  void merge(const std::string& text, const std::string& directory, int depth);
  std::map<std::string, std::map<std::string, std::string>> data_;
  mutable std::set<std::string> read_;
};

}  // namespace rdk
