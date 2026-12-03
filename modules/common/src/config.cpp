#include "rdk/common/config.hpp"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace rdk {
namespace {

std::string trim(const std::string& s) {
  const auto a = s.find_first_not_of(" \t\r\n");
  if (a == std::string::npos) return "";
  const auto b = s.find_last_not_of(" \t\r\n");
  return s.substr(a, b - a + 1);
}

std::string read_file(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw ConfigError("打不开配置文件: " + path);
  std::ostringstream out;
  out << in.rdbuf();
  return out.str();
}

std::string directory_of(const std::string& path) {
  const auto slash = path.find_last_of('/');
  return slash == std::string::npos ? "." : path.substr(0, slash);
}

double to_double(const std::string& where, const std::string& text) {
  char* end = nullptr;
  const double v = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || !trim(end).empty()) throw ConfigError(where + " 不是数字: " + text);
  return v;
}

}  // namespace

Config Config::load(const std::string& path) { return parse(read_file(path), directory_of(path)); }

Config Config::parse(const std::string& text, const std::string& directory) {
  Config c;
  c.merge(text, directory, 0);
  return c;
}

void Config::merge(const std::string& text, const std::string& directory, int depth) {
  if (depth > 8) throw ConfigError("include 嵌套太深");
  std::istringstream in(text);
  std::string line, section;
  int number = 0;
  while (std::getline(in, line)) {
    ++number;
    const auto hash = line.find('#');
    if (hash != std::string::npos) line = line.substr(0, hash);
    line = trim(line);
    if (line.empty()) continue;
    if (line.front() == '[') {
      if (line.back() != ']') throw ConfigError("第 " + std::to_string(number) + " 行: 小节名少了 ]");
      section = trim(line.substr(1, line.size() - 2));
      data_[section];
      continue;
    }
    const auto eq = line.find('=');
    if (eq == std::string::npos) throw ConfigError("第 " + std::to_string(number) + " 行: 不是 key = value");
    const std::string key = trim(line.substr(0, eq)), value = trim(line.substr(eq + 1));
    if (key == "include" && section.empty()) {
      const std::string path = value.front() == '/' ? value : directory + "/" + value;
      merge(read_file(path), directory_of(path), depth + 1);
      continue;
    }
    data_[section][key] = value;
  }
}

const std::string* Config::find(const std::string& section, const std::string& key) const {
  const auto s = data_.find(section);
  if (s == data_.end()) return nullptr;
  const auto k = s->second.find(key);
  if (k == s->second.end()) return nullptr;
  read_.insert(section + "." + key);
  return &k->second;
}

std::vector<std::string> Config::sections(const std::string& prefix) const {
  std::vector<std::string> out;
  for (const auto& [name, values] : data_) {
    if (!name.empty() && name.compare(0, prefix.size(), prefix) == 0) out.push_back(name);
  }
  return out;
}

void Config::set(const std::string& section, const std::string& key, const std::string& value) {
  data_[section][key] = value;
}

void Config::override_value(const std::string& assignment) {
  const auto eq = assignment.find('=');
  const auto dot = assignment.rfind('.', eq);
  if (eq == std::string::npos || dot == std::string::npos) {
    throw ConfigError("覆盖参数要写成 section.key=value: " + assignment);
  }
  set(trim(assignment.substr(0, dot)), trim(assignment.substr(dot + 1, eq - dot - 1)),
      trim(assignment.substr(eq + 1)));
}

std::vector<std::string> Config::unused() const {
  std::vector<std::string> out;
  for (const auto& [section, values] : data_) {
    for (const auto& [key, value] : values) {
      if (!read_.count(section + "." + key)) out.push_back(section + "." + key);
    }
  }
  return out;
}

bool Section::has(const std::string& key) const { return config_.find(name_, key) != nullptr; }

std::string Section::str(const std::string& key, const std::string& fallback) const {
  const auto* v = config_.find(name_, key);
  return v ? *v : fallback;
}

double Section::num(const std::string& key, double fallback) const {
  const auto* v = config_.find(name_, key);
  return v ? to_double(name_ + "." + key, *v) : fallback;
}

int Section::integer(const std::string& key, int fallback) const {
  return static_cast<int>(num(key, fallback));
}

bool Section::flag(const std::string& key, bool fallback) const {
  const auto* v = config_.find(name_, key);
  if (!v) return fallback;
  if (*v == "true" || *v == "1" || *v == "yes") return true;
  if (*v == "false" || *v == "0" || *v == "no") return false;
  throw ConfigError(name_ + "." + key + " 要写 true / false: " + *v);
}

std::vector<double> Section::list(const std::string& key, const std::vector<double>& fallback) const {
  const auto* v = config_.find(name_, key);
  if (!v) return fallback;
  std::istringstream in(*v);
  std::vector<double> out;
  std::string item;
  while (in >> item) out.push_back(to_double(name_ + "." + key, item));
  return out;
}

}  // namespace rdk
