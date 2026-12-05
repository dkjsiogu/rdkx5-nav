#include "rdk/telemetry/dashboard.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>

#include "page.hpp"
#include "rdk/common/log.hpp"

namespace rdk::telemetry {
namespace {

std::string response(const std::string& status, const std::string& type, const std::string& body) {
  return "HTTP/1.1 " + status + "\r\nContent-Type: " + type + "\r\nContent-Length: " + std::to_string(body.size()) +
         "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n" + body;
}

std::string text(const std::string& status, const std::string& body) {
  return response(status, "text/plain; charset=utf-8", body);
}

std::string quote(const std::string& s) {
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    if (static_cast<unsigned char>(c) < 0x20) {
      out += ' ';
      continue;
    }
    out += c;
  }
  return out + "\"";
}

std::string number(double v) {
  if (!std::isfinite(v)) return "0";
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.4g", v);
  return buffer;
}

std::string points(const std::vector<Eigen::Vector2d>& list, std::size_t limit) {
  std::string out = "[";
  const std::size_t step = list.size() / limit + 1;
  for (std::size_t i = 0; i < list.size(); i += step) {
    out += (i ? "," : "") + std::string("[") + number(list[i].x()) + "," + number(list[i].y()) + "]";
  }
  return out + "]";
}

std::string low_points(const std::vector<Eigen::Vector2d>& list, const std::vector<float>& freshness,
                       std::size_t limit) {
  std::string out = "[";
  const std::size_t step = list.size() / limit + 1;
  for (std::size_t i = 0; i < list.size(); i += step) {
    const double a = i < freshness.size() ? freshness[i] : 1.0;
    out += (i ? "," : "") + std::string("[") + number(list[i].x()) + "," + number(list[i].y()) + "," + number(a) + "]";
  }
  return out + "]";
}

std::string header(const std::string& request, const std::string& name) {
  std::istringstream in(request);
  std::string line;
  while (std::getline(in, line)) {
    if (line.size() > name.size() + 1 && line[name.size()] == ':') {
      bool same = true;
      for (std::size_t i = 0; i < name.size(); ++i) same = same && std::tolower(line[i]) == std::tolower(name[i]);
      if (!same) continue;
      std::string value = line.substr(name.size() + 1);
      value.erase(0, value.find_first_not_of(' '));
      value.erase(value.find_last_not_of("\r ") + 1);
      return value;
    }
  }
  return "";
}

}  // namespace

DashboardConfig load_dashboard_config(const Section& s) {
  DashboardConfig c;
  c.bind = s.str("bind", c.bind);
  c.port = s.integer("port", c.port);
  c.map_prefix = s.str("map_prefix", c.map_prefix);
  return c;
}

std::string Dashboard::state_json() const {
  const auto s = robot_.snapshot();
  std::string j = "{\"t\":" + number(s->stamp);
  j += ",\"pose\":[" + number(s->pose.x) + "," + number(s->pose.y) + "," + number(s->pose.theta) + "]";
  j += ",\"cmd\":[" + number(s->command.v) + "," + number(s->command.w) + "]";
  j += ",\"waiting\":" + quote(s->waiting);
  j += ",\"nav\":{\"state\":" + quote(nav::name(s->nav.state)) + ",\"detail\":" + quote(s->nav.detail) +
       ",\"distance\":" + number(s->nav.distance_to_goal) + "}";
  j += ",\"goal\":" + (s->goal ? "[" + number(s->goal->x) + "," + number(s->goal->y) + "]" : std::string("null"));
  j += ",\"loc\":{\"tracking\":" + std::string(s->localization.tracking ? "true" : "false") +
       ",\"score\":" + number(s->localization.score) + ",\"keyframes\":" + std::to_string(s->localization.keyframes) +
       ",\"loops\":" + std::to_string(s->localization.loops) + "}";
  j += ",\"ground\":{\"fitted\":" + std::string(s->ground.fitted ? "true" : "false") +
       ",\"mismatch\":" + std::string(s->ground.mismatch ? "true" : "false") +
       ",\"tilt\":" + number(rad2deg(s->ground.tilt)) + "}";
  j += ",\"step_ms\":" + number(s->step_ms) + ",\"devices\":[";
  const char* health[] = {"stopped", "starting", "ok", "failed"};
  for (std::size_t i = 0; i < s->devices.size(); ++i) {
    const auto& [name, status] = s->devices[i];
    j += (i ? "," : "") + std::string("[") + quote(name) + "," + quote(health[static_cast<int>(status.health)]) + "," +
         quote(status.detail) + "]";
  }
  j += "],\"path\":" + points(s->path, 300) + ",\"scan\":" + points(s->scan, 400) +
       ",\"low\":" + low_points(s->low_obstacles, s->low_freshness, 1500) + ",\"dboxes\":[";
  if (s->depth_preview) {
    const auto& boxes = s->depth_preview->boxes;
    for (std::size_t i = 0; i < boxes.size(); ++i) {
      const auto& b = boxes[i];
      j += (i ? "," : "") + std::string("[") + std::to_string(b.u0) + "," + std::to_string(b.v0) + "," +
           std::to_string(b.u1) + "," + std::to_string(b.v1) + "," + number(b.dist) + "," + number(b.height) + "," +
           (b.drop ? "1" : "0") + "]";
    }
  }
  j += "],\"auto\":{\"mode\":" + quote(runtime::name(s->explore.mode)) +
       ",\"state\":" + quote(s->explore.state) +
       ",\"frontiers\":" + std::to_string(s->explore.frontiers) +
       ",\"area\":" + number(s->explore.mapped_area) +
       ",\"zones\":" + std::to_string(s->explore.visited_zones) +
       ",\"pts\":" + points(s->explore.frontier_centers, 16) + "}}";
  return j;
}

std::string Dashboard::grid_binary() const {
  const auto s = robot_.snapshot();
  if (!s->costmap || s->costmap->empty()) return "";
  const auto& g = *s->costmap;
  std::string out = std::to_string(g.width) + " " + std::to_string(g.height) + " " + number(g.resolution) + " " +
                    number(g.origin_x) + " " + number(g.origin_y) + "\n";
  out.append(reinterpret_cast<const char*>(g.data.data()), g.data.size());
  return out;
}

std::string Dashboard::depth_binary() const {
  const auto s = robot_.snapshot();
  if (!s->depth_preview || s->depth_preview->pixels.empty()) return "";
  const auto& d = *s->depth_preview;
  std::string out = std::to_string(d.width) + " " + std::to_string(d.height) + " " + number(d.min_range) + " " +
                    number(d.max_range) + "\n";
  out.append(reinterpret_cast<const char*>(d.pixels.data()), d.pixels.size() * sizeof(std::uint16_t));
  return out;
}

std::string Dashboard::handle(const std::string& request) {
  std::istringstream first(request.substr(0, request.find('\n')));
  std::string method, target;
  first >> method >> target;
  const auto question = target.find('?');
  const std::string path = target.substr(0, question);
  std::map<std::string, double> query;
  if (question != std::string::npos) {
    std::istringstream in(target.substr(question + 1));
    std::string pair;
    while (std::getline(in, pair, '&')) {
      const auto eq = pair.find('=');
      if (eq == std::string::npos) continue;
      char* end = nullptr;
      const double v = std::strtod(pair.c_str() + eq + 1, &end);
      if (end != pair.c_str() + eq + 1 && std::isfinite(v)) query[pair.substr(0, eq)] = v;
    }
  }
  // 只监听本机时, Host 也必须是本机, 挡住 DNS 重绑定
  const std::string host = header(request, "Host");
  if (config_.bind == "127.0.0.1" && host.rfind("127.0.0.1", 0) != 0 && host.rfind("localhost", 0) != 0) {
    return text("403 Forbidden", "只接受本机访问");
  }
  if (method == "GET") {
    if (path == "/") return response("200 OK", "text/html; charset=utf-8", kPage);
    if (path == "/state") return response("200 OK", "application/json", state_json());
    if (path == "/grid") return response("200 OK", "application/octet-stream", grid_binary());
    if (path == "/depth") return response("200 OK", "application/octet-stream", depth_binary());
    return text("404 Not Found", "没有这个页面");
  }
  if (method != "POST") return text("405 Method Not Allowed", "不支持");
  if (header(request, "X-RDK") != "1") return text("403 Forbidden", "缺少 X-RDK 请求头");
  const bool has_xy = query.count("x") && query.count("y") && std::abs(query["x"]) < 1000 && std::abs(query["y"]) < 1000;
  if (path == "/goal") {
    if (!has_xy) return text("400 Bad Request", "要给 x y");
    robot_.set_goal({query["x"], query["y"], deg2rad(query["deg"])}, query.count("deg") > 0);
    return text("200 OK", "目标已下发");
  }
  if (path == "/pose") {
    if (!has_xy) return text("400 Bad Request", "要给 x y");
    robot_.set_pose({query["x"], query["y"], deg2rad(query["deg"])});
    return text("200 OK", "已设置当前位姿");
  }
  if (path == "/cancel") {
    robot_.cancel_goal();
    return text("200 OK", "已取消");
  }
  if (path == "/clear") {
    robot_.clear_obstacle_memory();
    return text("200 OK", "已清除低矮障碍记忆");
  }
  if (path == "/save") {
    robot_.request_map_save(config_.map_prefix);
    return text("200 OK", "地图保存到 " + config_.map_prefix + ".yaml");
  }
  if (path == "/explore") {
    robot_.set_auto_mode(runtime::AutoMode::Explore);
    return text("200 OK", "已启动自动探索建图");
  }
  if (path == "/patrol") {
    robot_.set_auto_mode(runtime::AutoMode::Patrol);
    return text("200 OK", "已启动活地图巡航刷新");
  }
  if (path == "/auto_off") {
    robot_.set_auto_mode(runtime::AutoMode::Off);
    return text("200 OK", "已停止自动模式");
  }
  return text("404 Not Found", "没有这个操作");
}

bool Dashboard::start() {
  if (config_.port <= 0) return true;
  listener_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listener_ < 0) return false;
  const int yes = 1;
  ::setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(static_cast<std::uint16_t>(config_.port));
  if (::inet_pton(AF_INET, config_.bind.c_str(), &address.sin_addr) != 1 ||
      ::bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0 || ::listen(listener_, 8) != 0) {
    ::close(listener_);
    listener_ = -1;
    return false;
  }
  running_ = true;
  thread_ = std::thread([this] { serve(); });
  RDK_INFO("dashboard", "监控页 http://%s:%d/", config_.bind.c_str(), config_.port);
  return true;
}

void Dashboard::serve() {
  while (running_) {
    pollfd p{listener_, POLLIN, 0};
    if (::poll(&p, 1, 200) <= 0) continue;
    const int client = ::accept(listener_, nullptr, nullptr);
    if (client < 0) continue;
    timeval timeout{1, 0};
    ::setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    ::setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    std::string request;
    char buffer[2048];
    while (request.find("\r\n\r\n") == std::string::npos && request.size() < 8192) {
      const ssize_t n = ::recv(client, buffer, sizeof(buffer), 0);
      if (n <= 0) break;
      request.append(buffer, static_cast<std::size_t>(n));
    }
    if (request.find("\r\n\r\n") != std::string::npos) {
      const std::string reply = handle(request);
      std::size_t sent = 0;
      while (sent < reply.size()) {
        const ssize_t n = ::send(client, reply.data() + sent, reply.size() - sent, MSG_NOSIGNAL);
        if (n <= 0) break;
        sent += static_cast<std::size_t>(n);
      }
    }
    ::close(client);
  }
}

void Dashboard::stop() {
  running_ = false;
  if (thread_.joinable()) thread_.join();
  if (listener_ >= 0) ::close(listener_);
  listener_ = -1;
}

}  // namespace rdk::telemetry
