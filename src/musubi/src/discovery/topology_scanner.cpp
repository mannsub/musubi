#include "musubi/discovery/topology_scanner.hpp"

#include <array>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <iostream>
#include <regex>
#include <set>
#include <sstream>

namespace musubi {
namespace discovery {

TopologyScanner::TopologyScanner() : Node("musubi_scanner") {
  topology_.ros_distro = "humble";
  topology_.robot_type = "unknown";
}

std::string TopologyScanner::run_cmd(const std::string &cmd, int timeout_sec) {
  std::string full =
      "timeout " + std::to_string(timeout_sec) + " " + cmd + " 2>/dev/null";
  std::array<char, 256> buf;
  std::string result;
  std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(full.c_str(), "r"),
                                                pclose);
  if (!pipe)
    return "";
  while (fgets(buf.data(), buf.size(), pipe.get()))
    result += buf.data();
  if (!result.empty() && result.back() == '\n')
    result.pop_back();
  return result;
}

std::string TopologyScanner::get_timestamp() {
  std::time_t now = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", std::localtime(&now));
  return std::string(buf);
}

std::string TopologyScanner::classify_topic(const std::string &topic) {
  std::string t = topic;
  std::transform(t.begin(), t.end(), t.begin(), ::tolower);

  const std::vector<std::pair<std::vector<std::string>, std::string>> rules = {
      {{"cmd_vel", "odom", "path", "goal_pose", "costmap"}, "navigation"},
      {{"scan", "lidar", "camera", "depth", "image", "imu"}, "sensor"},
      {{"joint_state", "joint_command", "gripper", "arm", "hand"},
       "manipulation"},
      {{"battery", "diagnostics", "status"}, "status"},
      {{"map", "slam", "occupancy"}, "mapping"},
  };

  for (const auto &[keywords, category] : rules) {
    for (const auto &kw : keywords) {
      if (t.find(kw) != std::string::npos)
        return category;
    }
  }
  return "general";
}

std::pair<std::vector<std::string>, std::vector<std::string>>
TopologyScanner::get_pub_sub(const std::string &topic) {
  std::vector<std::string> pubs, subs;
  std::string out = run_cmd("ros2 topic info -v " + topic, 5);
  std::istringstream ss(out);
  std::string line;
  std::string current_node;
  std::string endpoint_type;

  while (std::getline(ss, line)) {
    // 앞뒤 공백 제거
    std::string trimmed = line;
    trimmed.erase(0, trimmed.find_first_not_of(" \t"));
    trimmed.erase(trimmed.find_last_not_of(" \t\r\n") + 1);

    if (trimmed.find("Node name:") != std::string::npos) {
      current_node = trimmed.substr(trimmed.find("Node name:") + 10);
      current_node.erase(0, current_node.find_first_not_of(" \t"));
      current_node.erase(current_node.find_last_not_of(" \t\r\n") + 1);
    } else if (trimmed.find("Endpoint type:") != std::string::npos) {
      endpoint_type = trimmed.substr(trimmed.find("Endpoint type:") + 14);
      endpoint_type.erase(0, endpoint_type.find_first_not_of(" \t"));
      endpoint_type.erase(endpoint_type.find_last_not_of(" \t\r\n") + 1);
      // Node name + Endpoint type 둘 다 확인된 시점에 저장
      if (!current_node.empty()) {
        if (endpoint_type == "PUBLISHER") {
          // 중복 제거
          if (std::find(pubs.begin(), pubs.end(), current_node) == pubs.end()) {
            pubs.push_back(current_node);
          }
        } else if (endpoint_type == "SUBSCRIPTION") {
          if (std::find(subs.begin(), subs.end(), current_node) == subs.end()) {
            subs.push_back(current_node);
          }
        }
        current_node.clear();
        endpoint_type.clear();
      }
    }
  }
  return {pubs, subs};
}

void TopologyScanner::scan_topics() {
  std::string out = run_cmd("ros2 topic list -t");
  std::istringstream ss(out);
  std::string line;
  std::regex re(R"(^(\S+)\s+\[(.+)\]$)");

  while (std::getline(ss, line)) {
    std::smatch m;
    if (!std::regex_match(line, m, re))
      continue;
    std::string topic = m[1], msg_type = m[2];
    auto [pubs, subs] = get_pub_sub(topic);
    topology_.topics[topic] = {msg_type, pubs, subs, classify_topic(topic)};
  }
}

void TopologyScanner::scan_nodes() {
  std::string out = run_cmd("ros2 node list");
  std::istringstream ss(out);
  std::string line;
  while (std::getline(ss, line)) {
    if (!line.empty())
      topology_.nodes.push_back(line);
  }
}

void TopologyScanner::scan_actions() {
  std::string out = run_cmd("ros2 action list -t");
  std::istringstream ss(out);
  std::string line;
  std::regex re(R"(^(\S+)\s+\[(.+)\]$)");
  while (std::getline(ss, line)) {
    std::smatch m;
    if (std::regex_match(line, m, re))
      topology_.actions[m[1]] = m[2];
  }
}

double TopologyScanner::get_param(const std::string &node,
                                  const std::string &param) {
  std::string out = run_cmd("ros2 param get " + node + " " + param, 5);
  std::regex re(R"((?:value is|is:)\s*([\d.\-]+))");
  std::smatch m;
  if (std::regex_search(out, m, re))
    return std::stod(m[1]);
  return std::numeric_limits<double>::quiet_NaN();
}

void TopologyScanner::scan_nav2_params() {
  using ParamDef =
      std::map<std::string, std::tuple<double, double, std::string>>;
  const std::map<std::string, ParamDef> nav2_defs = {
      {"/controller_server",
       {
           {"FollowPath.max_vel_x", {0.05, 1.5, "m/s"}},
           {"FollowPath.min_vel_x", {-0.5, 0.0, "m/s"}},
           {"FollowPath.max_vel_theta", {0.1, 2.0, "rad/s"}},
           {"FollowPath.xy_goal_tolerance", {0.05, 1.0, "m"}},
       }},
      {"/planner_server",
       {
           {"GridBased.tolerance", {0.1, 2.0, "m"}},
       }},
      {"/amcl",
       {
           {"min_particles", {100, 5000, "count"}},
           {"max_particles", {500, 10000, "count"}},
           {"update_min_d", {0.1, 1.0, "m"}},
       }},
      {"/slam_toolbox",
       {
           {"resolution", {0.01, 0.1, "m"}},
           {"max_laser_range", {5.0, 30.0, "m"}},
       }},
  };

  for (const auto &[node_name, params] : nav2_defs) {
    bool node_active = false;
    for (const auto &n : topology_.nodes) {
      if (n == node_name) {
        node_active = true;
        break;
      }
    }
    if (!node_active)
      continue;

    for (const auto &[param_name, bounds] : params) {
      double val = get_param(node_name, param_name);
      if (!std::isnan(val)) {
        auto [mn, mx, unit] = bounds;
        topology_.parameters[node_name][param_name] = {val, mn, mx, unit};
      }
    }
  }
}

void TopologyScanner::infer_capabilities() {
  std::vector<std::string> caps;
  std::set<std::string> cats;
  for (const auto &[_, info] : topology_.topics)
    cats.insert(info.category);

  if (cats.count("navigation"))
    caps.push_back("navigation");
  if (cats.count("mapping"))
    caps.push_back("slam_mapping");
  if (cats.count("manipulation"))
    caps.push_back("manipulation");
  if (cats.count("sensor"))
    caps.push_back("sensor_perception");
  if (topology_.actions.count("/navigate_to_pose"))
    caps.push_back("nav2_autonomy");

  for (const auto &[t, _] : topology_.topics) {
    if (t.find("pick") != std::string::npos ||
        t.find("grasp") != std::string::npos) {
      caps.push_back("pick_and_place");
      break;
    }
  }

  std::string all_names;
  for (const auto &n : topology_.nodes)
    all_names += n + " ";
  for (const auto &[t, _] : topology_.topics)
    all_names += t + " ";
  std::transform(all_names.begin(), all_names.end(), all_names.begin(),
                 ::tolower);

  const std::vector<std::pair<std::string, std::vector<std::string>>>
      robot_indicators = {
          {"unitree_g1", {"g1", "unitree", "inspire"}},
          {"turtlebot3", {"turtlebot3", "burger", "waffle"}},
          {"spot", {"spot", "boston"}},
          {"fetch", {"fetch", "freight"}},
      };
  for (const auto &[robot, keywords] : robot_indicators) {
    for (const auto &kw : keywords) {
      if (all_names.find(kw) != std::string::npos) {
        topology_.robot_type = robot;
        goto done;
      }
    }
  }
done:
  topology_.capabilities = caps;
}

std::string TopologyScanner::to_yaml() {
  std::ostringstream ss;
  ss << "ros_distro: " << topology_.ros_distro << "\n";
  ss << "robot_type: " << topology_.robot_type << "\n";
  ss << "scan_time: " << topology_.scan_time << "\n";

  ss << "capabilities:\n";
  for (const auto &c : topology_.capabilities)
    ss << "  - " << c << "\n";

  ss << "topics:\n";
  for (const auto &[name, info] : topology_.topics) {
    ss << "  " << name << ":\n";
    ss << "    type: " << info.type << "\n";
    ss << "    category: " << info.category << "\n";
    ss << "    publishers:\n";
    for (const auto &p : info.publishers)
      ss << "      - " << p << "\n";
    ss << "    subscribers:\n";
    for (const auto &s : info.subscribers)
      ss << "      - " << s << "\n";
  }

  ss << "nodes:\n";
  for (const auto &n : topology_.nodes)
    ss << "  - " << n << "\n";

  ss << "actions:\n";
  for (const auto &[name, type] : topology_.actions) {
    ss << "  " << name << ": " << type << "\n";
  }

  ss << "parameters:\n";
  for (const auto &[node, params] : topology_.parameters) {
    ss << "  " << node << ":\n";
    for (const auto &[pname, pinfo] : params) {
      ss << "    " << pname << ":\n";
      ss << "      current: " << pinfo.current << "\n";
      ss << "      min: " << pinfo.min_val << "\n";
      ss << "      max: " << pinfo.max_val << "\n";
      ss << "      unit: " << pinfo.unit << "\n";
    }
  }

  ss << "semantic_locations: {}\n";
  ss << "known_objects: []\n";
  ss << "safety:\n";
  ss << "  max_speed: 0.5\n";
  ss << "  workspace_bounds:\n";
  ss << "    x: [-10, 10]\n";
  ss << "    y: [-10, 10]\n";
  ss << "  forbidden_zones: []\n";

  return ss.str();
}

std::string TopologyScanner::save(const std::string &path) {
  std::string out_path =
      path.empty() ? std::string(getenv("HOME")) + "/.musubi/robot.yaml" : path;

  std::string dir = out_path.substr(0, out_path.rfind('/'));
  system(("mkdir -p " + dir).c_str());

  std::ofstream f(out_path);
  f << to_yaml();
  f.close();

  RCLCPP_INFO(this->get_logger(), "MUSUBI: robot.yaml saved → %s",
              out_path.c_str());
  return out_path;
}

RobotTopology TopologyScanner::scan() {
  RCLCPP_INFO(this->get_logger(), "MUSUBI: Starting topology scan...");
  scan_topics();
  scan_nodes();
  scan_actions();
  scan_nav2_params();
  infer_capabilities();
  topology_.scan_time = get_timestamp();
  RCLCPP_INFO(this->get_logger(),
              "MUSUBI: Scan complete. Topics: %zu, Nodes: %zu, Caps: %zu",
              topology_.topics.size(), topology_.nodes.size(),
              topology_.capabilities.size());
  return topology_;
}

} // namespace discovery
} // namespace musubi