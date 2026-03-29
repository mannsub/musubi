#ifndef MUSUBI__DISCOVERY__TOPOLOGY_SCANNER_HPP_
#define MUSUBI__DISCOVERY__TOPOLOGY_SCANNER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>
#include <map>

namespace musubi {

namespace discovery {

struct TopicInfo {
    std::string type;
    std::vector<std::string> publishers;
    std::vector<std::string> subscribers;
    std::string category; 
};

struct ParamInfo {
    double current;
    double min_val;
    double max_val;
    std::string unit;
};

struct RobotTopology {
    std::string ros_distro;
    std::string robot_type;
    std::string scan_time;
    std::map<std::string, TopicInfo> topics;
    std::vector<std::string> nodes;
    std::map<std::string, std::map<std::string, ParamInfo>> parameters;
    std::map<std::string, std::string> actions;
    std::vector<std::string> capabilities;
};

class TopologyScanner : public rclcpp::Node {
public:
    explicit TopologyScanner();
    RobotTopology scan();
    std::string save(const std::string & path = "");

private:
    RobotTopology topology_;

    std::string run_cmd(const std::string & cmd, int timeout_sec = 10);
    void scan_topics();
    void scan_nodes();
    void scan_actions();
    void scan_nav2_params();
    void infer_capabilities();

    std::pair<std::vector<std::string>, std::vector<std::string>>
    get_pub_sub(const std::string & topic);

    std::string classify_topic(const std::string & topic);
    double get_param(const std::string & node, const std::string & param);
    std::string get_timestamp();
    std::string to_yaml();
};

} // namespace discovery
} // namespace musubi

#endif // MUSUBI__DISCOVERY__TOPOLOGY_SCANNER_HPP_