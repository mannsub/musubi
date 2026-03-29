#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>

namespace musubi {

class NlpNode : public rclcpp::Node {
public:
  explicit NlpNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_query(const std_msgs::msg::String::SharedPtr msg);
  std::string call_llama_server(const std::string & user_input);
  std::string extract_content(const std::string & json_response);

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr    pub_;

  std::string server_url_;
  std::string system_prompt_;
};

}  // namespace musubi
