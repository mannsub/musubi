#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <map>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>

namespace musubi {

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using json = nlohmann::json;

struct SemanticPose {
  double x, y, yaw;
};

class ExecutorNode : public rclcpp::Node {
public:
  explicit ExecutorNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  void on_response(const std_msgs::msg::String::SharedPtr msg);
  void execute_task_planning(const json &plan);
  void execute_param_tuning(const json &plan);
  void navigate_to(const std::string &target);
  void goal_response_cb(const GoalHandle::SharedPtr &goal_handle);
  void result_cb(const GoalHandle::WrappedResult &result);

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;

  std::map<std::string, SemanticPose> locations_;
};

} // namespace musubi