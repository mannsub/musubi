#include "musubi/executor/executor_node.hpp"

namespace musubi {

ExecutorNode::ExecutorNode(const rclcpp::NodeOptions &options)
    : Node("musubi_executor", options) {
  // 시맨틱 위치 등록
  locations_["kitchen"] = {1.2, 0.8, 0.0};
  locations_["table_a"] = {3.1, 1.5, 0.0};
  locations_["table_b"] = {3.1, -1.5, 0.0};
  locations_["fridge"] = {0.5, 2.3, 0.0};
  locations_["shelf"] = {4.0, 0.8, 0.0};
  locations_["entrance"] = {0.0, 0.0, 0.0};
  locations_["living"] = {2.5, -0.5, 0.0};

  sub_ = this->create_subscription<std_msgs::msg::String>(
      "/musubi/response", 10,
      std::bind(&ExecutorNode::on_response, this, std::placeholders::_1));

  status_pub_ =
      this->create_publisher<std_msgs::msg::String>("/musubi/status", 10);

  nav_client_ =
      rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

  RCLCPP_INFO(this->get_logger(), "MUSUBI Executor node started.");
}

void ExecutorNode::on_response(const std_msgs::msg::String::SharedPtr msg) {
  RCLCPP_INFO(this->get_logger(), "Plan received: %s", msg->data.c_str());
  try {
    json plan = json::parse(msg->data);
    std::string type = plan["type"].get<std::string>();

    if (type == "task_planning") {
      execute_task_planning(plan);
    } else if (type == "param_tuning") {
      execute_param_tuning(plan);
    } else if (type == "diagnostic") {
      RCLCPP_WARN(this->get_logger(), "Diagnostic: %s",
                  plan.value("symptom", "unknown").c_str());
    } else if (type == "error") {
      RCLCPP_ERROR(this->get_logger(), "Error: %s",
                   plan.value("reason", "unknown").c_str());
    }
  } catch (const std::exception &e) {
    RCLCPP_ERROR(this->get_logger(), "Plan parse error: %s", e.what());
  }
}

void ExecutorNode::execute_task_planning(const json &plan) {
  std::string intent = plan.value("intent", "");

  if (intent == "navigation") {
    // steps 배열이 있으면 steps[0]에서, 없으면 최상위 target에서
    std::string target;
    if (plan.contains("steps") && plan["steps"].is_array()) {
      target = plan["steps"][0]["target"].get<std::string>();
    } else if (plan.contains("target")) {
      target = plan["target"].get<std::string>();
    } else {
      RCLCPP_ERROR(this->get_logger(), "No target found in plan");
      return;
    }
    navigate_to(target);
  } else if (intent == "pick_and_place" || intent == "composite") {
    if (!plan.contains("steps")) {
      RCLCPP_ERROR(this->get_logger(), "No steps found in plan");
      return;
    }
    for (const auto &step : plan["steps"]) {
      std::string action = step["action"].get<std::string>();
      std::string target = step["target"].get<std::string>();
      if (action == "navigate") {
        navigate_to(target);
      } else {
        RCLCPP_INFO(this->get_logger(), "Step: %s %s (not yet implemented)",
                    action.c_str(), target.c_str());
      }
    }
  }
}

void ExecutorNode::execute_param_tuning(const json &plan) {
  for (const auto &change : plan["param_changes"]) {
    std::string node = change["node"].get<std::string>();
    std::string param = change["param"].get<std::string>();
    double new_val = change["new_value"].get<double>();

    std::string cmd =
        "ros2 param set " + node + " " + param + " " + std::to_string(new_val);
    RCLCPP_INFO(this->get_logger(), "Executing: %s", cmd.c_str());
    std::system(cmd.c_str());
  }
}

void ExecutorNode::navigate_to(const std::string &target) {
  auto it = locations_.find(target);
  if (it == locations_.end()) {
    RCLCPP_ERROR(this->get_logger(), "Unknown location: %s", target.c_str());
    return;
  }

  if (!nav_client_->wait_for_action_server(std::chrono::seconds(3))) {
    RCLCPP_ERROR(this->get_logger(), "NavigateToPose server not available");
    return;
  }

  auto goal = NavigateToPose::Goal();
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = this->now();
  goal.pose.pose.position.x = it->second.x;
  goal.pose.pose.position.y = it->second.y;
  goal.pose.pose.orientation.w = 1.0;

  RCLCPP_INFO(this->get_logger(), "Navigating to %s (%.2f, %.2f)",
              target.c_str(), it->second.x, it->second.y);

  auto send_goal_options =
      rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

  send_goal_options.goal_response_callback =
      std::bind(&ExecutorNode::goal_response_cb, this, std::placeholders::_1);

  send_goal_options.result_callback =
      std::bind(&ExecutorNode::result_cb, this, std::placeholders::_1);

  nav_client_->async_send_goal(goal, send_goal_options);
}

void ExecutorNode::goal_response_cb(const GoalHandle::SharedPtr &goal_handle) {
  if (!goal_handle) {
    RCLCPP_ERROR(this->get_logger(), "Goal rejected by Nav2");
  } else {
    RCLCPP_INFO(this->get_logger(), "Goal accepted by Nav2");
  }
}

void ExecutorNode::result_cb(const GoalHandle::WrappedResult &result) {
  auto out = std_msgs::msg::String();
  switch (result.code) {
  case rclcpp_action::ResultCode::SUCCEEDED:
    RCLCPP_INFO(this->get_logger(), "Navigation succeeded");
    out.data = "{\"status\": \"succeeded\"}";
    break;
  case rclcpp_action::ResultCode::ABORTED:
    RCLCPP_ERROR(this->get_logger(), "Navigation aborted");
    out.data = "{\"status\": \"aborted\"}";
    break;
  case rclcpp_action::ResultCode::CANCELED:
    RCLCPP_WARN(this->get_logger(), "Navigation canceled");
    out.data = "{\"status\": \"canceled\"}";
    break;
  default:
    out.data = "{\"status\": \"unknown\"}";
    break;
  }
  status_pub_->publish(out);
}

} // namespace musubi