#include "musubi/core/nlp_node.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<musubi::NlpNode>());
  rclcpp::shutdown();
  return 0;
}