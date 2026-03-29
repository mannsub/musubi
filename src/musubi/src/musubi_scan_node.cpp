#include "musubi/discovery/topology_scanner.hpp"
#include <iostream>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto scanner = std::make_shared<musubi::discovery::TopologyScanner>();
  auto topology = scanner->scan();
  auto path = scanner->save();

  std::cout << "\n========== MUSUBI Topology Scan ==========\n";
  std::cout << "  Robot type   : " << topology.robot_type << "\n";
  std::cout << "  Topics       : " << topology.topics.size() << "\n";
  std::cout << "  Nodes        : " << topology.nodes.size() << "\n";
  std::cout << "  Actions      : " << topology.actions.size() << "\n";
  std::cout << "  Capabilities : ";
  for (const auto &c : topology.capabilities)
    std::cout << c << " ";
  std::cout << "\n";
  std::cout << "  Saved to     : " << path << "\n";
  std::cout << "==========================================\n\n";

  rclcpp::shutdown();
  return 0;
}