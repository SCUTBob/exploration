#include "local_planner.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("grid_map_node");

  LocalPlanner localplanner(node);

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}