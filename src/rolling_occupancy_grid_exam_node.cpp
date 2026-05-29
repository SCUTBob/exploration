#include "rolling_occupancy_grid.h"
#include <rclcpp/executors/single_threaded_executor.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("rolling_occupancy_grid_node");

  RollingOccupancyGrid rollingoccupancygrid(node);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
