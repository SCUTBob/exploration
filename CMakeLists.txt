cmake_minimum_required(VERSION 3.8)
project(exploration)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# =========================================================
# Find dependencies
# =========================================================

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)

find_package(rclcpp REQUIRED)

find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

find_package(message_filters REQUIRED)

find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)

find_package(Eigen3 REQUIRED)

ament_auto_find_build_dependencies()

# =========================================================
# Include directories
# =========================================================

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

link_directories(
  ${PCL_LIBRARY_DIRS}
)

add_definitions(
  ${PCL_DEFINITIONS}
)

# =========================================================
# Executable
# =========================================================

add_executable(grid_map_exam_node
  src/grid_map_exam_node.cpp
  src/grid_map.cpp
  src/local_planner.cpp
  src/plan_edge_follow.cpp
)

add_executable(local_planner_exam_node
  src/local_planner_exam_node.cpp
  src/local_planner.cpp
  src/plan_edge_follow.cpp
)

add_executable(global_planner_exam_node
  src/global_planner.cpp
)


add_executable(path_follow_exam_node
  src/path_follow.cpp
)

add_executable(rolling_occupancy_grid_exam_node
  src/rolling_occupancy_grid_exam_node.cpp
  src/rolling_occupancy_grid.cpp
  src/rolling_grid.cpp
)

# =========================================================
# Dependencies
# =========================================================

ament_target_dependencies(grid_map_exam_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  message_filters
  pcl_conversions
)

ament_target_dependencies(local_planner_exam_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  message_filters
  pcl_conversions
)

ament_target_dependencies(global_planner_exam_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  message_filters
  pcl_conversions
)

ament_target_dependencies(path_follow_exam_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  message_filters
  pcl_conversions
)
ament_target_dependencies(rolling_occupancy_grid_exam_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  message_filters
  pcl_conversions
)

# =========================================================
# Link libraries
# =========================================================

target_link_libraries(grid_map_exam_node
  ${PCL_LIBRARIES}
)

target_link_libraries(local_planner_exam_node
  ${PCL_LIBRARIES}
)

target_link_libraries(global_planner_exam_node
  ${PCL_LIBRARIES}
)

target_link_libraries(path_follow_exam_node
  ${PCL_LIBRARIES}
)

target_link_libraries(rolling_occupancy_grid_exam_node
  ${PCL_LIBRARIES}
)
# =========================================================
# Install launch
# =========================================================

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

# =========================================================
# Install executable
# =========================================================

install(TARGETS
  grid_map_exam_node
  local_planner_exam_node
  global_planner_exam_node
  path_follow_exam_node
  rolling_occupancy_grid_exam_node
  DESTINATION lib/${PROJECT_NAME}/
)

# =========================================================
# Package
# =========================================================

ament_auto_package()