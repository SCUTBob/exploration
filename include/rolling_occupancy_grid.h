/**
 * @file rolling_occupancy_grid.h
 * @author laosi
 * @brief Class that implements a 3D rolling ocuupancy grid
 * @version 1.0
 * @date 2026-05-28
 */
#pragma once
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/time_synchronizer.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/transform_datatypes.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/transform_listener.h>
#include <chrono>
#include <eigen3/Eigen/Dense>
#include <functional>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <queue>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "data_type.hpp"
#include "edge_follow_context.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "grid.h"
#include "plan_edge_follow.hpp"
#include "rolling_grid.h"
#include "std_msgs/msg/int8.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
class RollingOccupancyGrid {
 public:
  explicit RollingOccupancyGrid(rclcpp::Node::SharedPtr nh);
  ~RollingOccupancyGrid();
  void GetVisualizationCloud(pcl::PointCloud<pcl::PointXYZI>::Ptr& vis_cloud);

 private:
  enum CellState : int {
    UNKNOWN = 0,
    OCCUPIED = 1,
    FREE = 2,
    NOT_FRONTIER = 3
  };
  bool initialized_;
  int dimension_;
  Eigen::Vector3d range_;
  Eigen::Vector3i grid_size_;
  Eigen::Vector3d rollover_range_;
  Eigen::Vector3i rollover_step_size_;
  Eigen::Vector3d resolution_;
  Eigen::Vector3d origin_;
  Eigen::Vector3d robot_position_;
  std::shared_ptr<RollingGrid> rolling_grid_;
  std::shared_ptr<grid_ns::Grid<CellState>> occupancy_array_;
  std::vector<int> updated_grid_indices_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr vis_cloud_;
  std::string sub_state_estimation_topic_{"/odom"};
  std::string sub_point_cloud_topic_{"/point_cloud"};
  bool has_cloud_{false};
  bool has_pos_{false};
  pcl::PointCloud<pcl::PointXYZI>::Ptr occupancy_cloud_;

  // Internal state
  std::mutex point_cloud_mutex_;
  Eigen::Vector3d odom_pos_;
  pcl::PointCloud<pcl::PointXYZ> cloud_;

  /*----------------------ROS---------------------------*/
  rclcpp::Node::SharedPtr nh_;
  // ROS subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      point_cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      state_estimation_sub_;
  //ROS publishers
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_local_map_;
  //tf2
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  /*----------------------Private methods---------------------------*/
  void PointCloudCallback(
      const sensor_msgs::msg::PointCloud2::ConstSharedPtr point_cloud_msg);
  void StateEstimationCallback(
      const nav_msgs::msg::Odometry::ConstSharedPtr state_estimation_msg);
  bool UpdateRobotPosition(const Eigen::Vector3d& robot_position);
  void UpdateOccupancy(const pcl::PointCloud<pcl::PointXYZ>& cloud);
  void RayTrace(const Eigen::Vector3d& origin, const Eigen::Vector3d& range);
  void RayTraceHelper(const Eigen::Vector3i& start_sub,
                      const Eigen::Vector3i& end_sub,
                      std::vector<Eigen::Vector3i>& cells);
  void pub_rolling_grid();
  void UniquifyIntVector(std::vector<int>& list) {
    std::sort(list.begin(), list.end());
    std::vector<int>::iterator it;
    it = std::unique(list.begin(), list.end());
    list.resize(std::distance(list.begin(), it));
  }
  int signum(int x) { return x == 0 ? 0 : x < 0 ? -1 : 1; }

  double mod(double value, double modulus) {
    return fmod(fmod(value, modulus) + modulus, modulus);
  }

  double intbound(double s, double ds) {
    // Find the smallest positive t such that s+t*ds is an integer.
    if (ds < 0) {
      return intbound(-s, -ds);
    } else {
      s = mod(s, 1);
      // problem is now s+t*ds = 1
      return (1 - s) / ds;
    }
  }
};
