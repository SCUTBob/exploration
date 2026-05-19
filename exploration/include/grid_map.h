/**
 * @file grid_map.h
 * @author laosi
 * @brief Class that creat static map base on odom and point cloud 
 * @version 1.0
 * @date 2026-05-07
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
#include <functional>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <queue>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "grid.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#define logit(x) (log((x) / (1 - (x))))

class GridMap {
 public:
  enum { Unknown, Unoccupied, Occupied };

  explicit GridMap(rclcpp::Node::SharedPtr nh);

  void StateEstimationCallback(
      const nav_msgs::msg::Odometry::ConstSharedPtr state_estimation_msg);
  void PointCloudCallback(
      const sensor_msgs::msg::PointCloud2::ConstSharedPtr point_cloud_msg);
  void updateOccupancyCallback();
  bool isInGloMap(Eigen::Vector2d point);
  Eigen::Vector2d closetPointInMap(const Eigen::Vector2d& pt,
                                   const Eigen::Vector2d& pos);

  //物理位置与逻辑位置的映射,默认逻辑起点(0,0)对应左下角
  Eigen::Vector2d gridIndex2coordd(const Eigen::Vector2i& index);
  Eigen::Vector2d gridIndex2coordd(const int& x, const int& y);
  Eigen::Vector2i coord2gridIndex(const Eigen::Vector2d& pt);
  void setObs(const Eigen::Vector3d coord);
  void setObs(const Eigen::Vector2d coord);
  Eigen::Vector2i vectornum2gridIndex(const int& num);
  int Index2Vectornum(const int& x, const int& y);
  int Index2Vectornum(const Eigen::Vector2i& index);
  std::vector<Eigen::Vector2i> getGridsBetweenPoints2D(
      const Eigen::Vector2i& start, const Eigen::Vector2i& end);
  void updateOccupancyMap();
  void RemoveOutliers();
  void raycastProcess();
  int setCacheOccupancy(Eigen::Vector2d pos, int occ);
  void publish_gridmap();
  void visCallback();
  ~GridMap() {
    delete[] gridmap_;
    gridmap_ = nullptr;
  }

 private:
  double detection_range_;
  double grid_interval_;
  double inv_grid_interval_;

  double x_upper_ = -DBL_MAX, y_upper_ = -DBL_MAX;
  double x_lower_ = DBL_MAX, y_lower_ = DBL_MAX;
  int X_SIZE_, Y_SIZE_, XY_SIZE_;

  double global_x_upper_ = -DBL_MAX, global_y_upper_ = -DBL_MAX;
  double global_x_lower_ = DBL_MAX, global_y_lower_ = DBL_MAX;
  int GLX_SIZE_, GLY_SIZE_;
  int GLXY_SIZE_;
  Eigen::Vector2i EIXY_SIZE_;
  Eigen::Vector3i EIXYZ_SIZE_;
  uint8_t* gridmap_ = nullptr;
  std::vector<double> distance_buffer_all_;
  std::vector<double> occupancy_map_;  //占据地图，通过概率进行占据判断
  std::vector<short> count_hit_, count_hit_and_miss_;
  std::queue<Eigen::Vector2i> cache_voxel_;
  double prob_hit_log_, prob_miss_log_;
  double clamp_max_log_, clamp_min_log_;
  double unknown_flag_;
  double min_occupancy_log_;

  // String
  std::string sub_state_estimation_topic_{"/odom"};
  std::string sub_point_cloud_topic_{"/point_cloud"};
  rclcpp::Node::SharedPtr nh_;
  //ROS timer
  rclcpp::TimerBase::SharedPtr occ_timer_;
  rclcpp::TimerBase::SharedPtr vis_timer_;

  // ROS subscribers
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      state_estimation_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      point_cloud_sub_;
  //ROS publishers
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_gridmap_;

  //tf2
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  Eigen::Vector3d odom_pos_;
  Eigen::Vector2d update_odom_;
  pcl::PointCloud<pcl::PointXYZ> cloud_;

  bool occ_need_update_ = false;
  bool has_map_ = false;
  bool has_esdf_ = false;
  bool esdf_need_update_ = false;
};
