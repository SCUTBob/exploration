/**
 * @file local_planner.h
 * @author laosi
 * @brief Class that creat local planner
 * @version 1.0
 * @date 2026-05-15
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
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <queue>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "edge_follow_context.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "grid.h"
#include "plan_edge_follow.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "std_msgs/msg/int8.hpp"
#include <random>
/*
    1. 订阅点云信息并做过滤
    2. 订阅odom信息
    3. 订阅目标点信息
*/

class LocalPlanner {
 public:
  explicit LocalPlanner(rclcpp::Node::SharedPtr nh);

  void StateEstimationCallback(
      const nav_msgs::msg::Odometry::ConstSharedPtr state_estimation_msg);
  void PointCloudCallback(
      const sensor_msgs::msg::PointCloud2::ConstSharedPtr point_cloud_msg);

  void GlobalPlanCallback(const nav_msgs::msg::Path::ConstSharedPtr path_msgs);
  void StaticgoalHandler(const geometry_msgs::msg::PoseStamped::ConstSharedPtr goal);

  void pub_local_path();
  void plan();
  void pub_path();
  void pub_path(Eigen::Vector3d local_odom_pos);

  void pub_obs();
  void pub_obs(const std::vector<PointXYI>& point_cloud_);
  void pub_res(Eigen::Vector3d local_odom_pos);
  void pub_odom_res(Eigen::Vector3d local_odom_pos);
  void pub_goal();
  void pub_stop();

  ~LocalPlanner() = default;

 private:
  std::mutex point_cloud_mutex_;
  EdgeFollowContext context_data_;

  // String
  std::string sub_state_estimation_topic_{"/odom"};
  std::string sub_point_cloud_topic_{"/local_map"};//point_cloud
  rclcpp::Node::SharedPtr nh_;
  //ROS timer
  rclcpp::TimerBase::SharedPtr planner_timer_;
  rclcpp::TimerBase::SharedPtr vis_timer_;

  // ROS subscribers
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      state_estimation_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      point_cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr gloabl_path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr static_goal_sub_;
  
  //ROS publishers
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_path_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_res_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_obs_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_goal_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_local_path_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_odom_path_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_static_goal_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr pub_stop_signal_;

  //tf2
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  Eigen::Vector3d odom_pos_;
  pcl::PointCloud<pcl::PointXYZ> cloud_;
  bool has_cloud_;
  float test_center_y_{-1.0f};  // 用于测试的center_y，从-1.0到1.0
  nav_msgs::msg::Path global_path_;
  bool has_global_path_{false};
  std::mutex odom_mutex_;
  float end_x_;
  float end_y_;
};
