#include "local_planner.h"
#include <pcl/conversions.h>
#include <cmath>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
LocalPlanner::LocalPlanner(rclcpp::Node::SharedPtr nh) {
  nh_ = nh;

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(nh_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  pub_path_ =
      nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/free_path", 1);
  pub_obs_ = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/obs", 1);
  pub_res_ = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/res", 1);
  pub_odom_path_ = nh_->create_publisher<nav_msgs::msg::Path>("/odom_local_path", 1);
  pub_local_path_ = nh_->create_publisher<nav_msgs::msg::Path>("/local_path", 1);
  pub_goal_ = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/goal", 1);
  pub_static_goal_ = nh_->create_publisher<geometry_msgs::msg::PointStamped>("/goal_point", 1);
  pub_stop_signal_ = nh_->create_publisher<std_msgs::msg::Int8>("/stop",1);
  state_estimation_sub_ = nh_->create_subscription<nav_msgs::msg::Odometry>(
      sub_state_estimation_topic_, 5,
      std::bind(&LocalPlanner::StateEstimationCallback, this,
                std::placeholders::_1));
  point_cloud_sub_ = nh_->create_subscription<sensor_msgs::msg::PointCloud2>(
      sub_point_cloud_topic_, 1,
      std::bind(&LocalPlanner::PointCloudCallback, this,
                std::placeholders::_1));

  planner_timer_ = nh_->create_wall_timer(std::chrono::milliseconds(100),
                                          std::bind(&LocalPlanner::plan, this));
  // vis_timer_ = nh_->create_wall_timer(std::chrono::milliseconds(45),
  //                                     std::bind(&LocalPlanner::pub_obs, this));
  static_goal_sub_ = nh_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/goal_pose", 1,
    std::bind(&LocalPlanner::StaticgoalHandler, this,
              std::placeholders::_1));

  gloabl_path_sub_ = nh_->create_subscription<nav_msgs::msg::Path>(
      "/global_plan", 5,
      std::bind(&LocalPlanner::GlobalPlanCallback, this,
                std::placeholders::_1));

  context_data_ = EdgeFollowContext();

  if (!context_data_.plan_edge_follow_params) {
    context_data_.plan_edge_follow_params =
        std::make_shared<PlanEdgeFollowParams>();
  }
  if (!context_data_.plan_edge_follow_params) {
    std::cerr << "plan_edge_follow_params is null" << std::endl;
  }

  /*读取文件*/
  Readstart_paths(context_data_);
  ReadPaths(context_data_);
  ReadPathList(context_data_);
  ReadCorrespondences(context_data_);

  RCLCPP_WARN(nh_->get_logger(), "LocalPlanner init finish!");
}

void LocalPlanner::StateEstimationCallback(
    const nav_msgs::msg::Odometry::ConstSharedPtr state_estimation_msg) {

    odom_pos_.head(2) =
        Eigen::Vector2d(state_estimation_msg->pose.pose.position.x,
                        state_estimation_msg->pose.pose.position.y);
    double roll, pitch, yaw;
    geometry_msgs::msg::Quaternion geo_quat =
        state_estimation_msg->pose.pose.orientation;
    tf2::Matrix3x3(
        tf2::Quaternion(geo_quat.x, geo_quat.y, geo_quat.z, geo_quat.w))
        .getRPY(roll, pitch, yaw);
    odom_pos_[2] = yaw;
  RCLCPP_WARN_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 10000,
                       "get odom x:{%f}, y:{%f}",
                       state_estimation_msg->pose.pose.position.x,
                       state_estimation_msg->pose.pose.position.y);
}
//raw point cloud
#if 0
void LocalPlanner::PointCloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr point_cloud_msg) {
  geometry_msgs::msg::TransformStamped transform_stamped;
  try {
    transform_stamped = tf_buffer_->lookupTransform(
        "base_link", point_cloud_msg->header.frame_id, point_cloud_msg->header.stamp,
        rclcpp::Duration::from_seconds(0.1));
  } catch (const tf2::TransformException& ex) {
    RCLCPP_WARN(nh_->get_logger(), "%s", ex.what());
    return;
  }

  // Perform coordinate transformation
  sensor_msgs::msg::PointCloud2 transformed_cloud;
  tf2::doTransform(*point_cloud_msg, transformed_cloud, transform_stamped);

  // Convert to PCL format,已经转换到车体坐标系
  pcl::fromROSMsg(transformed_cloud, cloud_);
  std::lock_guard<std::mutex> lock(point_cloud_mutex_);
  auto& point_cloud_ = context_data_.plan_edge_follow_params->point_cloud_;
  point_cloud_.clear();  // 清除之前的障碍物点
  for (const auto& point : cloud_) {
    if (point.z >= 0.5f) {
      PointXYI filtered_point;
      filtered_point.x = point.x;
      filtered_point.y = point.y;
      filtered_point.intensity = point.z;
      point_cloud_.push_back(filtered_point);
    }
  }
  // std::cout << "point_cloud size:" << point_cloud_.size() << std::endl;
  has_cloud_ = true;
}
#else
//local map
void LocalPlanner::PointCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr point_cloud_msg) {
  auto odom = odom_pos_;
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
pcl::fromROSMsg(*point_cloud_msg, cloud);
std::lock_guard<std::mutex> lock(point_cloud_mutex_);
auto& point_cloud_ = context_data_.plan_edge_follow_params->point_cloud_;
point_cloud_.clear();  // 清除之前的障碍物点
for (const auto& point : cloud) {
  float dx = point.x - odom[0];
  float dy = point.y - odom[1];
  float r_x =  dx * cos(odom[2]) + dy * sin(odom[2]);
  float r_y = -dx * sin(odom[2]) + dy * cos(odom[2]);
  float dis = hypot(r_x,r_y);
  if (dis<= 3.5 && point.r == 255) {
    PointXYI filtered_point;
    filtered_point.x = r_x;
    filtered_point.y = r_y;
    filtered_point.intensity = 1.0;
    point_cloud_.push_back(filtered_point);
  }
}
has_cloud_ = true;
pub_obs(point_cloud_);
}
#endif

void LocalPlanner::GlobalPlanCallback(
    const nav_msgs::msg::Path::ConstSharedPtr path_msgs) {
    if (has_global_path_)
    {
      return;
    }
  auto& context_data = context_data_;
  global_path_.header.stamp = nh_->get_clock()->now();
  global_path_.header.frame_id = "odom";
  int pose_size = path_msgs->poses.size();
  for (int i = 0; i < pose_size; i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = path_msgs->header.stamp;
    pose.header.frame_id = "odom";
    pose.pose.position.x = path_msgs->poses[i].pose.position.x;
    pose.pose.position.y = path_msgs->poses[i].pose.position.y;
    pose.pose.position.z = path_msgs->poses[i].pose.position.z;
    pose.pose.orientation.w = path_msgs->poses[i].pose.orientation.w;
    pose.pose.orientation.x = path_msgs->poses[i].pose.orientation.x;
    pose.pose.orientation.y = path_msgs->poses[i].pose.orientation.y;
    pose.pose.orientation.z = path_msgs->poses[i].pose.orientation.z;
    global_path_.poses.push_back(pose);

    float yaw = std::atan2(
        2.0 * (pose.pose.orientation.w * pose.pose.orientation.z +
               pose.pose.orientation.x * pose.pose.orientation.y),
        1.0 - 2.0 * (pose.pose.orientation.y * pose.pose.orientation.y +
                     pose.pose.orientation.z * pose.pose.orientation.z));
    PointXYYAW pose2(pose.pose.position.x, pose.pose.position.y, yaw);
    context_data.global_path.push_back(pose2);
  }
  end_x_ = context_data.global_path.back().x;
  end_y_ = context_data.global_path.back().y;

  has_global_path_ = true;
}

void LocalPlanner::plan() {
  if (!context_data_.edge_follow_finish && has_global_path_ && has_cloud_) {
    has_cloud_ = false;
    Eigen::Vector3d local_odom_pos;
    {
      std::lock_guard<std::mutex> lock_odom(odom_mutex_);
      local_odom_pos = odom_pos_;
    }
    GoalHandler(context_data_, local_odom_pos);
    pub_goal();
    {
      std::lock_guard<std::mutex> lock(point_cloud_mutex_);
      // PathSelection(context_data_);
      PathSelection(context_data_,local_odom_pos);
    }
    if (hypot(end_x_ - local_odom_pos[0],end_y_ - local_odom_pos[1])<0.1)
    {
      pub_stop();
    }
    // pub_path();
    // pub_res(local_odom_pos);
    pub_odom_res(local_odom_pos);
    pub_path(local_odom_pos);
    pub_local_path();
    
  }
}


void LocalPlanner::StaticgoalHandler(const geometry_msgs::msg::PoseStamped::ConstSharedPtr goal)
{
  context_data_.plan_edge_follow_params->static_goal_x_ = goal->pose.position.x;
  context_data_.plan_edge_follow_params->static_goal_y_ = goal->pose.position.y;
  std::cout<<"get stateic pose"<<goal->pose.position.x<<" "<<goal->pose.position.y<<std::endl;
  has_global_path_ = true;
}


#if 0
void LocalPlanner::pub_path() {
  int path_num = context_data_.plan_edge_follow_params->path_num_;
  auto& paths = context_data_.plan_edge_follow_params->paths_;
  auto path_scale = context_data_.plan_edge_follow_params->path_scale_;
  auto& clear_path_list = context_data_.plan_edge_follow_params->clear_path_list_;
  auto point_per_path_thre = context_data_.plan_edge_follow_params->point_per_path_thre_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr freePaths(
      new pcl::PointCloud<pcl::PointXYZI>());
  freePaths->clear();
  for (int i = 0; i < 5 * path_num; i++) {
    int rotDir = int(i / path_num);
    float rotAng = (10.0 * rotDir - 20.0) * M_PI / 180;
    if (clear_path_list[i] < point_per_path_thre) {
      int free_path_length = paths[i % path_num].size();
      for (int j = 0; j < free_path_length; j++) {
        auto point = paths[i % path_num][j];
        float x = point.x;
        float y = point.y;
        point.x = path_scale * (cos(rotAng) * x - sin(rotAng) * y);
        point.y = path_scale * (sin(rotAng) * x + cos(rotAng) * y);

        pcl::PointXYZI freepoint(point.x, point.y, 0.0, 1.0);
        freePaths->push_back(freepoint);
      }
    }
  }

  sensor_msgs::msg::PointCloud2 freePaths2;
  pcl::toROSMsg(*freePaths, freePaths2);
  freePaths2.header.stamp = nh_->get_clock()->now();
  freePaths2.header.frame_id = "odom";
  pub_path_->publish(freePaths2);
  //   RCLCPP_WARN(nh_->get_logger(), "pub path! size:");
}
#endif
void LocalPlanner::pub_path() {
  int path_num = context_data_.plan_edge_follow_params->path_num_;
  auto& paths = context_data_.plan_edge_follow_params->paths_;
  auto path_scale = context_data_.plan_edge_follow_params->path_scale_;
  auto& clear_path_list =
      context_data_.plan_edge_follow_params->clear_path_list_;
  int point_per_path_thre =
      context_data_.plan_edge_follow_params->point_per_path_thre_;
  int res = context_data_.plan_edge_follow_params->res_;
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr freePaths(
      new pcl::PointCloud<pcl::PointXYZRGB>());
  freePaths->clear();

  const uint8_t r = 0, g = 255, b = 0;  // 绿色
  for (int i = 0; i < 5 * path_num; i++) {
    // 只发布没有被阻挡的路径
    if (clear_path_list[i] >= point_per_path_thre) {
      continue;
    }
    // if (res >= 0) {
    //   if (i == res) {
    //     continue;
    //   }
    // }

    int rotDir = int(i / path_num);
    float rotAng = (10.0 * rotDir - 20.0) * M_PI / 180;
    int freePathLength = paths[i % path_num].size();

    for (int j = 0; j < freePathLength; j++) {
      auto point = paths[i % path_num][j];
      float x = point.x;
      float y = point.y;
      point.x = path_scale * (cos(rotAng) * x - sin(rotAng) * y);
      point.y = path_scale * (sin(rotAng) * x + cos(rotAng) * y);

      pcl::PointXYZRGB freepoint;
      freepoint.x = point.x;
      freepoint.y = point.y;
      freepoint.z = 0.0;
      freepoint.r = r;
      freepoint.g = g;
      freepoint.b = b;
      freePaths->push_back(freepoint);
    }
  }

  sensor_msgs::msg::PointCloud2 freePaths2;
  pcl::toROSMsg(*freePaths, freePaths2);
  freePaths2.header.stamp = nh_->get_clock()->now();
  freePaths2.header.frame_id = "odom";
  pub_path_->publish(freePaths2);
}


void LocalPlanner::pub_path(Eigen::Vector3d local_odom_pos) {
  int path_num = context_data_.plan_edge_follow_params->path_num_;
  auto& paths = context_data_.plan_edge_follow_params->paths_;
  auto path_scale = context_data_.plan_edge_follow_params->path_scale_;
  auto& clear_path_list =
      context_data_.plan_edge_follow_params->clear_path_list_;
  int point_per_path_thre =
      context_data_.plan_edge_follow_params->point_per_path_thre_;
  int res = context_data_.plan_edge_follow_params->res_;
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr freePaths(
      new pcl::PointCloud<pcl::PointXYZRGB>());
  freePaths->clear();

  const uint8_t r = 0, g = 255, b = 0;  // 绿色
  for (int i = 0; i < 5 * path_num; i++) {
    // 只发布没有被阻挡的路径
    if (clear_path_list[i] >= point_per_path_thre) {
      continue;
    }
    int rotDir = int(i / path_num);
    float rotAng = (10.0 * rotDir - 20.0) * M_PI / 180;
    int idx = int(i%path_num);
    int freePathLength = paths[idx].size();

    for (int j = 0; j < freePathLength; j++) {
      auto point = paths[idx][j];
      float x = path_scale * (cos(rotAng) * point.x - sin(rotAng) * point.y);
      float y = path_scale * (sin(rotAng) * point.x + cos(rotAng) * point.y);

      pcl::PointXYZRGB freepoint;
      freepoint.x = local_odom_pos[0] + cos(local_odom_pos[2])*x - sin(local_odom_pos[2])*y;
      freepoint.y = local_odom_pos[1] + sin(local_odom_pos[2])*x + cos(local_odom_pos[2])*y;
      freepoint.z = 0.0;
      freepoint.r = r;
      freepoint.g = g;
      freepoint.b = b;
      freePaths->push_back(freepoint);
    }
  }

  sensor_msgs::msg::PointCloud2 freePaths2;
  pcl::toROSMsg(*freePaths, freePaths2);
  freePaths2.header.stamp = nh_->get_clock()->now();
  freePaths2.header.frame_id = "odom";
  pub_path_->publish(freePaths2);
}




void LocalPlanner::pub_odom_res(Eigen::Vector3d local_odom_pos)
{
  std::cout<<"local_odom_pos :" << local_odom_pos[0] <<" "<<local_odom_pos[1]<<" "<<local_odom_pos[2]<<std::endl;
  int group_num = context_data_.plan_edge_follow_params->group_num_;
  auto& start_paths = context_data_.plan_edge_follow_params->start_paths_;
  auto path_scale = context_data_.plan_edge_follow_params->path_scale_;
  int path_num = context_data_.plan_edge_follow_params->path_num_;
  auto& paths = context_data_.plan_edge_follow_params->paths_;

  int res = context_data_.plan_edge_follow_params->res_;

  auto local_path = nav_msgs::msg::Path();
  local_path.header.stamp = nh_->get_clock()->now();
  local_path.header.frame_id = "odom";
  if (res >= 0) {
    int rotDir = int(res / path_num);
    float rotAng = (10.0 * rotDir - 20.0) * M_PI / 180;
    int id = int(res % path_num);
    int freePathLength = paths[id].size();

    for (int j = 0; j < freePathLength; j++) {
      auto point = paths[id][j];
      float x = path_scale * (cos(rotAng) * point.x - sin(rotAng) * point.y);
      float y = path_scale * (sin(rotAng) * point.x + cos(rotAng) * point.y);
      geometry_msgs::msg::PoseStamped path_point;
      path_point.header.stamp = local_path.header.stamp;
      path_point.header.frame_id = "odom";
      path_point.pose.position.x = local_odom_pos[0]+ cos(local_odom_pos[2])* x - sin(local_odom_pos[2]) * y;
      path_point.pose.position.y = local_odom_pos[1]+ sin(local_odom_pos[2])* x + cos(local_odom_pos[2]) * y;
      path_point.pose.position.z = 0;

      local_path.poses.push_back(path_point);
    }
  }

  pub_odom_path_->publish(local_path);
}


void LocalPlanner::pub_res(Eigen::Vector3d local_odom_pos) {
  int group_num = context_data_.plan_edge_follow_params->group_num_;
  auto& start_paths = context_data_.plan_edge_follow_params->start_paths_;
  auto path_scale = context_data_.plan_edge_follow_params->path_scale_;
  auto path_num = context_data_.plan_edge_follow_params->path_num_;

  int res = context_data_.plan_edge_follow_params->res_;

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr resPaths(
      new pcl::PointCloud<pcl::PointXYZRGB>());
  resPaths->clear();

  const uint8_t r = 0, g = 0, b = 255;
  if (res >= 0) {
    int rotDir = int(res / path_num);
    float rotAng = (10.0 * rotDir - 20.0) * M_PI / 180;
    int selectedid = int(res % path_num);
    int freePathLength = start_paths[selectedid].size();

    for (int j = 0; j < freePathLength; j++) {
      auto point = start_paths[selectedid][j];
      float x = point.x;
      float y = point.y;
      point.x = path_scale * (cos(rotAng) * x - sin(rotAng) * y);
      point.y = path_scale * (sin(rotAng) * x + cos(rotAng) * y);

      pcl::PointXYZRGB freepoint;
      freepoint.x = point.x; 
      freepoint.y = point.y;
      freepoint.z = 0.0;
      freepoint.r = r;
      freepoint.g = g;
      freepoint.b = b;
      resPaths->push_back(freepoint);
    }
  }
  sensor_msgs::msg::PointCloud2 resPaths2;
  pcl::toROSMsg(*resPaths, resPaths2);
  resPaths2.header.stamp = nh_->get_clock()->now();
  resPaths2.header.frame_id = "odom";
  pub_res_->publish(resPaths2);
}

//所发布的轨迹是基于车体坐标系的
void LocalPlanner::pub_local_path() {
  auto& paths = context_data_.plan_edge_follow_params->paths_;
  auto path_scale = context_data_.plan_edge_follow_params->path_scale_;
  int res = context_data_.plan_edge_follow_params->res_;
  auto path_num = context_data_.plan_edge_follow_params->path_num_;

  auto local_path = nav_msgs::msg::Path();
  local_path.header.stamp = nh_->get_clock()->now();
  local_path.header.frame_id = "odom";
  if (res >= 0) {
    int rotDir = int(res / path_num);
    int id = int(res%path_num);
    float rotAng = (10.0 * rotDir - 20.0) * M_PI / 180;
    int freePathLength = paths[id].size();
    std::cout << "rotDir:" << rotDir << "rotAng:"<<rotAng<<" freePathLength:"<<freePathLength<<std::endl;
    for (int j = 0; j < freePathLength; j++) {
      auto point = paths[id][j];
      float x =path_scale * (cos(rotAng) * point.x - sin(rotAng) * point.y);
      float y = path_scale * (sin(rotAng) * point.x + cos(rotAng) * point.y);
      geometry_msgs::msg::PoseStamped path_point;
      path_point.header.stamp = local_path.header.stamp;
      path_point.header.frame_id = "odom";
      path_point.pose.position.x = x;
      path_point.pose.position.y = y;
      path_point.pose.position.z = 0;
      local_path.poses.push_back(path_point);
      // std::cout<<"x:" << x <<" y:"<<y<<std::endl;
    }
  }

  pub_local_path_->publish(local_path);
}

void LocalPlanner::pub_obs() {
  auto& cloud = context_data_.plan_edge_follow_params->point_cloud_;
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr obs_cloud(
      new pcl::PointCloud<pcl::PointXYZRGB>());
  const uint8_t r = 255, g = 0, b = 0;

  obs_cloud->clear();
  cloud.clear();  // 清除之前的障碍物点

  float step = 0.05;
  int obs_interval = 50;

  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_real_distribution<> radius_dis(0.2, 0.4);  
  std::uniform_real_distribution<> offset_dis(-0.3, 0.3);  

  int path_size = global_path_.poses.size();
  for (int i = 50; i < path_size; i += obs_interval) {
    float center_x = global_path_.poses[i].pose.position.x;
    float center_y = global_path_.poses[i].pose.position.y + offset_dis(gen);  // y方向加扰动

    float obs_radius = radius_dis(gen);  // 随机 radius 0.2~0.4

    for (float dx = -obs_radius; dx <= obs_radius; dx += step) {
      for (float dy = -obs_radius; dy <= obs_radius; dy += step) {
        if (dx * dx + dy * dy <= obs_radius * obs_radius) {
          pcl::PointXYZRGB p;
          p.x = center_x + dx;
          p.y = center_y + dy;
          p.z = 0.0;
          p.r = r;
          p.g = g;
          p.b = b;
          obs_cloud->push_back(p);

          PointXYI obs_p(p.x, p.y, 10.0);
          cloud.push_back(obs_p);
        }
      }
    }
  }

  sensor_msgs::msg::PointCloud2 obs;
  pcl::toROSMsg(*obs_cloud, obs);
  obs.header.stamp = nh_->get_clock()->now();
  obs.header.frame_id = "odom";
  pub_obs_->publish(obs);

  // has_cloud_ = true;
}

void LocalPlanner::pub_obs( const std::vector<PointXYI>& point_cloud_) {
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr obs_cloud(
      new pcl::PointCloud<pcl::PointXYZRGB>());
  obs_cloud->clear();

  auto odom = odom_pos_;
  float cos_t = cos(odom[2]);
  float sin_t = sin(odom[2]);

  for (const auto& p : point_cloud_) {
    // 局部坐标 → odom 坐标
    float gx = p.x * cos_t - p.y * sin_t + odom[0];
    float gy = p.x * sin_t + p.y * cos_t + odom[1];

    pcl::PointXYZRGB pt;
    pt.x = gx;
    pt.y = gy;
    pt.z = 0.0;
    pt.r = 255;
    pt.g = 0;
    pt.b = 0;
    obs_cloud->push_back(pt);
  }

  sensor_msgs::msg::PointCloud2 obs;
  pcl::toROSMsg(*obs_cloud, obs);
  obs.header.stamp = nh_->get_clock()->now();
  obs.header.frame_id = "odom";
  pub_obs_->publish(obs);
}


void LocalPlanner::pub_goal() {
  geometry_msgs::msg::PointStamped goal_msg;
  goal_msg.header.stamp = nh_->get_clock()->now();
  goal_msg.header.frame_id = "odom";
  goal_msg.point.x = context_data_.plan_edge_follow_params->static_goal_x_;
  goal_msg.point.y = context_data_.plan_edge_follow_params->static_goal_y_;
  goal_msg.point.z = 0.0;
  pub_static_goal_->publish(goal_msg);
}

void LocalPlanner::pub_stop() {
  std_msgs::msg::Int8 stop_msg;
  stop_msg.data = 1;  // 1 表示停止
  pub_stop_signal_->publish(stop_msg);
}
