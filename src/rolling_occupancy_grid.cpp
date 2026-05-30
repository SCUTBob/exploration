#include "rolling_occupancy_grid.h"
#include "data_type.hpp"

RollingOccupancyGrid::RollingOccupancyGrid(rclcpp::Node::SharedPtr nh)
    : initialized_(true), dimension_(2) {
  nh_ = nh;

  range_.x() = 6.0;
  range_.y() = 6.0;
  range_.z() = 0.02;

  resolution_.x() = 0.02;
  resolution_.y() = 0.02;
  resolution_.z() = 0.02;

  rollover_range_.x() = 0.02;
  rollover_range_.y() = 0.02;
  rollover_range_.z() = 0.02;
  //确保grid_size第三维度为1
  grid_size_(2) = 1;
  for (int i = 0; i < dimension_; i++) {
    grid_size_(i) = static_cast<int>(range_(i) / resolution_(i));
    rollover_step_size_(i) =
        static_cast<int>(rollover_range_(i) / resolution_(i));
    origin_(i) = -range_(i) / 2;
  }

  occupancy_cloud_ =
      pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>);
  occupancy_cloud_->clear();

  rolling_grid_ = std::make_shared<RollingGrid>(grid_size_);

  occupancy_array_ = std::make_shared<grid_ns::Grid<CellState>>(
      grid_size_, FREE, origin_, resolution_, 2);

  robot_position_ = Eigen::Vector3d(0, 0, 0);

  vis_cloud_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(
      new pcl::PointCloud<pcl::PointXYZI>());

  /**********************ROS****************************/
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(nh_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  pub_local_map_ =
      nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/local_map", 1);

  point_cloud_sub_ = nh_->create_subscription<sensor_msgs::msg::PointCloud2>(
      sub_point_cloud_topic_, 1,
      std::bind(&RollingOccupancyGrid::PointCloudCallback, this,
                std::placeholders::_1));
  state_estimation_sub_ = nh_->create_subscription<nav_msgs::msg::Odometry>(
      sub_state_estimation_topic_, 5,
      std::bind(&RollingOccupancyGrid::StateEstimationCallback, this,
                std::placeholders::_1));
}

void RollingOccupancyGrid::StateEstimationCallback(
    const nav_msgs::msg::Odometry::ConstSharedPtr state_estimation_msg) {

  robot_position_.head(2) =
      Eigen::Vector2d(state_estimation_msg->pose.pose.position.x,
                      state_estimation_msg->pose.pose.position.y);
  robot_position_[2] = 0;
  RCLCPP_WARN_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 10000,
                       "get odom x:{%f}, y:{%f}",
                       state_estimation_msg->pose.pose.position.x,
                       state_estimation_msg->pose.pose.position.y);
  has_pos_ = true;
}

/*
*   只要接收到点云，就马上更新rolling grid 10hz
*   
*/
void RollingOccupancyGrid::PointCloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr point_cloud_msg) {
  if (!has_pos_)
  {
    return;
  }
      
  geometry_msgs::msg::TransformStamped transform_stamped;
  try {
    transform_stamped = tf_buffer_->lookupTransform(
        "odom", point_cloud_msg->header.frame_id, point_cloud_msg->header.stamp,
        rclcpp::Duration::from_seconds(0.1));
  } catch (const tf2::TransformException& ex) {
    RCLCPP_WARN(nh_->get_logger(), "%s", ex.what());
    return;
  }

  // Perform coordinate transformation
  sensor_msgs::msg::PointCloud2 transformed_cloud;
  tf2::doTransform(*point_cloud_msg, transformed_cloud, transform_stamped);

  // Convert to PCL format,已经转换到odom
  pcl::fromROSMsg(transformed_cloud, cloud_);

  //处理点云更新rolling map 1.根据rolling 保存即将抛出的数据 2.更新original and grid 3.根据点云进行物理内存更新 4.raytrace 更新 free格子 5.发布rolling grid
  UpdateRobotPosition(robot_position_);
  UpdateOccupancy(cloud_);  //需要基于odom的点云
  RayTrace(robot_position_, range_);
  GetVisualizationCloud(vis_cloud_);
  pub_rolling_grid();
}

bool RollingOccupancyGrid::UpdateRobotPosition(
    const Eigen::Vector3d& robot_position) {
  if (!initialized_) {
    return false;
  }
  robot_position_ = robot_position;
  Eigen::Vector3i robot_grid_sub;
  robot_grid_sub.z() = -1;
  //diff 不可能小于0，因为设置了左下角作为grid 原点
  Eigen::Vector3d diff = robot_position_ - origin_;
  Eigen::Vector3i sub = Eigen::Vector3i::Zero();
  for (int i = 0; i < dimension_; i++) {
    robot_grid_sub(i) =
        diff(i) > 0 ? static_cast<int>(
                          diff(i) / (rollover_step_size_(i) * resolution_(i)))
                    : -1;
  }
  // std::cout << "robot_grid_sub" << robot_grid_sub.transpose()<<std::endl;
  Eigen::Vector3i sub_diff = Eigen::Vector3i::Zero();
  for (int i = 0; i < dimension_; i++) {
    sub_diff(i) =
        (grid_size_(i) / rollover_step_size_(i)) / 2 -
        robot_grid_sub(
            i);  //以当前grid为frame，计算中点跟当前车辆的差值。中点就是上一个更新周期车辆位置
  }

  if (sub_diff.x() == 0 && sub_diff.y() == 0 && sub_diff.z() == 0) {
    return false;
  }
  // std::cout << "sub_diff" << sub_diff.transpose()<<std::endl;

  Eigen::Vector3i rollover_step(0, 0, 0);
  //根据rollover_step_size_计算运动偏移格子数，目前设置为1，不影响
  for (int i = 0; i < dimension_; i++) {
    rollover_step(i) = std::abs(sub_diff(i)) > 0
                           ? rollover_step_size_(i) *
                                 ((sub_diff(i) > 0) ? 1 : -1) *
                                 std::abs(sub_diff(i))
                           : 0;
  }
  // std::cout << "rollover_step" << rollover_step.transpose()<<std::endl;

  std::vector<int> rolled_out_grid_indices;
  rolling_grid_->GetRolledOutIndices(rollover_step, rolled_out_grid_indices);
  // occupancy_cloud_->clear();
  for (const auto& ind : rolled_out_grid_indices) {
    int array_ind = rolling_grid_->GetArrayInd(
        ind);  //通过grid需要抛弃逻辑ind拿到存在grid中的物理ind
    if (occupancy_array_->GetCellValue(array_ind) == CellState::FREE) {
      Eigen::Vector3d position = occupancy_array_->Ind2Pos(ind);
      pcl::PointXYZI point;
      point.x = position.x();
      point.y = position.y();
      point.z = position.z();
      point.intensity = 0;
      occupancy_cloud_->points.push_back(point);
    } else if (occupancy_array_->GetCellValue(array_ind) ==
               CellState::OCCUPIED) {
      Eigen::Vector3d position = occupancy_array_->Ind2Pos(ind);
      pcl::PointXYZI point;
      point.x = position.x();
      point.y = position.y();
      point.z = position.z();
      point.intensity = 1;
      occupancy_cloud_->points.push_back(point);
    }
  }

  rolling_grid_->Roll(rollover_step);
  // Update origin
  for (int i = 0; i < dimension_; i++) {
    origin_(i) -= rollover_step(i) * resolution_(i);
  }
  occupancy_array_->SetOrigin(origin_);

  std::vector<int> updated_grid_indices;
  rolling_grid_->GetUpdatedArrayIndices(
      updated_grid_indices);  //这里的ind就已经是物理ind

  for (const auto& ind : updated_grid_indices) {
    occupancy_array_->SetCellValue(ind, CellState::UNKNOWN);
  }

  return true;
}

void RollingOccupancyGrid::UpdateOccupancy(
    const pcl::PointCloud<pcl::PointXYZ>& cloud) {
  if (!initialized_) {
    return;
  }
  updated_grid_indices_.clear();
  for (const auto& point : cloud.points) {
    if (point.z <= 0.5 )
    {
      continue;
    }
    Eigen::Vector3i sub =
        occupancy_array_->Pos2Sub(Eigen::Vector3d(point.x, point.y, point.z));
    if (occupancy_array_->InRange(sub)) {
      int ind = occupancy_array_->Sub2Ind(sub);
      int array_ind = rolling_grid_->GetArrayInd(ind);
      occupancy_array_->SetCellValue(array_ind, OCCUPIED);
      updated_grid_indices_.push_back(ind);
    }
  }
}

void RollingOccupancyGrid::RayTrace(const Eigen::Vector3d& origin,
                                    const Eigen::Vector3d& range) {
  if (!initialized_) {
    return;
  }
  Eigen::Vector3i origin_sub = occupancy_array_->Pos2Sub(origin);
  int ray_trace_count = 0;
  if (!occupancy_array_->InRange(origin_sub)) {
    RCLCPP_WARN(nh_->get_logger(),
                "RollingOccupancyGrid::RayTrace(), robot not in range");
    return;
  }

  UniquifyIntVector(updated_grid_indices_);

  for (const auto& ind : updated_grid_indices_) {
    if (occupancy_array_->InRange(ind)) {
      Eigen::Vector3i cur_sub = occupancy_array_->Ind2Sub(ind);
      if (!occupancy_array_->InRange(cur_sub)) {
        RCLCPP_WARN(nh_->get_logger(),
                    "RollingOccupancyGrid::RayTrace() ,sub out of range");
        continue;
      }
      int array_ind = rolling_grid_->GetArrayInd(ind);
      if (occupancy_array_->GetCellValue(array_ind) != OCCUPIED) {

        RCLCPP_WARN(nh_->get_logger(),
                    "RollingOccupancyGrid::RayTrace() ,sub not occupied");
        continue;
      }
      ray_trace_count++;
      std::vector<Eigen::Vector3i> ray_cast_cells;
      RayTraceHelper(origin_sub, cur_sub, ray_cast_cells);
      for (long unsigned int i = 0; i < ray_cast_cells.size(); i++) {
        Eigen::Vector3i ray_sub = ray_cast_cells[i];
        int array_ind = rolling_grid_->GetArrayInd(ray_sub);
        if (occupancy_array_->GetCellValue(array_ind) == OCCUPIED) {
          break;
        } else {
          if (occupancy_array_->GetCellValue(array_ind) != OCCUPIED) {
            occupancy_array_->SetCellValue(array_ind, FREE);
          }
        }
      }
    }
  }
}

void RollingOccupancyGrid::RayTraceHelper(const Eigen::Vector3i& start_sub,
                                          const Eigen::Vector3i& end_sub,
                                          std::vector<Eigen::Vector3i>& cells) {
  cells.clear();
  if (start_sub == end_sub) {
    cells.push_back(start_sub);
    return;
  }
  Eigen::Vector3i diff_sub = end_sub - start_sub;
  double max_dist = diff_sub.squaredNorm();
  int step_x = signum(diff_sub.x());
  int step_y = signum(diff_sub.y());
  int step_z = signum(diff_sub.z());
  double t_max_x =
      step_x == 0 ? DBL_MAX : intbound(start_sub.x(), diff_sub.x());
  double t_max_y =
      step_y == 0 ? DBL_MAX : intbound(start_sub.y(), diff_sub.y());
  double t_max_z =
      step_z == 0 ? DBL_MAX : intbound(start_sub.z(), diff_sub.z());
  double t_delta_x =
      step_x == 0 ? DBL_MAX : (double)step_x / (double)diff_sub.x();
  double t_delta_y =
      step_y == 0 ? DBL_MAX : (double)step_y / (double)diff_sub.y();
  double t_delta_z =
      step_z == 0 ? DBL_MAX : (double)step_z / (double)diff_sub.z();
  double dist = 0;
  Eigen::Vector3i cur_sub = start_sub;

  // RCLCPP_INFO(nh_->get_logger(), " RayTraceHelper diff_sub: %d, %d, %d",
  //             diff_sub.x(), diff_sub.y(), diff_sub.z());

  while (occupancy_array_->InRange(cur_sub)) {
    cells.push_back(cur_sub);
    dist = (cur_sub - start_sub).squaredNorm();
    int array_ind = rolling_grid_->GetArrayInd(cur_sub);
    if (cur_sub == end_sub || dist > max_dist ||
        occupancy_array_->GetCellValue(array_ind) == OCCUPIED) {
      return;
    }
    if (t_max_x < t_max_y) {
      if (t_max_x < t_max_z) {
        cur_sub.x() += step_x;
        t_max_x += t_delta_x;
      } else {
        cur_sub.z() += step_z;
        t_max_z += t_delta_z;
      }
    } else {
      if (t_max_y < t_max_z) {
        cur_sub.y() += step_y;
        t_max_y += t_delta_y;
      } else {
        cur_sub.z() += step_z;
        t_max_z += t_delta_z;
      }
    }
  }
}

void RollingOccupancyGrid::GetVisualizationCloud(
    pcl::PointCloud<pcl::PointXYZI>::Ptr& vis_cloud) {
  vis_cloud->clear();
  int cell_number = occupancy_array_->GetCellNumber();
  for (int i = 0; i < cell_number; i++) {
    int array_ind = rolling_grid_->GetArrayInd(i);
    if (occupancy_array_->GetCellValue(array_ind) == CellState::OCCUPIED ||
        occupancy_array_->GetCellValue(array_ind) == CellState::FREE||
        occupancy_array_->GetCellValue(array_ind) == CellState::UNKNOWN) {
      Eigen::Vector3d position = occupancy_array_->Ind2Pos(i);
      pcl::PointXYZI point;
      point.x = position.x();
      point.y = position.y();
      point.z = position.z();
      if (occupancy_array_->GetCellValue(array_ind) == CellState::OCCUPIED) {
        point.intensity = 0.0;
      } else if (occupancy_array_->GetCellValue(array_ind) == CellState::FREE) {
        point.intensity = 1.0;
      } else {
        point.intensity = 2.0;
      }
      vis_cloud->points.push_back(point);
    }
  }
}

void RollingOccupancyGrid::pub_rolling_grid() {
  const uint8_t r = 0, g = 0, b = 0;
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr res_grid(
      new pcl::PointCloud<pcl::PointXYZRGB>());
  res_grid->clear();
  if (vis_cloud_->size() <= 0) {
    RCLCPP_WARN_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 10000,
                         "vis_cloud is empty!");
    return;
  }

  for (long unsigned int i = 0; i < vis_cloud_->size(); i++) {
    pcl::PointXYZRGB grid_point;
    grid_point.x = vis_cloud_->at(i).x;
    grid_point.y = vis_cloud_->at(i).y;
    grid_point.z = 0.0;
    grid_point.r = r;
    grid_point.g = g;
    grid_point.b = b;
    if (vis_cloud_->at(i).intensity == 0.0) {
      grid_point.r = 255;
    } else if (vis_cloud_->at(i).intensity == 1.0) {
      grid_point.g = 255;
    } else {
      grid_point.b = 255;
    }
    res_grid->push_back(grid_point);
  }
  sensor_msgs::msg::PointCloud2 res_grid2;
  pcl::toROSMsg(*res_grid, res_grid2);
  res_grid2.header.stamp = nh_->get_clock()->now();
  res_grid2.header.frame_id = "odom";
  pub_local_map_->publish(res_grid2);
}

RollingOccupancyGrid::~RollingOccupancyGrid() = default;
