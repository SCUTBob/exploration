#include "grid_map.h"
#include <pcl/conversions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

GridMap::GridMap(rclcpp::Node::SharedPtr nh) {
  nh_ = nh;
  detection_range_ = nh_->get_parameter("detection_range").as_double();
  grid_interval_ = nh_->get_parameter("resolution").as_double();
  inv_grid_interval_ = 1 / grid_interval_;

  global_x_upper_ = nh_->get_parameter("global_x_upper").as_double();  //24.5
  global_y_upper_ = nh_->get_parameter("global_y_upper").as_double();
  global_x_lower_ = nh_->get_parameter("global_x_lower").as_double();  //-24.5
  global_y_lower_ = nh_->get_parameter("global_y_lower").as_double();

  GLX_SIZE_ = ceil((global_x_upper_ - global_x_lower_) / grid_interval_);
  GLY_SIZE_ = ceil((global_y_upper_ - global_y_lower_) / grid_interval_);
  GLXY_SIZE_ = GLX_SIZE_ * GLY_SIZE_;
  // EIXY_SIZE_ << GLX_SIZE_, GLY_SIZE_;
  gridmap_ = new uint8_t[GLXY_SIZE_];
  memset(gridmap_, Unknown, GLXY_SIZE_ * sizeof(uint8_t));
  distance_buffer_all_ =
      std::vector<double>(GLXY_SIZE_, std::numeric_limits<double>::max());

  double p_hit, p_miss, p_min, p_max, p_occ;
  p_hit = nh_->get_parameter("p_hit").as_double();
  p_miss = nh_->get_parameter("p_miss").as_double();
  p_min = nh_->get_parameter("p_min").as_double();
  p_max = nh_->get_parameter("p_max").as_double();
  p_occ = nh_->get_parameter("p_occ").as_double();

  prob_hit_log_ = logit(p_hit);
  prob_miss_log_ = logit(p_miss);
  clamp_min_log_ = logit(p_min);
  clamp_max_log_ = logit(p_max);
  min_occupancy_log_ = logit(p_occ);

  sub_state_estimation_topic_ =
      nh_->get_parameter("state_estimation_topic").as_string();
  sub_point_cloud_topic_ = nh_->get_parameter("point_cloud_topic").as_string();

  unknown_flag_ = 0.01;
  occupancy_map_ =
      std::vector<double>(GLXY_SIZE_, clamp_min_log_ - unknown_flag_);
  count_hit_ = std::vector<short>(GLXY_SIZE_, 0);
  count_hit_and_miss_ = std::vector<short>(GLXY_SIZE_, 0);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(nh_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  pub_gridmap_ =
      nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/gridmap", 1);

  state_estimation_sub_ = nh_->create_subscription<nav_msgs::msg::Odometry>(
      sub_state_estimation_topic_, 5,
      std::bind(&GridMap::StateEstimationCallback, this,
                std::placeholders::_1));
  point_cloud_sub_ = nh_->create_subscription<sensor_msgs::msg::PointCloud2>(
      sub_point_cloud_topic_, 5,
      std::bind(&GridMap::PointCloudCallback, this, std::placeholders::_1));

  occ_timer_ = nh_->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&GridMap::updateOccupancyCallback, this));
  vis_timer_ = nh_->create_wall_timer(std::chrono::milliseconds(500),
                                      std::bind(&GridMap::visCallback, this));
  RCLCPP_WARN(nh_->get_logger(), "GridMap init finish!");
}

void GridMap::StateEstimationCallback(
    const nav_msgs::msg::Odometry::ConstSharedPtr state_estimation_msg) {

  //   odom_pos_.head(2) =
  //       Eigen::Vector2d(state_estimation_msg->pose.pose.position.x,
  //                       state_estimation_msg->pose.pose.position.y);
  //   double roll, pitch, yaw;
  //   geometry_msgs::msg::Quaternion geo_quat =
  //       state_estimation_msg->pose.pose.orientation;
  //   tf2::Matrix3x3(
  //       tf2::Quaternion(geo_quat.x, geo_quat.y, geo_quat.z, geo_quat.w))
  //       .getRPY(roll, pitch, yaw);
  //   odom_pos_[2] = yaw;
  RCLCPP_WARN_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 10000,
                       "get odom x:{%f}, y:{%f}",
                       state_estimation_msg->pose.pose.position.x,
                       state_estimation_msg->pose.pose.position.y);
  //   std::cout << "1" << std::endl;
}

void GridMap::PointCloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr point_cloud_msg) {
  geometry_msgs::msg::TransformStamped transform_stamped;
  try {
    transform_stamped = tf_buffer_->lookupTransform(
        "odom", point_cloud_msg->header.frame_id, point_cloud_msg->header.stamp,
        rclcpp::Duration::from_seconds(0.1));
  } catch (const tf2::TransformException& ex) {
    RCLCPP_WARN(nh_->get_logger(), "%s", ex.what());
    return;
  }
  odom_pos_.head(2) =
      Eigen::Vector2d(transform_stamped.transform.translation.x,
                      transform_stamped.transform.translation.y);
  tf2::Quaternion q(transform_stamped.transform.rotation.x,
                    transform_stamped.transform.rotation.y,
                    transform_stamped.transform.rotation.z,
                    transform_stamped.transform.rotation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  odom_pos_[2] = yaw;

  // Perform coordinate transformation
  sensor_msgs::msg::PointCloud2 transformed_cloud;
  tf2::doTransform(*point_cloud_msg, transformed_cloud, transform_stamped);

  // Convert to PCL format
  pcl::fromROSMsg(transformed_cloud, cloud_);
  occ_need_update_ = true;
}

void GridMap::updateOccupancyCallback() {
  if (!occ_need_update_)
    return;
  x_lower_ = std::max(
      odom_pos_.x() - ceil(detection_range_ / grid_interval_) * grid_interval_,
      global_x_lower_);
  x_upper_ = std::min(
      odom_pos_.x() + ceil(detection_range_ / grid_interval_) * grid_interval_,
      global_x_upper_);
  y_lower_ = std::max(
      odom_pos_.y() - ceil(detection_range_ / grid_interval_) * grid_interval_,
      global_y_lower_);
  y_upper_ = std::min(
      odom_pos_.y() + ceil(detection_range_ / grid_interval_) * grid_interval_,
      global_y_upper_);

  X_SIZE_ = ceil((x_upper_ - x_lower_) / grid_interval_);
  Y_SIZE_ = ceil((y_upper_ - y_lower_) / grid_interval_);
  XY_SIZE_ = X_SIZE_ * Y_SIZE_;

  raycastProcess();  //固定周期处理点云数据

  RemoveOutliers();

  // Update the map based on occupancy_map_
  Eigen::Vector2i min_id, max_id;
  min_id = coord2gridIndex(Eigen::Vector2d(x_lower_, y_lower_));
  max_id = coord2gridIndex(Eigen::Vector2d(x_upper_, y_upper_));

  for (int x = min_id.x(); x <= max_id.x(); x++) {
    for (int y = min_id.y(); y <= max_id.y(); y++) {
      int vecIndex = Index2Vectornum(x, y);
      if (gridmap_[vecIndex] == Unknown &&
          occupancy_map_[vecIndex] >= clamp_min_log_ &&
          occupancy_map_[vecIndex] <= min_occupancy_log_) {
        gridmap_[vecIndex] = Unoccupied;
      } else if (occupancy_map_[vecIndex] > min_occupancy_log_) {
        gridmap_[vecIndex] = Occupied;
      }
    }
  }
  has_map_ = true;
  esdf_need_update_ = true;
  occ_need_update_ = false;
}

void GridMap::raycastProcess() {
  int points_cnt = cloud_.points.size();

  update_odom_ = odom_pos_.head(2);
  Eigen::Vector2d cur_point;
  int vox_idx;
  double length;

  Eigen::Vector3d ray_pt;
  //   Eigen::Vector2d half = Eigen::Vector2d(0.5, 0.5);

  for (int i = 0; i < points_cnt; ++i) {
    //过滤地面点
    if (cloud_.points[i].z <= 0.5) {
      continue;
    }

    cur_point << cloud_.points[i].x, cloud_.points[i].y;
    //超出全局地图的点，先寻找其距离地图最近的点，然后将其调整到检测范围，并将该点设置为clear即unoccupancy
    if (!isInGloMap(cur_point)) {
      cur_point = closetPointInMap(cur_point, update_odom_);
      length = (cur_point - update_odom_).norm();
      if (length > detection_range_) {
        cur_point = (cur_point - update_odom_) / length * detection_range_ +
                    update_odom_;
      }
      vox_idx = setCacheOccupancy(cur_point, 0);
    } else {
      length = (cur_point - update_odom_).norm();
      if (length >= detection_range_) {
        cur_point = (cur_point - update_odom_) / length * detection_range_ +
                    update_odom_;
        vox_idx = setCacheOccupancy(cur_point, 0);
      } else {
        vox_idx = setCacheOccupancy(cur_point, 1);
      }  //如果某点对应的range小于detection_range那么就说明该点有障碍物，激光反射的原理
    }
    std::vector<Eigen::Vector2i> line = getGridsBetweenPoints2D(
        coord2gridIndex(update_odom_), coord2gridIndex(cur_point));

    int size = line.size() - 1;
    //激光反射点到机器人当前位置点连线上的所有点都是clear的，否则激光早就反射回来了
    for (int i = 0; i < size; i++) {
      vox_idx = setCacheOccupancy(line[i].cast<double>(), 0);
    }
  }
  if (vox_idx > GLXY_SIZE_) {
    RCLCPP_WARN(nh_->get_logger(), "Vox idx > GLXY_SIZE");
  }

  updateOccupancyMap();
}

void GridMap::updateOccupancyMap() {
  Eigen::Vector2i min_id, max_id;
  min_id = coord2gridIndex(Eigen::Vector2d(x_lower_, y_lower_));
  max_id = coord2gridIndex(Eigen::Vector2d(x_upper_, y_upper_));

  while (!cache_voxel_.empty()) {
    Eigen::Vector2i idx = cache_voxel_.front();
    int idx_ctns = Index2Vectornum(idx);
    cache_voxel_.pop();

    double log_odds_update =
        count_hit_[idx_ctns] >=
                count_hit_and_miss_[idx_ctns] - 3 * count_hit_[idx_ctns]
            ? prob_hit_log_
            : prob_miss_log_;

    count_hit_[idx_ctns] = count_hit_and_miss_[idx_ctns] = 0;
    //单个方格的占据概率大于最大概率或者小于最小概率则不用继续累加
    if (log_odds_update >= 0 && occupancy_map_[idx_ctns] >= clamp_max_log_) {
      continue;
    } else if (log_odds_update <= 0 &&
               occupancy_map_[idx_ctns] <= clamp_min_log_) {
      occupancy_map_[idx_ctns] = clamp_min_log_;
      continue;
    }

    bool in_local = idx(0) >= min_id(0) && idx(0) <= max_id(0) &&
                    idx(1) >= min_id(1) && idx(1) <= max_id(1);
    if (!in_local) {
      occupancy_map_[idx_ctns] = clamp_min_log_;
    }

    occupancy_map_[idx_ctns] = std::min(
        std::max(occupancy_map_[idx_ctns] + log_odds_update, clamp_min_log_),
        clamp_max_log_);
  }
}

/* 
1. 填充离散点
2. 将车身周围的区域设置为未占据，保证后续规划的可行性。这个可以根据分辨率以及车身尺寸进行修改！ 
*/
void GridMap::RemoveOutliers() {
  std::vector<Eigen::Vector2d> cir_points;
  for (double x = odom_pos_.x() - detection_range_;
       x < odom_pos_.x() + detection_range_ + 1e-10; x += grid_interval_) {
    for (double y = odom_pos_.y() - detection_range_;
         y < odom_pos_.y() + detection_range_ + 1e-10; y += grid_interval_) {
      cir_points.emplace_back(x, y);
    }
  }

  double xlow = global_x_lower_ + grid_interval_;
  double xup = global_x_upper_ - grid_interval_;
  double ylow = global_y_lower_ + grid_interval_;
  double yup = global_y_upper_ - grid_interval_;
  for (auto cir_point : cir_points) {
    if (cir_point.x() > xlow && cir_point.x() < xup && cir_point.y() > ylow &&
        cir_point.y() < yup) {
      if (gridmap_[Index2Vectornum(coord2gridIndex(cir_point))] == Unknown) {
        if (gridmap_[Index2Vectornum(coord2gridIndex(cir_point)) + 1] ==
                Unoccupied &&
            gridmap_[Index2Vectornum(coord2gridIndex(cir_point)) - 1] ==
                Unoccupied &&
            gridmap_[Index2Vectornum(coord2gridIndex(cir_point)) + GLY_SIZE_] ==
                Unoccupied &&
            gridmap_[Index2Vectornum(coord2gridIndex(cir_point)) - GLY_SIZE_] ==
                Unoccupied) {
          gridmap_[Index2Vectornum(coord2gridIndex(cir_point))] = Unoccupied;
        }
      }
    }
  }
  Eigen::Vector2i idx =
      coord2gridIndex(Eigen::Vector2d(odom_pos_.x(), odom_pos_.y()));
  for (int i = -1; i <= 1; i++) {
    for (int j = -1; j <= 1; j++) {
      if (gridmap_[Index2Vectornum(idx.x() + i, idx.y() + j)] == Unknown) {
        gridmap_[Index2Vectornum(idx.x() + i, idx.y() + j)] = Unoccupied;
      }
    }
  }
}

bool GridMap::isInGloMap(Eigen::Vector2d point) {
  return point.x() < global_x_upper_ && point.x() > global_x_lower_ &&
         point.y() < global_y_upper_ && point.y() > global_y_lower_;
}

Eigen::Vector2d GridMap::closetPointInMap(const Eigen::Vector2d& pt,
                                          const Eigen::Vector2d& pos) {
  Eigen::Vector2d diff = pt - pos;
  Eigen::Vector2d max_tc =
      Eigen::Vector2d(global_x_upper_, global_y_upper_) - pos;
  Eigen::Vector2d min_tc =
      Eigen::Vector2d(global_x_lower_, global_y_lower_) - pos;

  double min_t = 1000000;

  for (int i = 0; i < 2; ++i) {
    if (fabs(diff[i]) > 0) {

      double t1 = max_tc[i] / diff[i];
      if (t1 > 0 && t1 < min_t)
        min_t = t1;

      double t2 = min_tc[i] / diff[i];
      if (t2 > 0 && t2 < min_t)
        min_t = t2;
    }
  }

  return pos + (min_t - 1e-3) * diff;
}

//对雷达感知数据进行缓冲，统一管理。调高效率并且采用多帧的数据增强鲁棒性
int GridMap::setCacheOccupancy(Eigen::Vector2d pos, int occ) {
  if (occ != 1 && occ != 0)
    return -1;

  Eigen::Vector2i idx = coord2gridIndex(pos);
  int idx_ctns = Index2Vectornum(idx);

  count_hit_and_miss_[idx_ctns] += 1;

  if (count_hit_and_miss_[idx_ctns] == 1) {
    cache_voxel_.push(idx);
  }

  if (occ == 1)
    count_hit_[idx_ctns] += 1;

  return idx_ctns;
}

Eigen::Vector2d GridMap::gridIndex2coordd(const Eigen::Vector2i& index) {
  Eigen::Vector2d pt;
  pt(0) = ((double)index(0) + 0.5) * grid_interval_ + global_x_lower_;
  pt(1) = ((double)index(1) + 0.5) * grid_interval_ + global_y_lower_;
  return pt;
}

Eigen::Vector2d GridMap::gridIndex2coordd(const int& x, const int& y) {
  Eigen::Vector2d pt;
  pt(0) = ((double)x + 0.5) * grid_interval_ + global_x_lower_;
  pt(1) = ((double)y + 0.5) * grid_interval_ + global_y_lower_;
  return pt;
}

Eigen::Vector2i GridMap::coord2gridIndex(const Eigen::Vector2d& pt) {
  Eigen::Vector2i idx;
  idx << std::min(
      std::max(int((pt(0) - global_x_lower_) * inv_grid_interval_), 0),
      GLX_SIZE_ - 1),
      std::min(std::max(int((pt(1) - global_y_lower_) * inv_grid_interval_), 0),
               GLY_SIZE_ - 1);
  return idx;
}

void GridMap::setObs(const Eigen::Vector3d coord) {
  float coord_x = coord.x();
  float coord_y = coord.y();
  if (coord_x < global_x_lower_ || coord_y < global_y_lower_ ||
      coord_x >= global_x_upper_ || coord_y >= global_y_upper_)
    return;
  int idx_x =
      static_cast<int>((coord_x - global_x_lower_) * inv_grid_interval_);
  int idx_y =
      static_cast<int>((coord_y - global_y_lower_) * inv_grid_interval_);
  gridmap_[idx_x + idx_y * GLX_SIZE_] = Occupied;
}

void GridMap::setObs(const Eigen::Vector2d coord) {
  float coord_x = coord.x();
  float coord_y = coord.y();
  if (coord_x < global_x_lower_ || coord_y < global_y_lower_ ||
      coord_x >= global_x_upper_ || coord_y >= global_y_upper_)
    return;
  int idx_x =
      static_cast<int>((coord_x - global_x_lower_) * inv_grid_interval_);
  int idx_y =
      static_cast<int>((coord_y - global_y_lower_) * inv_grid_interval_);
  gridmap_[idx_x + idx_y * GLX_SIZE_] = Occupied;
}

Eigen::Vector2i GridMap::vectornum2gridIndex(const int& num) {
  Eigen::Vector2i index;
  index(0) = num % GLX_SIZE_;
  index(1) = num / GLX_SIZE_;
  return index;
}

int GridMap::Index2Vectornum(const int& x, const int& y) {
  return x + y * GLX_SIZE_;
}

int GridMap::Index2Vectornum(const Eigen::Vector2i& index) {
  return index.x() + index.y() * GLX_SIZE_;
}

std::vector<Eigen::Vector2i> GridMap::getGridsBetweenPoints2D(
    const Eigen::Vector2i& start, const Eigen::Vector2i& end) {
  std::vector<Eigen::Vector2i> line;

  int dx = abs(end.x() - start.x());
  int dy = abs(end.y() - start.y());
  int sx = (start.x() < end.x()) ? 1 : -1;
  int sy = (start.y() < end.y()) ? 1 : -1;
  int err = dx - dy;

  double x0 = start.x();
  double y0 = start.y();

  while (true) {
    line.emplace_back(x0, y0);
    if (x0 == end.x() && y0 == end.y())
      break;
    int e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x0 += sx;
    }
    if (e2 < dx) {
      err += dx;
      y0 += sy;
    }
  }

  return line;
}

//visual
void GridMap::publish_gridmap() {
  if (!gridmap_) {
    RCLCPP_WARN_ONCE(nh_->get_logger(), "gridmap_ is null!");
    return;
  }
  pcl::PointCloud<pcl::PointXYZI> cloud_vis;
  cloud_vis.reserve(GLXY_SIZE_);  // 预分配内存，避免频繁重分配
  sensor_msgs::msg::PointCloud2 map_vis;
  for (int idx = 1; idx < GLXY_SIZE_; idx++) {
    if (gridmap_[idx] == Unoccupied) {
      Eigen::Vector2d corrd = gridIndex2coordd(vectornum2gridIndex(idx));
      pcl::PointXYZI pt;
      pt.x = corrd.x();
      pt.y = corrd.y();
      pt.z = 0.01;
      pt.intensity = 0.5;
      cloud_vis.points.push_back(pt);
    }
    if (gridmap_[idx] == Occupied) {
      Eigen::Vector2d corrd = gridIndex2coordd(vectornum2gridIndex(idx));
      pcl::PointXYZI pt;
      pt.x = corrd.x();
      pt.y = corrd.y();
      pt.z = 0.01;
      pt.intensity = 0.0;
      cloud_vis.points.push_back(pt);
    }
    if (gridmap_[idx] == Unknown) {
      Eigen::Vector2d corrd = gridIndex2coordd(vectornum2gridIndex(idx));
      pcl::PointXYZI pt;
      pt.x = corrd.x();
      pt.y = corrd.y();
      pt.z = 0.01;
      pt.intensity = 1.0;
      cloud_vis.points.push_back(pt);
    }
  }
  pcl::PointXYZI pt;
  pt.x = 100.0;
  pt.y = 100.0;
  pt.z = 0.1;
  pt.intensity = 1.0;
  cloud_vis.points.push_back(pt);

  cloud_vis.width = cloud_vis.points.size();
  cloud_vis.height = 1;
  cloud_vis.is_dense = true;
  pcl::toROSMsg(cloud_vis, map_vis);
  map_vis.header.frame_id = "odom";
  pub_gridmap_->publish(map_vis);
  //   RCLCPP_WARN(nh_->get_logger(), "pub grid map");
}

void GridMap::visCallback() {

  //   RCLCPP_WARN(nh_->get_logger(), "has_map_{%d}", has_map_);
  if (has_map_) {
    publish_gridmap();
  }
  //   if (has_esdf_) {
  //     publish_ESDF();
  //   }
}