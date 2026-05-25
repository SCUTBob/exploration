#include "plan_edge_follow.hpp"

int ReadPlyHeader(FILE* filePtr) {
  char str[50];
  int val, point_num;
  std::string strCur, strLast;
  while (strCur != "end_header") {
    val = fscanf(filePtr, "%s", str);
    if (val != 1) {
      std::cerr << "ReadPlyHeader: Error reading input files, exit."
                << std::endl;
      return -1;
    }

    strLast = strCur;
    strCur = std::string(str);

    if (strCur == "vertex" && strLast == "element") {
      val = fscanf(filePtr, "%d", &point_num);
      std::cout << "num:" << point_num << std::endl;
      if (val != 1) {
        std::cerr << "ReadPlyHeader Error reading input files, exit."
                  << std::endl;
        return -1;
      }
    }
  }

  return point_num;
}

void Readstart_paths(EdgeFollowContext& context_data) {
  auto& plan_edge_follow_params = context_data.plan_edge_follow_params;
  if (!plan_edge_follow_params) {
    std::cerr << "plan_edge_follow_params is nullptr" << std::endl;
    return;
  }
  std::string file_name =
      plan_edge_follow_params->path_folder_ + "/startPaths.ply";
  std::cout << "file name :" << file_name << std::endl;
  FILE* filePtr = fopen(file_name.c_str(), "r");
  if (filePtr == NULL) {
    std::cerr << "Readstart_paths Cannot read input files, exit." << std::endl;
    return;
  }

  int point_num = ReadPlyHeader(filePtr);
  if (point_num == -1) {
    fclose(filePtr);
    std::cerr << "Readstart_paths Error reading input files, exit."
              << std::endl;
    return;
  }
  Point2f point;
  float z;
  int val1, val2, val3, val4, group_id;
  for (int i = 0; i < point_num; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &z);
    val4 = fscanf(filePtr, "%d", &group_id);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1) {
      fclose(filePtr);
      std::cerr << "Readstart_paths Error reading input files, exit."
                << std::endl;
      return;
    }

    if (group_id >= 0 && group_id < plan_edge_follow_params->group_num_) {
      plan_edge_follow_params->start_paths_[group_id].push_back(point);
    }
  }
  fclose(filePtr);
}

void ReadPaths(EdgeFollowContext& context_data) {

  auto& plan_edge_follow_params = context_data.plan_edge_follow_params;
  if (!plan_edge_follow_params) {
    std::cerr << "ReadPaths plan_edge_follow_params is nullptr" << std::endl;
    return;
  }
  std::string file_name = plan_edge_follow_params->path_folder_ + "/paths.ply";

  FILE* filePtr = fopen(file_name.c_str(), "r");
  if (filePtr == NULL) {
    std::cerr << "ReadPaths Cannot read input files, exit." << std::endl;
    return;
  }

  int point_num = ReadPlyHeader(filePtr);
  if (point_num == -1) {
    fclose(filePtr);
    std::cerr << "ReadPaths Error reading input files, exit." << std::endl;
    return;
  }
  Point2f point;
  float z;
  int point_skip_num = 5;
  int point_skip_count = 0;
  int val1, val2, val3, val4, val5, path_id, group_id;
  for (int i = 0; i < point_num; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &z);
    val4 = fscanf(filePtr, "%d", &path_id);
    val5 = fscanf(filePtr, "%d", &group_id);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      fclose(filePtr);
      std::cerr << "ReadPaths 1  Error reading input files, exit." << std::endl;
      return;
    }

    if (path_id >= 0 && path_id < plan_edge_follow_params->path_num_) {
      point_skip_count++;
      if (point_skip_count > point_skip_num) {
        plan_edge_follow_params->paths_[path_id].push_back(point);
        point_skip_count = 0;
      }
    }
  }

  fclose(filePtr);
}

void ReadPathList(EdgeFollowContext& context_data) {
  auto& plan_edge_follow_params = context_data.plan_edge_follow_params;
  if (!plan_edge_follow_params) {
    std::cerr << "plan_edge_follow_params is nullptr" << std::endl;
    return;
  }
  std::string file_name =
      plan_edge_follow_params->path_folder_ + "/pathList.ply";

  FILE* filePtr = fopen(file_name.c_str(), "r");
  if (filePtr == NULL) {
    std::cerr << "ReadPathList Cannot read input files, exit." << std::endl;
    return;
  }

  if (plan_edge_follow_params->path_num_ != ReadPlyHeader(filePtr)) {
    std::cerr << "ReadPathList Incorrect path number, exit." << std::endl;
    fclose(filePtr);
    return;
  }

  int val1, val2, val3, val4, val5, path_id, group_id;
  float endX, endY, endZ;
  for (int i = 0; i < plan_edge_follow_params->path_num_; i++) {
    val1 = fscanf(filePtr, "%f", &endX);
    val2 = fscanf(filePtr, "%f", &endY);
    val3 = fscanf(filePtr, "%f", &endZ);
    val4 = fscanf(filePtr, "%d", &path_id);
    val5 = fscanf(filePtr, "%d", &group_id);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      std::cerr << "ReadPathList Error reading input files, exit." << std::endl;
      fclose(filePtr);
      return;
    }

    if (path_id >= 0 && path_id < plan_edge_follow_params->path_num_ &&
        group_id >= 0 && group_id < plan_edge_follow_params->group_num_) {
      plan_edge_follow_params->path_list_[path_id] = group_id;
      plan_edge_follow_params->end_dir_path_list_[path_id] =
          atan2(endY, endX) * 180 / M_PI;
    }
  }

  fclose(filePtr);
}

void ReadCorrespondences(EdgeFollowContext& context_data) {
  auto& plan_edge_follow_params = context_data.plan_edge_follow_params;
  if (!plan_edge_follow_params) {
    std::cerr << "plan_edge_follow_params is nullptr" << std::endl;
    return;
  }
  std::string file_name =
      plan_edge_follow_params->path_folder_ + "/correspondences.txt";
  FILE* filePtr = fopen(file_name.c_str(), "r");
  if (filePtr == NULL) {
    std::cerr << "ReadCorrespondences Cannot read input files, exit."
              << std::endl;
    return;
  }

  int val1, gridVoxelID, path_id;
  for (int i = 0; i < plan_edge_follow_params->grid_voxel_num_; i++) {
    val1 = fscanf(filePtr, "%d", &gridVoxelID);
    if (val1 != 1) {
      std::cerr << "ReadCorrespondences 1 Error reading input files, exit."
                << std::endl;
      fclose(filePtr);
      return;
    }

    while (1) {
      val1 = fscanf(filePtr, "%d", &path_id);
      if (val1 != 1) {
        std::cerr << "ReadCorrespondences  2 Error reading input files, exit."
                  << std::endl;
        fclose(filePtr);
        return;
      }

      if (path_id != -1) {
        if (gridVoxelID >= 0 &&
            gridVoxelID < plan_edge_follow_params->grid_voxel_num_ &&
            path_id >= 0 && path_id < plan_edge_follow_params->path_num_) {
          plan_edge_follow_params->correspondences[gridVoxelID].push_back(
              path_id);
        }
      } else {
        break;
      }
    }
  }

  fclose(filePtr);
}

#if 1
void GoalHandler(EdgeFollowContext& context_data, Eigen::Vector3d odom_pose) {
  auto& path = context_data.global_path;
  auto& start_index = context_data.start_path_index;
  auto& param = context_data.plan_edge_follow_params;
  if (!param) {  // 添加空指针检查
    std::cerr << "GoalHandler: plan_edge_follow_params is nullptr" << std::endl;
    return;
  }
  if (path.size() <= 0) {
    std::cerr << "global path is nullptr" << std::endl;
    return;
  }
  if (start_index >= static_cast<int>(path.size()) - 1) {
    context_data.edge_follow_finish = true;
    std::cout << "edge follow finfish" << std::endl;
    return;
  }
  for (int i = start_index; i < static_cast<int>(path.size()); i++) {
    if (hypot(path[i].x - odom_pose[0], path[i].y - odom_pose[1]) >= 2.0) {
      start_index = i;
      param->relative_goal_x_ = path[i].x - odom_pose[0];
      param->relative_goal_y_ = path[i].y - odom_pose[1];
      param->relative_goal_dis_ =
          hypot(path[i].x - odom_pose[0], path[i].y - odom_pose[1]);
      param->target_direction_ =
          std::atan2(param->relative_goal_y_, param->relative_goal_x_) * 180.0 /
          M_PI;
      std::cout << "index:" << i << "w_x: " << path[i].x << " w_y:" << path[i].y
                << " " << std::endl;
      std::cout << "index:" << i << "r_x: " << param->relative_goal_x_ << "r_y "
                << param->relative_goal_y_ << " r_yaw"
                << param->target_direction_ << std::endl;
      param->static_goal_x_ = path[i].x;
      param->static_goal_y_ = path[i].y;
      break;
    }
  }
}
#endif
#if 0
void GoalHandler(EdgeFollowContext& context_data, Eigen::Vector3d odom_pose) {
  auto& param = context_data.plan_edge_follow_params;
  param->relative_goal_x_ = param->static_goal_x_ - odom_pose[0];
  param->relative_goal_y_ = param->static_goal_y_ - odom_pose[1];
  param->relative_goal_dis_ = hypot(param->static_goal_x_ - odom_pose[0],
                                    param->static_goal_y_ - odom_pose[1]);
  param->target_direction_ =
      std::atan2(param->relative_goal_y_, param->relative_goal_x_) * 180.0 /
      M_PI;
  std::cout << "index:" << 0 << "w_x: " << param->static_goal_x_
            << " w_y:" << param->static_goal_y_ << " " << std::endl;
  std::cout << "index:" << 0 << "r_x: " << param->relative_goal_x_ << "r_y "
            << param->relative_goal_y_ << " r_yaw" << param->target_direction_
            << std::endl;
}
#endif
#if 0
void GoalHandler(EdgeFollowContext& context_data, Eigen::Vector3d odom_pose) {
    auto& path = context_data.global_path;
    auto& start_index = context_data.start_path_index;
    auto& param = context_data.plan_edge_follow_params;
    auto& last_target_idx = context_data.last_target_idx;
    auto& stuck_counter = context_data.stuck_counter;
    
    if (!param) {
        std::cerr << "GoalHandler: plan_edge_follow_params is nullptr" << std::endl;
        return;
    }
    if (path.size() <= 0) {
        std::cerr << "global path is nullptr" << std::endl;
        return;
    }
    
    int path_size = static_cast<int>(path.size());
    
    if (start_index >= path_size - 1) {
        context_data.edge_follow_finish = true;
        std::cout << "edge follow finish" << std::endl;
        return;
    }
    
    // Step 1: 找到最近点
    float min_dis = 1e9f;
    int nearest_idx = start_index;
    for (int i = start_index; i < path_size; i++) {
        float d = hypot(path[i].x - odom_pose[0], path[i].y - odom_pose[1]);
        if (d < min_dis) {
            min_dis = d;
            nearest_idx = i;
        }
    }
    
    // Step 2: 找 lookahead 点
    float lookahead = 1.5f;
    int target_idx = nearest_idx;
    for (int i = nearest_idx; i < path_size; i++) {
        float d = hypot(path[i].x - path[nearest_idx].x, path[i].y - path[nearest_idx].y);
        if (d >= lookahead) {
            target_idx = i;
            break;
        }
    }
    
    // Step 3: 防卡机制（在设置目标信息之前）
    if (target_idx <= last_target_idx) {
        stuck_counter++;
        if (stuck_counter > 10) {
            if (target_idx < path_size - 1) {
                target_idx++;
                std::cout << "GoalHandler: Force advancing to " << target_idx << std::endl;
            }
            stuck_counter = 0;
        }
    } else {
        stuck_counter = 0;
    }
    
    
    // Step 4: 设置目标信息（在防卡之后，这样强制推进的点也会生效）
    param->relative_goal_x_ = path[target_idx].x - odom_pose[0];
    param->relative_goal_y_ = path[target_idx].y - odom_pose[1];
    param->relative_goal_dis_ = hypot(param->relative_goal_x_, param->relative_goal_y_);
    param->target_direction_ = 
        std::atan2(param->relative_goal_y_, param->relative_goal_x_) * 180.0 / M_PI;
    
    // Step 5: 推进 start_index
    if (min_dis < 0.3f && start_index < path_size - 1) {
        start_index++;
    }
    
    last_target_idx = target_idx;
    
    std::cout << "nearest_idx: " << nearest_idx 
              << ", target_idx: " << target_idx
              << ", min_dis: " << min_dis
              << ", target_dir: " << param->target_direction_ << std::endl;
}
#endif

#if 1
void PathSelection(EdgeFollowContext& context_data) {
  auto& plan_edge_follow_params = context_data.plan_edge_follow_params;
  if (!plan_edge_follow_params) {
    std::cerr << "plan_edge_follow_params is nullptr" << std::endl;
    return;
  }

  auto& correspondences = plan_edge_follow_params->correspondences;

  auto& path_list = plan_edge_follow_params->path_list_;
  auto& end_dir_path_list = plan_edge_follow_params->end_dir_path_list_;
  auto& clear_path_list = plan_edge_follow_params->clear_path_list_;
  auto& path_penalty_list = plan_edge_follow_params->path_penalty_list_;
  auto& clear_path_per_group_score =
      plan_edge_follow_params->clear_path_per_group_score_;

  float vehicle_length_front = plan_edge_follow_params->vehicle_length_front_;
  float vehicle_length_rear = plan_edge_follow_params->vehicle_length_rear_;
  float vehicle_width = plan_edge_follow_params->vehicle_width_;

  auto path_num = plan_edge_follow_params->path_num_;
  auto group_num = plan_edge_follow_params->group_num_;
  float adjacent_range = plan_edge_follow_params->adjacent_range_;
  float path_range = plan_edge_follow_params->adjacent_range_;
  float path_range_step = plan_edge_follow_params->path_range_step_;
  float path_scale_step = plan_edge_follow_params->path_scale_step_;
  float path_scale = plan_edge_follow_params->path_scale_;
  float min_path_scale = plan_edge_follow_params->min_path_scale_;
  float min_path_range = plan_edge_follow_params->min_path_range_;

  float relative_goal_x = plan_edge_follow_params->relative_goal_x_;
  float relative_goal_y = plan_edge_follow_params->relative_goal_y_;
  float relative_goal_dis = plan_edge_follow_params->relative_goal_dis_;

  std::cout << "get relative_goal x:" << relative_goal_x
            << ", y:" << relative_goal_y << ", dis:" << relative_goal_dis
            << std::endl;

  float target_dir = plan_edge_follow_params->target_direction_;
  float goal_clear_range = plan_edge_follow_params->goal_clear_range_;
  const bool check_obstacle = plan_edge_follow_params->check_obstacle_;
  const bool path_crop_by_goal = plan_edge_follow_params->path_crop_by_goal_;
  const bool dir_to_vehicle = plan_edge_follow_params->dir_to_vehicle_;
  const float dir_thre = plan_edge_follow_params->dir_thre_;
  const float dir_weight = plan_edge_follow_params->dir_weight_;

  const float grid_voxel_offset_x =
      plan_edge_follow_params->grid_voxel_offset_x_;
  const float grid_voxel_offset_y =
      plan_edge_follow_params->grid_voxel_offset_y_;
  const float grid_voxel_size = plan_edge_follow_params->grid_voxel_size_;
  auto grid_voxel_num_x = plan_edge_follow_params->grid_voxel_num_x_;
  auto grid_voxel_num_y = plan_edge_follow_params->grid_voxel_num_y_;
  const float search_radius = plan_edge_follow_params->search_radius_;
  const float obstacle_height_thre =
      plan_edge_follow_params->obstacle_height_thre_;
  const float ground_height_thre = plan_edge_follow_params->ground_height_thre_;
  const float cost_height_thre = plan_edge_follow_params->cost_height_thre_;
  const float cost_score = plan_edge_follow_params->cost_score_;
  const bool check_rot_obstacle = plan_edge_follow_params->check_rot_obstacle_;
  const bool use_terrain_analysis =
      plan_edge_follow_params->use_terrain_analysis_;
  int point_per_path_thre = plan_edge_follow_params->point_per_path_thre_;
  const bool two_way_drive = plan_edge_follow_params->two_way_drive_;

  if (!two_way_drive) {
    if (target_dir > 90.0)
      target_dir = 90.0;
    else if (target_dir < -90.0)
      target_dir = -90.0;
  }

  auto& point_cloud = plan_edge_follow_params->point_cloud_;

  bool path_found = false;
  while (path_scale >= min_path_scale && path_range >= min_path_range) {
    for (int i = 0; i < 36 * path_num; i++) {
      clear_path_list[i] = 0;
      path_penalty_list[i] = 0;
    }
    for (int i = 0; i < 36 * group_num; i++) {
      clear_path_per_group_score[i] = 0;
    }

    float min_obs_ang_cw = -180.0;
    float min_obs_ang_ccw = 180.0;
    float diameter_outer = sqrt(vehicle_length_front * vehicle_length_front +
                                vehicle_width / 2.0 * vehicle_width / 2.0);
    float diameter_inner = sqrt(vehicle_length_rear * vehicle_length_rear +
                                vehicle_width / 2.0 * vehicle_width / 2.0);

    float ang_offset_front_left =
        atan2(vehicle_width / 2.0, vehicle_length_front) * 180.0 / M_PI;
    float ang_offset_front_right =
        atan2(-vehicle_width / 2.0, vehicle_length_front) * 180.0 / M_PI;
    float ang_offset_rear_left =
        atan2(vehicle_width / 2.0, -vehicle_length_rear) * 180.0 / M_PI;
    float ang_offset_rear_right =
        atan2(-vehicle_width / 2.0, -vehicle_length_rear) * 180.0 / M_PI;

    int planner_point_cloud_size = point_cloud.size();
    for (int i = 0; i < planner_point_cloud_size; i++) {
      float x = point_cloud[i].x / path_scale;
      float y = point_cloud[i].y / path_scale;
      float h = point_cloud[i].intensity;
      float dis = sqrt(x * x + y * y);

      if (dis < path_range / path_scale &&
          (dis <= (relative_goal_dis + goal_clear_range) / path_scale ||
           !path_crop_by_goal) &&
          check_obstacle) {
        for (int rot_dir = 0; rot_dir < 36; rot_dir++) {
          float rot_ang = (10.0 * rot_dir - 180.0) * M_PI / 180;
          float ang_diff = fabs(target_dir - (10.0 * rot_dir - 180.0));
          if (ang_diff > 180.0) {
            ang_diff = 360.0 - ang_diff;
          }
          if ((ang_diff > dir_thre && !dir_to_vehicle) ||
              (fabs(10.0 * rot_dir - 180.0) > dir_thre &&
               fabs(target_dir) <= 90.0 && dir_to_vehicle) ||
              ((10.0 * rot_dir > dir_thre &&
                360.0 - 10.0 * rot_dir > dir_thre) &&
               fabs(target_dir) > 90.0 && dir_to_vehicle)) {
            continue;
          }
          float x2 = cos(rot_ang) * x + sin(rot_ang) * y;
          float y2 = -sin(rot_ang) * x + cos(rot_ang) * y;
          float scaleY = x2 / grid_voxel_offset_x +
                         search_radius / grid_voxel_offset_y *
                             (grid_voxel_offset_x - x2) / grid_voxel_offset_x;
          int indX = int((grid_voxel_offset_x + grid_voxel_size / 2 - x2) /
                         grid_voxel_size);
          int indY =
              int((grid_voxel_offset_y + grid_voxel_size / 2 - y2 / scaleY) /
                  grid_voxel_size);
          if (indX >= 0 && indX < grid_voxel_num_x && indY >= 0 &&
              indY < grid_voxel_num_y) {
            int ind = grid_voxel_num_y * indX + indY;
            int blocked_path_by_voxel_num = correspondences[ind].size();
            for (int j = 0; j < blocked_path_by_voxel_num; j++) {
              if (h > obstacle_height_thre || !use_terrain_analysis) {
                clear_path_list[path_num * rot_dir + correspondences[ind][j]]++;
              } else {
                if (path_penalty_list[path_num * rot_dir +
                                      correspondences[ind][j]] < h &&
                    h > ground_height_thre) {
                  path_penalty_list[path_num * rot_dir +
                                    correspondences[ind][j]] = h;
                }
              }
            }
          }
        }
      }

      if (dis < diameter_outer / path_scale &&
          (x > vehicle_length_front / path_scale ||
           x < -vehicle_length_rear / path_scale ||
           fabs(y) > vehicle_width / path_scale / 2.0) &&
          (h > obstacle_height_thre || !use_terrain_analysis) &&
          check_obstacle) {
        float ang_obs = atan2(y, x) * 180.0 / M_PI;
        if (dis > diameter_inner / path_scale) {
          if (min_obs_ang_ccw > ang_obs - ang_offset_front_left)
            min_obs_ang_ccw = ang_obs - ang_offset_front_left;
          if (min_obs_ang_cw < ang_obs - ang_offset_front_right)
            min_obs_ang_cw = ang_obs - ang_offset_front_right;
        } else {
          if (min_obs_ang_ccw > ang_obs - ang_offset_rear_right)
            min_obs_ang_ccw = ang_obs - ang_offset_rear_right;
          if (min_obs_ang_cw < ang_obs - ang_offset_rear_left)
            min_obs_ang_cw = ang_obs - ang_offset_rear_left;
        }
      }
      if (min_obs_ang_cw > 0)
        min_obs_ang_cw = 0;
      if (min_obs_ang_ccw < 0)
        min_obs_ang_ccw = 0;

      for (int i = 0; i < 36 * path_num; i++) {
        int rot_dir = int(i / path_num);
        float angDiff = fabs(target_dir - (10.0 * rot_dir - 180.0));
        if (angDiff > 180.0) {
          angDiff = 360.0 - angDiff;
        }
        if ((angDiff > dir_thre && !dir_to_vehicle) ||
            (fabs(10.0 * rot_dir - 180.0) > dir_thre &&
             fabs(target_dir) <= 90.0 && dir_to_vehicle) ||
            ((10.0 * rot_dir > dir_thre && 360.0 - 10.0 * rot_dir > dir_thre) &&
             fabs(target_dir) > 90.0 && dir_to_vehicle)) {
          continue;
        }
        if (clear_path_list[i] < point_per_path_thre) {
          float penaltyScore = 1.0 - path_penalty_list[i] / cost_height_thre;
          if (penaltyScore < cost_score)
            penaltyScore = cost_score;

          float dir_diff = fabs(target_dir - end_dir_path_list[i % path_num] -
                                (10.0 * rot_dir - 180.0));
          if (dir_diff > 360.0) {
            dir_diff -= 360.0;
          }
          if (dir_diff > 180.0) {
            dir_diff = 360.0 - dir_diff;
          }
          float rot_dirw;
          if (rot_dir < 18)
            rot_dirw = fabs(fabs(rot_dir - 9) + 1);
          else
            rot_dirw = fabs(fabs(rot_dir - 27) + 1);
          float score = (1 - sqrt(sqrt(dir_weight * dir_diff))) * rot_dirw *
                        rot_dirw * rot_dirw * rot_dirw * penaltyScore;
          // float score =
          //     (1 - sqrt(sqrt(dir_weight * dir_diff))) * rot_dirw * penaltyScore;
          if (score > 0) {
            clear_path_per_group_score[group_num * rot_dir +
                                       path_list[i % path_num]] += score;
          }
        }
      }
    }
    int selected_group_id = -1;
    float max_score = 0;
    for (int i = 0; i < 36 * group_num; i++) {
      int rot_dir = int(i / group_num);
      float rot_ang = (10.0 * rot_dir - 180.0) * M_PI / 180;
      float rot_deg = 10.0 * rot_dir;
      if (rot_deg > 180.0)
        rot_deg -= 360.0;
      if (max_score < clear_path_per_group_score[i] &&
          ((rot_ang * 180.0 / M_PI > min_obs_ang_cw &&
            rot_ang * 180.0 / M_PI < min_obs_ang_ccw) ||
           (rot_deg > min_obs_ang_cw && rot_deg < min_obs_ang_ccw &&
            two_way_drive) ||
           !check_rot_obstacle)) {
        max_score = clear_path_per_group_score[i];
        selected_group_id = i;
        std::cout << "New max: i=" << i << ", rot_dir=" << int(i / group_num)
                  << ", group=" << i % group_num
                  << ", score=" << clear_path_per_group_score[i] << std::endl;
      }
    }

    if (selected_group_id < 0) {
      if (path_scale >= min_path_scale + path_scale_step) {
        path_scale -= path_scale_step;
        path_range = adjacent_range * path_scale;
      } else {
        path_range -= path_range_step;
      }
    } else {
      path_found = true;
      context_data.plan_edge_follow_params->res_ = selected_group_id;
      std::cout << "found path " << path_found << ", id: " << selected_group_id
                << std::endl;
      break;
    }
  }
}
#endif

void PathSelection(EdgeFollowContext& context_data,Eigen::Vector3d odom_pos) {
  auto& plan_edge_follow_params = context_data.plan_edge_follow_params;
  if (!plan_edge_follow_params) {
    std::cerr << "plan_edge_follow_params is nullptr" << std::endl;
    return;
  }

  auto& correspondences = plan_edge_follow_params->correspondences;

  auto& path_list = plan_edge_follow_params->path_list_;
  auto& end_dir_path_list = plan_edge_follow_params->end_dir_path_list_;
  auto& clear_path_list = plan_edge_follow_params->clear_path_list_;
  auto& path_penalty_list = plan_edge_follow_params->path_penalty_list_;
  auto& clear_path_per_group_score = plan_edge_follow_params->clear_path_per_group_score_;
  auto& start_paths = plan_edge_follow_params->start_paths_;
  auto& global_path = context_data.global_path;
  auto& clear_path_score = plan_edge_follow_params->clear_path_score_;
  auto paths = plan_edge_follow_params->paths_;
  float vehicle_length_front = plan_edge_follow_params->vehicle_length_front_;
  float vehicle_length_rear = plan_edge_follow_params->vehicle_length_rear_;
  float vehicle_width = plan_edge_follow_params->vehicle_width_;

  auto path_num = plan_edge_follow_params->path_num_;
  auto group_num = plan_edge_follow_params->group_num_;
  float adjacent_range = plan_edge_follow_params->adjacent_range_;
  float path_range = plan_edge_follow_params->adjacent_range_;
  float path_range_step = plan_edge_follow_params->path_range_step_;
  float path_scale_step = plan_edge_follow_params->path_scale_step_;
  float path_scale = plan_edge_follow_params->path_scale_;
  float min_path_scale = plan_edge_follow_params->min_path_scale_;
  float min_path_range = plan_edge_follow_params->min_path_range_;

  float relative_goal_x = plan_edge_follow_params->relative_goal_x_;
  float relative_goal_y = plan_edge_follow_params->relative_goal_y_;
  float relative_goal_dis = plan_edge_follow_params->relative_goal_dis_;

  std::cout << "get relative_goal x:" << relative_goal_x
            << ", y:" << relative_goal_y << ", dis:" << relative_goal_dis
            << std::endl;

  float target_dir = plan_edge_follow_params->target_direction_;
  float goal_clear_range = plan_edge_follow_params->goal_clear_range_;
  const bool check_obstacle = plan_edge_follow_params->check_obstacle_;
  const bool path_crop_by_goal = plan_edge_follow_params->path_crop_by_goal_;
  const bool dir_to_vehicle = plan_edge_follow_params->dir_to_vehicle_;
  const float dir_thre = plan_edge_follow_params->dir_thre_;
  const float dir_weight = plan_edge_follow_params->dir_weight_;

  const float grid_voxel_offset_x =
      plan_edge_follow_params->grid_voxel_offset_x_;
  const float grid_voxel_offset_y =
      plan_edge_follow_params->grid_voxel_offset_y_;
  const float grid_voxel_size = plan_edge_follow_params->grid_voxel_size_;
  auto grid_voxel_num_x = plan_edge_follow_params->grid_voxel_num_x_;
  auto grid_voxel_num_y = plan_edge_follow_params->grid_voxel_num_y_;
  const float search_radius = plan_edge_follow_params->search_radius_;
  const float obstacle_height_thre =
      plan_edge_follow_params->obstacle_height_thre_;
  const float ground_height_thre = plan_edge_follow_params->ground_height_thre_;
  const float cost_height_thre = plan_edge_follow_params->cost_height_thre_;
  const float cost_score = plan_edge_follow_params->cost_score_;
  const bool check_rot_obstacle = plan_edge_follow_params->check_rot_obstacle_;
  const bool use_terrain_analysis =
      plan_edge_follow_params->use_terrain_analysis_;
  int point_per_path_thre = plan_edge_follow_params->point_per_path_thre_;
  const bool two_way_drive = plan_edge_follow_params->two_way_drive_;

  float k_ref = 0.01;
  float k_dir = 0.0;
  float k_obs = 50;

  if (!two_way_drive) {
    if (target_dir > 90.0)
      target_dir = 90.0;
    else if (target_dir < -90.0)
      target_dir = -90.0;
  }

  auto& point_cloud = plan_edge_follow_params->point_cloud_;

  bool path_found = false;
  while (path_scale >= min_path_scale && path_range >= min_path_range) {
    for (int i = 0; i < 5 * path_num; i++) {
      clear_path_list[i] = 0;
      path_penalty_list[i] = 0;
      clear_path_score[i] = 0;
    }

    float min_obs_ang_cw = -180.0;
    float min_obs_ang_ccw = 180.0;
    float diameter_outer = sqrt(vehicle_length_front * vehicle_length_front +
                                vehicle_width / 2.0 * vehicle_width / 2.0);
    float diameter_inner = sqrt(vehicle_length_rear * vehicle_length_rear +
                                vehicle_width / 2.0 * vehicle_width / 2.0);

    float ang_offset_front_left =
        atan2(vehicle_width / 2.0, vehicle_length_front) * 180.0 / M_PI;
    float ang_offset_front_right =
        atan2(-vehicle_width / 2.0, vehicle_length_front) * 180.0 / M_PI;
    float ang_offset_rear_left =
        atan2(vehicle_width / 2.0, -vehicle_length_rear) * 180.0 / M_PI;
    float ang_offset_rear_right =
        atan2(-vehicle_width / 2.0, -vehicle_length_rear) * 180.0 / M_PI;

    int planner_point_cloud_size = point_cloud.size();
    for (int i = 0; i < planner_point_cloud_size; i++) {
      float x = point_cloud[i].x / path_scale;
      float y = point_cloud[i].y / path_scale;
      float h = point_cloud[i].intensity;
      float dis = sqrt(x * x + y * y);

      if (dis < path_range / path_scale &&
          (dis <= (relative_goal_dis + goal_clear_range) / path_scale ||
           !path_crop_by_goal) &&
          check_obstacle) {
        for (int rot_dir = 0; rot_dir < 5; rot_dir++) {
          float rot_ang = (10.0 * rot_dir - 20.0) * M_PI / 180;
          float ang_diff = fabs(target_dir - (10.0 * rot_dir - 20.0));
          if (ang_diff > 180.0) {
            ang_diff = 360.0 - ang_diff;
          }
          if ((ang_diff > dir_thre && !dir_to_vehicle) ||
              (fabs(10.0 * rot_dir - 20.0) > dir_thre &&
               fabs(target_dir) <= 90.0 && dir_to_vehicle) ||
              ((10.0 * rot_dir > dir_thre &&
                360.0 - 10.0 * rot_dir > dir_thre) &&
               fabs(target_dir) > 90.0 && dir_to_vehicle)) {
            continue;//过滤角度
          }
          float x2 = cos(rot_ang) * x + sin(rot_ang) * y;
          float y2 = -sin(rot_ang) * x + cos(rot_ang) * y;
          float scaleY = x2 / grid_voxel_offset_x +
                         search_radius / grid_voxel_offset_y *
                             (grid_voxel_offset_x - x2) / grid_voxel_offset_x;
          int indX = int((grid_voxel_offset_x + grid_voxel_size / 2 - x2) /
                         grid_voxel_size);
          int indY =
              int((grid_voxel_offset_y + grid_voxel_size / 2 - y2 / scaleY) /
                  grid_voxel_size);
          if (indX >= 0 && indX < grid_voxel_num_x && indY >= 0 &&
              indY < grid_voxel_num_y) {
            int ind = grid_voxel_num_y * indX + indY;
            int blocked_path_by_voxel_num = correspondences[ind].size();
            for (int j = 0; j < blocked_path_by_voxel_num; j++) {
              if (h > obstacle_height_thre || !use_terrain_analysis) {
                clear_path_list[path_num * rot_dir + correspondences[ind][j]]++;//合适角度内的轨迹如果碰撞则++
              } else {
                if (path_penalty_list[path_num * rot_dir +
                                      correspondences[ind][j]] < h &&
                    h > ground_height_thre) {
                  path_penalty_list[path_num * rot_dir +
                                    correspondences[ind][j]] = h;
                }
              }
            }
          }
        }
      }

      if (dis < diameter_outer / path_scale &&
          (x > vehicle_length_front / path_scale ||
           x < -vehicle_length_rear / path_scale ||
           fabs(y) > vehicle_width / path_scale / 2.0) &&
          (h > obstacle_height_thre || !use_terrain_analysis) &&
          check_obstacle) {
        float ang_obs = atan2(y, x) * 180.0 / M_PI;
        if (dis > diameter_inner / path_scale) {
          if (min_obs_ang_ccw > ang_obs - ang_offset_front_left)
            min_obs_ang_ccw = ang_obs - ang_offset_front_left;
          if (min_obs_ang_cw < ang_obs - ang_offset_front_right)
            min_obs_ang_cw = ang_obs - ang_offset_front_right;
        } else {
          if (min_obs_ang_ccw > ang_obs - ang_offset_rear_right)
            min_obs_ang_ccw = ang_obs - ang_offset_rear_right;
          if (min_obs_ang_cw < ang_obs - ang_offset_rear_left)
            min_obs_ang_cw = ang_obs - ang_offset_rear_left;
        }
      }
      if (min_obs_ang_cw > 0)
        min_obs_ang_cw = 0;
      if (min_obs_ang_ccw < 0)
        min_obs_ang_ccw = 0;
    }

    for (int j = 0; j < 5 * path_num; j++) {
      int rot_dir = int(j / path_num);
      // std::cout<<"the "<<j << "path"<<std::endl;
      float angDiff = fabs(target_dir - (10.0 * rot_dir - 20.0));
      if (angDiff > 180.0) {
        angDiff = 360.0 - angDiff;
      }
      if ((angDiff > dir_thre && !dir_to_vehicle) ||
          (fabs(10.0 * rot_dir - 20.0) > dir_thre &&
           fabs(target_dir) <= 90.0 && dir_to_vehicle) ||
          ((10.0 * rot_dir > dir_thre && 360.0 - 10.0 * rot_dir > dir_thre) &&
           fabs(target_dir) > 90.0 && dir_to_vehicle)) {
        continue;
      }
      if (clear_path_list[j] <point_per_path_thre ) {
        float obs_score = exp(-k_obs * path_penalty_list[j]);

        //路径贴合分数
        float rot_ang = (10.0 * rot_dir - 20.0) * M_PI / 180;
        int start_path_length = paths[j%path_num].size();
        float ref_error = 0.0;
        int total_cal_idx = 0.0;
        for (int  k = 0; k < start_path_length; k+=10)
        {
          auto point = paths[j%path_num][k];
          float x = path_scale*(cos(rot_ang) * point.x - sin(rot_ang) * point.y);
          float y = path_scale*(sin(rot_ang) * point.x + cos(rot_ang) * point.y);
          float w_x = odom_pos[0] + (cos(odom_pos[2]) * x - sin(odom_pos[2]) * y);
          float w_y = odom_pos[1] + (sin(odom_pos[2]) * x + cos(odom_pos[2]) * y);
          float d = ComputeDistanceToPath(w_x,w_y,global_path);
          ref_error += d; 
          total_cal_idx++;
        }
        ref_error /= total_cal_idx;
        float ref_score = exp(-k_ref * ref_error); 
        
        //方向分数
        float dir_diff = fabs(target_dir - end_dir_path_list[j % path_num] -(10.0 * rot_dir - 20.0));
        if (dir_diff > 360.0) {
          dir_diff -= 360.0;
        }
        if (dir_diff > 180.0) {
          dir_diff = 360.0 - dir_diff;
        }
        float dir_score = exp(-k_dir * dir_diff * dir_diff);
        float score =  obs_score * ref_score * dir_score;
        if (score > 0) {
          clear_path_score[j] += score;
          // std::cout << "the j:"<<j <<"path score: "<<score<<std::endl;
        }
      }
    }

    int selected_id = -1;
    float max_score = 0;
    for (int i = 0; i < 5 * path_num; i++) {
      int rot_dir = int(i / path_num);
      float rot_ang = (10.0 * rot_dir - 20.0) * M_PI / 180;
      float rot_deg = 10.0 * rot_dir;
      if (rot_deg > 180.0)
        rot_deg -= 360.0;
      if (max_score < clear_path_score[i] &&
          ((rot_ang * 180.0 / M_PI > min_obs_ang_cw &&
            rot_ang * 180.0 / M_PI < min_obs_ang_ccw) ||
           (rot_deg > min_obs_ang_cw && rot_deg < min_obs_ang_ccw &&
            two_way_drive) ||
           !check_rot_obstacle)) {
        max_score = clear_path_score[i];
        selected_id = i;
        std::cout << "New max: i=" << i << ", score=" << clear_path_score[i] << std::endl;
      }
    }
    
    if (selected_id < 0) {
      if (path_scale >= min_path_scale + path_scale_step) {
        path_scale -= path_scale_step;
        path_range = adjacent_range * path_scale;
      } else {
        path_range -= path_range_step;
      }
    } else {
      path_found = true;
      context_data.plan_edge_follow_params->res_ = selected_id;
      std::cout << "found path " << path_found << ", id: " << selected_id
                << std::endl;
      break;
    }
  }
}



float PointToSegmentDistance(
  float px, float py,
  float x1, float y1,
  float x2, float y2)
{
  float dx = x2 - x1;
  float dy = y2 - y1;

  if (dx * dx + dy * dy < 1e-6) {
      return hypot(px - x1, py - y1);
  }

  float t =
      ((px - x1) * dx + (py - y1) * dy) /
      (dx * dx + dy * dy);

  t = std::max(0.0f, std::min(1.0f, t));

  float proj_x = x1 + t * dx;
  float proj_y = y1 + t * dy;

  return hypot(px - proj_x, py - proj_y);
}

float ComputeDistanceToPath(
  float x,
  float y,
  const std::vector<PointXYYAW>& global_path)
{
  float min_dist = 1e9;

  for (size_t i = 0; i + 1 < global_path.size(); i++) {

      float d = PointToSegmentDistance(
          x, y,
          global_path[i].x,
          global_path[i].y,
          global_path[i + 1].x,
          global_path[i + 1].y);

      if (d < min_dist) {
          min_dist = d;
      }
  }

  return min_dist;
}