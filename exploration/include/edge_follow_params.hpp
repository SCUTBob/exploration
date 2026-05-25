#pragma once

#include "data_type.hpp"
#include <eigen3/Eigen/Dense>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>


#define PLOTPATHSET 1

struct PlanEdgeFollowParams
{
    std::string path_folder_ = "/home/orbbec/IsaacSim-ros_workspaces/humble_ws/src/navigation/exploration/path";
    double vehicle_length_front_ = 0.43;
    double vehicle_length_rear_ = 0.15;
    double vehicle_width_ = 0.4;

    bool two_way_drive_ = false;
    double laser_voxel_size_ = 0.02;
    double terrain_voxel_size_ = 0.2;
    bool use_terrain_analysis_ = false;
    bool check_obstacle_ = true;
    bool check_rot_obstacle_ = true;
    double adjacent_range_ = 2.0;
    double obstacle_height_thre_ = 0.2;
    double ground_height_thre_ = 0.1;
    double cost_height_thre_ = 0.1;
    double cost_score_ = 0.02;
    bool use_cost_ = false;
    const int laser_cloud_stack_num_ = 1;
    int laser_cloud_count_ = 0;
    int point_per_path_thre_ = 1;
    double min_rel_z_ = -0.5;
    double max_rel_z_ = 0.25;
    double max_speed_ = 1.0;
    double dir_weight_ = 0.02;
    double dir_thre_ = 90.0;
    //当为 false（默认值）时：规划器以目标方向为基准，过滤掉偏离目标太远的路径。
    //当为 true 时：规划器以车辆当前车头方向为基准进行过滤，同时根据目标点在前方还是后方来决定搜索范围。
    bool dir_to_vehicle_ = false;
    double path_scale_ = 1.0;
    double min_path_scale_ = 1.0;
    double path_scale_step_ = 0.25;
    bool path_scale_by_speed_ = false;
    double min_path_range_ = 1.0;
    double path_range_step_ = 0.25;
    bool path_range_by_speed_ = false;
    bool path_crop_by_goal_ = true;
    bool autonomy_mode_ = true;
    double autonomy_speed_ = 1.0;



    //路径相关
    static constexpr int path_num_ = 361;//343 //路径的个数
    static constexpr int group_num_ = 19;//7
    float grid_voxel_size_ = 0.02;
    float search_radius_ = 0.45;//搜索半径
    float grid_voxel_offset_x_ = 2;//网格x偏移
    float grid_voxel_offset_y_ = 2;//网格y偏移
    static constexpr int grid_voxel_num_x_ = 101;//网格x数量
    static constexpr int grid_voxel_num_y_ = 201;//网格y数量 = 2 * grid_voxel_offset_y_ / grid_voxel_size_
    static constexpr int grid_voxel_num_ = grid_voxel_num_x_ * grid_voxel_num_y_;//网格总数


    std::vector<Point2f> planner_cloud_crop_;
    std::vector<std::vector<Point2f>> start_paths_ = std::vector<std::vector<Point2f>>(group_num_);

    std::vector<std::vector<Point2f>> paths_ = std::vector<std::vector<Point2f>>(path_num_);
    std::vector<Point2f> free_paths_;


    int path_list_[path_num_] = {0};
    float end_dir_path_list_[path_num_] = {0};
    int clear_path_list_[5 * path_num_] = {0};
    float path_penalty_list_[5 * path_num_] = {0};
    float clear_path_per_group_score_[5 * group_num_] = {0};
    float clear_path_score_[5 * path_num_] = {0};
    std::vector<int> correspondences[grid_voxel_num_];


    float odom_time_ = 0;

    float vehicle_roll_ = 0, vehicle_pitch_ = 0, vehicle_yaw_ = 0;
    float vehicle_x_ = 0, vehicle_y_ = 0, vehicle_z_ = 0;


    std::vector<PointXYI> point_cloud_;//接受input点云数据，要求已经对齐到车体坐标系

    float relative_goal_x_ = 0;
    float relative_goal_y_ = 0;
    float relative_goal_dis_ = 0;
    float goal_clear_range_ = 0.05;
    float car_linear_ = 0;
    float target_direction_ = 0;
    int res_{-1};


    float static_goal_x_{0};
    float static_goal_y_{0};
};

