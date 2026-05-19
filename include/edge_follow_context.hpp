#pragma once

#include <unordered_map>
#include "edge_follow_params.hpp"
#include <memory> 
struct EdgeFollowContext
{
    ~EdgeFollowContext() = default;

    /***需要恢复的数据 start***/
    // 所有需要沿的边界
    std::vector<PointXYYAW> global_path;
    int start_path_index = 0;
    bool edge_follow_finish;
    int stuck_counter = 0;
    int last_target_idx = 0;
    // 当前需要沿的边界索引
    int cur_boundary_path_index = 0;

    // 当前边界中，起始点的索引
    int cur_boundary_start_point_index = 0;

    // 已经沿过的格子

    // 已沿边点的标记信息

    /***需要恢复的数据 end***/

    /*规划沿边参数*/
    std::shared_ptr<PlanEdgeFollowParams> plan_edge_follow_params = nullptr;
};
