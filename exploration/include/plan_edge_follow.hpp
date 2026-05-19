#pragma once
#include "edge_follow_context.hpp"
#include "data_type.hpp"
#include <cmath>
#include <iostream>
int ReadPlyHeader(FILE* filePtr);
void Readstart_paths(EdgeFollowContext& context_data);
void ReadPaths(EdgeFollowContext& context_data);
void ReadPathList(EdgeFollowContext& context_data);
void ReadCorrespondences(EdgeFollowContext& context_data);
void GoalHandler(EdgeFollowContext& context_data,Eigen::Vector3d odom_pose);
void PathSelection(EdgeFollowContext& context_data);