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
void PathSelection(EdgeFollowContext& context_data,Eigen::Vector3d odom_pos);
float PointToSegmentDistance(float px, float py,float x1, float y1,float x2, float y2);
float ComputeDistanceToPath(float x,float y,const std::vector<PointXYYAW>& global_path);