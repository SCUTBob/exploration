#pragma once

#include <cstdint>
#include <cstddef>
#include <cmath>
#include <functional>
#include <string>
#include <unordered_set>
#include <vector>



struct Point2i
{
    Point2i(int _x, int _y)
        : x(_x), y(_y)
    {
    }

    int x;
    int y;

    bool operator==(const Point2i &other) const
    {
        return x == other.x && y == other.y;
    }
};

struct Point2iHash
{
    size_t operator()(const Point2i &p) const
    {
        // 将x和y转换为无符号64位整数
        uint64_t x64 = static_cast<uint64_t>(static_cast<uint32_t>(p.x));
        uint64_t y64 = static_cast<uint64_t>(static_cast<uint32_t>(p.y));

        // 左移32位后与另一个值按位或
        uint64_t hash_val = (x64 << 32) | y64;

        // 返回64位哈希值的长度可能大于size_t，使用标准库哈希进行适配
        return std::hash<uint64_t>{}(hash_val);
    }
};

struct Point2f
{
    Point2f(float _x, float _y)
        : x(_x), y(_y)
    {
    }
    Point2f() = default;
    float x;
    float y;
};

struct Pose2f
{
    Pose2f() = default;
    Pose2f(float _x, float _y, float _theta)
        : x(_x), y(_y), theta(_theta)
    {
    }

    float x;
    float y;
    float theta;
};





enum class GridObsType : uint8_t
{
    NORMAL_OBS = 1 << 0,
    MARK_OBS = 1 << 1,
};
struct PointXYYAW
{
    float x = 0.0f;
    float y = 0.0f;
    float yaw = 0.0f;

    PointXYYAW() = default;

    PointXYYAW(float _x, float _y,float _yaw = 0.0f)
        : x(_x), y(_y), yaw(_yaw)
    {
    }
};
//intensity:语义信息
struct PointXYI
{
    float x = 0.0f;
    float y = 0.0f;
    float intensity = 0.0f;

    PointXYI() = default;

    PointXYI(float _x, float _y,float _i = 0.0f)
        : x(_x), y(_y), intensity(_i)
    {
    }
};
struct ObstacleGridInfo
{
    // FOV坐标系下，障碍物的格子
    std::unordered_set<Point2i, Point2iHash> obstacle_grids;
    // FOV坐标系下，障碍物的轮廓
    std::vector<std::vector<Point2i>> obstacle_contours;
    // FOV坐标系下，障碍物射线投影后的格子，表示不可以擦除的区域
    std::unordered_set<Point2i, Point2iHash> obstacle_ray_grids;
};

struct PointCloud2f
{
    float cur_pose_x = 0.0f;
    float cur_pose_y = 0.0f;
    float cur_pose_yaw = 0.0f;
    std::vector<Point2f> point_cloud;
};

struct CollisionInfo
{
    bool is_collision = false;
    float collision_dist = 0;
};

