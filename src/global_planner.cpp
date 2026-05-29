#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <vector>
#include <cmath>

class CustomPathPublisher : public rclcpp::Node
{
public:
    CustomPathPublisher() : Node("custom_path_publisher")
    {
        publisher_ = this->create_publisher<nav_msgs::msg::Path>("/global_plan", 10);
        timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&CustomPathPublisher::publish_path, this));
        path_points_ = generate_custom_path();
        RCLCPP_INFO(this->get_logger(), "已生成包含 %zu 个带方向的自定义路径点。", path_points_.size());
    }

private:
    // struct Point { double x, y, z; };

    // 辅助函数：将角度（弧度）转换为四元数 (绕 Z 轴旋转)
    geometry_msgs::msg::Quaternion get_orientation(double yaw) {
        geometry_msgs::msg::Quaternion q;
        q.x = 0.0;
        q.y = 0.0;
        q.z = sin(yaw / 2.0);
        q.w = cos(yaw / 2.0);
        return q;
    }
    // 假设这是你的 Point 结构体
    struct Point {
        double x, y, z;
    };

    // 计算二项式系数 (用于贝塞尔曲线公式)
    double binomialCoefficient(int n, int k) {
        if (k < 0 || k > n) return 0;
        if (k == 0 || k == n) return 1;
        double res = 1;
        for (int i = 0; i < k; ++i) {
            res = res * (n - i) / (i + 1);
        }
        return res;
    }

    // 计算 N 阶贝塞尔曲线上的单点坐标
    Point bezierPoint(double t, const std::vector<std::pair<double, double>>& controls) {
        int n = controls.size() - 1;
        double x = 0.0, y = 0.0;
        for (int i = 0; i <= n; ++i) {
            double bernstein = binomialCoefficient(n, i) * std::pow(1 - t, n - i) * std::pow(t, i);
            x += controls[i].first * bernstein;
            y += controls[i].second * bernstein;
        }
        return {x, y, 0.0};
    }
#if 0
    std::vector<Point> generate_custom_path()
    {
        // 定义5个核心顶点
        std::vector<std::pair<double, double>> waypoints = {
            {1.0, 0.0},       // 起点
            {23.0, 0.0},      // 顶点2
            {23.0, -23.0},    // 顶点3
            {-23.0, -23.0},   // 顶点4
            {-23.0, 23.0},     // 顶点5
            {23.0,23.0},
            {23.0,3.0}
        };
        
        std::vector<Point> path_points;
        for (size_t i = 0; i < waypoints.size(); ++i) {
            auto start_point = waypoints[i];
            auto end_point = (i == waypoints.size() - 1) ?  waypoints[i]: waypoints[i + 1];
            
            double distance = std::sqrt(std::pow(end_point.first - start_point.first, 2) + 
                                       std::pow(end_point.second - start_point.second, 2));
            int num_steps = static_cast<int>(std::round(distance)*5); 
            
            for (int j = 0; j < num_steps; ++j) {
                double ratio = static_cast<double>(j) / num_steps;
                double x = start_point.first + (end_point.first - start_point.first) * ratio;
                double y = start_point.second + (end_point.second - start_point.second) * ratio;
                path_points.push_back({x, y, 0.0});
            }
        }
        return path_points;
    }
#else
    std::vector<Point> generate_custom_path()
    {
        std::vector<std::pair<double, double>> waypoints = {
            {0.0, 0.0},
            {10.0, 0.0},
            {10.0, -10.0},
            {-10.0, -10.0},
            {-10.0, 10.0},
            {10.0, 10.0},
            {10.0, 3.0}
        };

        std::vector<Point> path_points;

        int steps_per_segment = 50;

        double tension = 0.25;

        for (size_t i = 0; i < waypoints.size() - 1; ++i)
        {
            auto p0 = waypoints[i];
            auto p3 = waypoints[i + 1];

            auto p_prev = (i == 0) ?
                p0 :
                waypoints[i - 1];

            auto p_next = (i >= waypoints.size() - 2) ?
                p3 :
                waypoints[i + 2];

            std::vector<std::pair<double, double>> controls(4);

            // 起点终点
            controls[0] = p0;
            controls[3] = p3;

            // 控制点1
            controls[1] = {
                p0.first + (p3.first - p_prev.first) * tension,
                p0.second + (p3.second - p_prev.second) * tension
            };

            // 控制点2
            controls[2] = {
                p3.first - (p_next.first - p0.first) * tension,
                p3.second - (p_next.second - p0.second) * tension
            };

            // 采样
            for (int j = 0; j < steps_per_segment; ++j)
            {
                double t =
                    static_cast<double>(j) / steps_per_segment;

                path_points.push_back(
                    bezierPoint(t, controls)
                );
            }
        }

        // 补最后一个点
        auto last = waypoints.back();

        path_points.push_back({
            last.first,
            last.second,
            0.0
        });

        return path_points;
    }
#endif

    void publish_path()
    {
        auto path_msg = nav_msgs::msg::Path();
        path_msg.header.stamp = this->get_clock()->now();
        path_msg.header.frame_id = "odom"; 

        for (size_t i = 0; i < path_points_.size(); ++i) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header.stamp = path_msg.header.stamp;
            pose.header.frame_id = "odom";
            pose.pose.position.x = path_points_[i].x;
            pose.pose.position.y = path_points_[i].y;
            pose.pose.position.z = path_points_[i].z;

            // --- 核心修改：计算并设置方向 ---
            if (i == 0) {
                // 第一个点：方向固定为 0
                pose.pose.orientation = get_orientation(0.0);
            } else {
                // 后续点：计算从上一个点指向当前点的方向
                double dx = path_points_[i].x - path_points_[i - 1].x;
                double dy = path_points_[i].y - path_points_[i - 1].y;
                double yaw = std::atan2(dy, dx); // 计算偏航角（弧度）
                pose.pose.orientation = get_orientation(yaw);
            }

            path_msg.poses.push_back(pose);
        }

        publisher_->publish(path_msg);
    }



    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<Point> path_points_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CustomPathPublisher>());
    rclcpp::shutdown();
    return 0;
}