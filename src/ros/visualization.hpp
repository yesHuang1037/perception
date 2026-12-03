#pragma once

#include "parameters.hpp"

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace ly_sensing::ros {

class Visualization {
public:
    Visualization(rclcpp::Node & node, const NodeConfig & config);

    /// 在建图系查询跟踪位置附近的数据，变换到 header.frame_id 后发布同一快照的所有显示层。
    void publish(const LySensing & map, const Vec3 & tracking_position, const std_msgs::msg::Header & header,
        const Eigen::Isometry3d & output_from_map);

private:
    using CloudPublisher = rclcpp::Publisher<sensor_msgs::msg::PointCloud2>;
    std::array<CloudPublisher::SharedPtr, LayerCount> clouds_{};
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr bounds_;
    VisualizationConfig config_;
};

}  // namespace ly_sensing::ros
