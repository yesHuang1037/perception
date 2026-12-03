#pragma once

#include "parameters.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace ly_sensing::ros {

class Visualization {
public:
    Visualization(rclcpp::Node & node, const NodeConfig & config);

    /// 发布本次地图快照的各显示层；位姿和 header 对应最近已提交帧。
    void publish(const LySensing & map, const Vec3 & lidar_position, const std_msgs::msg::Header & header);

private:
    using CloudPublisher = rclcpp::Publisher<sensor_msgs::msg::PointCloud2>;
    std::array<CloudPublisher::SharedPtr, LayerCount> clouds_{};
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr bounds_;
    VisualizationConfig config_;
};

}  // namespace ly_sensing::ros
