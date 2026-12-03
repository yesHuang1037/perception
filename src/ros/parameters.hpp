#pragma once

#include <ly_sensing/ly_sensing.hpp>
#include <rclcpp/node.hpp>

#include <array>
#include <string>

namespace ly_sensing::ros {

struct InputConfig {
    std::string cloud_topic, odom_topic, map_frame, odom_child_frame;
    double sync_max_delay_sec;
    int sync_queue_size;
};

// 顺序与输出参数、发布器数组一致。
enum CloudLayer { Occupied, Inflated, Unknown, InflatedUnknown, Frontier, Esdf, EsdfNegative, LayerCount };

struct VisualizationConfig {
    bool enabled, publish_unknown;
    double rate_hz, esdf_slice_offset_z;
    Vec3 range;
    std::array<std::string, LayerCount> cloud_topics;
    std::string bounds_topic;
};

struct NodeConfig {
    InputConfig input;
    MapConfig map;
    VisualizationConfig visualization;
};

/// 声明只读 ROS 参数，并将 YAML 值转成建图和接入配置；值不合法时抛出异常。
NodeConfig loadParameters(rclcpp::Node & node);

}  // namespace ly_sensing::ros
