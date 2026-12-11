#pragma once

#include <ly_sensing/ly_sensing.hpp>
#include "input_parameters.hpp"
#include <rclcpp/node.hpp>

#include <array>
#include <optional>
#include <string>

namespace ly_sensing::ros {

// 顺序与输出参数、发布器数组一致。
enum CloudLayer { Occupied, Inflated, Unknown, InflatedUnknown, Frontier, Esdf, EsdfNegative, LayerCount };

struct VisualizationConfig {
    bool enabled, publish_unknown;
    double rate_hz, esdf_slice_offset_z;
    Vec3 range;
    std::array<std::string, LayerCount> cloud_topics;
    std::string bounds_topic, output_frame;
};

struct NodeConfig {
    InputConfig input;
    MapConfig map;
    std::string integration_frame;
    VisualizationConfig visualization;
};

/// TF 帧名非空、不带前导斜杠且不含空白字符。
bool validFrame(const std::string & frame);

/// 声明只读 ROS 参数，并将 YAML 值转成建图和接入配置；值不合法时抛出异常。
NodeConfig loadParameters(rclcpp::Node & node);

}  // namespace ly_sensing::ros
