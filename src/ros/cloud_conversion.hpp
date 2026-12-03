#pragma once

#include <ly_sensing/ly_sensing.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace ly_sensing::ros {

/// 读取 PointCloud2 的 float32 XYZ；跳过非有限点，支持行填充和两种字节序。
/// 要求强度时同时读取 float32 intensity；字段或布局无效时抛出 std::invalid_argument。
PointCloud readCloud(const sensor_msgs::msg::PointCloud2 & message, bool require_intensity);

}  // namespace ly_sensing::ros
