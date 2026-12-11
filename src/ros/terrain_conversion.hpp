#pragma once
#include <ly_sensing/terrain.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
namespace ly_sensing::ros {
/// 只读取有限 XYZ，保留原始坐标；支持行填充和大小端，不要求 intensity。
TerrainPoints readTerrainCloud(const sensor_msgs::msg::PointCloud2 & message);
}  // namespace ly_sensing::ros
