#pragma once

#include <ly_sensing/terrain.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

namespace ly_sensing::ros {

sensor_msgs::msg::PointCloud2 terrainCloud(const TerrainGrid & grid, const std_msgs::msg::Header & header);

sensor_msgs::msg::PointCloud2 terrainSurfacesCloud(const std::vector<TerrainSurface> & surfaces,
    const std_msgs::msg::Header & header);

}  // namespace ly_sensing::ros
