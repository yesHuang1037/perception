#pragma once
#include "input_parameters.hpp"
#include <ly_sensing/terrain.hpp>

namespace ly_sensing::ros {
struct TerrainNodeConfig {
    InputConfig input;
    TerrainConfig terrain;
    bool enabled{};
    std::string integration_frame;
};
TerrainNodeConfig loadTerrainParameters(rclcpp::Node & node);
}  // namespace ly_sensing::ros
