#pragma once

#include <Eigen/Core>
#include <rclcpp/node.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace ly_sensing::ros {
struct InputConfig {
    std::string cloud_topic, odom_topic, odom_child_frame, lidar_frame;
    double sync_max_delay_sec, tf_timeout_sec;
    int sync_queue_size;
};
inline bool validFrame(const std::string & frame) {
    return !frame.empty() && frame.front() != '/' && std::none_of(frame.begin(), frame.end(),
        [](unsigned char c) { return std::isspace(c); });
}

class Parameters {
public:
    explicit Parameters(rclcpp::Node & node) : node_{node} {}

    template<typename T>
    T get(const std::string & name, const T & fallback) {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        return node_.declare_parameter<T>(name, fallback, descriptor);
    }

    std::string text(const std::string & name, const char * fallback) {
        auto value = get<std::string>(name, fallback);
        if (value.empty() || std::any_of(value.begin(), value.end(),
            [](unsigned char c) { return std::isspace(c); })) {
            throw std::invalid_argument(name + ": expected a nonempty name without spaces");
        }
        return value;
    }

    std::string frame(const std::string & name, const char * fallback, bool allow_empty = false) {
        auto value = get<std::string>(name, fallback);
        if (!(allow_empty && value.empty()) && !validFrame(value)) {
            throw std::invalid_argument(name + ": expected a TF frame without whitespace or a leading '/'");
        }
        return value;
    }

    int integer(const std::string & name, int fallback, int low, int high = std::numeric_limits<int>::max()) {
        const auto value = get<int64_t>(name, fallback);
        if (value < low || value > high) {
            throw std::invalid_argument(name + ": expected an integer in [" +
                std::to_string(low) + ", " + std::to_string(high) + "]");
        }
        return static_cast<int>(value);
    }

    std::vector<double> array(const std::string & name, const std::vector<double> & fallback) {
        auto value = get(name, fallback);
        if (value.size() != fallback.size() || std::any_of(value.begin(), value.end(),
            [](double x) { return !std::isfinite(x); })) {
            throw std::invalid_argument(name + ": expected " + std::to_string(fallback.size()) +
                " finite numbers");
        }
        return value;
    }

    Eigen::Vector3d xyz(const std::string & name, const Eigen::Vector3d & fallback) {
        const auto values = array(name, {fallback.x(), fallback.y(), fallback.z()});
        return {values[0], values[1], values[2]};
    }

private:
    rclcpp::Node & node_;
};

inline void rejectLegacyTerrain(rclcpp::Node & node) {
    for (const auto & entry : node.get_node_parameters_interface()->get_parameter_overrides()) {
        if (entry.first.rfind("map.terrain.", 0) == 0)
            throw std::invalid_argument(entry.first +
                " was removed; migrate to terrain.* in terrain.yaml and terrain_analysis_node");
        if (entry.first == "terrain.below_probe_depth_m" || entry.first == "terrain.below_free_ratio")
            throw std::invalid_argument(entry.first + " was removed: raw point clouds do not prove free space");
    }
}
inline InputConfig loadInput(Parameters & p) {
    InputConfig input;
    input.cloud_topic = p.text("input.cloud_topic", "~/input/cloud");
    input.odom_topic = p.text("input.odom_topic", "~/input/odom");
    input.odom_child_frame = p.frame("input.odom_child_frame", "base_link");
    input.lidar_frame = p.frame("input.lidar_frame", "lidar_link");
    input.tf_timeout_sec = p.get("input.tf_timeout_sec", 0.05);
    if (!std::isfinite(input.tf_timeout_sec) || input.tf_timeout_sec < 0.0 || input.tf_timeout_sec > 60.0) {
        throw std::invalid_argument("input.tf_timeout_sec: expected a finite timeout in [0, 60] s");
    }
    input.sync_max_delay_sec = p.get("input.sync_max_delay_sec", 0.05);
    input.sync_queue_size = p.integer("input.sync_queue_size", 20, 2, 1000);
    if (!std::isfinite(input.sync_max_delay_sec) || input.sync_max_delay_sec < 1e-9 ||
        input.sync_max_delay_sec > 60.0) {
        throw std::invalid_argument("input.sync_max_delay_sec: expected 1 ns to 60 s");
    }

    return input;
}
}  // namespace ly_sensing::ros
