#include "parameters.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace ly_sensing::ros {
namespace {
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

    Vec3 xyz(const std::string & name, const Vec3 & fallback) {
        const auto values = array(name, {fallback.x(), fallback.y(), fallback.z()});
        return {values[0], values[1], values[2]};
    }

private:
    rclcpp::Node & node_;
};
}  // namespace

bool validFrame(const std::string & frame) {
    return !frame.empty() && frame.front() != '/' && std::none_of(frame.begin(), frame.end(),
        [](unsigned char c) { return std::isspace(c); });
}

NodeConfig loadParameters(rclcpp::Node & node) {
    const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
    if (overrides.count("input.map_frame")) {
        throw std::invalid_argument("input.map_frame was removed; set map.integration_frame for storage "
            "and visualization.output_frame for output; input frames now come from message headers");
    }
    Parameters p(node);
    NodeConfig config{};
    auto & input = config.input;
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

    auto & map = config.map;
    config.integration_frame = p.frame("map.integration_frame", "odom");
    map.resolution = p.get("map.resolution", map.resolution);
    map.map_size_d = p.xyz("map.size", map.map_size_d);
    const auto heights = p.array("map.virtual_height_range", {map.virtual_ground_height, map.virtual_ceil_height});
    map.virtual_ground_height = heights[0];
    map.virtual_ceil_height = heights[1];
    map.map_sliding_en = p.get("map.sliding.enabled", map.map_sliding_en);
    map.map_sliding_thresh = p.get("map.sliding.threshold", map.map_sliding_thresh);
    map.fix_map_origin = p.xyz("map.sliding.fixed_origin", map.fix_map_origin);
    map.inflation_resolution = p.get("map.inflation.resolution", map.inflation_resolution);
    map.inflation_step = p.integer("map.inflation.steps", map.inflation_step, 0, 15);
    map.unk_inflation_en = p.get("map.inflation.unknown_enabled", map.unk_inflation_en);
    map.unk_inflation_step = p.integer("map.inflation.unknown_steps", map.unk_inflation_step, 0, 15);
    map.unk_thresh = p.get("map.inflation.unknown_threshold", map.unk_thresh);
    map.frontier_extraction_en = p.get("map.frontier.enabled", map.frontier_extraction_en);
    map.esdf_en = p.get("map.esdf.enabled", map.esdf_en);
    map.esdf_resolution = p.get("map.esdf.resolution", map.esdf_resolution);
    map.esdf_local_update_box = p.xyz("map.esdf.update_box", map.esdf_local_update_box);
    map.point_filt_num = p.integer("map.filter.point_stride", map.point_filt_num, 1);
    map.intensity_filter_en = p.get("map.filter.intensity_enabled", map.intensity_filter_en);
    map.intensity_thresh = p.get("map.filter.intensity_min", map.intensity_thresh);
    map.raycasting_en = p.get("map.raycasting.enabled", map.raycasting_en);
    map.batch_update_size = p.integer("map.raycasting.batch_size", map.batch_update_size, 1);
    map.local_update_box_d = p.xyz("map.raycasting.update_box", map.local_update_box_d);
    const auto ray_range = p.array("map.raycasting.range", {map.raycast_range_min, map.raycast_range_max});
    map.raycast_range_min = ray_range[0];
    map.raycast_range_max = ray_range[1];
    map.fading_en = p.get("map.fading.enabled", map.fading_en);
    map.fading_timeout_sec = p.get("map.fading.timeout_sec", map.fading_timeout_sec);
    map.p_hit = p.get("map.probability.hit", map.p_hit);
    map.p_miss = p.get("map.probability.miss", map.p_miss);
    map.p_min = p.get("map.probability.min", map.p_min);
    map.p_max = p.get("map.probability.max", map.p_max);
    map.p_occ = p.get("map.probability.occupied", map.p_occ);
    map.p_free = p.get("map.probability.free", map.p_free);

    const bool terrain_enabled = p.get("map.terrain.enabled", false);
    TerrainConfig terrain;
    const auto size_xy = p.array("map.terrain.size_xy", {terrain.size_x_m, terrain.size_y_m});
    terrain.size_x_m = size_xy[0];
    terrain.size_y_m = size_xy[1];
    terrain.resolution_m = p.get("map.terrain.resolution_m", terrain.resolution_m);
    terrain.tracking_height_m = p.get("map.terrain.tracking_height_m", terrain.tracking_height_m);
    terrain.cluster_band_m = p.get("map.terrain.cluster_band_m", terrain.cluster_band_m);
    terrain.fit_tolerance_m = p.get("map.terrain.fit_tolerance_m", terrain.fit_tolerance_m);
    terrain.seed_radius_m = p.get("map.terrain.seed_radius_m", terrain.seed_radius_m);
    terrain.seed_tolerance_m = p.get("map.terrain.seed_tolerance_m", terrain.seed_tolerance_m);
    terrain.max_connection_height_m = p.get("map.terrain.max_connection_height_m",
        terrain.max_connection_height_m);
    terrain.min_step_height_m = p.get("map.terrain.min_step_height_m", terrain.min_step_height_m);
    if (terrain_enabled) config.terrain = terrain;

    auto & viz = config.visualization;
    viz.output_frame = p.frame("visualization.output_frame", "", true);
    if (viz.output_frame.empty()) viz.output_frame = config.integration_frame;
    viz.enabled = p.get("visualization.enabled", true);
    viz.publish_unknown = p.get("visualization.publish_unknown", false);
    viz.rate_hz = p.get("visualization.rate_hz", 5.0);
    viz.range = p.xyz("visualization.range", {12.0, 12.0, 4.0});
    viz.esdf_slice_offset_z = p.get("visualization.esdf_slice_offset_z", -0.5);
    if (!std::isfinite(viz.rate_hz) || viz.rate_hz < 0.01 || viz.rate_hz > 1000.0) {
        throw std::invalid_argument("visualization.rate_hz: expected a finite rate in [0.01, 1000] Hz");
    }
    if (viz.range.minCoeff() <= 0.0) {
        throw std::invalid_argument("visualization.range: expected three positive sizes");
    }
    if (!std::isfinite(viz.esdf_slice_offset_z)) {
        throw std::invalid_argument("visualization.esdf_slice_offset_z: expected a finite height offset");
    }
    viz.cloud_topics = {
        p.text("visualization.topics.occ", "~/map/occ"),
        p.text("visualization.topics.inf_occ", "~/map/inf_occ"),
        p.text("visualization.topics.unk", "~/map/unk"),
        p.text("visualization.topics.inf_unk", "~/map/inf_unk"),
        p.text("visualization.topics.frontier", "~/map/frontier"),
        p.text("visualization.topics.esdf", "~/map/esdf"),
        p.text("visualization.topics.esdf_negative", "~/map/esdf/neg")
    };
    viz.bounds_topic = p.text("visualization.topics.map_bound", "~/map/map_bound");
    return config;
}

}  // namespace ly_sensing::ros
