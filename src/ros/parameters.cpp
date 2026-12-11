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
NodeConfig loadParameters(rclcpp::Node & node) {
    const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
    if (overrides.count("input.map_frame")) {
        throw std::invalid_argument("input.map_frame was removed; set map.integration_frame for storage "
            "and visualization.output_frame for output; input frames now come from message headers");
    }
    rejectLegacyTerrain(node);
    Parameters p(node);
    NodeConfig config{};
    config.input = loadInput(p);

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
