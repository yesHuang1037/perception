#include "terrain_parameters.hpp"

namespace ly_sensing::ros {
TerrainNodeConfig loadTerrainParameters(rclcpp::Node & node) {
    rejectLegacyTerrain(node);
    Parameters p(node);
    TerrainNodeConfig config;
    config.input = loadInput(p);
    config.integration_frame = p.frame("terrain.integration_frame", "map");
    const bool terrain_enabled = p.get("terrain.enabled", false);
    auto & terrain = config.terrain;
    const auto size_xy = p.array("terrain.size_xy", {terrain.size_x_m, terrain.size_y_m});
    terrain.size_x_m = size_xy[0];
    terrain.size_y_m = size_xy[1];
    terrain.resolution_m = p.get("terrain.resolution_m", terrain.resolution_m);
    terrain.tracking_height_m = p.get("terrain.tracking_height_m", terrain.tracking_height_m);
    terrain.cluster_band_m = p.get("terrain.cluster_band_m", terrain.cluster_band_m);
    terrain.fit_tolerance_m = p.get("terrain.fit_tolerance_m", terrain.fit_tolerance_m);
    terrain.seed_radius_m = p.get("terrain.seed_radius_m", terrain.seed_radius_m);
    terrain.seed_tolerance_m = p.get("terrain.seed_tolerance_m", terrain.seed_tolerance_m);
    terrain.max_connection_height_m = p.get("terrain.max_connection_height_m",
        terrain.max_connection_height_m);
    terrain.min_step_height_m = p.get("terrain.min_step_height_m", terrain.min_step_height_m);
    terrain.fit_radius_m = p.get("terrain.fit_radius_m", terrain.fit_radius_m);
    terrain.min_fit_columns = p.integer("terrain.min_fit_columns", terrain.min_fit_columns, 3);
    terrain.fit_max_hypotheses = p.integer("terrain.fit_max_hypotheses", terrain.fit_max_hypotheses, 1, 100000);
    terrain.max_surface_slope_deg = p.get("terrain.max_surface_slope_deg", terrain.max_surface_slope_deg);
    terrain.normal_angle_deg = p.get("terrain.normal_angle_deg", terrain.normal_angle_deg);
    terrain.publish_debug_surfaces = p.get("terrain.publish_debug_surfaces", terrain.publish_debug_surfaces);
    terrain.max_result_age_sec = p.get("terrain.max_result_age_sec", terrain.max_result_age_sec);
    if (!std::isfinite(terrain.max_result_age_sec) || terrain.max_result_age_sec <= 0) {
        throw std::invalid_argument("terrain.max_result_age_sec: expected finite positive seconds");
    }
    terrain.support_resolution_m = p.get("terrain.support_resolution_m", terrain.support_resolution_m);
    terrain.accumulation_frames = p.integer("terrain.accumulation_frames", terrain.accumulation_frames, 1);
    terrain.max_accumulated_points = static_cast<std::size_t>(p.integer(
        "terrain.max_accumulated_points", static_cast<int>(terrain.max_accumulated_points), 1, 100000000));
    config.enabled = terrain_enabled;
    // 关闭时允许未配置离地高度；其他几何参数仍集中验证。
    auto validated = terrain;
    if (!terrain_enabled && validated.tracking_height_m == -1) validated.tracking_height_m = 0;
    TerrainAnalyzer validator(validated);
    return config;
}
}  // namespace ly_sensing::ros
