#include <ly_sensing/ly_sensing.hpp>

namespace ly_sensing {

LySensing::LySensing(MapConfig config) : LySensing(std::move(config), {}) {}

LySensing::LySensing(MapConfig config, FadingClock clock) : ProbMap(std::move(clock)) {
    config.validateAndDerive();
    cfg_ = std::move(config);
    initProbMap();
}

UpdateResult LySensing::updateMap(const PointCloud & cloud, const Pose & lidar_pose) {
    return updateProbMap(cloud, lidar_pose);
}

UpdateResult LySensing::updateMap(const PointCloud & cloud, const Vec3 & tracking_position,
    const std::optional<Vec3> & ray_origin) {
    return updateProbMap(cloud, tracking_position, ray_origin);
}

bool LySensing::isLineFree(const Vec3 & start, const Vec3 & end,
    bool use_inflation, bool unknown_is_occupied) const {
    const auto clear = [&](const Vec3 & point) {
        if (!insideLocalMap(point)) return false;
        const auto raw = getGridType(point);
        if (raw == rog_map::OCCUPIED || (unknown_is_occupied && raw != rog_map::KNOWN_FREE)) return false;
        if (!use_inflation) return true;
        const auto inflated = getInfGridType(point);
        return inflated != rog_map::OCCUPIED && inflated != rog_map::OUT_OF_MAP &&
            !(unknown_is_occupied && cfg_.unk_inflation_en && inflated == rog_map::UNKNOWN);
    };
    if (map_empty_ || !clear(start) || !clear(end)) return false;
    const auto trace = [&](double resolution) {
        rog_map::raycaster::RayCaster ray(resolution);
        if (!ray.setInput(start, end)) return true;  // 两个端点已检查，且处于同一格。
        Vec3 point;
        while (ray.step(point)) {
            if (!clear(point)) return false;
        }
        return true;
    };
    return trace(getResolution()) && (!use_inflation || trace(getInfResolution()));
}

Bounds LySensing::mapBounds() const {
    return {local_map_bound_min_d_, local_map_bound_max_d_};
}

Bounds LySensing::updateBounds() const {
    return {raycast_data_.cache_box_min, raycast_data_.cache_box_max};
}

PointCloud LySensing::occupiedCenters() const {
    PointCloud points;
    if (map_empty_) return points;
    for (int x = local_map_bound_min_i_.x(); x <= local_map_bound_max_i_.x(); ++x)
        for (int y = local_map_bound_min_i_.y(); y <= local_map_bound_max_i_.y(); ++y)
            for (int z = local_map_bound_min_i_.z(); z <= local_map_bound_max_i_.z(); ++z) {
                if (z <= sc_.virtual_ground_height_id_g || z >= sc_.virtual_ceil_height_id_g)
                    continue;
                const rog_map::Vec3i index{x, y, z};
                if (getGridType(index) != rog_map::OCCUPIED) continue;
                Vec3 center;
                globalIndexToPos(index, center);
                rog_map::PclPoint point{};
                point.x = center.x();
                point.y = center.y();
                point.z = center.z();
                points.push_back(point);
            }
    return points;
}

}  // namespace ly_sensing
