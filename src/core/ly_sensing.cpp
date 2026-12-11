#include <ly_sensing/ly_sensing.hpp>

#include <cmath>
#include <stdexcept>

namespace ly_sensing {

LySensing::LySensing(MapConfig config) : LySensing(std::move(config), {}) {}

LySensing::LySensing(MapConfig config, FadingClock clock) : ProbMap(std::move(clock)) {
    config.validateAndDerive();
    cfg_ = std::move(config);
    initProbMap();
}

UpdateResult LySensing::updateMap(const PointCloud & cloud, const Pose & lidar_pose) {
    const auto before = mapBounds();
    const auto result = updateProbMap(cloud, lidar_pose);
    if (result == UpdateResult::Committed || !before.min.isApprox(mapBounds().min, 0.0)) ++version_;
    return result;
}

UpdateResult LySensing::updateMap(const PointCloud & cloud, const Vec3 & tracking_position,
    const std::optional<Vec3> & ray_origin) {
    const auto before = mapBounds();
    const auto result = updateProbMap(cloud, tracking_position, ray_origin);
    if (result == UpdateResult::Committed || !before.min.isApprox(mapBounds().min, 0.0)) ++version_;
    return result;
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

VoxelState VoxelSnapshot::at(int x, int y, int z) const noexcept {
    if (x < 0 || y < 0 || z < 0 || static_cast<std::size_t>(x) >= dimensions[0] ||
        static_cast<std::size_t>(y) >= dimensions[1] || static_cast<std::size_t>(z) >= dimensions[2]) {
        return VoxelState::Unavailable;
    }
    const auto i = (static_cast<std::size_t>(z) * dimensions[1] + y) * dimensions[0] + x;
    return i < states.size() ? states[i] : VoxelState::Unavailable;
}

VoxelSnapshot LySensing::regionSnapshot(const Bounds & bounds) const {
    if (!bounds.min.allFinite() || !bounds.max.allFinite() ||
        (bounds.max.array() <= bounds.min.array()).any()) {
        throw std::invalid_argument("voxel snapshot: expected finite nonempty half-open bounds");
    }
    const double r = getResolution();
    const Vec3 lo = (bounds.min / r).array().floor();
    const Vec3 hi = (bounds.max / r).array().ceil();
    if (lo.cwiseAbs().maxCoeff() > (1 << 28) || hi.cwiseAbs().maxCoeff() > (1 << 28)) {
        throw std::invalid_argument("voxel snapshot: bounds exceed index range");
    }
    VoxelSnapshot result;
    result.resolution_m = r;
    result.origin = lo * r;
    result.version = version_;
    std::size_t count = 1;
    for (int axis = 0; axis < 3; ++axis) {
        const double n = hi[axis] - lo[axis];
        if (n < 1 || n > 2000000 || count > 2000000 / static_cast<std::size_t>(n)) {
            throw std::invalid_argument("voxel snapshot: analysis region exceeds 2000000 voxels");
        }
        result.dimensions[axis] = static_cast<std::size_t>(n);
        count *= result.dimensions[axis];
    }
    result.states.resize(count, VoxelState::Unavailable);
    for (int z = 0; z < static_cast<int>(result.dimensions[2]); ++z)
        for (int y = 0; y < static_cast<int>(result.dimensions[1]); ++y)
            for (int x = 0; x < static_cast<int>(result.dimensions[0]); ++x) {
                const rog_map::Vec3i id = lo.cast<int>() + rog_map::Vec3i{x, y, z};
                if (!insideLocalMap(id) || id.z() <= sc_.virtual_ground_height_id_g ||
                    id.z() >= sc_.virtual_ceil_height_id_g) continue;
                const auto type = getGridType(id);
                const auto state = type == rog_map::OCCUPIED ? VoxelState::Occupied :
                    type == rog_map::KNOWN_FREE ? VoxelState::KnownFree : VoxelState::Unknown;
                result.states[(z * result.dimensions[1] + y) * result.dimensions[0] + x] = state;
            }
    return result;
}

std::size_t LySensing::expireObstacles() {
    const auto count = ProbMap::expireObstacles();
    if (count) ++version_;
    return count;
}

}  // namespace ly_sensing
