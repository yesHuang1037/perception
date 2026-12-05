/**
* This file is part of ROG-Map
*
* Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
* Developed by Yunfan REN <renyf at connect dot hku dot hk>
* for more information see <https://github.com/hku-mars/ROG-Map>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* ROG-Map is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ROG-Map is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with ROG-Map. If not, see <http://www.gnu.org/licenses/>.
*/

#include <ly_sensing/rog_map/rog_map_core/config.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace rog_map {
namespace {
void require(bool valid, const char * name, const char * rule) {
    if (!valid) throw std::invalid_argument(std::string(name) + ": " + rule);
}

// 保留足够整数空间给全局栅格位置、地图边界和滑动差值。
constexpr double index_limit = std::numeric_limits<int>::max() / 8.0;

void checkGrid(const Vec3f & half, const char * name) {
    const Vec3f extent = 2.0 * half + Vec3f::Ones();
    require(half.allFinite() && (half.array() >= 0.0).all() &&
        extent.maxCoeff() < index_limit && extent.prod() <= std::numeric_limits<int>::max(),
        name, "derived grid exceeds the supported index capacity");
}

void makeNeighbors(int step, std::vector<Vec3i> & neighbors) {
    neighbors.clear();
    for (int x = -step; x <= step; ++x)
        for (int y = -step; y <= step; ++y)
            for (int z = -step; z <= step; ++z)
                if (step == 1 || x*x + y*y + z*z <= step*step) neighbors.emplace_back(x, y, z);
    std::sort(neighbors.begin(), neighbors.end(), [](const Vec3i & a, const Vec3i & b) {
        return a.squaredNorm() < b.squaredNorm();
    });
}
}  // namespace

void Config::validateAndDerive() {
    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    const auto size = [&](const Vec3f & value) {
        return value.allFinite() && value.minCoeff() > 0.0 && value.maxCoeff() / resolution < index_limit;
    };
    require(positive(resolution) && std::isfinite(1.0 / resolution),
        "map.resolution", "must be a finite positive resolution");
    const auto inflation_ratio = [this]() {
        const double ratio = inflation_resolution / resolution;
        const double nearest = std::round(ratio);
        return std::abs(ratio - nearest) < 1e-10 ? nearest : std::ceil(ratio);
    };
    require(positive(inflation_resolution) && inflation_resolution >= resolution &&
        inflation_ratio() <= 31,
        "map.inflation.resolution", "must be >= map.resolution and span at most 31 fine cells (per axis)");
    require(inflation_step >= 0 && inflation_step <= 15,
        "map.inflation.steps", "must be in [0, 15]");
    require(unk_inflation_step >= 0 && unk_inflation_step <= 15,
        "map.inflation.unknown_steps", "must be in [0, 15]");
    require(size(map_size_d), "map.size", "must contain three positive sizes in meters");
    require(fix_map_origin.allFinite() && fix_map_origin.cwiseAbs().maxCoeff() / resolution < index_limit,
        "map.sliding.fixed_origin", "must be a finite position within the index range");
    require(std::isfinite(map_sliding_thresh) && map_sliding_thresh >= 0.0,
        "map.sliding.threshold", "must be finite and nonnegative");
    require(std::isfinite(virtual_ground_height) && std::isfinite(virtual_ceil_height) &&
        virtual_ground_height < virtual_ceil_height &&
        std::max(std::abs(virtual_ground_height), std::abs(virtual_ceil_height)) / resolution < index_limit,
        "map.virtual_height_range", "expected finite ground < ceiling within the index range");
    require(point_filt_num >= 1, "map.filter.point_stride", "must be >= 1");
    require(std::isfinite(intensity_thresh), "map.filter.intensity_min", "must be finite");
    require(batch_update_size >= 1, "map.raycasting.batch_size", "must be >= 1");
    require(positive(fading_timeout_sec), "map.fading.timeout_sec", "must be finite and positive");
    require(size(local_update_box_d), "map.raycasting.update_box", "must contain three positive sizes");
    require(std::isfinite(raycast_range_min) && raycast_range_min >= 0.0 &&
        positive(raycast_range_max) && raycast_range_min < raycast_range_max &&
        raycast_range_max / resolution < index_limit && std::isfinite(raycast_range_max * raycast_range_max),
        "map.raycasting.range", "expected finite 0 <= min < max within the index range");
    require(std::isfinite(unk_thresh) && unk_thresh >= 0.0 && unk_thresh <= 1.0,
        "map.inflation.unknown_threshold", "must be in [0, 1]");
    require(0.0 < p_miss && p_miss < 0.5, "map.probability.miss", "must be in (0, 0.5)");
    require(0.5 < p_hit && p_hit < 1.0, "map.probability.hit", "must be in (0.5, 1)");
    require(0.0 < p_min && p_min < p_free && p_free < 0.5 &&
        0.5 < p_occ && p_occ < p_max && p_max < 1.0,
        "map.probability.{min,free,occupied,max}", "expected 0 < min < free < 0.5 < occupied < max < 1");
    require(positive(esdf_resolution) && esdf_resolution >= resolution &&
        std::round(esdf_resolution / resolution) <= 31,
        "map.esdf.resolution", "must be >= map.resolution and span at most 31 fine cells (per axis)");
    require(size(esdf_local_update_box), "map.esdf.update_box", "must contain three positive sizes");

    const int ratio = static_cast<int>(inflation_ratio());
    inflation_resolution = resolution * ratio;
    const Vec3f coarse_half = (map_size_d / (2.0 * inflation_resolution)).array().floor();
    require(coarse_half.minCoeff() >= 1.0, "map.size", "each axis must span at least two inflation cells");
    const int padding = 1 + (unk_inflation_en ? std::max(inflation_step, unk_inflation_step) : inflation_step);
    const Vec3f fine_half = coarse_half * ratio;
    checkGrid(coarse_half + Vec3f::Constant(padding), "map.inflation.resolution/map.size");
    checkGrid(fine_half, "map.resolution/map.size");
    if (frontier_extraction_en) checkGrid(fine_half + Vec3f::Constant(2), "map.frontier.enabled/map.size");
    if (esdf_en) {
        esdf_resolution = std::round(esdf_resolution / resolution) * resolution;
        checkGrid((fine_half * resolution / esdf_resolution).array().floor().matrix() + Vec3f::Ones(),
            "map.esdf.resolution/map.size");
    }
    require(std::floor(virtual_ceil_height / resolution) - std::floor(virtual_ground_height / resolution) >= 2.0,
        "map.virtual_height_range", "height interval must span at least two fine cells");
    require(raycast_range_min <= fine_half.minCoeff() * resolution,
        "map.raycasting.range", "min cannot exceed the shortest map half-size");
    inf_half_map_size_i = coarse_half.cast<int>() + Vec3i::Constant(padding);
    half_map_size_i = fine_half.cast<int>();
    map_size_d = (2 * half_map_size_i + Vec3i::Ones()).cast<double>() * resolution;
    half_map_size_d = map_size_d / 2.0;
    half_local_update_box_i = (local_update_box_d / (2.0 * resolution)).cast<int>();
    local_update_box_i = 2 * half_local_update_box_i + Vec3i::Ones();
    local_update_box_d = local_update_box_i.cast<double>() * resolution;
    half_local_update_box_d = local_update_box_d / 2.0;
    sqr_raycast_range_min = raycast_range_min * raycast_range_min;
    sqr_raycast_range_max = raycast_range_max * raycast_range_max;

    const auto logit = [](double p) { return std::log(p / (1.0 - p)); };
    l_hit = logit(p_hit);
    l_miss = logit(p_miss);
    l_min = logit(p_min);
    l_max = logit(p_max);
    l_occ = logit(p_occ);
    l_free = logit(p_free);
    makeNeighbors(inflation_step, spherical_neighbor);
    if (unk_inflation_en) makeNeighbors(unk_inflation_step, unk_spherical_neighbor);
    else unk_spherical_neighbor.clear();
}
}  // namespace rog_map
