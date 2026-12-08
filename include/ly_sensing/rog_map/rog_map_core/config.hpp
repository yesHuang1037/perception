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

#pragma once

#include <ly_sensing/utils/common_lib.hpp>

namespace rog_map {

// 建图输入配置，单位为 m（尺寸、距离、坐标）、无量纲（概率、栅格步数）。
// validateAndDerive() 在分配地图前检查参数并计算内部索引尺寸与 log-odds。
struct Config {
    double resolution{0.1}, inflation_resolution{0.2};
    Vec3f map_size_d{20.0, 20.0, 4.0};
    double virtual_ground_height{-2.0}, virtual_ceil_height{3.0};
    bool map_sliding_en{true};
    double map_sliding_thresh{0.3};
    Vec3f fix_map_origin{Vec3f::Zero()};
    int inflation_step{1}, unk_inflation_step{1};
    bool unk_inflation_en{false}, frontier_extraction_en{false};
    bool esdf_en{false};
    double esdf_resolution{0.2};
    Vec3f esdf_local_update_box{5.0, 5.0, 3.0};
    int point_filt_num{2};
    bool intensity_filter_en{false};
    double intensity_thresh{0.0};
    bool raycasting_en{true};
    int batch_update_size{1};
    Vec3f local_update_box_d{18.0, 18.0, 4.0};
    double raycast_range_min{0.3}, raycast_range_max{8.0};
    double p_hit{0.70}, p_miss{0.40}, p_min{0.12}, p_max{0.97}, p_occ{0.65}, p_free{0.35};
    double unk_thresh{0.70};

    void validateAndDerive();

    // 派生字段由 validateAndDerive() 写入；调用方无需设置。
    Vec3f half_map_size_d, half_local_update_box_d;
    Vec3i inf_half_map_size_i, half_map_size_i, local_update_box_i, half_local_update_box_i;
    int virtual_ceil_height_id_g{}, virtual_ground_height_id_g{};
    double sqr_raycast_range_min{}, sqr_raycast_range_max{};
    float l_hit{}, l_miss{}, l_min{}, l_max{}, l_occ{}, l_free{};
    std::vector<Vec3i> spherical_neighbor, unk_spherical_neighbor;

    // 输入配置；保留已有聚合字段的顺序。
    bool fading_en{false};
    double fading_timeout_sec{5.0};
    // 实例级常规输出开关，不影响错误检查和算法；原入口默认保持输出。
    bool routine_output_enabled{true};
};

}  // namespace rog_map
