#pragma once

#include <ly_sensing/ly_sensing.hpp>

#include <cstddef>
#include <limits>
#include <vector>

namespace ly_sensing {

struct TerrainConfig {
    double size_x_m{6.0}, size_y_m{6.0};
    double resolution_m{0.20};
    double tracking_height_m{-1.0};  // 跟踪帧原点到地面的竖直距离；-1 表示未配置。
    double cluster_band_m{0.04};
    double fit_tolerance_m{0.04};
    double seed_radius_m{0.75};
    double seed_tolerance_m{0.15};
    double max_connection_height_m{0.35};
    double min_step_height_m{0.08};
};

struct TerrainCell {
    double ground_z{std::numeric_limits<double>::quiet_NaN()};
    double slope_deg{std::numeric_limits<double>::quiet_NaN()};
    double step_height_m{std::numeric_limits<double>::quiet_NaN()};
    bool ground_valid{false};
    bool step_valid{false};
};

struct TerrainGrid {
    double origin_x{}, origin_y{};  // 首格的左下角（建图系，m），不是格中心。
    double resolution_m{};
    std::size_t width{}, height{};
    std::vector<TerrainCell> cells;  // cells[y * width + x]。
};

/// 无历史状态。只读当前帧的点和跟踪位置，要求建图系 Z 轴与重力方向对齐且向上。
class TerrainAnalyzer {
public:
    /// 无效配置（包括未配置 tracking_height_m）抛出 std::invalid_argument。
    explicit TerrainAnalyzer(TerrainConfig config);

    /// 返回随跟踪位置平移的网格。无可靠地面时仍返回同尺寸网格，未知值为 NaN。
    /// 非有限或超出格网索引范围的跟踪位置抛出 std::invalid_argument。
    TerrainGrid analyze(const PointCloud & cloud_in_map, const Vec3 & tracking_position_in_map) const;

private:
    TerrainConfig config_;
    int width_{}, height_{};
};

}  // namespace ly_sensing
