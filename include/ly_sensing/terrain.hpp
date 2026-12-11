#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace ly_sensing {

using TerrainPosition = Eigen::Vector3d;
using TerrainPoints = std::vector<TerrainPosition>;

/// 独立拥有的原始坐标副本；version 是输入窗口版本，不是地图版本。
struct TerrainSnapshot {
    TerrainPoints points;
    std::uint64_t version{};
};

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
    double fit_radius_m{0.30};
    int min_fit_columns{6};
    int fit_max_hypotheses{128};
    double max_surface_slope_deg{60.0};
    double normal_angle_deg{15.0};
    double support_resolution_m{0.05};
    int accumulation_frames{5};
    std::size_t max_accumulated_points{1000000};
    bool publish_debug_surfaces{true};
    double max_result_age_sec{0.5};  // 从复制快照开始的单调时钟发布年龄上限。
};

struct TerrainCell {
    double ground_z{std::numeric_limits<double>::quiet_NaN()};
    double slope_deg{std::numeric_limits<double>::quiet_NaN()};
    double step_height_m{std::numeric_limits<double>::quiet_NaN()};
    bool ground_valid{false};
    bool step_valid{false};
};

struct TerrainGrid {
    double origin_x{}, origin_y{};  // 首格的左下角（分析系，m），不是格中心。
    double resolution_m{};
    std::size_t width{}, height{};
    std::vector<TerrainCell> cells;  // cells[y * width + x]。
};

enum class SurfaceClass : std::uint8_t { Unknown = 0, CurrentGround = 1, Suspended = 2, Other = 3 };

struct TerrainSurface {
    TerrainPosition position{TerrainPosition::Zero()};
    TerrainPosition normal{TerrainPosition::Constant(std::numeric_limits<double>::quiet_NaN())};
    double slope_deg{std::numeric_limits<double>::quiet_NaN()};
    double thickness_m{};  // 候选观测点最大 Z - 最小 Z，非实体厚度。
    std::uint32_t support_columns{}, fit_columns{};
    double fit_residual_m{std::numeric_limits<double>::quiet_NaN()};
    // 原始点云不证明空闲；保留消息字段，始终为 NaN。
    double below_free_ratio{std::numeric_limits<double>::quiet_NaN()};
    SurfaceClass classification{SurfaceClass::Unknown};
    std::uint32_t region_id{};  // 0 表示未属于当前地面的平面区域；编号只在本轮有效。
};

struct TerrainResult {
    TerrainGrid grid;
    std::vector<TerrainSurface> surfaces;
};

/// 只分析上游已配准点的真实坐标；分析系 Z 轴须向上。不补全缺测地面。
class TerrainAnalyzer {
public:
    explicit TerrainAnalyzer(TerrainConfig config);
    /// XY 半开分析范围及拟合边缘；不限定高度、不依赖地图窗口。
    bool contains(const TerrainPosition & point, const TerrainPosition & tracking,
        bool include_fit_margin = true) const;
    TerrainResult analyze(const TerrainSnapshot & snapshot,
        const TerrainPosition & tracking) const;

private:
    TerrainConfig config_;
    int width_{}, height_{};
};

}  // namespace ly_sensing
