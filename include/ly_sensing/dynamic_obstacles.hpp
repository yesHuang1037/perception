/** @file dynamic_obstacles.hpp
 *  @brief 占据结构过滤、可选先验差分与随跟踪高度移动的二维增量图。
 */
#pragma once

#include <ly_sensing/ly_sensing.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

namespace ly_sensing {

struct DynamicConfig {
    double voxel_resolution_m{0.05};
    double difference_distance_m{0.10};
    std::size_t min_cluster_voxels{3};
    bool density_filter_enabled{true};
    double density_radius_m{0.15};
    std::size_t density_min_points{6};  // 三维半径邻域中的体素数，包含自身。
    bool area_filter_enabled{true};
    double min_projected_area_m2{0.02};
    double grid_resolution_m{0.05};
    double size_x_m{6.0}, size_y_m{6.0};
    // map 系 Z 轴偏移，必须由调用方显式提供，不代表 IMU 系轴向或离地高度。
    double z_min_offset_m{std::numeric_limits<double>::quiet_NaN()};
    double z_max_offset_m{std::numeric_limits<double>::quiet_NaN()};
    bool closing_enabled{true};
    bool difference_enabled{true};
    void validate() const;
};

struct DynamicGrid {
    double origin_x{}, origin_y{}, resolution_m{};
    std::size_t width{}, height{};
    std::vector<std::int8_t> cells;
};

struct DynamicResult {
    PointCloud structured;
    PointCloud obstacles;  // 密度过滤后的全高度差分体素；未经过投影高度及面积筛选。
    DynamicGrid grid;
};

class DynamicObstacles final {
public:
    /// 开启差分时 prior 必须为 map 系有限非空 XYZ；关闭时忽略 prior，不构建索引。
    DynamicObstacles(DynamicConfig config, const PointCloud & prior = {});
    ~DynamicObstacles();
    DynamicObstacles(const DynamicObstacles &) = delete;
    DynamicObstacles & operator=(const DynamicObstacles &) = delete;

    /// occupied 为原始占据体素中心；tracking 仅取 map 系 XYZ，不使用机体姿态。
    /// 每轮默认 0，障碍为 100；关闭差分时尚无占据判定，输出全 0。调用方串行执行。
    DynamicResult process(const PointCloud & occupied, const Vec3 & tracking) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace ly_sensing
