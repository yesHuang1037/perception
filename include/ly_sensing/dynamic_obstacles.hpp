/** @file dynamic_obstacles.hpp
 *  @brief 全局先验差分、占据结构过滤与随跟踪高度移动的二维增量图。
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
    double grid_resolution_m{0.05};
    double size_x_m{6.0}, size_y_m{6.0};
    // map 系 Z 轴偏移，必须由调用方显式提供，不代表 IMU 系轴向或离地高度。
    double z_min_offset_m{std::numeric_limits<double>::quiet_NaN()};
    double z_max_offset_m{std::numeric_limits<double>::quiet_NaN()};
    bool closing_enabled{true};
    void validate() const;
};

struct DynamicGrid {
    double origin_x{}, origin_y{}, resolution_m{};
    std::size_t width{}, height{};
    std::vector<std::int8_t> cells;
};

struct DynamicResult {
    PointCloud structured;
    PointCloud obstacles;  // 全部高度的差分体素，尚未经过投影高度裁剪。
    DynamicGrid grid;
};

class DynamicObstacles final {
public:
    /// prior 的有限 XYZ 已在 map 系；复制保存，不保留外部可变对象。
    DynamicObstacles(DynamicConfig config, const PointCloud & prior);
    ~DynamicObstacles();
    DynamicObstacles(const DynamicObstacles &) = delete;
    DynamicObstacles & operator=(const DynamicObstacles &) = delete;

    /// occupied 为原始占据体素中心；observed 是本帧完整有效输入，供零值证据使用。
    /// tracking 仅取 map 系 XYZ，不使用机体姿态；调用方串行执行。
    DynamicResult process(const PointCloud & occupied, const PointCloud & observed,
        const Vec3 & tracking) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace ly_sensing
