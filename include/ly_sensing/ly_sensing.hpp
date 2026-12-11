#pragma once

#include <ly_sensing/rog_map/prob_map.h>
#include <optional>
#include <array>
#include <cstdint>
#include <vector>

namespace ly_sensing {

using MapConfig = rog_map::Config;
using UpdateResult = rog_map::UpdateResult;
using PointCloud = rog_map::PointCloud;
using Pose = rog_map::Pose;
using Vec3 = rog_map::Vec3f;

struct Bounds {
    Vec3 min, max;
};

/// 原始概率层的四类状态；虚拟边界和窗口外均不可分析。
enum class VoxelState : std::uint8_t { Unknown, Occupied, KnownFree, Unavailable };

struct VoxelSnapshot {
    double resolution_m{};
    Vec3 origin{Vec3::Zero()};  // 首体素左下角，与全局概率体素格对齐。
    std::array<std::size_t, 3> dimensions{};
    std::vector<VoxelState> states;  // (z * ny + y) * nx + x。
    std::uint64_t version{};

    VoxelState at(int x, int y, int z) const noexcept;
};

// 不依赖 ROS 的地图入口。调用方须串行调用同一对象的更新及查询。
class LySensing final : public rog_map::ProbMap {
public:
    /// 输入地图配置；校验失败时抛出 std::invalid_argument，不分配地图。
    explicit LySensing(MapConfig config = {});

    /// 注入 fading 时钟；不改变点云或位姿的时间语义。
    LySensing(MapConfig config, FadingClock clock);

    /// cloud 已处于地图系；lidar_pose.first 是同帧雷达原点（m）。返回本次更新结果。
    UpdateResult updateMap(const PointCloud & cloud, const Pose & lidar_pose);

    /// 坐标均在建图系（m）。tracking_position 用于滑窗及 ESDF。
    /// 射线启用时必须提供 ray_origin；未提供原点时不清空雷达近场。
    /// 返回本次更新状态：拒绝、待提交、仅滑动或已提交。
    UpdateResult updateMap(const PointCloud & cloud, const Vec3 & tracking_position,
        const std::optional<Vec3> & ray_origin);

    /// 检查地图系线段（含起点、终点）。窗口外或未有地图时返回 false。
    /// use_inflation=true 加查膨胀障碍；unknown_is_occupied=true 要求原始体素已知空闲。
    bool isLineFree(const Vec3 & start, const Vec3 & end,
        bool use_inflation = false, bool unknown_is_occupied = true) const;

    /// 返回地图系的当前滑窗、最近批次候选体素的包围盒（m）。
    Bounds mapBounds() const;
    Bounds updateBounds() const;

    /// 完整窗口的原始占据体素中心；含窗口边缘，不包含虚拟地面和顶面。
    PointCloud occupiedCenters() const;

    /// 半开区域 [min,max) 的独立原始层副本。调用时须与更新串行，最多 200 万体素。
    /// 非有限/无效范围及超限抛出 std::invalid_argument，不裁掉窗口外的不可分析状态。
    VoxelSnapshot regionSnapshot(const Bounds & bounds) const;
    std::uint64_t mapVersion() const noexcept { return version_; }
    std::size_t expireObstacles();

    /// 可选 ESDF；关闭时返回 nullptr。只查询 hasUpdatedRegion() 对应的范围。
    rog_map::ESDFMap * esdf() noexcept { return esdf_map_.get(); }
    const rog_map::ESDFMap * esdf() const noexcept { return esdf_map_.get(); }
private:
    std::uint64_t version_{0};
};

}  // namespace ly_sensing
