#include <gtest/gtest.h>
#include <ly_sensing/ly_sensing.hpp>

using namespace ly_sensing;

namespace {
const Vec3 tracking{0.25, 0.25, 0.25};
const Vec3 sensor{0.25, 1.25, 0.25};
const Vec3 obstacle{2.25, 1.25, 0.25};

MapConfig config() {
    MapConfig c;
    c.map_size_d = {10.0, 8.0, 4.0};
    c.resolution = c.inflation_resolution = c.esdf_resolution = 0.5;
    c.point_filt_num = 1;
    c.raycast_range_min = 0.5;
    c.raycast_range_max = 2.1;
    c.p_miss = 0.25;
    return c;
}

PointCloud cloud() {
    PointCloud points;
    rog_map::PclPoint p{};
    p.x = obstacle.x();
    p.y = obstacle.y();
    p.z = obstacle.z();
    points.push_back(p);
    return points;
}
}  // namespace

TEST(MapUpdate, TracksOdometryButCastsFromLidar) {
    LySensing map(config());
    EXPECT_EQ(map.updateMap(cloud(), tracking, std::nullopt), UpdateResult::Rejected);
    EXPECT_EQ(map.updateMap(cloud(), tracking, Vec3{0.25, 10.25, 0.25}), UpdateResult::Rejected);
    ASSERT_EQ(map.updateMap(cloud(), tracking, sensor), UpdateResult::Committed);
    const auto bounds = map.mapBounds();
    EXPECT_TRUE(((bounds.min + bounds.max) / 2.0).isApprox(tracking));
    EXPECT_TRUE(map.isOccupied(obstacle));
    EXPECT_TRUE(map.isKnownFree(Vec3{1.25, 1.25, 0.25}));
    EXPECT_TRUE(map.isUnknown(tracking));
}

TEST(MapUpdate, NoRayOriginDoesNotClearNearField) {
    auto c = config();
    c.raycasting_en = false;
    LySensing map(c);
    ASSERT_EQ(map.updateMap(cloud(), tracking, std::nullopt), UpdateResult::Committed);
    EXPECT_TRUE(map.isOccupied(obstacle));
    EXPECT_TRUE(map.isUnknown(tracking));

    // The exported two-argument API is still callable and preserves legacy initialization.
    LySensing legacy(c);
    ASSERT_EQ(legacy.updateMap(cloud(), Pose{tracking, rog_map::Quatf::Identity()}), UpdateResult::Committed);
    EXPECT_TRUE(legacy.isKnownFree(tracking));
}

TEST(MapSnapshot, FourStatesNegativeIndicesVirtualBoundsAndIndependentCopy) {
    auto c = config();
    c.virtual_ground_height = -0.5;
    c.virtual_ceil_height = 1.5;
    LySensing map(c);
    ASSERT_EQ(map.updateMap(cloud(), tracking, sensor), UpdateResult::Committed);
    const auto version = map.mapVersion();
    const auto s = map.regionSnapshot({{-6, -1, -1}, {3, 2, 2}});
    EXPECT_EQ(s.version, version);
    const auto state = [&](double x, double y, double z) {
        return s.at(static_cast<int>(std::floor((x - s.origin.x()) / s.resolution_m)),
            static_cast<int>(std::floor((y - s.origin.y()) / s.resolution_m)),
            static_cast<int>(std::floor((z - s.origin.z()) / s.resolution_m)));
    };
    EXPECT_EQ(state(2.25, 1.25, 0.25), VoxelState::Occupied);
    EXPECT_EQ(state(1.25, 1.25, 0.25), VoxelState::KnownFree);
    EXPECT_EQ(state(-0.25, -0.25, 0.25), VoxelState::Unknown);
    EXPECT_EQ(state(-5.75, 0.25, 0.25), VoxelState::Unavailable);
    EXPECT_EQ(state(0.25, 0.25, -0.25), VoxelState::Unavailable);
    EXPECT_EQ(state(0.25, 0.25, 1.75), VoxelState::Unavailable);
    EXPECT_EQ(s.at(-1, 0, 0), VoxelState::Unavailable);
    map.updateMap(cloud(), Vec3{20.25, 0.25, 0.25}, Vec3{20.25, 0.25, 0.25});
    EXPECT_GT(map.mapVersion(), version);
    EXPECT_EQ(state(2.25, 1.25, 0.25), VoxelState::Occupied);
    EXPECT_THROW(map.regionSnapshot({Vec3::Constant(-100), Vec3::Constant(100)}), std::invalid_argument);
    EXPECT_THROW(map.regionSnapshot({Vec3::Zero(), Vec3::Zero()}), std::invalid_argument);
}
