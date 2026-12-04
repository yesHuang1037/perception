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
