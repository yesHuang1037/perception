#include <gtest/gtest.h>
#include <ly_sensing/ly_sensing.hpp>

#include <chrono>
#include <initializer_list>
#include <limits>
#include <optional>
#include <stdexcept>

namespace {
using namespace ly_sensing;
using namespace std::chrono_literals;

const Vec3 tracking{0.25, 0.25, 0.25};
const Vec3 sensor{0.25, 1.25, 0.25};
const Vec3 obstacle{2.25, 1.25, 0.25};
const Vec3 traversed{1.75, 1.25, 0.25};
const Vec3 beyond{3.25, 1.25, 0.25};

MapConfig config(bool raycasting = false) {
    MapConfig c;
    c.map_size_d = {10.0, 8.0, 4.0};
    c.resolution = c.inflation_resolution = c.esdf_resolution = 0.5;
    c.point_filt_num = 1;
    c.raycast_range_min = 0.5;
    c.raycast_range_max = 4.0;
    c.raycasting_en = raycasting;
    c.fading_en = true;
    return c;
}

PointCloud cloud(std::initializer_list<Vec3> positions) {
    PointCloud points;
    for (const auto & position : positions) {
        rog_map::PclPoint point{};
        point.x = position.x();
        point.y = position.y();
        point.z = position.z();
        points.push_back(point);
    }
    return points;
}

struct ManualClock {
    std::optional<std::chrono::nanoseconds> time{0ns};
    LySensing::FadingClock source() { return [this]() { return time; }; }
};
}  // namespace

TEST(MapFading, ValidatesTimeoutAndDoesNotReadClockWhenDisabled) {
    auto c = config();
    c.fading_en = false;
    LySensing map(c, []() -> std::optional<std::chrono::nanoseconds> {
        ADD_FAILURE() << "Disabled fading must not sample the clock";
        return 0ns;
    });
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Committed);
    EXPECT_EQ(map.expireObstacles(), 0U);
    EXPECT_TRUE(map.isOccupied(obstacle));
    for (double invalid : {0.0, -1.0, std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::quiet_NaN()}) {
        c.fading_timeout_sec = invalid;
        EXPECT_THROW(LySensing{c}, std::invalid_argument);
    }
}

TEST(MapFading, ExpiresToUnknownAndUpdatesInflationFrontierAndEsdf) {
    auto c = config(true);
    c.p_miss = 0.25;
    c.unk_inflation_en = c.frontier_extraction_en = c.esdf_en = true;
    c.esdf_local_update_box = {8.0, 6.0, 3.0};
    ManualClock clock;
    LySensing map(c, clock.source());
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, sensor), UpdateResult::Committed);
    ASSERT_TRUE(map.isOccupied(obstacle));
    ASSERT_TRUE(map.isOccupiedInflate(obstacle));
    ASSERT_TRUE(map.isKnownFree(traversed));
    ASSERT_TRUE(map.esdf()->hasUpdatedRegion());
    const auto old_distance = map.esdf()->getDistance(obstacle);
    ASSERT_LE(old_distance, 0.0);

    clock.time = 5s - 1ns;
    EXPECT_EQ(map.expireObstacles(), 0U);
    clock.time = 5s;
    EXPECT_EQ(map.expireObstacles(), 1U);
    EXPECT_EQ(map.expireObstacles(), 0U);
    EXPECT_EQ(map.getGridType(obstacle), rog_map::UNKNOWN);
    EXPECT_DOUBLE_EQ(map.getMapValue(obstacle), 0.0);
    EXPECT_FALSE(map.isOccupiedInflate(obstacle));
    EXPECT_TRUE(map.isUnknownInflate(obstacle));
    EXPECT_TRUE(map.isFrontier(obstacle));
    EXPECT_TRUE(map.isKnownFree(traversed));
    EXPECT_GT(map.esdf()->getDistance(obstacle), old_distance);
}

TEST(MapFading, RepeatedCommittedHitRenewsOnlyItsOwnDeadline) {
    ManualClock clock;
    LySensing map(config(), clock.source());
    ASSERT_EQ(map.updateMap(cloud({obstacle, beyond}), tracking, std::nullopt), UpdateResult::Committed);
    clock.time = 4s;
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Committed);
    clock.time = 5s;
    EXPECT_EQ(map.expireObstacles(), 1U);
    EXPECT_TRUE(map.isUnknown(beyond));
    EXPECT_TRUE(map.isOccupied(obstacle));
    clock.time = 9s;
    EXPECT_EQ(map.expireObstacles(), 1U);
    EXPECT_TRUE(map.isUnknown(obstacle));
}

TEST(MapFading, BufferedHitsDoNotRenewAndRemainAvailableAfterExpiration) {
    auto c = config();
    c.batch_update_size = 2;
    ManualClock clock;
    LySensing map(c, clock.source());
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Buffered);
    clock.time = 1s;
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Committed);
    clock.time = 5s;
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Buffered);
    EXPECT_EQ(map.expireObstacles(), 0U);
    clock.time = 6s;
    EXPECT_EQ(map.expireObstacles(), 1U);
    EXPECT_TRUE(map.isUnknown(obstacle));
    clock.time = 7s;
    ASSERT_EQ(map.updateMap(cloud({beyond}), tracking, std::nullopt), UpdateResult::Committed);
    EXPECT_TRUE(map.isOccupied(obstacle));
}

TEST(MapFading, ForcedRecenteringDiscardsBufferedHitButPreservesOverlapDeadline) {
    auto c = config();
    c.batch_update_size = 2;
    ManualClock clock;
    LySensing map(c, clock.source());
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Buffered);
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Committed);
    clock.time = 4s;
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Buffered);
    const Vec3 moved{map.mapBounds().max.x() + map.getResolution(), tracking.y(), tracking.z()};
    ASSERT_EQ(map.updateMap(cloud({obstacle}), moved, std::nullopt), UpdateResult::WindowShifted);
    ASSERT_TRUE(map.isOccupied(obstacle));
    clock.time = 5s;
    EXPECT_EQ(map.expireObstacles(), 1U);
    ASSERT_EQ(map.updateMap(cloud({moved}), moved, std::nullopt), UpdateResult::Buffered);
    ASSERT_EQ(map.updateMap(cloud({moved}), moved, std::nullopt), UpdateResult::Committed);
    EXPECT_TRUE(map.isUnknown(obstacle));
}

TEST(MapFading, AgesObstacleInsideWindowButOutsideCurrentRayRange) {
    auto c = config(true);
    c.raycast_range_max = 2.1;
    ManualClock clock;
    LySensing map(c, clock.source());
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, sensor), UpdateResult::Committed);
    clock.time = 2s;
    const Vec3 shift{-0.5, 0, 0};
    ASSERT_EQ(map.updateMap(cloud({Vec3{-1.25, 1.25, 0.25}}), tracking + shift, sensor + shift),
        UpdateResult::Committed);
    ASSERT_TRUE(map.isOccupied(obstacle));
    clock.time = 5s;
    EXPECT_EQ(map.expireObstacles(), 1U);
    EXPECT_TRUE(map.isUnknown(obstacle));
}

TEST(MapFading, MissDoesNotRenewAnObstacleThatIsStillOccupied) {
    ManualClock clock;
    LySensing map(config(true), clock.source());
    ASSERT_EQ(map.updateMap(cloud({obstacle, obstacle}), tracking, sensor), UpdateResult::Committed);
    const double before = map.getMapValue(obstacle);
    clock.time = 4s;
    ASSERT_EQ(map.updateMap(cloud({beyond}), tracking, sensor), UpdateResult::Committed);
    ASSERT_LT(map.getMapValue(obstacle), before);
    ASSERT_TRUE(map.isOccupied(obstacle));
    clock.time = 5s;
    EXPECT_EQ(map.expireObstacles(), 1U);
    EXPECT_TRUE(map.isUnknown(obstacle));
    EXPECT_TRUE(map.isOccupied(beyond));
}

TEST(MapFading, ClearsDeadlineWhenMissMakesVoxelFree) {
    auto c = config(true);
    c.p_miss = 0.15;
    ManualClock clock;
    LySensing map(c, clock.source());
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, sensor), UpdateResult::Committed);
    clock.time = 1s;
    ASSERT_EQ(map.updateMap(cloud({beyond}), tracking, sensor), UpdateResult::Committed);
    ASSERT_TRUE(map.isKnownFree(obstacle));
    clock.time = 5s;
    EXPECT_EQ(map.expireObstacles(), 0U);
    EXPECT_TRUE(map.isKnownFree(obstacle));
}

TEST(MapFading, WaitsForClockAndKeepsAgeAcrossPauseAndBackwardJump) {
    ManualClock clock{std::nullopt};
    LySensing map(config(), clock.source());
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Committed);
    EXPECT_EQ(map.expireObstacles(), 0U);
    clock.time = 100s;
    EXPECT_EQ(map.expireObstacles(), 0U);
    clock.time = 103s;
    EXPECT_EQ(map.expireObstacles(), 0U);
    EXPECT_EQ(map.expireObstacles(), 0U);
    clock.time = 10s;
    EXPECT_EQ(map.expireObstacles(), 0U);
    clock.time = 12s;
    EXPECT_EQ(map.expireObstacles(), 1U);
}

TEST(MapFading, SlidingSlotReuseDoesNotInheritOldDeadline) {
    ManualClock clock;
    LySensing map(config(), clock.source());
    const auto bounds = map.mapBounds();
    const Vec3 exiting{bounds.min.x(), tracking.y(), tracking.z()};
    const Vec3 entering{bounds.max.x() + map.getResolution(), tracking.y(), tracking.z()};
    ASSERT_EQ(map.updateMap(cloud({exiting}), tracking, std::nullopt), UpdateResult::Committed);
    ASSERT_TRUE(map.isOccupied(exiting));
    clock.time = 2s;
    ASSERT_EQ(map.updateMap(cloud({entering}), tracking + Vec3{0.5, 0, 0}, std::nullopt),
        UpdateResult::Committed);
    EXPECT_EQ(map.getGridType(exiting), rog_map::OUT_OF_MAP);
    ASSERT_TRUE(map.isOccupied(entering));
    clock.time = 5s;
    EXPECT_EQ(map.expireObstacles(), 0U);
    EXPECT_TRUE(map.isOccupied(entering));
    clock.time = 7s;
    EXPECT_EQ(map.expireObstacles(), 1U);
}

TEST(MapFading, FullWindowResetDiscardsOldDeadlinesAndInvalidatesEsdf) {
    auto c = config();
    c.esdf_en = true;
    ManualClock clock;
    LySensing map(c, clock.source());
    ASSERT_EQ(map.updateMap(cloud({obstacle}), tracking, std::nullopt), UpdateResult::Committed);
    ASSERT_TRUE(map.esdf()->hasUpdatedRegion());
    clock.time = 1s;
    const Vec3 moved = tracking + Vec3{30, 0, 0};
    ASSERT_EQ(map.updateMap(cloud({moved}), moved, std::nullopt), UpdateResult::WindowShifted);
    clock.time = 5s;
    EXPECT_EQ(map.expireObstacles(), 0U);
    EXPECT_EQ(map.getGridType(obstacle), rog_map::OUT_OF_MAP);
    EXPECT_FALSE(map.esdf()->hasUpdatedRegion());
}

TEST(MapFading, DoesNotFadeVirtualHeightBoundary) {
    ManualClock clock;
    auto c = config();
    c.virtual_ground_height = -1.0;
    LySensing map(c, clock.source());
    const Vec3 floor{obstacle.x(), obstacle.y(), -0.75};
    ASSERT_EQ(map.updateMap(cloud({floor}), tracking, std::nullopt), UpdateResult::Committed);
    ASSERT_EQ(map.getGridType(floor), rog_map::OCCUPIED);
    clock.time = 5s;
    EXPECT_EQ(map.expireObstacles(), 0U);
    EXPECT_EQ(map.getGridType(floor), rog_map::OCCUPIED);
}
