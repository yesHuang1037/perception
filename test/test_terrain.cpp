#include <gtest/gtest.h>
#include <ly_sensing/terrain.hpp>
#include <ly_sensing/terrain_accumulator.hpp>
#include <chrono>

#include <algorithm>
#include <cmath>
#include <functional>
#include <set>
#include <string>

using namespace ly_sensing;
namespace {
TerrainConfig config() {
    TerrainConfig c;
    c.size_x_m = c.size_y_m = 1.2;
    c.resolution_m = 0.1;
    c.tracking_height_m = 0.5;
    c.fit_tolerance_m = 0.025;
    return c;
}
TerrainSnapshot empty() { return {}; }
void layer(TerrainSnapshot & s, const std::function<double(double, double)> & height,
    int stride = 1) {
    for (int y = 0; y < 64; y += stride)
        for (int x = 0; x < 64; x += stride) {
            const double px = -1.6 + (x + 0.5) * 0.05;
            const double py = -1.6 + (y + 0.5) * 0.05;
            const double h = height(px, py);
            if (std::isfinite(h)) s.points.push_back({px, py, h});
        }
}
TerrainResult analyze(const TerrainSnapshot & s, TerrainConfig c = config(),
    TerrainPosition p = {0, 0, 0.5}) {
    return TerrainAnalyzer(c).analyze(s, p);
}
std::size_t valid(const TerrainResult & result) {
    return std::count_if(result.grid.cells.begin(), result.grid.cells.end(),
        [](const auto & c) { return c.ground_valid; });
}
}  // namespace

TEST(Terrain, ConfigValidationAndRawInputContract) {
    auto c = config();
    EXPECT_NO_THROW(TerrainAnalyzer{c});
    for (const auto support : {0.1, 0.03, 0.0, std::numeric_limits<double>::quiet_NaN()}) {
        c = config(); c.support_resolution_m = support;
        EXPECT_THROW(TerrainAnalyzer{c}, std::invalid_argument);
    }
    c = config(); c.min_fit_columns = 2;
    EXPECT_THROW(TerrainAnalyzer{c}, std::invalid_argument);
    c = config(); c.fit_max_hypotheses = 0;
    EXPECT_THROW(TerrainAnalyzer{c}, std::invalid_argument);
    c = config(); c.fit_radius_m = NAN;
    EXPECT_THROW(TerrainAnalyzer{c}, std::invalid_argument);
    c = config(); c.max_surface_slope_deg = 90;
    EXPECT_THROW(TerrainAnalyzer{c}, std::invalid_argument);
    c = config(); c.accumulation_frames = 0;
    EXPECT_THROW(TerrainAnalyzer{c}, std::invalid_argument);
    for (const auto age : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
        c = config(); c.max_result_age_sec = age;
        EXPECT_THROW(TerrainAnalyzer{c}, std::invalid_argument);
    }
    EXPECT_DOUBLE_EQ(config().max_result_age_sec, 0.5);
    EXPECT_THROW(TerrainAnalyzer(config()).analyze(empty(), TerrainPosition{NAN, 0, 0}), std::invalid_argument);
}

TEST(Terrain, EmptyInsufficientRepeatedAndCollinearColumnsStayUnknown) {
    auto s = empty();
    EXPECT_EQ(valid(analyze(s)), 0U);
    s.points.push_back({0.025, 0.025, 0});
    EXPECT_EQ(valid(analyze(s)), 0U);
    const auto result = analyze(s);
    ASSERT_EQ(result.surfaces.size(), 1U);
    EXPECT_FALSE(result.surfaces.front().normal.allFinite());
    for (int i = 0; i < 100; ++i) s.points.push_back({0.025, 0.025, i * 0.1});
    EXPECT_EQ(valid(analyze(s)), 0U);
    s.points.clear();
    for (int x = -20; x < 20; ++x) s.points.push_back({x * 0.05 + 0.025, 0.025, 0});
    EXPECT_EQ(valid(analyze(s)), 0U);
}

TEST(Terrain, SparseNeighborSupportFitsWithoutFillingMissingCells) {
    auto s = empty();
    layer(s, [](double, double) { return 0.0; }, 2);
    const auto result = analyze(s);
    ASSERT_EQ(valid(result), result.grid.cells.size());
    for (const auto & c : result.grid.cells) {
        EXPECT_NEAR(c.ground_z, 0.0, 1e-8);
        EXPECT_NEAR(c.slope_deg, 0, 1e-8);
    }
    for (const auto & c : result.surfaces) EXPECT_EQ(c.support_columns, 1U);
    // 移除一整列观测；平面经过缺测格也不能补地面。
    s.points.erase(std::remove_if(s.points.begin(), s.points.end(), [](const auto & p) {
        return p.x() >= 0 && p.x() < 0.1;
    }), s.points.end());
    auto c = config(); c.seed_radius_m = 0.15;
    const auto hole = analyze(s, c, {-0.25, 0, 0.5});
    bool left = false;
    for (std::size_t y = 0; y < hole.grid.height; ++y)
        for (std::size_t x = 0; x < hole.grid.width; ++x) {
            const double px = hole.grid.origin_x + (x + 0.5) * c.resolution_m;
            if (px >= 0) EXPECT_FALSE(hole.grid.cells[y * hole.grid.width + x].ground_valid);
            else left = left || hole.grid.cells[y * hole.grid.width + x].ground_valid;
        }
    EXPECT_TRUE(left);
}

TEST(Terrain, RawRampCoordinatesNormalsAndDeterminism) {
    auto s = empty();
    layer(s, [](double x, double) { return 0.3 * x; });
    const auto a = analyze(s), b = analyze(s);
    ASSERT_GT(valid(a), a.grid.cells.size() * 0.9);
    double max_height_error = 0, max_angle_error = 0;
    for (std::size_t y = 0; y < a.grid.height; ++y)
        for (std::size_t x = 0; x < a.grid.width; ++x) {
            const auto & cell = a.grid.cells[y * a.grid.width + x];
            if (!cell.ground_valid) continue;
            const double px = a.grid.origin_x + (x + 0.5) * a.grid.resolution_m;
            max_height_error = std::max(max_height_error, std::abs(cell.ground_z - 0.3 * px));
            max_angle_error = std::max(max_angle_error, std::abs(cell.slope_deg - std::atan(0.3) * 180 / M_PI));
        }
    EXPECT_LT(max_height_error, 1e-10);
    EXPECT_LT(max_angle_error, 1e-8);
    ASSERT_EQ(a.surfaces.size(), b.surfaces.size());
    for (std::size_t i = 0; i < a.surfaces.size(); ++i) {
        EXPECT_EQ(a.surfaces[i].classification, b.surfaces[i].classification);
        EXPECT_EQ(a.surfaces[i].region_id, b.surfaces[i].region_id);
        EXPECT_TRUE(a.surfaces[i].normal.isApprox(b.surfaces[i].normal, 1e-12));
    }
    RecordProperty("max_height_error_m", std::to_string(max_height_error));
    RecordProperty("max_slope_error_deg", std::to_string(max_angle_error));
}

TEST(Terrain, MultilayerSelectionDoesNotInventGroundOrFreeSpace) {
    auto s = empty();
    layer(s, [](double, double) { return 0.0; });
    layer(s, [](double, double) { return 1.0; });
    const auto low = analyze(s);
    ASSERT_EQ(valid(low), low.grid.cells.size());
    std::size_t upper = 0;
    for (const auto & surface : low.surfaces) {
        EXPECT_TRUE(std::isnan(surface.below_free_ratio));
        EXPECT_NE(surface.classification, SurfaceClass::Suspended);
        if (surface.position.z() > 0.5) {
            EXPECT_EQ(surface.classification, SurfaceClass::Other);
            ++upper;
        }
    }
    EXPECT_EQ(upper, low.grid.cells.size());
    const auto high = analyze(s, config(), {0, 0, 1.5});
    ASSERT_EQ(valid(high), high.grid.cells.size());
    for (const auto & cell : high.grid.cells) EXPECT_NEAR(cell.ground_z, 1.0, 1e-10);
    auto roof = empty();
    layer(roof, [](double, double) { return 1.0; });
    EXPECT_EQ(valid(analyze(roof)), 0U);
    EXPECT_FALSE(analyze(roof).surfaces.empty());
}

TEST(Terrain, CandidateThicknessIsObservedSpanAndCoordinatesAreNotQuantized) {
    auto s = empty();
    layer(s, [](double, double) { return 0.013; });
    layer(s, [](double, double) { return 0.021; });
    const auto result = analyze(s);
    ASSERT_FALSE(result.surfaces.empty());
    for (const auto & surface : result.surfaces) {
        EXPECT_NEAR(surface.position.z(), 0.017, 1e-12);
        EXPECT_NEAR(surface.thickness_m, 0.008, 1e-12);
    }
    // 同一列重复多帧不增加支撑数或改变拟合平面的支撑要求。
    auto repeated = s.points;
    for (int i = 0; i < 4; ++i) s.points.insert(s.points.end(), repeated.begin(), repeated.end());
    const auto again = analyze(s);
    ASSERT_EQ(result.surfaces.size(), again.surfaces.size());
    for (std::size_t i = 0; i < again.surfaces.size(); ++i)
        EXPECT_EQ(result.surfaces[i].support_columns, again.surfaces[i].support_columns);
}

TEST(Terrain, StepRemainsAcrossPlaneRegionsAndLargeDropStopsGrowth) {
    auto s = empty();
    layer(s, [](double x, double) { return x < 0 ? 0.0 : 0.25; });
    auto c = config(); c.fit_tolerance_m = 0.012;
    const auto result = analyze(s, c, {-0.25, 0, 0.5});
    std::set<std::uint32_t> regions;
    double largest_step = 0;
    for (const auto & surf : result.surfaces) if (surf.region_id) regions.insert(surf.region_id);
    for (const auto & cell : result.grid.cells) if (cell.step_valid)
        largest_step = std::max(largest_step, cell.step_height_m);
    EXPECT_GE(regions.size(), 2U);
    EXPECT_NEAR(largest_step, 0.25, 0.025);
    c.max_connection_height_m = 0.15;
    const auto blocked = analyze(s, c, {-0.25, 0, 0.5});
    for (std::size_t y = 0; y < blocked.grid.height; ++y)
        for (std::size_t x = 0; x < blocked.grid.width; ++x)
            if (blocked.grid.origin_x + (x + 0.5) * c.resolution_m > 0) {
                EXPECT_FALSE(blocked.grid.cells[y * blocked.grid.width + x].ground_valid);
            }
}

TEST(Terrain, CurvatureDoesNotCollapseIntoOnePlaneRegion) {
    auto s = empty();
    layer(s, [](double x, double) { return 0.5 * x * x; });
    auto c = config(); c.normal_angle_deg = 12;
    const auto result = analyze(s, c);
    std::set<std::uint32_t> regions;
    for (const auto & surf : result.surfaces) if (surf.region_id) regions.insert(surf.region_id);
    EXPECT_GT(valid(result), result.grid.cells.size() / 2);
    EXPECT_GE(regions.size(), 2U);
}

TEST(Terrain, RandomSparseFluctuationsRemainUnseeded) {
    auto s = empty();
    std::uint32_t rng = 12345;
    for (int y = 20; y < 44; y += 4) for (int x = 20; x < 44; x += 4) {
        rng = rng * 1664525U + 1013904223U;
        s.points.push_back({-1.6 + (x + 0.5) * 0.05, -1.6 + (y + 0.5) * 0.05,
            static_cast<double>(rng % 12) * 0.05});
    }
    auto c = config(); c.fit_tolerance_m = 0.001; c.fit_radius_m = 0.16;
    EXPECT_EQ(valid(analyze(s, c)), 0U);
}

TEST(TerrainAccumulator, LastFramesEmptyInputAndExactPointCoordinates) {
    auto c = config(); c.accumulation_frames = 3;
    TerrainAccumulator a(c);
    using U = TerrainAccumulator::Update;
    const TerrainPosition tracking{0, 0, 0.5};
    for (int frame = 1; frame <= 4; ++frame) {
        EXPECT_EQ(a.add({{0.013, 0.027, frame * 0.001}}, std::chrono::seconds(frame), tracking), U::Accepted);
        EXPECT_EQ(a.frameCount(), static_cast<std::size_t>(std::min(frame, 3)));
    }
    auto snapshot = a.snapshot(tracking);
    ASSERT_EQ(snapshot.points.size(), 3U);
    EXPECT_DOUBLE_EQ(snapshot.points[0].z(), 0.002);
    EXPECT_DOUBLE_EQ(snapshot.points[0].x(), 0.013);
    for (int frame = 5; frame <= 7; ++frame) a.add({}, std::chrono::seconds(frame), tracking);
    EXPECT_EQ(a.pointCount(), 0U);
    EXPECT_TRUE(a.snapshot(tracking).points.empty());
}

TEST(TerrainAccumulator, LimitRejectsWholeFrameAndRetirementIsTransactional) {
    auto c = config(); c.accumulation_frames = 2; c.max_accumulated_points = 3;
    TerrainAccumulator a(c);
    using U = TerrainAccumulator::Update;
    const TerrainPosition p{0, 0, 0.5};
    EXPECT_EQ(a.add({{0, 0, 1}, {0, 0, 2}}, std::chrono::seconds(1), p), U::Accepted);
    EXPECT_EQ(a.add({{0, 0, 3}, {0, 0, 4}}, std::chrono::seconds(2), p), U::TooManyPoints);
    EXPECT_EQ(a.pointCount(), 2U);
    EXPECT_EQ(a.frameCount(), 1U);
    EXPECT_EQ(a.add({{0, 0, 3}}, std::chrono::seconds(3), p), U::Accepted);
    EXPECT_EQ(a.add({{0, 0, 4}, {0, 0, 5}}, std::chrono::seconds(4), p), U::Accepted);
    EXPECT_EQ(a.pointCount(), 3U);
    EXPECT_DOUBLE_EQ(a.snapshot(p).points.front().z(), 3.0);
}

TEST(TerrainAccumulator, RewindAndLeavingWindowResetButIncrementalMotionDoesNot) {
    TerrainAccumulator a(config());
    using U = TerrainAccumulator::Update;
    EXPECT_EQ(a.add({{0, 0, 1}}, std::chrono::seconds(10), {0, 0, 0.5}), U::Accepted);
    EXPECT_EQ(a.add({{0.1, 0, 2}}, std::chrono::seconds(11), {0.1, 0, 0.5}), U::Accepted);
    EXPECT_EQ(a.pointCount(), 2U);
    EXPECT_EQ(a.add({{0.1, 0, 3}}, std::chrono::seconds(1), {0.1, 0, 0.5}), U::Reset);
    EXPECT_EQ(a.pointCount(), 1U);
    EXPECT_EQ(a.add({{5, 0, 4}}, std::chrono::seconds(2), {5, 0, 0.5}), U::Reset);
    EXPECT_EQ(a.pointCount(), 1U);
    EXPECT_DOUBLE_EQ(a.snapshot({5, 0, 0.5}).points.front().z(), 4.0);
}

TEST(TerrainAccumulator, CropsOnlySnapshotWithoutReprojectingHistoricalCoordinates) {
    TerrainAccumulator a(config());
    a.add({{0.013, 0.027, -0.123}, {20, 0, 0}}, std::chrono::seconds(1), {0, 0, 0.5});
    a.add({{0.1, 0, 0}}, std::chrono::seconds(2), {0.1, 0, 0.5});
    const auto s = a.snapshot({0.1, 0, 0.5});
    ASSERT_EQ(s.points.size(), 2U);
    EXPECT_TRUE(s.points.front().isApprox(TerrainPosition{0.013, 0.027, -0.123}, 1e-14));
    EXPECT_EQ(a.pointCount(), 3U);
}
