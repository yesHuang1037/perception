#include <gtest/gtest.h>
#include <ly_sensing/dynamic_obstacles.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <optional>

namespace {
using namespace ly_sensing;
PointCloud cloud(std::initializer_list<Vec3> positions) {
    PointCloud out;
    for (const auto & v : positions) {
        rog_map::PclPoint p{};
        p.x = v.x(); p.y = v.y(); p.z = v.z();
        out.push_back(p);
    }
    return out;
}
DynamicConfig config() {
    DynamicConfig c;
    c.voxel_resolution_m = c.grid_resolution_m = 0.25;
    c.difference_distance_m = 0.1;
    c.z_min_offset_m = -0.5; c.z_max_offset_m = 0.5;
    c.closing_enabled = false;
    c.density_filter_enabled = false;
    c.area_filter_enabled = false;
    return c;
}
int cell(const DynamicGrid & g, double x, double y) {
    const auto ix = static_cast<size_t>(std::floor((x - g.origin_x) / g.resolution_m));
    const auto iy = static_cast<size_t>(std::floor((y - g.origin_y) / g.resolution_m));
    return g.cells.at(iy * g.width + ix);
}
}  // namespace

TEST(Dynamic, RequiresExplicitHeightsAndValidPrior) {
    const auto p = cloud({{0.125, 0.125, 0.125}});
    EXPECT_THROW(DynamicObstacles(DynamicConfig{}, p), std::invalid_argument);
    auto c = config();
    EXPECT_THROW(DynamicObstacles(c, {}), std::invalid_argument);
    auto bad = p; bad[0].z = std::numeric_limits<float>::quiet_NaN();
    EXPECT_THROW(DynamicObstacles(c, bad), std::invalid_argument);
    c.z_min_offset_m = c.z_max_offset_m;
    EXPECT_THROW(c.validate(), std::invalid_argument);
    c = config(); c.size_x_m = 6.01;
    EXPECT_THROW(c.validate(), std::invalid_argument);
}

TEST(Dynamic, StaticMatchAddedObstacleAndNoiseInOnePass) {
    const auto prior = cloud({{0.125, 0.125, 0.125}, {0.375, 0.125, 0.125}, {0.625, 0.125, 0.125}});
    auto occupied = prior;
    occupied += cloud({{1.125, 1.125, 0.125}, {1.375, 1.125, 0.125}, {1.625, 1.125, 0.125},
                       {-1.125, 1.125, 0.125}, {-1.375, 1.125, 0.125}, {2.125, 2.125, 0.125}});
    const auto result = DynamicObstacles(config(), prior).process(occupied, Vec3::Zero());
    EXPECT_EQ(result.structured.size(), 6U);
    EXPECT_EQ(result.obstacles.size(), 3U);
    EXPECT_EQ(cell(result.grid, 0.125, 0.125), 0);
    EXPECT_EQ(cell(result.grid, 1.125, 1.125), 100);
    EXPECT_EQ(cell(result.grid, -1.125, 1.125), 0);
    EXPECT_EQ(cell(result.grid, 2.125, 2.125), 0);
}

TEST(Dynamic, TwentySixNeighborsAndDistinctVoxels) {
    const auto p = cloud({{-0.625, -0.625, -0.625}, {-0.375, -0.375, -0.375},
                          {-0.125, -0.125, -0.125}});
    auto duplicate = cloud({p[0].getVector3fMap().cast<double>()});
    duplicate += duplicate; duplicate += duplicate;
    DynamicObstacles core(config(), p);
    EXPECT_TRUE(core.process(duplicate, Vec3::Zero()).structured.empty());
    EXPECT_EQ(core.process(p, Vec3::Zero()).structured.size(), 3U);
}

TEST(Dynamic, EmptyDifferenceAndUnobservedColumnsAreFree) {
    const auto p = cloud({{0.125, 0.125, 0.125}, {0.375, 0.125, 0.125}, {0.625, 0.125, 0.125}});
    DynamicObstacles core(config(), p);
    auto out = core.process(p, Vec3::Zero());
    EXPECT_TRUE(out.obstacles.empty());
    EXPECT_EQ(cell(out.grid, 0.125, 0.125), 0);
    EXPECT_EQ(cell(out.grid, 0.375, 0.125), 0);
    out = core.process({}, Vec3::Zero());
    EXPECT_TRUE(std::all_of(out.grid.cells.begin(), out.grid.cells.end(), [](int8_t v) { return v == 0; }));
}

TEST(Dynamic, NegativeOffsetsMovingHeightAndClosedVoxelBoundary) {
    auto c = config(); c.min_cluster_voxels = 1;
    c.z_min_offset_m = -0.5; c.z_max_offset_m = -0.25;
    const auto p = cloud({{0.125, 0.125, 0.125}}); // 高度区间 [0, .25]
    DynamicObstacles core(c, cloud({{5.125, 0.125, 0.125}}));
    EXPECT_EQ(cell(core.process(p, {0, 0, 0.25}).grid, 0.125, 0.125), 100); // 上界=0
    EXPECT_EQ(cell(core.process(p, {0, 0, 0.75}).grid, 0.125, 0.125), 100); // 下界=.25
    const auto out = core.process(p, {0, 0, 0.751});
    EXPECT_EQ(cell(out.grid, 0.125, 0.125), 0);
    EXPECT_EQ(out.obstacles.size(), 1U); // 三维差分不按高度裁剪
}

TEST(Dynamic, ClosingFillsGapPreservesBorderAndOverridesFree) {
    auto c = config(); c.closing_enabled = true; c.min_cluster_voxels = 1;
    const auto prior = cloud({{0.375, 0.125, 0.125}});
    const auto p = cloud({{0.125, 0.125, 0.125}, {0.375, 0.125, 0.125}, {0.625, 0.125, 0.125},
                          {-2.875, -2.875, 0.125}});
    const auto out = DynamicObstacles(c, prior).process(p, Vec3::Zero());
    EXPECT_EQ(cell(out.grid, 0.375, 0.125), 100);
    EXPECT_EQ(cell(out.grid, -2.875, -2.875), 100);
    EXPECT_EQ(out.grid.width, 24U);
    EXPECT_EQ(out.grid.height, 24U);
    EXPECT_EQ(out.grid.cells[0], 100);
}

TEST(Dynamic, OccupiedSnapshotExcludesVirtualBoundsAndExpires) {
    MapConfig c;
    c.resolution = c.inflation_resolution = c.esdf_resolution = 0.25;
    c.map_size_d = {4, 4, 4}; c.point_filt_num = 1; c.raycasting_en = false;
    c.virtual_ground_height = -1; c.virtual_ceil_height = 1;
    c.fading_en = true; c.fading_timeout_sec = 0.5;
    std::chrono::nanoseconds time{0};
    LySensing map(c, [&] { return std::optional<std::chrono::nanoseconds>{time}; });
    const auto points = cloud({{1.875, 0.125, 0.125}, {0.125, 0.125, -1.125}, {0.125, 0.125, 1.125}});
    ASSERT_EQ(map.updateMap(points, {0.125, 0.125, 0.125}, std::nullopt), UpdateResult::Committed);
    const auto centers = map.occupiedCenters();
    ASSERT_EQ(centers.size(), 1U);
    EXPECT_FLOAT_EQ(centers[0].x, 1.875);
    time = std::chrono::milliseconds(500);
    map.expireObstacles();
    EXPECT_TRUE(map.occupiedCenters().empty());
}

TEST(Dynamic, StrictDistanceThresholdDefaultGeometryAndObstacleColumnPriority) {
    auto c = config(); c.min_cluster_voxels = 1; c.difference_distance_m = 0.125;
    const auto prior = cloud({{0.125, 0.125, 0.125}});
    const auto exact = cloud({{0.25, 0.125, 0.125}});
    EXPECT_TRUE(DynamicObstacles(c, prior).process(exact, Vec3::Zero()).obstacles.empty());
    const auto outside = cloud({{0.251, 0.125, 0.125}});
    EXPECT_EQ(DynamicObstacles(c, prior).process(outside, Vec3::Zero()).obstacles.size(), 1U);
    const auto column = cloud({{0.125, 0.125, 0.125}, {0.125, 0.125, 0.375}});
    EXPECT_EQ(cell(DynamicObstacles(c, prior).process(column, Vec3::Zero()).grid,
        0.125, 0.125), 100);
    DynamicConfig defaults;
    defaults.z_min_offset_m = -0.25; defaults.z_max_offset_m = 0.25;
    const auto grid = DynamicObstacles(defaults, prior).process({}, {-0.01, 0, 0}).grid;
    EXPECT_EQ(grid.width, 120U);
    EXPECT_EQ(grid.height, 120U);
    EXPECT_NEAR(grid.origin_x, -3.05, 1e-9);
    EXPECT_NEAR(grid.origin_y, -3.0, 1e-9);
    EXPECT_EQ(grid.cells.size(), 14400U);
}

TEST(Dynamic, RoutineOutputIsPerInstanceAndDoesNotChangeMapResults) {
    MapConfig c;
    c.resolution = c.inflation_resolution = c.esdf_resolution = 0.5;
    c.map_size_d = {4, 4, 4};
    c.point_filt_num = 1;
    c.raycasting_en = false;
    c.esdf_en = c.frontier_extraction_en = true;
    EXPECT_TRUE(c.routine_output_enabled);
    c.routine_output_enabled = false;
    const auto points = cloud({{0.75, 0.75, 0.25}});
    testing::internal::CaptureStdout();
    LySensing quiet(c);
    const auto quiet_update = quiet.updateMap(points, {0.25, 0.25, 0.25}, std::nullopt);
    const auto quiet_centers = quiet.occupiedCenters();
    // 触发滑动和旧窗口清理，检查常规清图提示也按实例关闭。
    quiet.updateMap(points, {10.25, 0.25, 0.25}, std::nullopt);
    EXPECT_TRUE(testing::internal::GetCapturedStdout().empty());

    c.routine_output_enabled = true;
    testing::internal::CaptureStdout();
    LySensing original(c);
    const auto original_update = original.updateMap(points, {0.25, 0.25, 0.25}, std::nullopt);
    const auto output = testing::internal::GetCapturedStdout();
    EXPECT_NE(output.find("[ProbMap] Init successfully"), std::string::npos);
    EXPECT_NE(output.find("resolution:"), std::string::npos);
    EXPECT_EQ(quiet_update, original_update);
    const auto original_centers = original.occupiedCenters();
    ASSERT_EQ(original_centers.size(), 1U);
    ASSERT_EQ(quiet_centers.size(), original_centers.size());
    EXPECT_FLOAT_EQ(quiet_centers[0].x, original_centers[0].x);
    EXPECT_FLOAT_EQ(quiet_centers[0].y, original_centers[0].y);
    EXPECT_FLOAT_EQ(quiet_centers[0].z, original_centers[0].z);
}

TEST(Dynamic, DisabledDifferenceNeedsNoPriorAndKeepsStructure) {
    auto c = config();
    EXPECT_TRUE(c.difference_enabled);
    c.difference_enabled = false;
    const auto p = cloud({{0.125, 0.125, 0.125}, {0.375, 0.125, 0.125}, {0.625, 0.125, 0.125},
                          {2.125, 2.125, 0.125}});
    const auto out = DynamicObstacles(c).process(p, Vec3::Zero());
    EXPECT_EQ(out.structured.size(), 3U);
    EXPECT_TRUE(out.obstacles.empty());
    EXPECT_TRUE(std::all_of(out.grid.cells.begin(), out.grid.cells.end(), [](int8_t v) { return v == 0; }));
    auto invalid = p; invalid[0].z = std::numeric_limits<float>::quiet_NaN();
    EXPECT_NO_THROW(DynamicObstacles(c, invalid)); // 关闭时先验不参与处理。
    EXPECT_THROW(DynamicObstacles(c).process(invalid, Vec3::Zero()), std::invalid_argument);
}

TEST(Dynamic, GridHasNoTwoDimensionalObstacleHistory) {
    auto c = config(); c.min_cluster_voxels = 1;
    const auto prior = cloud({{0.125, 0.125, 0.125}});
    DynamicObstacles core(c, prior);
    EXPECT_EQ(cell(core.process(cloud({{1.125, 0.125, 0.125}}), Vec3::Zero()).grid, 1.125, 0.125), 100);
    EXPECT_EQ(cell(core.process(prior, Vec3::Zero()).grid, 1.125, 0.125), 0);
}

TEST(Dynamic, DensityKeepsCoreAndBorderInInputOrderAndCountsSelf) {
    auto c = config();
    c.voxel_resolution_m = 0.0625;
    c.min_cluster_voxels = 1;
    c.density_filter_enabled = true;
    c.density_radius_m = 0.125;
    c.density_min_points = 4;
    // 两端只有三个邻域点，是边界点；中间两个点各有四个邻域点。
    const auto points = cloud({{0.75, 0, 0}, {0.125, 0, 0}, {0, 0, 0},
                               {-0.0625, 0, 0}, {0.0625, 0, 0}});
    const auto prior = cloud({{5, 5, 5}});
    const auto out = DynamicObstacles(c, prior).process(points, Vec3::Zero());
    ASSERT_EQ(out.structured.size(), 5U);
    ASSERT_EQ(out.obstacles.size(), 4U);
    for (std::size_t i = 0; i < out.obstacles.size(); ++i)
        EXPECT_FLOAT_EQ(out.obstacles[i].x, points[i + 1].x);

    c.density_min_points = 5;
    const auto rejected = DynamicObstacles(c, prior).process(points, Vec3::Zero());
    EXPECT_TRUE(rejected.obstacles.empty());
    EXPECT_TRUE(std::all_of(rejected.grid.cells.begin(), rejected.grid.cells.end(),
        [](int8_t v) { return v == 0; }));
    c.density_min_points = 1;
    EXPECT_EQ(DynamicObstacles(c, prior).process(points, Vec3::Zero()).obstacles.size(), 5U);
    c.density_filter_enabled = false;
    EXPECT_EQ(DynamicObstacles(c, prior).process(points, Vec3::Zero()).obstacles.size(), 5U);
}

TEST(Dynamic, DensityUsesOnlyDifferenceAndEmptyCloudIsValid) {
    auto c = config();
    c.voxel_resolution_m = 0.0625;
    c.min_cluster_voxels = 1;
    c.difference_distance_m = 0.01;
    c.density_filter_enabled = true;
    c.density_radius_m = 0.125;
    c.density_min_points = 4;
    const auto prior = cloud({{-0.0625, 0, 0}, {0, 0, 0}, {0.0625, 0, 0}});
    auto points = prior;
    points += cloud({{0.125, 0, 0}});
    DynamicObstacles core(c, prior);
    EXPECT_EQ(core.process(points, Vec3::Zero()).structured.size(), 4U);
    EXPECT_TRUE(core.process(points, Vec3::Zero()).obstacles.empty());
    EXPECT_TRUE(core.process({}, Vec3::Zero()).obstacles.empty());
    c.density_filter_enabled = false;
    EXPECT_EQ(DynamicObstacles(c, prior).process(points, Vec3::Zero()).obstacles.size(), 1U);
}

TEST(Dynamic, AreaThresholdIncludesEqualityAndMapBorder) {
    auto c = config();
    c.min_cluster_voxels = 1;
    c.area_filter_enabled = true;
    c.min_projected_area_m2 = 3 * 0.25 * 0.25;
    const auto prior = cloud({{5, 5, 5}});
    for (int n = 2; n <= 4; ++n) {
        PointCloud points;
        for (int i = 0; i < n; ++i)
            points += cloud({{-2.875 + i * 0.25, -2.875, 0.125}});
        const auto out = DynamicObstacles(c, prior).process(points, Vec3::Zero());
        EXPECT_EQ(out.obstacles.size(), static_cast<std::size_t>(n));
        EXPECT_EQ(std::count(out.grid.cells.begin(), out.grid.cells.end(), 100), n < 3 ? 0 : n);
        EXPECT_EQ(out.grid.cells[0], n < 3 ? 0 : 100);
    }
}

TEST(Dynamic, AreaUsesEightNeighborsAndUniqueObservedCells) {
    auto c = config();
    c.min_cluster_voxels = 1;
    c.area_filter_enabled = true;
    c.min_projected_area_m2 = 3 * 0.25 * 0.25;
    const auto prior = cloud({{5, 5, 5}});
    const auto diagonal = cloud({{0.125, 0.125, 0.125}, {0.375, 0.375, 0.125},
                                  {0.625, 0.625, 0.125}});
    const auto out = DynamicObstacles(c, prior).process(diagonal, Vec3::Zero());
    EXPECT_EQ(std::count(out.grid.cells.begin(), out.grid.cells.end(), 100), 3);
    // 多高度体素只形成一个投影格；不能用包围盒或三维点数计算面积。
    const auto column = cloud({{0.125, 0.125, -0.375}, {0.125, 0.125, -0.125},
                                {0.125, 0.125, 0.125}});
    const auto rejected = DynamicObstacles(c, prior).process(column, Vec3::Zero());
    EXPECT_EQ(rejected.obstacles.size(), 3U);
    EXPECT_EQ(cell(rejected.grid, 0.125, 0.125), 0);
    c.area_filter_enabled = false;
    EXPECT_EQ(cell(DynamicObstacles(c, prior).process(column, Vec3::Zero()).grid,
        0.125, 0.125), 100);
}

TEST(Dynamic, AreaRunsAfterHeightClippingAndBeforeClosing) {
    auto c = config();
    c.min_cluster_voxels = 1;
    c.area_filter_enabled = true;
    c.min_projected_area_m2 = 2 * 0.25 * 0.25;
    c.closing_enabled = true;
    const auto prior = cloud({{5, 5, 5}});
    // 左侧两个单格可被闭运算连接，但必须先删除；右侧两格正常保留。
    const auto points = cloud({{0.125, 0.125, 0.125}, {0.625, 0.125, 0.125},
                                {1.625, 0.125, 0.125}, {1.875, 0.125, 0.125}});
    const auto out = DynamicObstacles(c, prior).process(points, Vec3::Zero());
    EXPECT_EQ(out.obstacles.size(), 4U);
    EXPECT_EQ(cell(out.grid, 0.125, 0.125), 0);
    EXPECT_EQ(cell(out.grid, 0.375, 0.125), 0);
    EXPECT_EQ(cell(out.grid, 0.625, 0.125), 0);
    EXPECT_EQ(cell(out.grid, 1.625, 0.125), 100);
    EXPECT_EQ(cell(out.grid, 1.875, 0.125), 100);
    const auto clipped = cloud({{0.125, 0.125, 0.125}, {0.375, 0.125, 1.125}});
    const auto small = DynamicObstacles(c, prior).process(clipped, Vec3::Zero());
    EXPECT_EQ(small.obstacles.size(), 2U);
    EXPECT_EQ(cell(small.grid, 0.125, 0.125), 0);
}

TEST(Dynamic, AreaDecimalThresholdAndDefaultFilterConfiguration) {
    DynamicConfig c;
    EXPECT_TRUE(c.density_filter_enabled);
    EXPECT_TRUE(c.area_filter_enabled);
    EXPECT_DOUBLE_EQ(c.density_radius_m, 0.15);
    EXPECT_EQ(c.density_min_points, 6U);
    EXPECT_DOUBLE_EQ(c.min_projected_area_m2, 0.02);
    c.z_min_offset_m = -0.5; c.z_max_offset_m = 0.5;
    c.min_cluster_voxels = 1;
    c.density_filter_enabled = false;
    c.closing_enabled = false;
    c.min_projected_area_m2 = std::nextafter(0.02, 1.0);
    PointCloud points;
    for (int i = 0; i < 8; ++i)
        points += cloud({{0.025 + 0.05 * i, 0.025, 0.025}});
    const auto out = DynamicObstacles(c, cloud({{5, 5, 5}})).process(points, Vec3::Zero());
    EXPECT_EQ(std::count(out.grid.cells.begin(), out.grid.cells.end(), 100), 8);
}

TEST(Dynamic, RejectsInvalidDensityAndAreaEvenWhenDisabled) {
    for (const double value : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity()}) {
        auto c = config(); c.density_radius_m = value;
        EXPECT_THROW(c.validate(), std::invalid_argument);
        c = config(); c.min_projected_area_m2 = value;
        EXPECT_THROW(c.validate(), std::invalid_argument);
    }
    auto c = config(); c.density_min_points = 0;
    EXPECT_THROW(c.validate(), std::invalid_argument);
}
