#include <gtest/gtest.h>
#include <ly_sensing/terrain.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>

namespace {
using namespace ly_sensing;
constexpr double resolution = 0.2;
const Vec3 tracking{0, 0, 0.5};

TerrainConfig config() {
    TerrainConfig c;
    c.size_x_m = 2.4;
    c.size_y_m = 2.0;
    c.tracking_height_m = 0.5;
    return c;
}

PointCloud surface(const std::function<double(double, double)> & height,
    int xmin = -10, int xmax = 11, int ymin = -10, int ymax = 11) {
    PointCloud cloud;
    for (int y = ymin; y < ymax; ++y) {
        for (int x = xmin; x < xmax; ++x) {
            for (const double offset : {0.4, 0.5, 0.6}) {
                rog_map::PclPoint point{};
                point.x = (x + offset) * resolution;
                point.y = (y + offset) * resolution;
                point.z = height(point.x, point.y);
                if (std::isfinite(point.z)) cloud.push_back(point);
            }
        }
    }
    return cloud;
}

const TerrainCell & at(const TerrainGrid & grid, double x, double y) {
    const auto col = static_cast<std::size_t>(std::floor((x - grid.origin_x) / grid.resolution_m));
    const auto row = static_cast<std::size_t>(std::floor((y - grid.origin_y) / grid.resolution_m));
    return grid.cells.at(row * grid.width + col);
}
}  // namespace

TEST(Terrain, FlatGroundRejectsSparseLowOutlierAndUpperSurface) {
    const TerrainAnalyzer analyzer(config());
    auto cloud = surface([](double, double) { return 0.0; });
    cloud += surface([](double, double) { return 0.7; }, -3, 4, -3, 4);
    auto noise = cloud.front();
    noise.x = noise.y = 0.1F;
    noise.z = -1.0F;
    cloud.push_back(noise);
    const auto grid = analyzer.analyze(cloud, tracking);
    ASSERT_EQ(grid.width, 12U);
    ASSERT_EQ(grid.height, 10U);
    EXPECT_NEAR(grid.origin_x, -1.2, 1e-12);
    EXPECT_NEAR(grid.origin_y, -1.0, 1e-12);
    for (const auto & cell : grid.cells) {
        ASSERT_TRUE(cell.ground_valid && cell.step_valid);
        EXPECT_NEAR(cell.ground_z, 0, 1e-9);
        EXPECT_NEAR(cell.slope_deg, 0, 1e-9);
        EXPECT_DOUBLE_EQ(cell.step_height_m, 0.0);
    }
}

TEST(Terrain, ContinuousRampHasSlopeButNoSteps) {
    const TerrainAnalyzer analyzer(config());
    const auto ramp = [](double x, double) { return 0.41 * x; };
    const auto grid = analyzer.analyze(surface(ramp), tracking);
    const double expected_slope = std::atan(0.41) * 180.0 / std::acos(-1.0);
    for (std::size_t y = 0; y < grid.height; ++y) {
        for (std::size_t x = 0; x < grid.width; ++x) {
            const auto & cell = grid.cells[y * grid.width + x];
            ASSERT_TRUE(cell.ground_valid && cell.step_valid);
            EXPECT_NEAR(cell.ground_z, ramp(grid.origin_x + (x + 0.5) * resolution, 0), 1e-6);
            EXPECT_NEAR(cell.slope_deg, expected_slope, 1e-5);
            EXPECT_DOUBLE_EQ(cell.step_height_m, 0.0);
        }
    }
}

TEST(Terrain, RampTransitionsDoNotCreateSteps) {
    const TerrainAnalyzer analyzer(config());
    const auto grid = analyzer.analyze(surface([](double x, double) {
        return 0.30 * std::clamp(x + 0.4, 0.0, 0.8);
    }), tracking);
    for (const auto & cell : grid.cells) {
        ASSERT_TRUE(cell.ground_valid && cell.step_valid);
        EXPECT_DOUBLE_EQ(cell.step_height_m, 0.0);
    }
    EXPECT_NEAR(at(grid, -1.1, 0.1).slope_deg, 0.0, 1e-6);
    EXPECT_GT(at(grid, -0.1, 0.1).slope_deg, 10.0);
    EXPECT_NEAR(at(grid, 1.1, 0.1).slope_deg, 0.0, 1e-6);
}

TEST(Terrain, DetectsStepAtItsBoundaryAndNotOnEitherFlatSide) {
    const TerrainAnalyzer analyzer(config());
    const auto grid = analyzer.analyze(surface([](double x, double) { return x >= 0.4 ? 0.2 : 0.0; }),
        tracking);
    for (double x : {0.3, 0.5}) {
        const auto & edge = at(grid, x, 0.1);
        ASSERT_TRUE(edge.ground_valid && edge.step_valid);
        EXPECT_NEAR(edge.step_height_m, 0.2, 1e-6);
        EXPECT_NEAR(edge.slope_deg, 0, 1e-6);
    }
    EXPECT_DOUBLE_EQ(at(grid, 0.1, 0.1).step_height_m, 0.0);
    EXPECT_DOUBLE_EQ(at(grid, 0.7, 0.1).step_height_m, 0.0);
}

TEST(Terrain, LeavesDeepDropAndUnobservedCellsUnknown) {
    const TerrainAnalyzer analyzer(config());
    const auto grid = analyzer.analyze(surface([](double x, double) {
        if (x < -0.4) return std::numeric_limits<double>::quiet_NaN();
        return x > 0.4 ? -0.8 : 0.0;
    }), tracking);
    ASSERT_TRUE(at(grid, 0.1, 0.1).ground_valid);
    for (const double x : {-0.7, 0.7}) {
        const auto & cell = at(grid, x, 0.1);
        EXPECT_FALSE(cell.ground_valid || cell.step_valid);
        EXPECT_TRUE(std::isnan(cell.ground_z));
        EXPECT_TRUE(std::isnan(cell.slope_deg));
        EXPECT_TRUE(std::isnan(cell.step_height_m));
    }
}

TEST(Terrain, UnseededTableAndEmptyFramesDoNotReusePreviousGround) {
    const TerrainAnalyzer analyzer(config());
    ASSERT_TRUE(at(analyzer.analyze(surface([](double, double) { return 0.0; }), tracking),
        0.1, 0.1).ground_valid);
    for (const auto & cloud : {surface([](double, double) { return 0.8; }), PointCloud{}}) {
        const auto grid = analyzer.analyze(cloud, tracking);
        ASSERT_EQ(grid.cells.size(), 120U);
        EXPECT_TRUE(std::none_of(grid.cells.begin(), grid.cells.end(),
            [](const auto & cell) { return cell.ground_valid || cell.step_valid; }));
    }
}

TEST(Terrain, UsesHaloAndSnapsOutputToGlobalGridAsTrackingMoves) {
    auto c = config();
    c.size_x_m = c.size_y_m = 0.4;
    const TerrainAnalyzer analyzer(c);
    auto cloud = surface([](double, double) { return 0.0; });
    const auto a = analyzer.analyze(cloud, tracking);
    const auto b = analyzer.analyze(cloud, Vec3{0.23, -0.42, 0.5});
    ASSERT_EQ(a.cells.size(), 4U);  // 少于平面所需格数；必须使用输出区外的点。
    ASSERT_EQ(b.cells.size(), 4U);
    EXPECT_NEAR(b.origin_x - a.origin_x, 0.2, 1e-12);
    EXPECT_NEAR(b.origin_y - a.origin_y, -0.4, 1e-12);
    EXPECT_TRUE(std::all_of(b.cells.begin(), b.cells.end(),
        [](const auto & cell) { return cell.ground_valid && cell.step_valid; }));
}

TEST(Terrain, RejectsDegenerateFitsAndMarksUncomparableStepsUnknown) {
    const TerrainAnalyzer analyzer(config());
    const auto line = surface([](double, double) { return 0.0; }, -4, 5, 0, 1);
    EXPECT_FALSE(at(analyzer.analyze(line, tracking), 0.1, 0.1).ground_valid);

    // 目标格有对角支撑，能拟合坡面，但没有四邻格可比较台阶。
    auto cloud = surface([](double, double) { return 0.0; }, 0, 1, 0, 1);
    for (int x : {-1, 1}) {
        for (int y : {-1, 1}) {
            cloud += surface([](double, double) { return 0.0; }, x, x + 1, y, y + 1);
        }
    }
    const auto grid = analyzer.analyze(cloud, tracking);
    const auto & isolated = at(grid, 0.1, 0.1);
    EXPECT_TRUE(isolated.ground_valid);
    EXPECT_FALSE(isolated.step_valid);
    EXPECT_TRUE(std::isnan(isolated.step_height_m));
}

TEST(Terrain, ValidatesConfigurationAndTrackingCoordinates) {
    EXPECT_THROW(TerrainAnalyzer{TerrainConfig{}}, std::invalid_argument);
    auto c = config();
    c.max_connection_height_m = 0.01;
    EXPECT_THROW(TerrainAnalyzer{c}, std::invalid_argument);
    c = config();
    c.size_x_m = c.size_y_m = 10000.0;
    EXPECT_THROW(TerrainAnalyzer{c}, std::invalid_argument);
    const TerrainAnalyzer analyzer(config());
    EXPECT_THROW(analyzer.analyze({}, Vec3{1e20, 0.0, 0.5}), std::invalid_argument);
}
