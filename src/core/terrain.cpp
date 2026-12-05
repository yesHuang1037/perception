#include <ly_sensing/terrain.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace ly_sensing {
namespace {
constexpr int fit_radius = 2;
constexpr int padding = fit_radius + 1;
constexpr int max_cells = 100000;
constexpr double index_limit = 1 << 30;
constexpr std::array<std::array<int, 2>, 4> neighbors{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};

struct Sample { double x, y, z; };
struct Plane {
    double a, b, c;
    double at(double x, double y) const { return a * x + b * y + c; }
};

void require(bool valid, const char * name, const char * reason) {
    if (!valid) throw std::invalid_argument(std::string("map.terrain.") + name + ": " + reason);
}

bool positive(double x) { return std::isfinite(x) && x > 0.0; }

int cellsFor(double size, double resolution) {
    const double cells = size / resolution;
    require(std::isfinite(cells) && cells > 0.0 && cells <= max_cells - 2 * padding,
        "size_xy", "requires a positive, representable number of cells");
    // 参数给出最小覆盖宽度；消除近整数比值的二进制舍入误差。
    const double rounded = std::round(cells);
    return static_cast<int>(std::max(1.0, std::abs(cells - rounded) < 1e-9 ? rounded : std::ceil(cells)));
}

// 选择最低的、至少含三个回波的窄高度带。用中位点的位置而非格中心做拟合。
std::optional<Sample> lowSample(std::vector<Sample> & points, double band) {
    if (points.size() < 3) return std::nullopt;
    std::sort(points.begin(), points.end(), [](const auto & a, const auto & b) {
        return std::tie(a.z, a.x, a.y) < std::tie(b.z, b.x, b.y);
    });
    std::size_t end = 0;
    for (std::size_t begin = 0; begin + 2 < points.size(); ++begin) {
        end = std::max(end, begin + 1);
        while (end < points.size() && points[end].z - points[begin].z <= band) ++end;
        if (end - begin < 3) continue;
        const auto & lo = points[begin + (end - begin - 1) / 2];
        const auto & hi = points[begin + (end - begin) / 2];
        return Sample{(lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5, (lo.z + hi.z) * 0.5};
    }
    return std::nullopt;
}

using Neighborhood = std::array<Sample, (2 * fit_radius + 1) * (2 * fit_radius + 1)>;

// x/y 以目标格为原点，以格边长为单位。z 相对于目标格的候选高度。
std::optional<Plane> fitPlane(const Neighborhood & points, int count, double tolerance) {
    if (count < 5) return std::nullopt;
    int best_count = 4;
    double best_error = std::numeric_limits<double>::infinity();
    std::uint32_t best_mask = 0;
    const auto & origin = points[0];
    for (int i = 1; i < count; ++i) {
        const double ux = points[i].x - origin.x, uy = points[i].y - origin.y;
        for (int j = i + 1; j < count; ++j) {
            const double vx = points[j].x - origin.x, vy = points[j].y - origin.y;
            const double det = ux * vy - uy * vx;
            if (std::abs(det) < 1e-8) continue;
            const double a = (points[i].z * vy - points[j].z * uy) / det;
            const double b = (ux * points[j].z - vx * points[i].z) / det;
            const Plane plane{a, b, -a * origin.x - b * origin.y};
            std::uint32_t mask = 1;
            int inliers = 1;
            double error = 0;
            for (int k = 1; k < count; ++k) {
                const auto & p = points[k];
                const double residual = plane.at(p.x, p.y) - p.z;
                if (std::abs(residual) <= tolerance) {
                    ++inliers;
                    error += residual * residual;
                    mask |= std::uint32_t{1} << k;
                }
            }
            if (inliers > best_count || (inliers == best_count && error < best_error)) {
                best_count = inliers;
                best_error = error;
                best_mask = mask;
            }
            // 全支持且残差为零时，没有其他假设能改善排序分数。
            if (inliers == count && error == 0.0) break;
        }
        if (best_count == count && best_error == 0.0) break;
    }
    if (best_count < 5) return std::nullopt;

    // 对最佳内点集合重拟合 z = ax + by + c；中心化后只需求解 2×2 正规方程。
    Sample mean{0, 0, 0};
    for (int k = 0; k < count; ++k) {
        if (!(best_mask & (std::uint32_t{1} << k))) continue;
        mean.x += points[k].x;
        mean.y += points[k].y;
        mean.z += points[k].z;
    }
    mean = {mean.x / best_count, mean.y / best_count, mean.z / best_count};
    double xx = 0, xy = 0, yy = 0, xz = 0, yz = 0;
    for (int k = 0; k < count; ++k) {
        if (!(best_mask & (std::uint32_t{1} << k))) continue;
        const double x = points[k].x - mean.x, y = points[k].y - mean.y, z = points[k].z - mean.z;
        xx += x * x;
        xy += x * y;
        yy += y * y;
        xz += x * z;
        yz += y * z;
    }
    const double det = xx * yy - xy * xy;
    if (det <= 1e-10 * (xx + yy) * (xx + yy)) return std::nullopt;
    const double a = (yy * xz - xy * yz) / det;
    const double b = (xx * yz - xy * xz) / det;
    const Plane model{a, b, mean.z - a * mean.x - b * mean.y};
    if (std::abs(model.at(origin.x, origin.y)) > tolerance) return std::nullopt;
    return model;
}

struct WorkCell {
    std::optional<Sample> sample;
    std::optional<Plane> plane;
    bool connected{false};
};

// 比较同一共享边界的两侧预测值。局部平面的 x/y 原点各在自己的格中心。
double edgeHeight(const WorkCell & a, const WorkCell & b, int dx, int dy) {
    return std::abs((a.sample->z - b.sample->z) + a.plane->at(0.5 * dx, 0.5 * dy) -
        b.plane->at(-0.5 * dx, -0.5 * dy));
}
}  // namespace

TerrainAnalyzer::TerrainAnalyzer(TerrainConfig config) : config_(config) {
    require(positive(config_.size_x_m) && positive(config_.size_y_m),
        "size_xy", "expected two finite positive sizes");
    require(positive(config_.resolution_m), "resolution_m", "must be finite and positive");
    require(std::isfinite(config_.tracking_height_m) && config_.tracking_height_m >= 0.0,
        "tracking_height_m", "set the actual nonnegative tracking-frame height above ground");
    require(positive(config_.cluster_band_m), "cluster_band_m", "must be finite and positive");
    require(positive(config_.fit_tolerance_m), "fit_tolerance_m", "must be finite and positive");
    require(positive(config_.seed_radius_m), "seed_radius_m", "must be finite and positive");
    require(positive(config_.seed_tolerance_m), "seed_tolerance_m", "must be finite and positive");
    require(positive(config_.min_step_height_m), "min_step_height_m", "must be finite and positive");
    require(positive(config_.max_connection_height_m) &&
        config_.max_connection_height_m >= config_.min_step_height_m,
        "max_connection_height_m", "must be finite and >= min_step_height_m");
    width_ = cellsFor(config_.size_x_m, config_.resolution_m);
    height_ = cellsFor(config_.size_y_m, config_.resolution_m);
    require(std::int64_t{width_ + 2 * padding} * (height_ + 2 * padding) <= max_cells,
        "size_xy", "analysis grid including the halo cannot exceed 100000 cells");
}

TerrainGrid TerrainAnalyzer::analyze(const PointCloud & cloud, const Vec3 & tracking) const {
    const double resolution = config_.resolution_m;
    const double first_x = std::floor(tracking.x() / resolution - 0.5 * width_ + 0.5);
    const double first_y = std::floor(tracking.y() / resolution - 0.5 * height_ + 0.5);
    const double expected_ground = tracking.z() - config_.tracking_height_m;
    constexpr double max_point_coordinate = std::numeric_limits<float>::max();
    if (!tracking.allFinite() || !std::isfinite(expected_ground) ||
        std::abs(first_x) + width_ + padding >= index_limit ||
        std::abs(first_y) + height_ + padding >= index_limit ||
        (std::abs(first_x) + width_ + padding) * resolution > max_point_coordinate ||
        (std::abs(first_y) + height_ + padding) * resolution > max_point_coordinate) {
        throw std::invalid_argument("terrain tracking position exceeds the finite grid index range");
    }

    TerrainGrid result{first_x * resolution, first_y * resolution, resolution,
        static_cast<std::size_t>(width_), static_cast<std::size_t>(height_), {}};
    result.cells.resize(result.width * result.height);
    const int work_width = width_ + 2 * padding, work_height = height_ + 2 * padding;
    const auto index = [work_width](int x, int y) { return y * work_width + x; };
    const double work_first_x = first_x - padding, work_first_y = first_y - padding;
    std::vector<WorkCell> work(work_width * work_height);
    {
        std::vector<std::vector<Sample>> buckets(work.size());
        for (const auto & p : cloud) {
            if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))) continue;
            const double x = p.x / resolution - work_first_x;
            const double y = p.y / resolution - work_first_y;
            if (x >= 0 && x < work_width && y >= 0 && y < work_height) {
                buckets[index(static_cast<int>(x), static_cast<int>(y))].push_back({x, y, p.z});
            }
        }
        for (std::size_t i = 0; i < work.size(); ++i) {
            work[i].sample = lowSample(buckets[i], config_.cluster_band_m);
        }
    }

    std::vector<int> queue;
    Neighborhood local{};
    for (int y = fit_radius; y < work_height - fit_radius; ++y) {
        for (int x = fit_radius; x < work_width - fit_radius; ++x) {
            auto & cell = work[index(x, y)];
            if (!cell.sample) continue;
            const double cx = x + 0.5, cy = y + 0.5, z = cell.sample->z;
            local[0] = {cell.sample->x - cx, cell.sample->y - cy, 0.0};
            int count = 1;
            for (int dy = -fit_radius; dy <= fit_radius; ++dy) {
                for (int dx = -fit_radius; dx <= fit_radius; ++dx) {
                    if (dx == 0 && dy == 0) continue;
                    const auto & sample = work[index(x + dx, y + dy)].sample;
                    if (sample) local[count++] = {sample->x - cx, sample->y - cy, sample->z - z};
                }
            }
            cell.plane = fitPlane(local, count, config_.fit_tolerance_m);
            const double dx = (work_first_x + cx) * resolution - tracking.x();
            const double dy = (work_first_y + cy) * resolution - tracking.y();
            if (cell.plane && std::hypot(dx, dy) <= config_.seed_radius_m &&
                std::abs((z - expected_ground) + cell.plane->c) <= config_.seed_tolerance_m) {
                cell.connected = true;
                queue.push_back(index(x, y));
            }
        }
    }
    // 最外两圈没有拟合模型；已入队格总能安全访问四邻格。
    for (std::size_t head = 0; head < queue.size(); ++head) {
        const int i = queue[head], x = i % work_width, y = i / work_width;
        for (const auto & d : neighbors) {
            const int j = index(x + d[0], y + d[1]);
            auto & adjacent = work[j];
            if (!adjacent.connected && adjacent.plane &&
                edgeHeight(work[i], adjacent, d[0], d[1]) <= config_.max_connection_height_m) {
                adjacent.connected = true;
                queue.push_back(j);
            }
        }
    }

    const double deg = 180.0 / std::acos(-1.0);
    for (int row = 0; row < height_; ++row) {
        for (int col = 0; col < width_; ++col) {
            const int x = col + padding, y = row + padding;
            const auto & cell = work[index(x, y)];
            if (!cell.connected) continue;
            auto & out = result.cells[static_cast<std::size_t>(row) * result.width + col];
            out.ground_valid = true;
            out.ground_z = cell.sample->z + cell.plane->c;
            out.slope_deg = deg * std::atan2(std::hypot(cell.plane->a, cell.plane->b), resolution);
            for (const auto & d : neighbors) {
                const auto & adjacent = work[index(x + d[0], y + d[1])];
                if (!adjacent.connected) continue;
                const double difference = edgeHeight(cell, adjacent, d[0], d[1]);
                if (!out.step_valid) out.step_height_m = 0.0;
                out.step_valid = true;
                if (difference >= config_.min_step_height_m) {
                    out.step_height_m = std::max(out.step_height_m, difference);
                }
            }
        }
    }
    return result;
}

}  // namespace ly_sensing
