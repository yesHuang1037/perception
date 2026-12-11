#include <ly_sensing/terrain.hpp>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <stdexcept>
#include <string>
#include <tuple>

namespace ly_sensing {
namespace {
constexpr double pi = 3.14159265358979323846;
constexpr std::array<std::array<int, 2>, 4> neighbors{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
void require(bool valid, const char * name) {
    if (!valid) throw std::invalid_argument(std::string("terrain.") + name + ": invalid value");
}
bool positive(double v) { return std::isfinite(v) && v > 0; }
int cellsFor(double size, double r) {
    const double n = size / r;
    require(std::isfinite(n) && n <= 100000, "size_xy");
    return static_cast<int>(std::ceil(n - 1e-9));
}
TerrainPosition gridOrigin(const TerrainPosition & tracking, double r, int width, int height) {
    require(tracking.allFinite() && tracking.cwiseAbs().maxCoeff() / r < (1 << 26),
        "tracking_position");
    return {std::floor(tracking.x() / r - width * 0.5 + 0.5) * r,
        std::floor(tracking.y() / r - height * 0.5 + 0.5) * r, 0};
}
struct Observation {
    TerrainPosition p;
    std::size_t column;
};
struct Candidate {
    TerrainSurface surface;
    std::vector<Observation> observations;
    double offset{};  // n.dot(p) + offset = 0；n 向上且单位化。
    int cell{};
    bool fitted{false}, ground{false};
    double height(double x, double y) const {
        const auto & n = surface.normal;
        return -(n.x() * x + n.y() * y + offset) / n.z();
    }
};

// 每个原始 XY 列只提供法向残差最小的观测，固定顺序解决平局。
std::vector<int> inliers(const std::vector<Observation> & points, const TerrainPosition & n, double d,
    double tolerance) {
    std::vector<int> selected;
    std::size_t column = std::numeric_limits<std::size_t>::max();
    double best = 0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double error = std::abs(n.dot(points[i].p) + d);
        if (error > tolerance + 1e-10) continue;
        if (points[i].column != column) {
            selected.push_back(static_cast<int>(i));
            column = points[i].column;
            best = error;
        } else if (error < best) {
            selected.back() = static_cast<int>(i);
            best = error;
        }
    }
    return selected;
}
bool ownsSupport(const Candidate & candidate, const std::vector<Observation> & points,
    const std::vector<int> & ids) {
    for (int id : ids)
        for (const auto & own : candidate.observations)
            if (own.column == points[id].column && own.p.isApprox(points[id].p, 1e-10)) return true;
    return false;
}

bool refit(const std::vector<Observation> & points, const std::vector<int> & ids, TerrainPosition & n,
    double & d) {
    TerrainPosition mean = TerrainPosition::Zero();
    for (int id : ids) mean += points[id].p;
    mean /= ids.size();
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (int id : ids) {
        const TerrainPosition delta = points[id].p - mean;
        covariance += delta * delta.transpose();
    }
    // 至少两个独立水平轴，拒绝共线和同列多高度造成的假支撑。
    const auto xy = covariance.topLeftCorner<2, 2>().eval();
    if (xy.determinant() <= 1e-6 * xy.trace() * xy.trace() || xy.trace() <= 1e-12) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success) return false;
    n = solver.eigenvectors().col(0);
    if (n.z() < 0) n = -n;
    if (n.z() < 1e-6) return false;
    d = -n.dot(mean);
    return true;
}

void fitCandidate(Candidate & candidate, std::vector<Observation> points, const TerrainConfig & cfg) {
    if (points.size() < static_cast<std::size_t>(cfg.min_fit_columns)) return;
    std::stable_sort(points.begin(), points.end(), [](const auto & a, const auto & b) {
        return std::tie(a.column, a.p.z(), a.p.x(), a.p.y()) <
            std::tie(b.column, b.p.z(), b.p.x(), b.p.y());
    });
    std::vector<int> best;
    double best_error = std::numeric_limits<double>::infinity();
    std::uint32_t random = 0x9e3779b9U ^ static_cast<std::uint32_t>(candidate.cell);
    const auto next = [&]() { random = random * 1664525U + 1013904223U; return random; };
    for (int trial = 0; trial < cfg.fit_max_hypotheses; ++trial) {
        const TerrainPosition anchor = candidate.observations[trial % candidate.observations.size()].p;
        TerrainPosition normal = TerrainPosition::UnitZ();
        if (trial != 0) {
            const auto & a = points[next() % points.size()];
            const auto & b = points[next() % points.size()];
            normal = (a.p - anchor).cross(b.p - anchor);
            if (normal.norm() < 1e-10) continue;
            normal.normalize();
            if (normal.z() < 0) normal = -normal;
            if (normal.z() < 1e-6) continue;
        }
        const double d = -normal.dot(anchor);
        auto ids = inliers(points, normal, d, cfg.fit_tolerance_m);
        if (ids.size() < static_cast<std::size_t>(cfg.min_fit_columns) ||
            !ownsSupport(candidate, points, ids)) continue;
        double error = 0;
        for (int id : ids) error += std::pow(normal.dot(points[id].p) + d, 2);
        if (ids.size() > best.size() || (ids.size() == best.size() && error < best_error)) {
            best = std::move(ids);
            best_error = error;
        }
    }
    if (best.empty()) return;
    TerrainPosition n;
    double d;
    // 有限次重拟合；最终内点、当前候选支持和二维非退化条件全部复验。
    for (int pass = 0; pass < 2; ++pass) {
        if (!refit(points, best, n, d)) return;
        best = inliers(points, n, d, cfg.fit_tolerance_m);
        if (best.size() < static_cast<std::size_t>(cfg.min_fit_columns) ||
            !ownsSupport(candidate, points, best)) return;
    }
    if (!refit(points, best, n, d)) return;
    double error = 0;
    for (int id : best) {
        const double e = n.dot(points[id].p) + d;
        if (std::abs(e) > cfg.fit_tolerance_m + 1e-10) return;
        error += e * e;
    }
    candidate.fitted = true;
    candidate.offset = d;
    candidate.surface.normal = n;
    candidate.surface.slope_deg = std::acos(std::clamp(n.z(), 0.0, 1.0)) * 180 / pi;
    candidate.surface.fit_residual_m = std::sqrt(error / best.size());
    candidate.surface.fit_columns = static_cast<std::uint32_t>(best.size());
}

double normalAngle(const Candidate & a, const Candidate & b) {
    return std::acos(std::clamp(a.surface.normal.dot(b.surface.normal), -1.0, 1.0)) * 180 / pi;
}
}  // namespace

TerrainAnalyzer::TerrainAnalyzer(TerrainConfig config) : config_(config) {
    require(positive(config.size_x_m) && positive(config.size_y_m), "size_xy");
    require(positive(config.resolution_m), "resolution_m");
    require(std::isfinite(config.tracking_height_m) && config.tracking_height_m >= 0, "tracking_height_m");
    require(positive(config.cluster_band_m), "cluster_band_m");
    require(positive(config.fit_tolerance_m), "fit_tolerance_m");
    require(positive(config.fit_radius_m), "fit_radius_m");
    require(positive(config.max_result_age_sec), "max_result_age_sec");
    require(config.min_fit_columns >= 3, "min_fit_columns");
    require(config.fit_max_hypotheses > 0 && config.fit_max_hypotheses <= 100000, "fit_max_hypotheses");
    require(positive(config.max_surface_slope_deg) && config.max_surface_slope_deg < 90, "max_surface_slope_deg");
    require(positive(config.normal_angle_deg) && config.normal_angle_deg <= 90, "normal_angle_deg");
    require(positive(config.support_resolution_m), "support_resolution_m");
    const double ratio = config.resolution_m / config.support_resolution_m;
    require(std::isfinite(ratio) && ratio >= 2 - 1e-9 && ratio < 100000 &&
        std::abs(ratio - std::round(ratio)) <= 1e-8, "support_resolution_m (resolution_m/support_resolution_m)");
    require(config.accumulation_frames > 0, "accumulation_frames");
    require(config.max_accumulated_points > 0 && config.max_accumulated_points <= 100000000,
        "max_accumulated_points");
    require(positive(config.seed_radius_m), "seed_radius_m");
    require(positive(config.seed_tolerance_m), "seed_tolerance_m");
    require(positive(config.min_step_height_m), "min_step_height_m");
    require(positive(config.max_connection_height_m) &&
        config.max_connection_height_m >= config.min_step_height_m, "max_connection_height_m");
    width_ = cellsFor(config.size_x_m, config.resolution_m);
    height_ = cellsFor(config.size_y_m, config.resolution_m);
    const double halo = std::ceil(config.fit_radius_m / config.resolution_m) + 1;
    require((width_ + 2 * halo) * (height_ + 2 * halo) <= 100000, "size_xy");
}

bool TerrainAnalyzer::contains(const TerrainPosition & point, const TerrainPosition & tracking,
    bool include_fit_margin) const {
    const auto origin = gridOrigin(tracking, config_.resolution_m, width_, height_);
    const double halo = include_fit_margin ?
        (std::ceil(config_.fit_radius_m / config_.resolution_m) + 1) * config_.resolution_m : 0;
    return point.allFinite() && point.x() >= origin.x() - halo &&
        point.y() >= origin.y() - halo &&
        point.x() < origin.x() + width_ * config_.resolution_m + halo &&
        point.y() < origin.y() + height_ * config_.resolution_m + halo;
}

TerrainResult TerrainAnalyzer::analyze(const TerrainSnapshot & snapshot,
    const TerrainPosition & tracking) const {
    require(snapshot.points.size() <= config_.max_accumulated_points, "max_accumulated_points");
    const double tr = config_.resolution_m;
    const TerrainPosition origin = gridOrigin(tracking, tr, width_, height_);
    TerrainResult result;
    result.grid = {origin.x(), origin.y(), tr, static_cast<std::size_t>(width_),
        static_cast<std::size_t>(height_), {}};
    result.grid.cells.resize(width_ * height_);
    const int halo = static_cast<int>(std::ceil(config_.fit_radius_m / tr)) + 1;
    const int ww = width_ + 2 * halo, wh = height_ + 2 * halo;
    const TerrainPosition work_origin = origin - TerrainPosition{halo * tr, halo * tr, 0};
    std::vector<std::vector<Observation>> columns(ww * wh);
    // 支撑列只用于去重计数；观测 XYZ 保持原样，不生成体素中心或占据厚度。
    const double sr = config_.support_resolution_m;
    for (const auto & p : snapshot.points) {
        if (!contains(p, tracking)) continue;
        require(p.cwiseAbs().maxCoeff() / sr < (1LL << 30), "point_coordinate");
        const int cx = static_cast<int>(std::floor((p.x() - work_origin.x()) / tr));
        const int cy = static_cast<int>(std::floor((p.y() - work_origin.y()) / tr));
        if (cx < 0 || cy < 0 || cx >= ww || cy >= wh) continue;
        const auto ix = static_cast<std::int32_t>(std::floor(p.x() / sr));
        const auto iy = static_cast<std::int32_t>(std::floor(p.y() / sr));
        const auto column = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 32) |
            static_cast<std::uint32_t>(iy);
        columns[cy * ww + cx].push_back({p, column});
    }
    std::vector<Candidate> candidates;
    std::vector<std::vector<int>> layers(ww * wh);
    for (int cell = 0; cell < ww * wh; ++cell) {
        auto & observations = columns[cell];
        std::stable_sort(observations.begin(), observations.end(), [](const auto & a, const auto & b) {
            return std::tie(a.p.z(), a.column, a.p.x(), a.p.y()) <
                std::tie(b.p.z(), b.column, b.p.x(), b.p.y());
        });
        for (std::size_t begin = 0; begin < observations.size();) {
            std::size_t end = begin + 1;
            while (end < observations.size() && observations[end].p.z() - observations[begin].p.z() <=
                config_.cluster_band_m + 1e-10) ++end;
            Candidate c;
            c.cell = cell;
            c.observations.assign(observations.begin() + begin, observations.begin() + end);
            std::vector<std::size_t> support;
            for (const auto & o : c.observations) {
                c.surface.position += o.p;
                support.push_back(o.column);
            }
            const auto uniqueCount = [](auto ids) {
                std::sort(ids.begin(), ids.end());
                return std::unique(ids.begin(), ids.end()) - ids.begin();
            };
            c.surface.position /= c.observations.size();
            c.surface.thickness_m = observations[end - 1].p.z() - observations[begin].p.z();
            c.surface.support_columns = static_cast<std::uint32_t>(uniqueCount(support));
            layers[cell].push_back(static_cast<int>(candidates.size()));
            candidates.push_back(std::move(c));
            begin = end;
        }
    }
    for (auto & c : candidates) {
        const int cx = c.cell % ww, cy = c.cell / ww;
        // 拟合只在实际输出区执行，外圈只提供观测支持。
        if (cx < halo || cy < halo || cx >= halo + width_ || cy >= halo + height_) continue;
        std::vector<Observation> nearby;
        for (int y = std::max(0, cy - halo); y <= std::min(wh - 1, cy + halo); ++y)
            for (int x = std::max(0, cx - halo); x <= std::min(ww - 1, cx + halo); ++x)
                for (const auto & o : columns[y * ww + x])
                    if ((o.p.head<2>() - c.surface.position.head<2>()).norm() <= config_.fit_radius_m + 1e-10)
                        nearby.push_back(o);
        fitCandidate(c, std::move(nearby), config_);
        c.surface.classification = c.fitted ? SurfaceClass::Other : SurfaceClass::Unknown;
    }
    const auto eligible = [&](int id) { return candidates[id].fitted &&
        candidates[id].surface.slope_deg <= config_.max_surface_slope_deg + 1e-10; };
    const auto center = [&](int cell) -> TerrainPosition {
        return {work_origin.x() + (cell % ww + 0.5) * tr,
            work_origin.y() + (cell / ww + 0.5) * tr, 0};
    };
    int seed = -1;
    std::tuple<double, double, int> best{INFINITY, INFINITY, 0};
    for (int id = 0; id < static_cast<int>(candidates.size()); ++id) {
        if (!eligible(id)) continue;
        const auto & c = candidates[id];
        const TerrainPosition p = center(c.cell);
        const double distance = (p.head<2>() - tracking.head<2>()).norm();
        const double error = std::abs(c.height(p.x(), p.y()) - (tracking.z() - config_.tracking_height_m));
        const auto score = std::make_tuple(error, distance, id);
        if (distance <= config_.seed_radius_m && error <= config_.seed_tolerance_m && score < best) {
            seed = id;
            best = score;
        }
    }
    const auto edge = [&](int i, int j) {
        const TerrainPosition p = (center(candidates[i].cell) + center(candidates[j].cell)) * 0.5;
        return std::abs(candidates[i].height(p.x(), p.y()) - candidates[j].height(p.x(), p.y()));
    };
    const auto adjacentCells = [&](int cell) {
        std::vector<int> adjacent;
        const int x = cell % ww, y = cell / ww;
        for (const auto & d : neighbors) {
            const int nx = x + d[0], ny = y + d[1];
            if (nx >= halo && ny >= halo && nx < halo + width_ && ny < halo + height_)
                adjacent.push_back(ny * ww + nx);
        }
        return adjacent;
    };
    std::vector<int> selected(ww * wh, -1), queue;
    if (seed >= 0) {
        selected[candidates[seed].cell] = seed;
        candidates[seed].ground = true;
        queue.push_back(seed);
    }
    for (std::size_t head = 0; head < queue.size(); ++head) {
        const int id = queue[head];
        for (int cell : adjacentCells(candidates[id].cell)) {
            if (selected[cell] >= 0) continue;
            int match = -1;
            double gap = INFINITY;
            for (int other : layers[cell]) {
                if (!eligible(other)) continue;
                const double difference = edge(id, other);
                if (difference > config_.max_connection_height_m + 1e-10) continue;
                if (difference < gap) { match = other; gap = difference; }
            }
            if (match >= 0) {
                selected[cell] = match;
                candidates[match].ground = true;
                queue.push_back(match);
            }
        }
    }
    std::uint32_t region = 0;
    // 每个区域与起始平面比较，阻止局部小变化累计成无限法向/高度漂移。
    for (int root : queue) {
        if (candidates[root].surface.region_id) continue;
        ++region;
        std::vector<int> region_queue{root};
        candidates[root].surface.region_id = region;
        for (std::size_t head = 0; head < region_queue.size(); ++head) {
            const int id = region_queue[head];
            for (int cell : adjacentCells(candidates[id].cell)) {
                const int other = selected[cell];
                if (other < 0 || candidates[other].surface.region_id) continue;
                const auto & c = candidates[other];
                const TerrainPosition p = center(cell);
                const TerrainPosition on_plane{p.x(), p.y(), c.height(p.x(), p.y())};
                if (edge(id, other) <= config_.fit_tolerance_m + 1e-10 &&
                    normalAngle(candidates[id], c) <= config_.normal_angle_deg &&
                    normalAngle(candidates[root], c) <= config_.normal_angle_deg &&
                    std::abs(candidates[root].surface.normal.dot(on_plane) + candidates[root].offset) <=
                        config_.fit_tolerance_m + 1e-10) {
                    candidates[other].surface.region_id = region;
                    region_queue.push_back(other);
                }
            }
        }
    }
    for (auto & c : candidates) {
        const int x = c.cell % ww - halo, y = c.cell / ww - halo;
        if (x < 0 || y < 0 || x >= width_ || y >= height_) continue;
        if (c.ground) {
            c.surface.classification = SurfaceClass::CurrentGround;
            auto & out = result.grid.cells[y * width_ + x];
            const TerrainPosition p = center(c.cell);
            out.ground_valid = true;
            out.ground_z = c.height(p.x(), p.y());
            out.slope_deg = c.surface.slope_deg;
            for (int cell : adjacentCells(c.cell)) {
                const int other = selected[cell];
                if (other < 0) continue;
                if (!out.step_valid) out.step_height_m = 0;
                out.step_valid = true;
                const double difference = edge(selected[c.cell], other);
                if (difference + 1e-10 >= config_.min_step_height_m)
                    out.step_height_m = std::max(out.step_height_m, difference);
            }
        }
        result.surfaces.push_back(c.surface);
    }
    return result;
}
}  // namespace ly_sensing
