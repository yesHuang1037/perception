/** @file dynamic_obstacles.cpp
 *  @brief 三维占据空间过滤、可选单向先验差分与二维增量图处理。
 */
#include <ly_sensing/dynamic_obstacles.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/kdtree/kdtree_flann.h>

#include <algorithm>
#include <array>
#include <functional>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace ly_sensing {
namespace {
using Index = std::array<int, 3>;
struct IndexHash {
    std::size_t operator()(const Index & index) const noexcept {
        std::size_t value = 0;
        for (const int x : index)
            value ^= std::hash<int>{}(x) + 0x9e3779b9U + (value << 6) + (value >> 2);
        return value;
    }
};
bool finite(const rog_map::PclPoint & p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
Index indexOf(const rog_map::PclPoint & p, double resolution) {
    Index result;
    const std::array<double, 3> xyz{p.x, p.y, p.z};
    for (int axis = 0; axis < 3; ++axis) {
        const double scaled = std::floor(xyz[axis] / resolution);
        if (!std::isfinite(scaled) || std::abs(scaled) > std::numeric_limits<int>::max() / 8.0)
            throw std::invalid_argument("dynamic point exceeds voxel index range");
        result[axis] = static_cast<int>(scaled);
    }
    return result;
}

// 空间过滤与障碍判定分开，后续体素柱分类可复用同一份稳定结构。
PointCloud filterStructure(const PointCloud & occupied, const DynamicConfig & c) {
    std::unordered_map<Index, std::size_t, IndexHash> voxels;
    for (std::size_t i = 0; i < occupied.size(); ++i) {
        if (!finite(occupied[i])) throw std::invalid_argument("occupied contains nonfinite XYZ");
        voxels.emplace(indexOf(occupied[i], c.voxel_resolution_m), i);
    }
    std::unordered_set<Index, IndexHash> visited;
    std::vector<Index> component;
    std::vector<std::size_t> stable;
    for (const auto & entry : voxels) {
        if (!visited.insert(entry.first).second) continue;
        component.assign(1, entry.first);
        for (std::size_t head = 0; head < component.size(); ++head) {
            const auto here = component[head];
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dz = -1; dz <= 1; ++dz) {
                        const Index next{here[0] + dx, here[1] + dy, here[2] + dz};
                        if (voxels.count(next) && visited.insert(next).second) component.push_back(next);
                    }
        }
        if (component.size() >= c.min_cluster_voxels)
            for (const auto & index : component) stable.push_back(voxels.at(index));
    }
    std::sort(stable.begin(), stable.end());
    PointCloud structured;
    structured.reserve(stable.size());
    for (const auto i : stable) structured.push_back(occupied[i]);
    return structured;
}

DynamicGrid projectObstacles(const PointCloud & obstacles, const Vec3 & tracking,
    const DynamicConfig & c) {
    DynamicGrid grid;
    grid.resolution_m = c.grid_resolution_m;
    grid.width = std::llround(c.size_x_m / c.grid_resolution_m);
    grid.height = std::llround(c.size_y_m / c.grid_resolution_m);
    grid.origin_x = std::floor((tracking.x() - c.size_x_m / 2) / c.grid_resolution_m) * c.grid_resolution_m;
    grid.origin_y = std::floor((tracking.y() - c.size_y_m / 2) / c.grid_resolution_m) * c.grid_resolution_m;
    grid.cells.assign(grid.width * grid.height, 0);

    cv::Mat seeds = cv::Mat::zeros(static_cast<int>(grid.height), static_cast<int>(grid.width), CV_8U);
    const double half = c.voxel_resolution_m / 2;
    const double z_min = tracking.z() + c.z_min_offset_m;
    const double z_max = tracking.z() + c.z_max_offset_m;
    for (const auto & p : obstacles) {
        if (p.z + half < z_min || p.z - half > z_max) continue;
        const double gx = std::floor((p.x - grid.origin_x) / c.grid_resolution_m);
        const double gy = std::floor((p.y - grid.origin_y) / c.grid_resolution_m);
        if (gx < 0 || gy < 0 || gx >= grid.width || gy >= grid.height) continue;
        seeds.at<unsigned char>(static_cast<int>(gy), static_cast<int>(gx)) = 255;
    }
    cv::Mat mask;
    if (c.closing_enabled) {
        // 扩展一圈后闭运算，避免 ROI 边缘被当作外部零值侵蚀；最后保留原始种子。
        cv::Mat padded, closed;
        cv::copyMakeBorder(seeds, padded, 2, 2, 2, 2, cv::BORDER_CONSTANT, cv::Scalar(0));
        cv::morphologyEx(padded, closed, cv::MORPH_CLOSE, cv::Mat::ones(3, 3, CV_8U));
        mask = closed(cv::Rect(2, 2, seeds.cols, seeds.rows)).clone();
        cv::bitwise_or(mask, seeds, mask);
    } else mask = seeds;
    for (std::size_t y = 0; y < grid.height; ++y)
        for (std::size_t x = 0; x < grid.width; ++x)
            if (mask.at<unsigned char>(y, x)) grid.cells[y * grid.width + x] = 100;
    return grid;
}
}  // namespace

void DynamicConfig::validate() const {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
    if (!positive(voxel_resolution_m) ||
        (difference_enabled && (!positive(difference_distance_m) ||
            !std::isfinite(difference_distance_m * difference_distance_m))) ||
        !positive(grid_resolution_m) || !positive(size_x_m) || !positive(size_y_m) ||
        min_cluster_voxels == 0 || !std::isfinite(z_min_offset_m) ||
        !std::isfinite(z_max_offset_m) || z_min_offset_m >= z_max_offset_m)
        throw std::invalid_argument("dynamic: invalid resolution, distance, cluster or height offsets");
    const double width = size_x_m / grid_resolution_m, height = size_y_m / grid_resolution_m;
    if (!std::isfinite(width * height) || width < 1 || height < 1 || width * height > 4000000 ||
        std::abs(width - std::round(width)) > 1e-7 ||
        std::abs(height - std::round(height)) > 1e-7)
        throw std::invalid_argument("dynamic: sizes must be integer cell counts (at most 4M cells)");
}

struct DynamicObstacles::Impl {
    DynamicConfig config;
    pcl::PointCloud<pcl::PointXYZ>::Ptr prior;
    std::unique_ptr<pcl::KdTreeFLANN<pcl::PointXYZ>> tree;

    PointCloud classifyByPrior(const PointCloud & structured) const {
        PointCloud obstacles;
        if (!config.difference_enabled) return obstacles;
        std::vector<int> nearest(1);
        std::vector<float> distances(1);
        for (const auto & p : structured) {
            if (tree->nearestKSearch(pcl::PointXYZ{p.x, p.y, p.z}, 1, nearest, distances) != 1)
                throw std::runtime_error("prior nearest neighbor search failed");
            if (distances[0] > config.difference_distance_m * config.difference_distance_m)
                obstacles.push_back(p);
        }
        return obstacles;
    }
};

DynamicObstacles::DynamicObstacles(DynamicConfig config, const PointCloud & prior)
: impl_(std::make_unique<Impl>()) {
    config.validate();
    impl_->config = config;
    if (!config.difference_enabled) return;
    if (prior.empty()) throw std::invalid_argument("prior PCD must not be empty");
    impl_->prior.reset(new pcl::PointCloud<pcl::PointXYZ>);
    impl_->prior->reserve(prior.size());
    for (const auto & p : prior) {
        if (!finite(p)) throw std::invalid_argument("prior PCD contains nonfinite XYZ");
        impl_->prior->push_back(pcl::PointXYZ{p.x, p.y, p.z});
    }
    impl_->tree = std::make_unique<pcl::KdTreeFLANN<pcl::PointXYZ>>();
    impl_->tree->setInputCloud(impl_->prior);
}

DynamicObstacles::~DynamicObstacles() = default;

DynamicResult DynamicObstacles::process(const PointCloud & occupied, const Vec3 & tracking) const {
    const auto & c = impl_->config;
    if (!tracking.allFinite() || tracking.cwiseAbs().maxCoeff() / c.grid_resolution_m >
        std::numeric_limits<int>::max() / 8.0 ||
        !std::isfinite(tracking.z() + c.z_min_offset_m) ||
        !std::isfinite(tracking.z() + c.z_max_offset_m))
        throw std::invalid_argument("dynamic tracking position exceeds finite grid range");
    DynamicResult out;
    out.structured = filterStructure(occupied, c);
    out.obstacles = impl_->classifyByPrior(out.structured);
    out.grid = projectObstacles(out.obstacles, tracking, c);
    return out;
}

}  // namespace ly_sensing
