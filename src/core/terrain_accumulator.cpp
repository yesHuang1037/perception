#include <ly_sensing/terrain_accumulator.hpp>

#include <stdexcept>
#include <utility>

namespace ly_sensing {
TerrainAccumulator::TerrainAccumulator(TerrainConfig config)
    : config_(config), analyzer_(config) {}

TerrainAccumulator::Update TerrainAccumulator::add(TerrainPoints points,
    std::chrono::nanoseconds stamp, const TerrainPosition & tracking) {
    if (stamp.count() <= 0 || !tracking.allFinite())
        throw std::invalid_argument("terrain input: expected positive stamp and finite tracking position");
    // 先校验范围；非法坐标与超限帧不能部分修改累积状态。
    analyzer_.contains(tracking, tracking);
    const bool reset = last_stamp_ && (stamp < *last_stamp_ ||
        !analyzer_.contains(tracking, previous_tracking_, false));
    const std::size_t retiring = !reset && frames_.size() ==
        static_cast<std::size_t>(config_.accumulation_frames) ? frames_.front().size() : 0;
    const std::size_t retained = reset ? 0 : point_count_ - retiring;
    if (points.size() > config_.max_accumulated_points - retained) return Update::TooManyPoints;
    if (reset) { frames_.clear(); point_count_ = 0; }
    if (frames_.size() == static_cast<std::size_t>(config_.accumulation_frames)) {
        point_count_ -= frames_.front().size();
        frames_.pop_front();
    }
    point_count_ += points.size();
    frames_.push_back(std::move(points));
    last_stamp_ = stamp;
    previous_tracking_ = tracking;
    ++version_;
    return reset ? Update::Reset : Update::Accepted;
}

TerrainSnapshot TerrainAccumulator::snapshot(const TerrainPosition & tracking) const {
    TerrainSnapshot result;
    result.version = version_;
    result.points.reserve(point_count_);
    for (const auto & frame : frames_)
        for (const auto & p : frame)
            if (analyzer_.contains(p, tracking)) result.points.push_back(p);
    return result;
}
}  // namespace ly_sensing
