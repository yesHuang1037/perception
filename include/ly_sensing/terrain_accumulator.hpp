#pragma once

#include <ly_sensing/terrain.hpp>
#include <chrono>
#include <deque>
#include <optional>

namespace ly_sensing {

/// 调用方串行更新；保存最近 N 帧原始点，空帧也推动窗口退出。
class TerrainAccumulator {
public:
    enum class Update { Accepted, Reset, TooManyPoints };
    explicit TerrainAccumulator(TerrainConfig config);
    Update add(TerrainPoints points, std::chrono::nanoseconds stamp,
        const TerrainPosition & tracking);
    TerrainSnapshot snapshot(const TerrainPosition & tracking) const;
    std::size_t frameCount() const { return frames_.size(); }
    std::size_t pointCount() const { return point_count_; }
private:
    TerrainConfig config_;
    TerrainAnalyzer analyzer_;
    std::deque<TerrainPoints> frames_;
    std::size_t point_count_{};
    std::uint64_t version_{};
    std::optional<std::chrono::nanoseconds> last_stamp_;
    TerrainPosition previous_tracking_{TerrainPosition::Zero()};
};
}  // namespace ly_sensing
