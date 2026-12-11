#pragma once

#include <ly_sensing/terrain.hpp>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace ly_sensing::ros {

/// 包内后台调度器：调用方串行采集、失效及发布；工作线程只读拥有的快照。
class TerrainWorker {
public:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;
    using Now = std::function<TimePoint()>;
    using Analyze = std::function<TerrainResult(const TerrainSnapshot &, const TerrainPosition &)>;
    struct Ticket {
        std::uint64_t sequence{}, generation{};
        TimePoint captured_at;
    };
    struct Completion {
        Ticket ticket;
        std::uint64_t source_version{};
        std::chrono::nanoseconds stamp{};
        TerrainPosition tracking_position{TerrainPosition::Zero()};
        TerrainResult result;
        std::string error;
        double analysis_sec{};
    };
    enum class Rejection { None, Invalidated, NonIncreasing, Expired };

    TerrainWorker(double max_result_age_sec, Analyze analyze, Now now = Clock::now);
    ~TerrainWorker();
    TerrainWorker(const TerrainWorker &) = delete;
    TerrainWorker & operator=(const TerrainWorker &) = delete;

    /// 在复制点云前调用，复制与排队耗时都计入年龄。序号不以点云时间戳排序。
    Ticket beginCapture();
    void submit(Ticket ticket, TerrainSnapshot snapshot, const TerrainPosition & tracking,
        std::chrono::nanoseconds stamp);
    /// 输入时间回退或跟踪离开地形窗口时硬失效；普通新帧不取消在途分析。
    void invalidate();
    std::optional<Completion> takeLatest();
    double ageSeconds(const Completion & completed) const;
    Rejection rejection(const Completion & completed) const;
    void markPublished(const Completion & completed);
    static const char * reason(Rejection rejection);

private:
    struct Task {
        Ticket ticket;
        TerrainSnapshot snapshot;
        TerrainPosition tracking;
        std::chrono::nanoseconds stamp;
    };
    void run();

    double max_result_age_sec_;
    Analyze analyze_;
    Now now_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::uint64_t sequence_{0}, generation_{0}, published_sequence_{0};
    std::optional<Task> pending_;
    std::optional<Completion> completed_;
    bool stop_{false};
    std::thread thread_;
};

}  // namespace ly_sensing::ros
