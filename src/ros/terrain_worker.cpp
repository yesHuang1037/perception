#include "terrain_worker.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace ly_sensing::ros {

TerrainWorker::TerrainWorker(double max_result_age_sec, Analyze analyze, Now now)
    : max_result_age_sec_(max_result_age_sec), analyze_(std::move(analyze)), now_(std::move(now)) {
    if (!std::isfinite(max_result_age_sec_) || max_result_age_sec_ <= 0 || !analyze_ || !now_) {
        throw std::invalid_argument("terrain worker: invalid age limit, analyzer or clock");
    }
    thread_ = std::thread([this]() { run(); });
}

TerrainWorker::~TerrainWorker() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
        pending_.reset();
    }
    cv_.notify_one();
    if (thread_.joinable()) thread_.join();
}

TerrainWorker::Ticket TerrainWorker::beginCapture() {
    std::lock_guard<std::mutex> lock(mutex_);
    return {++sequence_, generation_, now_()};
}

void TerrainWorker::submit(Ticket ticket, TerrainSnapshot snapshot, const TerrainPosition & tracking,
    std::chrono::nanoseconds stamp) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_ || ticket.generation != generation_) return;
        pending_ = Task{ticket, std::move(snapshot), tracking, stamp};
    }
    cv_.notify_one();
}

void TerrainWorker::invalidate() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;
    pending_.reset();
    completed_.reset();
}

std::optional<TerrainWorker::Completion> TerrainWorker::takeLatest() {
    std::lock_guard<std::mutex> lock(mutex_);
    auto result = std::move(completed_);
    completed_.reset();
    return result;
}

double TerrainWorker::ageSeconds(const Completion & completed) const {
    return std::chrono::duration<double>(now_() - completed.ticket.captured_at).count();
}

TerrainWorker::Rejection TerrainWorker::rejection(const Completion & completed) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (completed.ticket.generation != generation_) return Rejection::Invalidated;
    if (completed.ticket.sequence <= published_sequence_) return Rejection::NonIncreasing;
    if (ageSeconds(completed) > max_result_age_sec_) return Rejection::Expired;
    return Rejection::None;
}

void TerrainWorker::markPublished(const Completion & completed) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (completed.ticket.generation == generation_ &&
        completed.ticket.sequence > published_sequence_) {
        published_sequence_ = completed.ticket.sequence;
    }
}

const char * TerrainWorker::reason(Rejection rejection) {
    switch (rejection) {
        case Rejection::None: return "accepted";
        case Rejection::Invalidated: return "input time reversed or terrain window left";
        case Rejection::NonIncreasing: return "non-increasing task sequence";
        case Rejection::Expired: return "snapshot age exceeds max_result_age_sec";
    }
    return "unknown";
}

void TerrainWorker::run() {
    for (;;) {
        std::optional<Task> task;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this]() { return stop_ || pending_.has_value(); });
            if (stop_) return;
            task = std::move(pending_);
            pending_.reset();
        }
        Completion completed;
        completed.ticket = task->ticket;
        completed.source_version = task->snapshot.version;
        completed.stamp = task->stamp;
        completed.tracking_position = task->tracking;
        const auto started_at = now_();
        try {
            completed.result = analyze_(task->snapshot, task->tracking);
        } catch (const std::exception & e) {
            completed.error = e.what();
        }
        completed.analysis_sec = std::chrono::duration<double>(now_() - started_at).count();
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_) return;
        // 旧代次在途任务仍交给领取端诊断；发布判定禁止其进入输出。
        completed_ = std::move(completed);
    }
}

}  // namespace ly_sensing::ros
