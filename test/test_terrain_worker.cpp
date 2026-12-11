#include "terrain_worker.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

using ly_sensing::TerrainResult;
using ly_sensing::TerrainPosition;
using ly_sensing::TerrainSnapshot;
using ly_sensing::ros::TerrainWorker;
using namespace std::chrono_literals;

namespace {
// 屏障控制真实工作线程，虚拟时间控制年龄；不依赖机器是否恰好运行得足够慢。
struct Harness {
    std::atomic<std::int64_t> time_ns{0};
    std::mutex mutex;
    std::condition_variable cv;
    std::vector<std::uint64_t> started;
    unsigned permits{0};
    bool release_all{false}, throw_analysis{false};
    TerrainWorker worker{0.5,
        [this](const TerrainSnapshot & snapshot, const TerrainPosition & tracking) {
            std::unique_lock<std::mutex> lock(mutex);
            started.push_back(snapshot.version);
            cv.notify_all();
            cv.wait(lock, [this]() { return release_all || permits > 0; });
            if (permits) --permits;
            if (throw_analysis) throw std::runtime_error("synthetic analysis failure");
            TerrainResult result;
            result.grid.width = snapshot.version;
            result.grid.origin_x = tracking.x();
            return result;
        }, [this]() { return TerrainWorker::TimePoint(std::chrono::nanoseconds(time_ns.load())); }};

    ~Harness() {
        std::lock_guard<std::mutex> lock(mutex);
        release_all = true;
        cv.notify_all();
    }
    void advance(std::chrono::nanoseconds duration) { time_ns.fetch_add(duration.count()); }
    TerrainWorker::Ticket submit(std::uint64_t version, std::chrono::nanoseconds stamp = 10s) {
        const auto ticket = worker.beginCapture();
        TerrainSnapshot snapshot;
        snapshot.version = version;
        worker.submit(ticket, std::move(snapshot), {static_cast<double>(version), 0, 0}, stamp);
        return ticket;
    }
    bool waitStarted(std::size_t count) {
        std::unique_lock<std::mutex> lock(mutex);
        return cv.wait_for(lock, 2s, [&]() { return started.size() >= count; });
    }
    void release() {
        std::lock_guard<std::mutex> lock(mutex);
        ++permits;
        cv.notify_all();
    }
    std::optional<TerrainWorker::Completion> take() {
        const auto end = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < end) {
            auto result = worker.takeLatest();
            if (result) return result;
            std::this_thread::yield();
        }
        return std::nullopt;
    }
};
}  // namespace

TEST(TerrainWorker, SlowAnalysisPublishesWhileUpdatesContinueAndPendingKeepsLatest) {
    Harness h;
    h.submit(1, 100s);
    ASSERT_TRUE(h.waitStarted(1));
    h.advance(100ms);
    h.submit(2, 101s);
    h.advance(100ms);
    h.submit(3, 102s);  // 覆盖排队的 2；在途的 1 不取消。
    h.release();
    auto a = h.take();
    ASSERT_TRUE(a);
    EXPECT_EQ(a->source_version, 1U);
    EXPECT_EQ(a->stamp, 100s);
    EXPECT_DOUBLE_EQ(a->tracking_position.x(), 1.0);
    EXPECT_DOUBLE_EQ(a->result.grid.origin_x, 1.0);
    EXPECT_EQ(h.worker.rejection(*a), TerrainWorker::Rejection::None);
    EXPECT_DOUBLE_EQ(a->analysis_sec, 0.2);
    h.worker.markPublished(*a);
    EXPECT_EQ(h.worker.rejection(*a), TerrainWorker::Rejection::NonIncreasing);
    ASSERT_TRUE(h.waitStarted(2));
    h.advance(100ms);
    h.submit(4, 103s);  // 当前输入继续更新，3 仍须能发布。
    h.release();
    auto b = h.take();
    ASSERT_TRUE(b);
    EXPECT_EQ(b->source_version, 3U);
    EXPECT_GT(b->ticket.sequence, a->ticket.sequence);
    EXPECT_EQ(h.worker.rejection(*b), TerrainWorker::Rejection::None);
    h.worker.markPublished(*b);
    ASSERT_TRUE(h.waitStarted(3));
    EXPECT_EQ(h.started, (std::vector<std::uint64_t>{1, 3, 4}));
}

TEST(TerrainWorker, AgeIncludesCopyQueueAnalysisAndPublicationWaitWithExactBoundary) {
    Harness h;
    h.submit(1);
    ASSERT_TRUE(h.waitStarted(1));
    const auto ticket = h.worker.beginCapture();
    h.advance(100ms);  // 点云复制。
    TerrainSnapshot snapshot;
    snapshot.version = 2;
    h.worker.submit(ticket, std::move(snapshot), TerrainPosition::Zero(), 1s);
    h.advance(100ms);  // 排队等候在途任务。
    h.release();
    ASSERT_TRUE(h.take());
    ASSERT_TRUE(h.waitStarted(2));
    h.advance(200ms);  // 分析。
    h.release();
    auto done = h.take();
    ASSERT_TRUE(done);
    EXPECT_DOUBLE_EQ(done->analysis_sec, 0.2);
    h.advance(100ms);  // 等待互斥发布回调，恰好 0.5 s 仍保留。
    EXPECT_DOUBLE_EQ(h.worker.ageSeconds(*done), 0.5);
    EXPECT_EQ(h.worker.rejection(*done), TerrainWorker::Rejection::None);
    h.advance(1ns);
    EXPECT_EQ(h.worker.rejection(*done), TerrainWorker::Rejection::Expired);
}

TEST(TerrainWorker, InvalidationClearsPendingAndRejectsInFlightAndCapturedTasks) {
    Harness h;
    h.submit(1);
    ASSERT_TRUE(h.waitStarted(1));
    h.submit(2);
    const auto captured_before_reset = h.worker.beginCapture();
    h.worker.invalidate();
    h.worker.submit(captured_before_reset, {}, TerrainPosition::Zero(), 12s);
    h.release();
    auto old = h.take();
    ASSERT_TRUE(old);
    EXPECT_EQ(h.worker.rejection(*old), TerrainWorker::Rejection::Invalidated);
    h.submit(4);
    ASSERT_TRUE(h.waitStarted(2));
    h.release();
    auto fresh = h.take();
    ASSERT_TRUE(fresh);
    EXPECT_EQ(fresh->source_version, 4U);
    EXPECT_EQ(h.worker.rejection(*fresh), TerrainWorker::Rejection::None);
    EXPECT_EQ(h.started, (std::vector<std::uint64_t>{1, 4}));
    h.worker.invalidate();
    EXPECT_FALSE(h.worker.takeLatest());
    EXPECT_EQ(h.worker.rejection(*fresh), TerrainWorker::Rejection::Invalidated);
}

TEST(TerrainWorker, CompletedSlotIsClearedOnReset) {
    Harness h;
    h.submit(1);
    ASSERT_TRUE(h.waitStarted(1));
    h.submit(2);
    h.release();
    ASSERT_TRUE(h.waitStarted(2));  // 1 已写入完成槽，2 阻塞中。
    h.worker.invalidate();
    EXPECT_FALSE(h.worker.takeLatest());
}

TEST(TerrainWorker, SourceStampsDoNotControlSteadyAgeOrTaskSequence) {
    Harness h;
    std::uint64_t sequence = 0;
    for (const auto stamp : {100s, 100s, 1s, 1000000s}) {
        h.submit(sequence + 1, stamp);
        ASSERT_TRUE(h.waitStarted(sequence + 1));
        h.advance(50ms);
        h.release();
        auto done = h.take();
        ASSERT_TRUE(done);
        EXPECT_EQ(done->stamp, stamp);
        EXPECT_GT(done->ticket.sequence, sequence);
        EXPECT_DOUBLE_EQ(h.worker.ageSeconds(*done), 0.05);
        EXPECT_EQ(h.worker.rejection(*done), TerrainWorker::Rejection::None);
        h.worker.markPublished(*done);
        sequence = done->ticket.sequence;
    }
}

TEST(TerrainWorker, AnalysisFailureIsReturnedAndWorkerAcceptsNextTask) {
    Harness h;
    { std::lock_guard<std::mutex> lock(h.mutex); h.throw_analysis = true; }
    h.submit(1);
    ASSERT_TRUE(h.waitStarted(1));
    h.release();
    auto failure = h.take();
    ASSERT_TRUE(failure);
    EXPECT_EQ(failure->error, "synthetic analysis failure");
    { std::lock_guard<std::mutex> lock(h.mutex); h.throw_analysis = false; }
    h.submit(2);
    ASSERT_TRUE(h.waitStarted(2));
    h.release();
    auto success = h.take();
    ASSERT_TRUE(success);
    EXPECT_TRUE(success->error.empty());
}

TEST(TerrainWorker, ShutdownJoinsInFlightSafely) {
    std::promise<void> started, release;
    const auto signal = release.get_future().share();
    std::atomic<int> calls{0};
    auto worker = std::make_unique<TerrainWorker>(0.5,
        [&](const TerrainSnapshot &, const TerrainPosition &) {
            if (++calls == 1) started.set_value();
            signal.wait();
            return TerrainResult{};
        });
    worker->submit(worker->beginCapture(), {}, TerrainPosition::Zero(), 1s);
    ASSERT_EQ(started.get_future().wait_for(2s), std::future_status::ready);
    worker->submit(worker->beginCapture(), {}, TerrainPosition::Zero(), 2s);
    // 唤醒在途分析后，析构必须 join；是否抢到第二任务不依赖线程调度时序。
    release.set_value();
    worker.reset();
    EXPECT_GE(calls.load(), 1);
}
