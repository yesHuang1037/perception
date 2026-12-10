/** @file dynamic_obstacles_node.cpp
 *  @brief 单地图工作线程及定位门控，发布全局先验差分的二维增量层。
 */
#include "cloud_conversion.hpp"
#include "parameters.hpp"

#include <ly_sensing/dynamic_obstacles.hpp>
#include <message_filters/simple_filter.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/io.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/expand_topic_or_service_name.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>

namespace ly_sensing::ros {
namespace {
using Cloud = sensor_msgs::msg::PointCloud2;
using Odometry = nav_msgs::msg::Odometry;
using Text = std_msgs::msg::String;
using Steady = std::chrono::steady_clock;
using Version = std::array<uint64_t, 4>;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
using Policy = message_filters::sync_policies::ApproximateTime<Cloud, Odometry>;

template<class T> class CheckedInput : public message_filters::SimpleFilter<T> {
public:
    void forward(const typename T::ConstSharedPtr & message) { this->signalMessage(message); }
};

int64_t stampNs(const builtin_interfaces::msg::Time & t) {
    if (t.sec < 0 || t.nanosec >= 1000000000U) return 0;
    return int64_t(t.sec) * 1000000000LL + t.nanosec;
}

struct LocalizationState {
    bool trusted, has_map;
    int64_t stamp;
    Version version;
    std::string state, reason;
};
LocalizationState parseState(const std::string & text) {
    // 上游使用 JSON；YAML 的解析器也支持该语法。布尔字段只接纳明确的 true/false。
    const auto root = YAML::Load(text);
    if (!root.IsMap()) throw std::invalid_argument("localization state must be an object");
    auto scalar = [&](const char * key) {
        if (!root[key] || !root[key].IsScalar())
            throw std::invalid_argument(std::string("localization state missing/scalar field: ") + key);
        return root[key].as<std::string>();
    };
    auto boolean = [&](const char * key) {
        const auto value = scalar(key);
        if (value != "true" && value != "false")
            throw std::invalid_argument(std::string(key) + " must be true/false");
        return value == "true";
    };
    const auto trusted = boolean("trusted"), has_map = boolean("has_map");
    scalar("stamp_ns");
    int64_t stamp;
    try { stamp = root["stamp_ns"].as<int64_t>(); }
    catch (const YAML::Exception &) { throw std::invalid_argument("stamp_ns must be int64"); }
    LocalizationState state{trusted, has_map, stamp, {}, {}, {}};
    if (root["state"]) state.state = scalar("state");
    if (root["reason"]) state.reason = scalar("reason");
    const std::array<const char *, 4> keys{
        "runtime_generation", "epoch", "state_generation", "pose_revision"};
    for (size_t i = 0; i < keys.size(); ++i) {
        const auto value = scalar(keys[i]);
        if (value.empty() || !std::all_of(value.begin(), value.end(),
            [](unsigned char c) { return c >= '0' && c <= '9'; }))
            throw std::invalid_argument(std::string(keys[i]) + " must be uint64");
        try { state.version[i] = root[keys[i]].as<uint64_t>(); }
        catch (const YAML::Exception &) {
            throw std::invalid_argument(std::string(keys[i]) + " exceeds uint64 range");
        }
    }
    // 上游尚未初始化时可能没有扫描时间；此时只等待，不接受建图输入。
    const bool initializing = state.state.empty() || state.state == "INITIALIZING";
    if (state.stamp < 0 || (state.stamp == 0 && (state.trusted || !initializing)))
        throw std::invalid_argument("state stamp_ns must be positive outside untrusted initialization");
    return state;
}

PointCloud loadPrior(const std::string & path) {
    if (path.empty() || !std::filesystem::path(path).is_absolute())
        throw std::invalid_argument("dynamic.prior_pcd requires an explicit absolute PCD path");
    pcl::PCLPointCloud2 blob;
    if (pcl::io::loadPCDFile(path, blob) < 0) throw std::invalid_argument("cannot load prior PCD: " + path);
    std::array<pcl::PCLPointField, 3> fields;
    const std::array<std::string, 3> names{"x", "y", "z"};
    for (size_t i = 0; i < names.size(); ++i) {
        const auto field = std::find_if(blob.fields.begin(), blob.fields.end(),
            [&](const auto & f) { return f.name == names[i]; });
        if (field == blob.fields.end() || field->count != 1 ||
            (field->datatype != pcl::PCLPointField::FLOAT32 &&
             field->datatype != pcl::PCLPointField::FLOAT64))
            throw std::invalid_argument("prior PCD requires scalar float32/float64 XYZ fields");
        const size_t bytes = field->datatype == pcl::PCLPointField::FLOAT32 ? 4 : 8;
        if (blob.point_step < bytes || field->offset > blob.point_step - bytes)
            throw std::invalid_argument("invalid prior PCD field layout");
        fields[i] = *field;
    }
    if (uint64_t(blob.width) * blob.point_step > blob.row_step ||
        uint64_t(blob.height) * blob.row_step > blob.data.size())
        throw std::invalid_argument("invalid prior PCD data layout");
    const uint16_t endian_probe = 1;
    const bool native_big = *reinterpret_cast<const uint8_t *>(&endian_probe) == 0;
    auto coordinate = [&](const uint8_t * point, const pcl::PCLPointField & field) {
        std::array<uint8_t, 8> bytes{};
        const size_t count = field.datatype == pcl::PCLPointField::FLOAT32 ? 4 : 8;
        std::memcpy(bytes.data(), point + field.offset, count);
        if (native_big != bool(blob.is_bigendian)) std::reverse(bytes.begin(), bytes.begin() + count);
        double value;
        if (count == 4) {
            float scalar;
            std::memcpy(&scalar, bytes.data(), 4);
            value = scalar;
        } else std::memcpy(&value, bytes.data(), 8);
        if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
            throw std::invalid_argument("prior PCD contains nonfinite or unrepresentable XYZ");
        return static_cast<float>(value);
    };
    PointCloud result;
    result.reserve(size_t(blob.width) * blob.height);
    for (uint32_t y = 0; y < blob.height; ++y)
        for (uint32_t x = 0; x < blob.width; ++x) {
            const auto * point = blob.data.data() + size_t(y) * blob.row_step + size_t(x) * blob.point_step;
            rog_map::PclPoint out{};
            out.x = coordinate(point, fields[0]);
            out.y = coordinate(point, fields[1]);
            out.z = coordinate(point, fields[2]);
            result.push_back(out);
        }
    return result;  // 核心统一检查非空与有限值，不静默丢弃先验坏点。
}
}  // namespace

class DynamicObstaclesNode final : public rclcpp::Node {
public:
    DynamicObstaclesNode() : Node("ly_sensing"), config_(loadParameters(*this)) {
        if (config_.integration_frame != "map" || config_.input.odom_child_frame != "imu" ||
            config_.input.lidar_frame != "imu")
            throw std::invalid_argument("dynamic entry requires map integration and imu/imu input frames");
        if (config_.terrain) throw std::invalid_argument("dynamic entry requires map.terrain.enabled=false");
        if (config_.map.batch_update_size != 1)
            throw std::invalid_argument("dynamic entry requires map.raycasting.batch_size=1");
        const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
        if (overrides.count("dynamic.size_x_m") || overrides.count("dynamic.size_y_m"))
            throw std::invalid_argument("dynamic.size_x_m/size_y_m removed; set visualization.range XY");
        config_.map.validateAndDerive();
        config_.map.routine_output_enabled = false;
        DynamicConfig c;
        c.difference_enabled = parameter("dynamic.difference_enabled", true);
        c.voxel_resolution_m = config_.map.resolution;
        c.difference_distance_m = parameter("dynamic.difference_distance_m", 0.10);
        const auto minimum = parameter<int64_t>("dynamic.min_cluster_voxels", 3);
        if (minimum < 1) throw std::invalid_argument("dynamic.min_cluster_voxels must be >=1");
        c.min_cluster_voxels = minimum;
        c.density_filter_enabled = parameter("dynamic.density_filter_enabled", c.density_filter_enabled);
        c.density_radius_m = parameter("dynamic.density_radius_m", c.density_radius_m);
        const auto density_minimum = parameter<int64_t>("dynamic.density_min_points",
            static_cast<int64_t>(c.density_min_points));
        if (density_minimum < 1)
            throw std::invalid_argument("dynamic.density_min_points must be >=1");
        c.density_min_points = static_cast<std::size_t>(density_minimum);
        c.area_filter_enabled = parameter("dynamic.area_filter_enabled", c.area_filter_enabled);
        c.min_projected_area_m2 = parameter("dynamic.min_projected_area_m2", c.min_projected_area_m2);
        c.grid_resolution_m = parameter("dynamic.grid_resolution_m", 0.05);
        c.size_x_m = config_.visualization.range.x();
        c.size_y_m = config_.visualization.range.y();
        c.z_min_offset_m = parameter("dynamic.z_min_offset_m", std::numeric_limits<double>::quiet_NaN());
        c.z_max_offset_m = parameter("dynamic.z_max_offset_m", std::numeric_limits<double>::quiet_NaN());
        if (!std::isfinite(c.z_min_offset_m) || !std::isfinite(c.z_max_offset_m) ||
            c.z_min_offset_m >= c.z_max_offset_m)
            throw std::invalid_argument("dynamic.z_min_offset_m/z_max_offset_m: "
                "configure finite lower < upper map-Z offsets in YAML (.nan means unconfigured)");
        c.closing_enabled = parameter("dynamic.closing_enabled", true);
        c.validate();
        timeout_sec_ = parameter("dynamic.input_timeout_sec", 1.0);
        if (!std::isfinite(timeout_sec_) || timeout_sec_ <= 0 || timeout_sec_ > 60)
            throw std::invalid_argument("dynamic.input_timeout_sec must be in (0,60]");
        state_topic_ = parameter<std::string>("dynamic.state_topic", "/ly_localization/state");
        if (state_topic_.empty()) throw std::invalid_argument("dynamic.state_topic must not be empty");
        debug_topics_ = parameter("dynamic.publish_debug_topics", false);
        const auto prior_path = parameter<std::string>("dynamic.prior_pcd", "");
        const auto prior = c.difference_enabled ? loadPrior(prior_path) : PointCloud{};
        dynamic_ = std::make_unique<DynamicObstacles>(c, prior);
        const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
        const std::array<const char *, 4> keys{
            "dynamic_grid", "dynamic_structured_cloud", "dynamic_obstacle_cloud", "dynamic_status"};
        const std::array<const char *, 4> defaults{
            "~/dynamic/grid", "~/dynamic/structured_cloud", "~/dynamic/obstacle_cloud", "~/dynamic/status"};
        std::array<std::string, 4> topics;
        std::set<std::string> enabled_topics;
        for (size_t i = 0; i < topics.size(); ++i) {
            const auto key = std::string("visualization.topics.") + keys[i];
            topics[i] = parameter<std::string>(key, defaults[i]);
            if (topics[i].empty()) throw std::invalid_argument(key + ": topic must not be empty");
            // 展开校验名称，再按实际 remap 后的名称检查启用输出冲突。
            rclcpp::expand_topic_or_service_name(topics[i], get_name(), get_namespace(), false);
            if (i == 0 || debug_topics_) {
                const auto resolved = get_node_topics_interface()->resolve_topic_name(topics[i]);
                if (!enabled_topics.insert(resolved).second)
                    throw std::invalid_argument(key + ": duplicate enabled output topic " + resolved);
            }
        }
        grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(topics[0], qos);
        if (debug_topics_) {
            structured_pub_ = create_publisher<Cloud>(topics[1], qos);
            obstacles_pub_ = create_publisher<Cloud>(topics[2], qos);
            status_pub_ = create_publisher<Text>(topics[3], qos);
        }
        resetSync();
        const auto input_qos = rclcpp::SensorDataQoS().keep_last(config_.input.sync_queue_size);
        cloud_sub_ = create_subscription<Cloud>(config_.input.cloud_topic, input_qos,
            [this](Cloud::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
                if (acceptInput(0, m->header, info)) cloud_input_.forward(m);
            });
        odom_sub_ = create_subscription<Odometry>(config_.input.odom_topic, input_qos,
            [this](Odometry::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
                const auto & p = m->pose.pose.position;
                const auto & q = m->pose.pose.orientation;
                const double norm = Eigen::Quaterniond(q.w, q.x, q.y, q.z).norm();
                std::string failure;
                if (m->child_frame_id != config_.input.odom_child_frame)
                    failure = "Odometry child_frame_id='" + m->child_frame_id + "', expected imu";
                else if (!Vec3(p.x, p.y, p.z).allFinite()) failure = "Odometry XYZ must be finite";
                else if (!std::isfinite(norm) || norm < 1e-9)
                    failure = "Odometry quaternion must be nonzero and finite";
                if (!failure.empty()) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    invalidateLocked("invalid_odometry", failure, true);
                    return;
                }
                if (acceptInput(1, m->header, info)) odom_input_.forward(m);
            });
        state_sub_ = create_subscription<Text>(state_topic_, qos,
            [this](Text::ConstSharedPtr m, const rclcpp::MessageInfo & info) { onState(*m, info); });
        watchdog_ = create_wall_timer(std::chrono::milliseconds(100), [this] {
            std::lock_guard<std::mutex> lock(mutex_);
            checkTimeoutsLocked();
            publishStatusLocked();
        });
        logConfiguration(c, prior_path, prior.size());
        worker_ = std::thread([this] { run(); });
    }

    ~DynamicObstaclesNode() override {
        { std::lock_guard<std::mutex> lock(mutex_); stop_ = true; }
        cv_.notify_one();
        if (worker_.joinable()) worker_.join();
    }

private:
    struct Job {
        Cloud::ConstSharedPtr cloud;
        Odometry::ConstSharedPtr odom;
        uint64_t generation;
    };
    template<class T> T parameter(const std::string & name, T fallback) {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        return declare_parameter<T>(name, fallback, descriptor);
    }
    // 只由 ROS 默认互斥回调组访问 synchronizer；工作线程只读写容量为一的任务槽。
    void resetSync() {
        Policy policy(config_.input.sync_queue_size);
        policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(config_.input.sync_max_delay_sec));
        sync_ = std::make_unique<message_filters::Synchronizer<Policy>>(policy);
        sync_->connectInput(cloud_input_, odom_input_);
        sync_->registerCallback(std::bind(&DynamicObstaclesNode::onPair, this,
            std::placeholders::_1, std::placeholders::_2));
        sync_generation_ = generation_;
    }
    void onPair(const Cloud::ConstSharedPtr & cloud, const Odometry::ConstSharedPtr & odom) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!ready_ || !freshLocked()) return;
        pending_ = Job{cloud, odom, generation_};
        cv_.notify_one();
    }
    bool changedPublisherLocked(size_t stream, const rclcpp::MessageInfo & info) {
        Gid gid{};
        std::memcpy(gid.data(), info.get_rmw_message_info().publisher_gid.data, gid.size());
        const bool changed = gids_[stream] && *gids_[stream] != gid;
        gids_[stream] = gid;
        return changed;
    }
    struct Fault {
        std::string detail;
    };
    // 门控原因与终端 ERROR 分开记录。错误在新结果成功发布前一直去重。
    void reportFaultLocked(const std::string & key, const std::string & detail, bool error) {
        faults_[key] = Fault{detail};
        if (!error) return;
        const bool first = reported_errors_.emplace(key, detail).second;
        reported_errors_[key] = detail;
        if (!first) return;
        RCLCPP_ERROR(get_logger(), "[Dynamic/Error] %s: %s; generation=%llu; "
            "暂停输出，作废在途结果并清除在线历史，等待恢复", key.c_str(), detail.c_str(),
            static_cast<unsigned long long>(generation_));
    }
    void checkTimeoutsLocked() {
        // 状态静默即使发生在其他输入已失效之后，也必须报告可信度无法判断。
        if (had_trusted_state_ && received_[2] &&
            std::chrono::duration<double>(Steady::now() - *received_[2]).count() > timeout_sec_ &&
            faults_.count("localization_state_timeout") == 0)
            invalidateLocked("localization_state_timeout",
                "localization_state silent for " + std::to_string(timeout_sec_) +
                " s; localization trust unavailable", true);
        if (ready_ && !freshLocked()) invalidateLocked("input_timeout", timeoutDetailLocked());
    }
    void invalidateLocked(const std::string & reason, const std::string & detail = "",
        bool error = false, const std::string & key = "") {
        const auto fault_key = key.empty() ? reason : key;
        const auto existing = faults_.find(fault_key);
        // 持续同一失效不反复递增代次或清空恢复中的同步队列。
        if (ready_ || valid_ || pending_ || reason_ != reason || existing == faults_.end() ||
            existing->second.detail != detail) {
            ++generation_;
            ready_ = valid_ = false;
            pending_.reset();
            received_[0].reset(); received_[1].reset();
            last_input_stamp_.fill(0);
            cv_.notify_one();
        }
        reason_ = reason;
        reportFaultLocked(fault_key, detail, error);
        publishStatusLocked();
    }
    static const char * streamName(size_t stream) {
        return stream == 0 ? "cloud" : stream == 1 ? "odometry" : "localization_state";
    }
    std::string timeoutDetailLocked() const {
        std::string sources;
        const auto now = Steady::now();
        for (size_t i = 0; i < received_.size(); ++i)
            if (std::chrono::duration<double>(now - received_[i].value_or(ready_since_)).count() >
                timeout_sec_) sources += (sources.empty() ? "" : ", ") + std::string(streamName(i));
        return "no acceptable update for " + std::to_string(timeout_sec_) + " s: " + sources;
    }
    static std::string versionText(const Version & version) {
        return std::to_string(version[0]) + "/" + std::to_string(version[1]) + "/" +
            std::to_string(version[2]) + "/" + std::to_string(version[3]);
    }
    bool freshLocked() const {
        const auto now = Steady::now();
        for (const auto & received : received_) {
            const auto last = received.value_or(ready_since_);
            if (std::chrono::duration<double>(now - last).count() > timeout_sec_) return false;
        }
        return true;
    }
    bool acceptInput(size_t stream, const std_msgs::msg::Header & header,
        const rclcpp::MessageInfo & info) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (changedPublisherLocked(stream, info))
            invalidateLocked("publisher_restart", std::string(streamName(stream)) + " publisher GID changed");
        const auto stamp = stampNs(header.stamp);
        if (header.frame_id != config_.integration_frame || stamp == 0) {
            invalidateLocked("invalid_input_header", std::string(streamName(stream)) +
                ": expected frame=map and a valid nonzero stamp", true,
                "invalid_input_header/" + std::string(streamName(stream)));
            return false;
        }
        if (last_input_stamp_[stream] > stamp) {
            invalidateLocked("input_time_rollback", std::string(streamName(stream)) +
                " stamp " + std::to_string(last_input_stamp_[stream]) + " -> " + std::to_string(stamp));
            return false;
        }
        if (!ready_) return false;
        checkTimeoutsLocked();
        if (!ready_) return false;
        // 时间相同的冻结位姿/重复云不能刷新接收新鲜度。
        if (last_input_stamp_[stream] == stamp) return false;
        if (sync_generation_ != generation_) resetSync();
        last_input_stamp_[stream] = stamp;
        received_[stream] = Steady::now();
        return true;
    }
    void onState(const Text & message, const rclcpp::MessageInfo & info) {
        std::lock_guard<std::mutex> lock(mutex_);
        checkTimeoutsLocked();
        const bool restarted = changedPublisherLocked(2, info);
        if (restarted) {
            invalidateLocked("publisher_restart", "localization_state publisher GID changed");
            state_.reset();
        }
        LocalizationState incoming;
        try { incoming = parseState(message.data); }
        catch (const std::exception & e) {
            invalidateLocked("invalid_localization_state", e.what(), true);
            return;
        }
        const bool version_change = state_ && incoming.version != state_->version;
        if (version_change) invalidateLocked("localization_version_changed",
            "runtime/epoch/state/pose " + versionText(state_->version) + " -> " + versionText(incoming.version));
        else if (state_ && incoming.stamp < state_->stamp) {
            invalidateLocked("state_time_rollback", "state stamp " + std::to_string(state_->stamp) +
                " -> " + std::to_string(incoming.stamp));
            state_ = incoming;
            if (incoming.trusted && incoming.has_map && incoming.state != "LOST") return;
        }
        state_ = incoming;
        received_[2] = Steady::now();
        const bool lost = incoming.state == "LOST";
        if (lost || !incoming.trusted || !incoming.has_map || incoming.stamp == 0) {
            const auto detail = "trusted=" + std::string(incoming.trusted ? "true" : "false") +
                " has_map=" + (incoming.has_map ? "true" : "false") +
                " state=" + (incoming.state.empty() ? "unavailable" : incoming.state) +
                " reason=" + incoming.reason;
            invalidateLocked(lost ? "localization_lost" : "localization_untrusted", detail,
                lost || had_trusted_state_);
            return;
        }
        had_trusted_state_ = true;
        if (!ready_) {
            ready_since_ = Steady::now();
            ready_ = true;
            reason_ = "waiting_for_fresh_pair";
            publishStatusLocked();
        }
    }
    void publishStatusLocked() {
        if (!status_pub_) return;
        Text message;
        std::ostringstream out;
        out << "{\"valid\":" << (valid_ ? "true" : "false")
            << ",\"source_stamp_ns\":" << committed_stamp_ << ",\"generation\":" << generation_
            << ",\"reason\":\"" << reason_ << "\"}";
        message.data = out.str();
        status_pub_->publish(message);
    }
    void publishLocked(const DynamicResult & result, const std_msgs::msg::Header & header) {
        nav_msgs::msg::OccupancyGrid grid;
        grid.header = header;
        grid.info.map_load_time = header.stamp;
        grid.info.resolution = result.grid.resolution_m;
        grid.info.width = result.grid.width; grid.info.height = result.grid.height;
        grid.info.origin.position.x = result.grid.origin_x;
        grid.info.origin.position.y = result.grid.origin_y;
        grid.info.origin.orientation.w = 1.0;
        grid.data = result.grid.cells;
        if (debug_topics_) {
            Cloud structured, obstacles;
            pcl::toROSMsg(result.structured, structured);
            pcl::toROSMsg(result.obstacles, obstacles);
            structured.header = obstacles.header = header;
            structured_pub_->publish(structured);
            obstacles_pub_->publish(obstacles);
        }
        grid_pub_->publish(grid);
        committed_stamp_ = stampNs(header.stamp);
        if (!published_once_) {
            RCLCPP_INFO(get_logger(), "\033[1;32m[Dynamic/Output] 首帧二维占据栅格已发布; "
                "generation=%llu source_stamp_ns=%lld\033[0m",
                static_cast<unsigned long long>(generation_), static_cast<long long>(committed_stamp_));
        }
        if (!reported_errors_.empty()) {
            std::string previous;
            for (const auto & error : reported_errors_)
                previous += (previous.empty() ? "" : "; ") + error.first + ": " + error.second;
            RCLCPP_INFO(get_logger(), "\033[1;32m[Dynamic/Recovery] 二维占据栅格输出已恢复; "
                "previous=%s generation=%llu source_stamp_ns=%lld\033[0m", previous.c_str(),
                static_cast<unsigned long long>(generation_), static_cast<long long>(committed_stamp_));
        }
        reported_errors_.clear();
        faults_.clear();
        published_once_ = true;
        valid_ = true;
        reason_ = "ok";
        publishStatusLocked();
    }
    void logConfiguration(const DynamicConfig & c, const std::string & prior_path, size_t prior_points) {
        RCLCPP_INFO(get_logger(), "\033[1;36m-- [Dynamic/Input] --\033[0m");
        RCLCPP_INFO(get_logger(), "[Dynamic/Input] cloud=%s odometry=%s state=%s",
            cloud_sub_->get_topic_name(), odom_sub_->get_topic_name(), state_sub_->get_topic_name());
        RCLCPP_INFO(get_logger(), "[Dynamic/Input] timeout_sec=%.3f (cloud/odometry/state, steady clock)",
            timeout_sec_);
        RCLCPP_INFO(get_logger(), "\033[1;36m-- [Dynamic/Prior] --\033[0m");
        if (c.difference_enabled) {
            RCLCPP_INFO(get_logger(), "[Dynamic/Prior] loaded pcd=%s points=%zu; same coordinates/version as localization required",
                prior_path.c_str(), prior_points);
        } else {
            RCLCPP_INFO(get_logger(), "[Dynamic/Prior] skipped (difference disabled; no PCD/index loaded)");
        }
        RCLCPP_INFO(get_logger(), "\033[1;36m-- [Dynamic/Difference] --\033[0m");
        RCLCPP_INFO(get_logger(), "[Dynamic/Difference] enabled=%s; connectivity=26 min_cluster_voxels=%zu",
            c.difference_enabled ? "true" : "false", c.min_cluster_voxels);
        if (c.difference_enabled)
            RCLCPP_INFO(get_logger(), "[Dynamic/Difference] distance_m=%.3f (strictly greater)", c.difference_distance_m);
        else
            RCLCPP_INFO(get_logger(), "[Dynamic/Difference] no obstacle classification; grid is all free after valid commit");
        RCLCPP_INFO(get_logger(), "\033[1;36m-- [Dynamic/Density] --\033[0m");
        RCLCPP_INFO(get_logger(), "[Dynamic/Density] enabled=%s radius_m=%.3f min_points=%zu "
            "(includes self; DBSCAN core and border points; difference only)",
            c.density_filter_enabled ? "true" : "false", c.density_radius_m, c.density_min_points);
        RCLCPP_INFO(get_logger(), "\033[1;36m-- [Dynamic/Projection] --\033[0m");
        RCLCPP_INFO(get_logger(), "[Dynamic/Projection] map-Z=[imu_map_z%+.3f, imu_map_z%+.3f] m; "
            "XY=%.3fx%.3f m from visualization.range, resolution=%.3f m, grid=%lldx%lld; "
            "default_cell=0; closing=%s (3x3 square, once, preserve filtered seeds)", c.z_min_offset_m, c.z_max_offset_m,
            c.size_x_m, c.size_y_m, c.grid_resolution_m,
            std::llround(c.size_x_m / c.grid_resolution_m), std::llround(c.size_y_m / c.grid_resolution_m),
            c.closing_enabled ? "true" : "false");
        RCLCPP_INFO(get_logger(), "[Dynamic/Projection] area_filter=%s min_area_m2=%.6f "
            "(8-neighbor occupied cell area; before closing)",
            c.area_filter_enabled ? "true" : "false", c.min_projected_area_m2);
        RCLCPP_INFO(get_logger(), "[Dynamic/Pipeline] structure -> difference -> density -> "
            "height/projection -> area -> closing");
        RCLCPP_INFO(get_logger(), "\033[1;36m-- [Dynamic/Publication] --\033[0m");
        RCLCPP_INFO(get_logger(), "[Dynamic/Publication] grid=%s; debug_topics=%s; "
            "QoS=Reliable/Volatile/KeepLast1", grid_pub_->get_topic_name(), debug_topics_ ? "true" : "false");
        if (debug_topics_) RCLCPP_INFO(get_logger(), "[Dynamic/Publication] structured=%s obstacles=%s status=%s",
            structured_pub_->get_topic_name(), obstacles_pub_->get_topic_name(), status_pub_->get_topic_name());
        RCLCPP_INFO(get_logger(), "\033[1;32m[Dynamic] 初始化校验通过；等待可信定位状态和新云/位姿\033[0m");
    }
    void run() {
        std::unique_ptr<LySensing> map;
        uint64_t map_generation = 0;
        int64_t previous_ros_time = 0;
        while (true) {
            std::optional<Job> job;
            uint64_t token;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait_for(lock, std::chrono::milliseconds(50), [&] {
                    return stop_ || pending_ || map_generation != generation_;
                });
                if (stop_) return;
                token = generation_;
                if (pending_) { job = std::move(pending_); pending_.reset(); }
            }
            bool validating_cloud = false;
            try {
                if (map_generation != token) { map.reset(); map_generation = token; }
                const auto now_ns = get_clock()->now().nanoseconds();
                if (previous_ros_time > now_ns) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    invalidateLocked("clock_time_rollback", "ROS clock " +
                        std::to_string(previous_ros_time) + " -> " + std::to_string(now_ns));
                    previous_ros_time = now_ns;
                    continue;
                }
                previous_ros_time = now_ns;
                if (map) map->expireObstacles();
                if (!job) continue;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (job->generation != generation_ || !ready_ || !freshLocked()) continue;
                }
                if (!map) map = std::make_unique<LySensing>(config_.map,
                    [clock = get_clock()] {
                        return std::optional<std::chrono::nanoseconds>{
                            std::chrono::nanoseconds(clock->now().nanoseconds())};
                    });
                validating_cloud = true;
                auto points = readCloud(*job->cloud, config_.map.intensity_filter_en);
                if (points.empty()) throw std::invalid_argument("cloud has no finite points");
                validating_cloud = false;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (job->generation != generation_ || !ready_ || !freshLocked()) continue;
                }
                const auto & p = job->odom->pose.pose.position;
                const Vec3 tracking{p.x, p.y, p.z};
                const std::optional<Vec3> ray_origin = config_.map.raycasting_en ?
                    std::optional<Vec3>{tracking} : std::nullopt;
                const auto update = map->updateMap(points, tracking, ray_origin);
                if (update == UpdateResult::Rejected) throw std::invalid_argument("map rejected input");
                if (update != UpdateResult::Committed) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (job->generation == generation_) {
                        valid_ = false; reason_ = "waiting_for_map_commit";
                        reportFaultLocked("waiting_for_map_commit", "window recentered, awaiting next commit", false);
                        publishStatusLocked();
                    }
                    continue;
                }
                const auto result = dynamic_->process(map->occupiedCenters(), tracking);
                // 版本检查与整轮发布持同一把锁；状态回调可在计算期间作废结果。
                std::lock_guard<std::mutex> lock(mutex_);
                if (job->generation == generation_ && ready_ && freshLocked())
                    publishLocked(result, job->cloud->header);
            } catch (const std::exception & e) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (generation_ == token)
                    invalidateLocked(validating_cloud ? "invalid_cloud" : "processing_error", e.what(), true);
            }
        }
    }

    NodeConfig config_;
    std::unique_ptr<DynamicObstacles> dynamic_;
    double timeout_sec_{};
    std::string state_topic_;
    bool debug_topics_{false}, published_once_{false}, had_trusted_state_{false};
    std::map<std::string, std::string> reported_errors_;
    std::map<std::string, Fault> faults_;
    std::mutex mutex_;
    std::condition_variable cv_;
    bool stop_{false}, ready_{false}, valid_{false};
    uint64_t generation_{1}, sync_generation_{};
    int64_t committed_stamp_{};
    std::string reason_{"waiting_for_localization"};
    Steady::time_point ready_since_{Steady::now()};
    std::array<std::optional<Steady::time_point>, 3> received_;
    std::array<int64_t, 2> last_input_stamp_{};
    std::array<std::optional<Gid>, 3> gids_;
    std::optional<LocalizationState> state_;
    std::optional<Job> pending_;
    CheckedInput<Cloud> cloud_input_;
    CheckedInput<Odometry> odom_input_;
    std::unique_ptr<message_filters::Synchronizer<Policy>> sync_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<Text>::SharedPtr state_sub_;
    rclcpp::Publisher<Cloud>::SharedPtr structured_pub_, obstacles_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
    rclcpp::Publisher<Text>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr watchdog_;
    std::thread worker_;
};
}  // namespace ly_sensing::ros

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    try { rclcpp::spin(std::make_shared<ly_sensing::ros::DynamicObstaclesNode>()); }
    catch (const std::exception & e) {
        RCLCPP_ERROR(rclcpp::get_logger("dynamic_obstacles"), "[Dynamic/Startup] validation failed: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
