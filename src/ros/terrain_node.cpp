#include "terrain_parameters.hpp"
#include "terrain_conversion.hpp"
#include "terrain_cloud.hpp"
#include "terrain_worker.hpp"
#include <ly_sensing/terrain_accumulator.hpp>

#include <message_filters/simple_filter.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <Eigen/Geometry>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <thread>

namespace ly_sensing::ros {
namespace {
using Cloud = sensor_msgs::msg::PointCloud2;
using Odometry = nav_msgs::msg::Odometry;
using SyncPolicy = message_filters::sync_policies::ApproximateTime<Cloud, Odometry>;
template<typename Message>
class CheckedInput : public message_filters::SimpleFilter<Message> {
public:
    void forward(const typename Message::ConstSharedPtr & message) { this->signalMessage(message); }
};
bool validStamp(const builtin_interfaces::msg::Time & stamp) {
    return stamp.sec >= 0 && stamp.nanosec < 1000000000U && (stamp.sec != 0 || stamp.nanosec != 0);
}
}  // namespace

class TerrainNode final : public rclcpp::Node {
public:
    TerrainNode() : Node("terrain_analysis"), config_(loadTerrainParameters(*this)),
        tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, true) {
        if (!config_.enabled) { RCLCPP_INFO(get_logger(), "Terrain disabled"); return; }
        analyzer_ = std::make_unique<TerrainAnalyzer>(config_.terrain);
        accumulator_ = std::make_unique<TerrainAccumulator>(config_.terrain);
        worker_ = std::make_unique<TerrainWorker>(config_.terrain.max_result_age_sec,
            [this](const TerrainSnapshot & points, const TerrainPosition & tracking) {
                return analyzer_->analyze(points, tracking);
            });
        // 相对话题保留原 /ly_sensing/terrain/...，并随 launch 命名空间移动。
        grid_pub_ = create_publisher<Cloud>("ly_sensing/terrain/grid", rclcpp::SensorDataQoS().keep_last(1));
        if (config_.terrain.publish_debug_surfaces)
            surfaces_pub_ = create_publisher<Cloud>("ly_sensing/terrain/surfaces", rclcpp::SensorDataQoS().keep_last(1));
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { publish(); });
        SyncPolicy policy(config_.input.sync_queue_size);
        policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(config_.input.sync_max_delay_sec));
        sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(policy);
        sync_->connectInput(cloud_input_, odom_input_);
        sync_->registerCallback(std::bind(&TerrainNode::onPair, this, std::placeholders::_1, std::placeholders::_2));
        const auto qos = rclcpp::SensorDataQoS().keep_last(config_.input.sync_queue_size);
        cloud_sub_ = create_subscription<Cloud>(config_.input.cloud_topic, qos, [this](Cloud::ConstSharedPtr c) {
            if (validHeader(c->header, "PointCloud2")) cloud_input_.forward(c);
        });
        odom_sub_ = create_subscription<Odometry>(config_.input.odom_topic, qos, [this](Odometry::ConstSharedPtr o) {
            if (!validHeader(o->header, "Odometry")) return;
            if (o->child_frame_id != config_.input.odom_child_frame || !trackingPose(*o)) {
                RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000, "Ignoring invalid tracking odometry");
                return;
            }
            odom_input_.forward(o);
        });
        RCLCPP_INFO(get_logger(), "Terrain: raw upstream XYZ -> last %d frames (limit %zu points) -> "
            "multilayer candidates -> bounded RANSAC -> support BFS -> plane regions; "
            "frame=%s resolution=%.3f support=%.3f max_result_age=%.3f s; no ROG-MAP/free-space dependency",
            config_.terrain.accumulation_frames, config_.terrain.max_accumulated_points,
            config_.integration_frame.c_str(), config_.terrain.resolution_m,
            config_.terrain.support_resolution_m, config_.terrain.max_result_age_sec);
    }
    ~TerrainNode() override { worker_.reset(); }
private:
    /** @brief 检查消息头是否有效
     * @param header 消息头
     * @param source 消息来源
     * @return true 如果帧名及非零时间戳均有效，false 否则
     */
    bool validHeader(const std_msgs::msg::Header & header, const char * source) {
        if (!validFrame(header.frame_id)) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                "Ignoring %s: invalid frame_id='%s'", source, header.frame_id.c_str());
            return false;
        }
        if (!validStamp(header.stamp)) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                "Ignoring %s: invalid or unset stamp", source);
            return false;
        }
        return true;
    }

    /// 从消息读取 T_header<-child；无效位置或四元数返回空。
    static std::optional<Eigen::Isometry3d> trackingPose(const Odometry & odom) {
        const auto & p = odom.pose.pose.position;
        const auto & q = odom.pose.pose.orientation;
        const TerrainPosition position{p.x, p.y, p.z};
        const Eigen::Quaterniond rotation{q.w, q.x, q.y, q.z};
        const double norm = rotation.norm();
        if (!position.allFinite() || !std::isfinite(norm) || norm < 1e-9) return std::nullopt;
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        pose.linear() = rotation.normalized().toRotationMatrix();
        pose.translation() = position;
        return pose;
    }

    /// 查询指定时刻的 T_target<-source；同帧为单位变换，缺失为 nullopt。
    std::optional<Eigen::Isometry3d> lookup(const std::string & target, const std::string & source,
        const builtin_interfaces::msg::Time & stamp, double timeout_sec, const char * context) {
        if (target == source) return Eigen::Isometry3d::Identity();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
        for (;;) {
            try {
                // Buffer 的 ROS 时间超时在 /clock 暂停时可能永不结束；只按 steady clock 等待。
                const auto tf = tf_buffer_.lookupTransform(target, source, rclcpp::Time(stamp),
                    rclcpp::Duration::from_seconds(0.0));
                const auto & p = tf.transform.translation;
                const auto & q = tf.transform.rotation;
                const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
                if (!std::isfinite(rotation.norm()) || rotation.norm() < 1e-9) {
                    RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                        "%s: invalid TF quaternion", context);
                    return std::nullopt;
                }
                Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
                transform.linear() = rotation.normalized().toRotationMatrix();
                transform.translation() = TerrainPosition{p.x, p.y, p.z};
                if (transform.matrix().allFinite()) return transform;
                RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                    "%s: invalid TF '%s' <- '%s'", context, target.c_str(), source.c_str());
            } catch (const tf2::TransformException & e) {
                if (std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
                RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                    "%s: cannot transform '%s' <- '%s' at %d.%09u: %s", context, target.c_str(),
                    source.c_str(), stamp.sec, stamp.nanosec, e.what());
            }
            return std::nullopt;
        }
    }

    void onPair(const Cloud::ConstSharedPtr & cloud, const Odometry::ConstSharedPtr & odom) {
        try {
            auto points = readTerrainCloud(*cloud);
            const auto & frame = config_.integration_frame;
            const auto from_cloud = lookup(frame, cloud->header.frame_id, cloud->header.stamp,
                config_.input.tf_timeout_sec, "Ignoring terrain cloud");
            const auto from_odom = lookup(frame, odom->header.frame_id, odom->header.stamp,
                config_.input.tf_timeout_sec, "Ignoring terrain odometry");
            if (!from_cloud || !from_odom) return;
            const TerrainPosition tracking = (*from_odom * *trackingPose(*odom)).translation();
            for (auto & p : points) p = *from_cloud * p;
            const auto stamp = std::chrono::nanoseconds(rclcpp::Time(cloud->header.stamp).nanoseconds());
            const auto updated = accumulator_->add(std::move(points), stamp, tracking);
            if (updated == TerrainAccumulator::Update::TooManyPoints) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                    "Terrain frame rejected: terrain.max_accumulated_points exceeded (%zu)",
                    config_.terrain.max_accumulated_points);
                return;
            }
            if (updated == TerrainAccumulator::Update::Reset) worker_->invalidate();
            const auto ticket = worker_->beginCapture();
            worker_->submit(ticket, accumulator_->snapshot(tracking), tracking, stamp);
        } catch (const std::exception & e) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000, "Terrain input rejected: %s", e.what());
        }
    }
    bool reject(const TerrainWorker::Completion & result) {
        const auto why = worker_->rejection(result);
        if (why == TerrainWorker::Rejection::None) return false;
        RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
            "Terrain result discarded: %s; task=%llu age=%.3f s analysis=%.3f s",
            TerrainWorker::reason(why), static_cast<unsigned long long>(result.ticket.sequence),
            worker_->ageSeconds(result), result.analysis_sec);
        return true;
    }
    void publish() {
        auto result = worker_->takeLatest();
        if (!result || reject(*result)) return;
        if (!result->error.empty()) { RCLCPP_ERROR(get_logger(), "Terrain analysis failed: %s", result->error.c_str()); return; }
        std_msgs::msg::Header header;
        header.frame_id = config_.integration_frame;
        header.stamp = rclcpp::Time(result->stamp.count());
        auto grid = terrainCloud(result->result.grid, header);
        std::optional<Cloud> surfaces;
        if (surfaces_pub_) surfaces = terrainSurfacesCloud(result->result.surfaces, header);
        if (reject(*result)) return;
        grid_pub_->publish(grid);
        if (surfaces) surfaces_pub_->publish(*surfaces);
        worker_->markPublished(*result);
        RCLCPP_DEBUG_THROTTLE(get_logger(), diagnostic_clock_, 5000,
            "Terrain published: task=%llu age=%.3f s analysis=%.3f s",
            static_cast<unsigned long long>(result->ticket.sequence), worker_->ageSeconds(*result), result->analysis_sec);
    }
    TerrainNodeConfig config_;
    std::unique_ptr<TerrainAnalyzer> analyzer_;
    std::unique_ptr<TerrainAccumulator> accumulator_;
    std::unique_ptr<TerrainWorker> worker_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    rclcpp::Clock diagnostic_clock_{RCL_STEADY_TIME};
    CheckedInput<Cloud> cloud_input_;
    CheckedInput<Odometry> odom_input_;
    std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<Cloud>::SharedPtr grid_pub_, surfaces_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace ly_sensing::ros
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    int status = 0;
    try { rclcpp::spin(std::make_shared<ly_sensing::ros::TerrainNode>()); }
    catch (const std::exception & e) {
        RCLCPP_FATAL(rclcpp::get_logger("terrain_analysis"), "%s", e.what());
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
