#include "cloud_conversion.hpp"
#include "parameters.hpp"
#include "visualization.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <message_filters/simple_filter.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>

#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>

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

struct Snapshot {
    std_msgs::msg::Header header;
    Vec3 lidar_position;
};
}  // namespace

class SensingNode final : public rclcpp::Node {
public:
    SensingNode()
    : Node("ly_sensing"), config_(loadParameters(*this)), map_(config_.map), visualization_(*this, config_) {
        SyncPolicy policy(config_.input.sync_queue_size);
        policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(config_.input.sync_max_delay_sec));
        sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(policy);
        sync_->connectInput(cloud_input_, odom_input_);
        sync_->registerCallback(std::bind(&SensingNode::onPair, this, std::placeholders::_1, std::placeholders::_2));
        const auto qos = rclcpp::SensorDataQoS().keep_last(config_.input.sync_queue_size);
        
        cloud_sub_ = create_subscription<Cloud>(config_.input.cloud_topic, qos,
            [this](Cloud::ConstSharedPtr message) {
                if (validHeader(message->header, "PointCloud2")) cloud_input_.forward(message);
            });
        
        odom_sub_ = create_subscription<Odometry>(config_.input.odom_topic, qos,
            [this](Odometry::ConstSharedPtr message) {
                if (!validHeader(message->header, "Odometry")) return;
                if (message->child_frame_id != config_.input.odom_child_frame) {
                    RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                        "Ignoring Odometry: child_frame_id='%s', expected lidar pose in '%s'",
                        message->child_frame_id.c_str(), config_.input.odom_child_frame.c_str());
                    return;
                }
                if (!lidarPose(*message)) {
                    RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                        "Ignoring Odometry: non-finite position or invalid quaternion");
                    return;
                }
                odom_input_.forward(message);
            });

        if (config_.visualization.enabled) {
            const auto period = rclcpp::Duration::from_seconds(1.0 / config_.visualization.rate_hz);
            timer_ = rclcpp::create_timer(this, get_clock(), period, [this]() {
                if (snapshot_) visualization_.publish(map_, snapshot_->lidar_position, snapshot_->header);
            });
        }
        
        RCLCPP_INFO(get_logger(), "Waiting for %s and %s in '%s' (lidar child '%s', max delta %.3f s)",
            cloud_sub_->get_topic_name(), odom_sub_->get_topic_name(), config_.input.map_frame.c_str(),
            config_.input.odom_child_frame.c_str(), config_.input.sync_max_delay_sec);
    }

private:
    bool validHeader(const std_msgs::msg::Header & header, const char * source) {
        if (header.frame_id != config_.input.map_frame) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                "Ignoring %s: frame_id='%s', expected '%s' (no TF conversion)", source,
                header.frame_id.c_str(), config_.input.map_frame.c_str());
            return false;
        }
        if (!validStamp(header.stamp)) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                "Ignoring %s: invalid or unset stamp", source);
            return false;
        }
        return true;
    }

    static std::optional<Pose> lidarPose(const Odometry & odom) {
        const auto & p = odom.pose.pose.position;
        const auto & q = odom.pose.pose.orientation;
        Pose pose{Vec3{p.x, p.y, p.z}, rog_map::Quatf{q.w, q.x, q.y, q.z}};
        const double norm = pose.second.norm();
        if (!pose.first.allFinite() || !std::isfinite(norm) || norm < 1e-9) return std::nullopt;
        pose.second.normalize();
        return pose;
    }

    // 两个回调和显示定时器都在默认互斥组内，不并发读写同一张地图。
    void onPair(const Cloud::ConstSharedPtr & cloud, const Odometry::ConstSharedPtr & odom) {
        PointCloud points;
        try {
            points = readCloud(*cloud, config_.map.intensity_filter_en);
        } catch (const std::invalid_argument & e) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000, "Ignoring PointCloud2: %s", e.what());
            return;
        }
        if (points.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000, "Ignoring PointCloud2: no finite points");
            return;
        }
        const Pose pose = *lidarPose(*odom);  // 已在同步前验证；消息只读。
        switch (map_.updateMap(points, pose)) {
            case UpdateResult::Committed:
                snapshot_ = Snapshot{cloud->header, pose.first};
                break;
            case UpdateResult::WindowShifted:
                RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                    "Lidar pose left the window; recentered and waiting for the next map commit");
                snapshot_.reset();
                break;
            case UpdateResult::Buffered:
                snapshot_.reset();  // 批次首帧可能移动窗口，不用旧时间戳发布新范围。
                break;
            case UpdateResult::Rejected:
                RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                    "Ignoring lidar pose outside the configured height, fixed window or index limits");
                break;
        }
    }

    NodeConfig config_;
    LySensing map_;
    Visualization visualization_;
    rclcpp::Clock diagnostic_clock_{RCL_STEADY_TIME};
    std::optional<Snapshot> snapshot_;
    CheckedInput<Cloud> cloud_input_;
    CheckedInput<Odometry> odom_input_;
    std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace ly_sensing::ros

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    int status = 0;
    try {
        rclcpp::spin(std::make_shared<ly_sensing::ros::SensingNode>());
    } catch (const std::exception & e) {
        RCLCPP_FATAL(rclcpp::get_logger("ly_sensing"), "%s", e.what());
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
