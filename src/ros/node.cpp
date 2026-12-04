#include "cloud_conversion.hpp"
#include "parameters.hpp"
#include "terrain_cloud.hpp"
#include "visualization.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <message_filters/simple_filter.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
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
    builtin_interfaces::msg::Time stamp;
    Vec3 tracking_position;
};
}  // namespace

class SensingNode final : public rclcpp::Node {
public:
    SensingNode()
    : Node("ly_sensing"), config_(loadParameters(*this)),
      map_(config_.map, [clock = get_clock()]() -> std::optional<std::chrono::nanoseconds> {
          const auto ns = clock->now().nanoseconds();
          if (ns == 0 && clock->ros_time_is_active()) return std::nullopt;
          return std::chrono::nanoseconds(ns);
      }), visualization_(*this, config_),
      tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, true) {
        if (config_.terrain) {
            terrain_.emplace(*config_.terrain);
            terrain_pub_ = create_publisher<Cloud>("~/terrain/grid", rclcpp::SensorDataQoS().keep_last(1));
        }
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
                        "Ignoring Odometry: child_frame_id='%s', expected '%s'",
                        message->child_frame_id.c_str(), config_.input.odom_child_frame.c_str());
                    return;
                }
                if (!trackingPose(*message)) {
                    RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                        "Ignoring Odometry: non-finite position or invalid quaternion");
                    return;
                }
                odom_input_.forward(message);
            });

        if (config_.visualization.enabled) {
            const auto period = rclcpp::Duration::from_seconds(1.0 / config_.visualization.rate_hz);
            timer_ = rclcpp::create_timer(this, get_clock(), period, [this]() { publishSnapshot(); });
        }
        if (config_.map.fading_en) {
            fading_timer_ = rclcpp::create_timer(this, get_clock(),
                rclcpp::Duration::from_seconds(0.1), [this]() { map_.expireObstacles(); });
        }

        RCLCPP_INFO(get_logger(), "Waiting for %s and %s (tracking='%s', lidar='%s', max delta %.3f s); "
            "integrating in '%s', output frame '%s'",
            cloud_sub_->get_topic_name(), odom_sub_->get_topic_name(), config_.input.odom_child_frame.c_str(),
            config_.input.lidar_frame.c_str(), config_.input.sync_max_delay_sec,
            config_.integration_frame.c_str(), config_.visualization.output_frame.c_str());
    }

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
        const Vec3 position{p.x, p.y, p.z};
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
        try {
            const auto tf = tf_buffer_.lookupTransform(target, source, rclcpp::Time(stamp),
                rclcpp::Duration::from_seconds(timeout_sec));
            const auto & p = tf.transform.translation;
            const auto & q = tf.transform.rotation;
            Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
            transform.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
            transform.translation() = Vec3{p.x, p.y, p.z};
            if (transform.matrix().allFinite()) return transform;
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                "%s: invalid TF '%s' <- '%s'", context, target.c_str(), source.c_str());
        } catch (const tf2::TransformException & e) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                "%s: cannot transform '%s' <- '%s' at %d.%09u: %s", context, target.c_str(),
                source.c_str(), stamp.sec, stamp.nanosec, e.what());
        }
        return std::nullopt;
    }

    void publishSnapshot() {
        if (!snapshot_) return;
        const auto & target = config_.visualization.output_frame;
        // 缺失时由显示定时器下次重试，不等待输出 TF 而延迟同一互斥组中的建图回调。
        const auto output_from_map = lookup(target, config_.integration_frame, snapshot_->stamp, 0.0,
            "Skipping output");
        if (!output_from_map) return;
        std_msgs::msg::Header header;
        header.frame_id = target;
        header.stamp = snapshot_->stamp;
        visualization_.publish(map_, snapshot_->tracking_position, header, *output_from_map);
    }

    // 输入回调、显示和 fading 定时器都在默认互斥组，不并发读写同一张地图。
    void onPair(const Cloud::ConstSharedPtr & cloud, const Odometry::ConstSharedPtr & odom) {
        PointCloud points;
        try {
            points = readCloud(*cloud, config_.map.intensity_filter_en);
        } catch (const std::invalid_argument & e) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000, "Ignoring PointCloud2: %s", e.what());
            return;
        }
        const auto & frame = config_.integration_frame;
        const double timeout = config_.input.tf_timeout_sec;
        if (cloud->header.frame_id != frame && !points.empty()) {
            const auto map_from_cloud = lookup(frame, cloud->header.frame_id, cloud->header.stamp, timeout,
                "Ignoring input pair (cloud)");
            if (!map_from_cloud) return;
            transformCloud(points, *map_from_cloud);
        }
        if (points.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000, "Ignoring PointCloud2: no finite points");
            return;
        }
        const auto map_from_odom = lookup(frame, odom->header.frame_id, odom->header.stamp, timeout,
            "Ignoring input pair (odometry reference)");
        if (!map_from_odom) return;
        // 位姿已在同步前验证。header 指明参考系，消息 pose 本身给出子帧变换。
        const Eigen::Isometry3d map_from_tracking = *map_from_odom * *trackingPose(*odom);
        if (terrain_) {
            std_msgs::msg::Header header;
            header.frame_id = frame;
            header.stamp = cloud->header.stamp;
            try {
                terrain_pub_->publish(terrainCloud(terrain_->analyze(points,
                    map_from_tracking.translation()), header));
            } catch (const std::invalid_argument & e) {
                RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                    "Skipping terrain grid: %s", e.what());
            }
        }
        std::optional<Vec3> ray_origin;
        if (config_.map.raycasting_en) {
            const auto tracking_from_lidar = lookup(config_.input.odom_child_frame, config_.input.lidar_frame,
                odom->header.stamp, timeout, "Ignoring input pair (lidar extrinsic)");
            if (!tracking_from_lidar) return;
            ray_origin = map_from_tracking * tracking_from_lidar->translation();
        }
        switch (map_.updateMap(points, map_from_tracking.translation(), ray_origin)) {
            case UpdateResult::Committed:
                snapshot_ = Snapshot{cloud->header.stamp, map_from_tracking.translation()};
                break;
            case UpdateResult::WindowShifted:
                RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                    "Tracking position left the window; recentered and waiting for the next map commit");
                snapshot_.reset();
                break;
            case UpdateResult::Buffered:
                snapshot_.reset();  // 批次首帧可能移动窗口，不用旧时间戳发布新范围。
                break;
            case UpdateResult::Rejected:
                RCLCPP_WARN_THROTTLE(get_logger(), diagnostic_clock_, 5000,
                    "Ignoring input pair: tracking position or ray origin outside configured height, window or index limits");
                break;
        }
    }

    NodeConfig config_;
    LySensing map_;
    Visualization visualization_;
    std::optional<TerrainAnalyzer> terrain_;
    rclcpp::Publisher<Cloud>::SharedPtr terrain_pub_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;  // 独立线程接收 TF，等待查询时不阻塞 TF 回调。
    rclcpp::Clock diagnostic_clock_{RCL_STEADY_TIME};
    std::optional<Snapshot> snapshot_;
    CheckedInput<Cloud> cloud_input_;
    CheckedInput<Odometry> odom_input_;
    std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr fading_timer_;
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
