/** @file
 * @brief 验证 ESDF 有效范围变化时边框与语义文字的发布、变换及删除。
 */
#include "visualization.hpp"

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>

namespace {
using namespace ly_sensing;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

class VisualizationTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
};

const Marker * findMarker(const MarkerArray & message, const char * ns, int id) {
    for (const auto & marker : message.markers) {
        if (marker.ns == ns && marker.id == id) return &marker;
    }
    return nullptr;
}

TEST_F(VisualizationTest, EsdfLabelsFollowValidRegionLifecycle) {
    ly_sensing::ros::NodeConfig config{};
    config.map.map_size_d = {6.0, 6.0, 4.0};
    config.map.resolution = config.map.inflation_resolution = config.map.esdf_resolution = 0.5;
    config.map.raycasting_en = false;
    config.map.point_filt_num = 1;
    config.map.esdf_en = true;
    config.map.esdf_local_update_box = {3.0, 3.0, 2.0};
    config.visualization.enabled = true;
    config.visualization.range = {6.0, 6.0, 4.0};
    config.visualization.bounds_topic = "~/map/map_bound";
    for (std::size_t i = 0; i < config.visualization.cloud_topics.size(); ++i) {
        config.visualization.cloud_topics[i] = "~/layer_" + std::to_string(i);
    }
    LySensing map(config.map);
    auto node = std::make_shared<rclcpp::Node>("bounds_labels_test", "/ly_sensing_visualization_test");
    ly_sensing::ros::Visualization visualization(*node, config);
    MarkerArray::ConstSharedPtr received;
    auto subscription = node->create_subscription<MarkerArray>(config.visualization.bounds_topic,
        rclcpp::QoS(1).reliable(), [&](MarkerArray::ConstSharedPtr msg) { received = std::move(msg); });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    // 使用带倾斜的输出系，验证 0.2 m 偏移沿建图系 Z 轴计算后再变换。
    Eigen::Isometry3d output_from_map = Eigen::Isometry3d::Identity();
    output_from_map.linear() = Eigen::AngleAxisd(0.4, Vec3::UnitX()).toRotationMatrix();
    output_from_map.translation() = Vec3{3.0, 4.0, 1.0};
    std_msgs::msg::Header header;
    header.frame_id = "tilted_output";
    const Vec3 tracking{0.25, 0.25, 0.25};
    const auto publish = [&](int stamp) {
        header.stamp.sec = stamp;
        received.reset();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (std::chrono::steady_clock::now() < deadline) {
            visualization.publish(map, tracking, header, output_from_map);
            executor.spin_some();
            if (received && received->markers.front().header.stamp == header.stamp) return;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        received.reset();
    };

    publish(1);
    ASSERT_NE(received, nullptr);
    ASSERT_EQ(received->markers.size(), 8U);
    for (const char * ns : {"ly_sensing_bounds", "ly_sensing_bounds_labels"}) {
        const auto * marker = findMarker(*received, ns, 3);
        ASSERT_NE(marker, nullptr);
        EXPECT_EQ(marker->action, Marker::DELETE);
    }

    PointCloud cloud;
    rog_map::PclPoint point{};
    point.x = 1.25F;
    point.y = point.z = 0.25F;
    cloud.push_back(point);
    ASSERT_EQ(map.updateMap(cloud, tracking, std::nullopt), UpdateResult::Committed);
    ASSERT_TRUE(map.esdf()->hasUpdatedRegion());
    publish(2);
    ASSERT_NE(received, nullptr);
    ASSERT_EQ(received->markers.size(), 8U);
    const auto * box = findMarker(*received, "ly_sensing_bounds", 3);
    const auto * label = findMarker(*received, "ly_sensing_bounds_labels", 3);
    ASSERT_NE(box, nullptr);
    ASSERT_NE(label, nullptr);
    EXPECT_EQ(box->action, Marker::ADD);
    EXPECT_EQ(label->action, Marker::ADD);
    EXPECT_EQ(label->type, Marker::TEXT_VIEW_FACING);
    EXPECT_EQ(label->text, "ESDF updated region");
    EXPECT_EQ(label->header, header);
    EXPECT_EQ(label->header, box->header);
    EXPECT_DOUBLE_EQ(label->scale.z, 0.22);
    EXPECT_FLOAT_EQ(label->color.r, 1.0F);
    EXPECT_FLOAT_EQ(label->color.g, 1.0F);
    EXPECT_FLOAT_EQ(label->color.b, 1.0F);
    EXPECT_FLOAT_EQ(label->color.a, 1.0F);
    Vec3 min, max;
    map.esdf()->getUpdatedBbox(min, max);
    const Vec3 anchor = output_from_map * (max + Vec3{0.0, 0.0, 0.2});
    EXPECT_NEAR(label->pose.position.x, anchor.x(), 1e-9);
    EXPECT_NEAR(label->pose.position.y, anchor.y(), 1e-9);
    EXPECT_NEAR(label->pose.position.z, anchor.z(), 1e-9);

    map.esdf()->invalidateUpdatedRegion();
    publish(3);
    ASSERT_NE(received, nullptr);
    for (const char * ns : {"ly_sensing_bounds", "ly_sensing_bounds_labels"}) {
        const auto * marker = findMarker(*received, ns, 3);
        ASSERT_NE(marker, nullptr);
        EXPECT_EQ(marker->action, Marker::DELETE);
        EXPECT_EQ(marker->header, header);
    }
}
}  // namespace
