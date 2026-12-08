#include "visualization.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <visualization_msgs/msg/marker.hpp>

#include <array>
#include <utility>

namespace ly_sensing::ros {
namespace {
using sensor_msgs::msg::PointCloud2;
using visualization_msgs::msg::Marker;

Marker boxMarker(const Bounds & box, const std_msgs::msg::Header & header,
    const Eigen::Isometry3d & output_from_map, int id, float r, float g, float b, bool visible = true) {
    Marker marker;
    marker.header = header;
    marker.ns = "ly_sensing_bounds";
    marker.id = id;
    marker.type = Marker::LINE_LIST;
    marker.action = visible ? Marker::ADD : Marker::DELETE;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.035;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = 1.0F;
    if (!visible) return marker;
    const auto vertex = [&](int bits) {
        const Vec3 xyz = output_from_map * Vec3{
            bits & 1 ? box.max.x() : box.min.x(),
            bits & 2 ? box.max.y() : box.min.y(),
            bits & 4 ? box.max.z() : box.min.z()};
        geometry_msgs::msg::Point point;
        point.x = xyz.x();
        point.y = xyz.y();
        point.z = xyz.z();
        return point;
    };
    for (int bits = 0; bits < 8; ++bits) {
        for (const int edge : {1, 2, 4}) {
            if (bits & edge) continue;
            marker.points.push_back(vertex(bits));
            marker.points.push_back(vertex(bits | edge));
        }
    }
    return marker;
}

/// 角点及竖直偏移先在建图系计算，再与边框使用同一时刻的输出变换。
Marker labelMarker(const Bounds & box, const std_msgs::msg::Header & header,
    const Eigen::Isometry3d & output_from_map, int id, const char * text, int corner,
    bool visible = true) {
    Marker marker;
    marker.header = header;
    marker.ns = "ly_sensing_bounds_labels";
    marker.id = id;
    marker.type = Marker::TEXT_VIEW_FACING;
    marker.action = visible ? Marker::ADD : Marker::DELETE;
    marker.pose.orientation.w = 1.0;
    marker.scale.z = 0.22;
    marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0F;
    marker.text = text;
    if (!visible) return marker;
    const Vec3 anchor = output_from_map * Vec3{
        corner & 1 ? box.max.x() : box.min.x(),
        corner & 2 ? box.max.y() : box.min.y(), box.max.z() + 0.2};
    marker.pose.position.x = anchor.x();
    marker.pose.position.y = anchor.y();
    marker.pose.position.z = anchor.z();
    return marker;
}

template<typename PointT>
PointCloud2 cloudMessage(const pcl::PointCloud<PointT> & points, const std_msgs::msg::Header & header) {
    PointCloud2 message;
    pcl::toROSMsg(points, message);
    message.header = header;
    return message;
}
}  // namespace

Visualization::Visualization(rclcpp::Node & node, const NodeConfig & config)
: config_{config.visualization} {
    if (!config_.enabled) return;
    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    const auto add = [&](CloudLayer layer) {
        clouds_[layer] = node.create_publisher<PointCloud2>(config_.cloud_topics[layer], qos);
    };
    add(Occupied);
    add(Inflated);
    if (config_.publish_unknown) {
        add(Unknown);
        if (config.map.unk_inflation_en) add(InflatedUnknown);
    }
    if (config.map.frontier_extraction_en) add(Frontier);
    if (config.map.esdf_en) {
        add(Esdf);
        add(EsdfNegative);
    }
    bounds_ = node.create_publisher<visualization_msgs::msg::MarkerArray>(config_.bounds_topic, qos);
}

void Visualization::publish(const LySensing & map, const Vec3 & tracking_position,
    const std_msgs::msg::Header & header, const Eigen::Isometry3d & output_from_map) {
    if (!bounds_) return;
    Bounds display{tracking_position - config_.range / 2.0, tracking_position + config_.range / 2.0};
    map.boundBoxByLocalMap(display.min, display.max);
    if ((display.min.array() >= display.max.array()).any()) return;

    const auto connected = [&](CloudLayer layer) {
        return clouds_[layer] && clouds_[layer]->get_subscription_count() > 0;
    };
    const auto publishLayer = [&](CloudLayer layer, rog_map::GridType type, bool inflated = false) {
        if (!connected(layer)) return;
        rog_map::vec_E<rog_map::Vec3f> cells;
        if (inflated) map.boxSearchInflate(display.min, display.max, type, cells);
        else map.boxSearch(display.min, display.max, type, cells);
        pcl::PointCloud<pcl::PointXYZ> points;
        points.reserve(cells.size());
        for (const auto & center : cells) {
            const Vec3 point = output_from_map * center;
            points.emplace_back(point.x(), point.y(), point.z());
        }
        clouds_[layer]->publish(cloudMessage(points, header));
    };
    publishLayer(Occupied, rog_map::OCCUPIED);
    publishLayer(Inflated, rog_map::OCCUPIED, true);
    publishLayer(Unknown, rog_map::UNKNOWN);
    publishLayer(InflatedUnknown, rog_map::UNKNOWN, true);
    publishLayer(Frontier, rog_map::FRONTIER);

    const auto * esdf = map.esdf();
    if (esdf && (connected(Esdf) || connected(EsdfNegative))) {
        auto slice = esdf->sampleSlice(display.min, display.max, tracking_position.z() + config_.esdf_slice_offset_z);
        for (auto & point : slice) {
            const Vec3 xyz = output_from_map * Vec3{point.x, point.y, point.z};
            point.x = xyz.x();
            point.y = xyz.y();
            point.z = xyz.z();
        }
        if (connected(Esdf)) {
            // 与原版可视化强度编码一致；这是 RViz 色彩值而非查询 API。
            auto positive = slice;
            for (auto & point : positive) point.intensity += 10.0F;
            clouds_[Esdf]->publish(cloudMessage(positive, header));
        }
        if (connected(EsdfNegative)) {
            auto negative = slice;
            for (auto & point : negative) point.intensity = point.intensity > 0.0F ? 10.0F : -point.intensity;
            clouds_[EsdfNegative]->publish(cloudMessage(negative, header));
        }
    }

    if (bounds_->get_subscription_count() == 0) return;
    visualization_msgs::msg::MarkerArray markers;
    const auto local = map.mapBounds();
    const auto updated = map.updateBounds();
    markers.markers.push_back(boxMarker(display, header, output_from_map, 0, 0.64F, 0.3F, 0.92F));
    markers.markers.push_back(boxMarker(local, header, output_from_map, 1, 0.95F, 0.55F, 0.1F));
    markers.markers.push_back(boxMarker(updated, header, output_from_map, 2, 0.2F, 0.85F, 0.4F));
    if (esdf) {
        Bounds box;
        esdf->getUpdatedBbox(box.min, box.max);
        markers.markers.push_back(boxMarker(box, header, output_from_map, 3,
            0.1F, 0.55F, 1.0F, esdf->hasUpdatedRegion()));
        markers.markers.push_back(labelMarker(box, header, output_from_map, 3,
            "ESDF updated region", 3, esdf->hasUpdatedRegion()));
    }
    markers.markers.push_back(labelMarker(display, header, output_from_map, 0,
        "Visualization region", 1));
    markers.markers.push_back(labelMarker(local, header, output_from_map, 1,
        "Local map window", 0));
    markers.markers.push_back(labelMarker(updated, header, output_from_map, 2,
        "Update candidate bounds", 2));
    bounds_->publish(std::move(markers));
}

}  // namespace ly_sensing::ros
