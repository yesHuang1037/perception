#include "cloud_conversion.hpp"

#include <sensor_msgs/msg/point_field.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace ly_sensing::ros {
namespace {
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

std::size_t fieldOffset(const PointCloud2 & cloud, const std::string & name) {
    const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
        [&](const auto & f) { return f.name == name; });
    if (field == cloud.fields.end() || field->datatype != PointField::FLOAT32 || field->count != 1 ||
        cloud.point_step < sizeof(float) || field->offset > cloud.point_step - sizeof(float)) {
        throw std::invalid_argument("expected a valid float32 field named '" + name + "'");
    }
    return field->offset;
}

bool hostBigEndian() {
    const uint16_t value = 1;
    return *reinterpret_cast<const uint8_t *>(&value) == 0;
}

float fieldValue(const uint8_t * bytes, bool swap_bytes) {
    static_assert(sizeof(float) == 4);
    float result;
    if (!swap_bytes) {
        std::memcpy(&result, bytes, sizeof(result));
    } else {
        std::array<uint8_t, sizeof(float)> reversed;
        std::reverse_copy(bytes, bytes + sizeof(float), reversed.begin());
        std::memcpy(&result, reversed.data(), sizeof(result));
    }
    return result;
}
}  // namespace

PointCloud readCloud(const PointCloud2 & message, bool require_intensity) {
    PointCloud cloud;
    if (message.width == 0 || message.height == 0) return cloud;
    const auto x = fieldOffset(message, "x");
    const auto y = fieldOffset(message, "y");
    const auto z = fieldOffset(message, "z");
    const auto intensity = require_intensity ? fieldOffset(message, "intensity") : 0;
    if (uint64_t{message.width} * message.point_step > message.row_step ||
        uint64_t{message.height} * message.row_step > message.data.size()) {
        throw std::invalid_argument("inconsistent PointCloud2 width, height, point_step, row_step or data length");
    }
    const bool swap = message.is_bigendian != hostBigEndian();
    cloud.reserve(static_cast<std::size_t>(message.width) * message.height);
    for (uint32_t row = 0; row < message.height; ++row) {
        const auto * point = message.data.data() + static_cast<std::size_t>(row) * message.row_step;
        for (uint32_t col = 0; col < message.width; ++col, point += message.point_step) {
            rog_map::PclPoint sample{};
            sample.x = fieldValue(point + x, swap);
            sample.y = fieldValue(point + y, swap);
            sample.z = fieldValue(point + z, swap);
            if (!(std::isfinite(sample.x) && std::isfinite(sample.y) && std::isfinite(sample.z))) continue;
            if (require_intensity) {
                sample.intensity = fieldValue(point + intensity, swap);
                if (!std::isfinite(sample.intensity)) continue;
            }
            cloud.push_back(sample);
        }
    }
    cloud.is_dense = true;
    return cloud;
}

void transformCloud(PointCloud & cloud, const Eigen::Isometry3d & target_from_cloud) {
    auto out = cloud.begin();
    for (auto p = cloud.begin(); p != cloud.end(); ++p) {
        const Vec3 pt = target_from_cloud * Vec3{p->x, p->y, p->z};
        if (!pt.allFinite() || pt.cwiseAbs().maxCoeff() > std::numeric_limits<float>::max()) continue;
        if (out != p) *out = *p;
        out->x = static_cast<float>(pt.x());
        out->y = static_cast<float>(pt.y());
        out->z = static_cast<float>(pt.z());
        ++out;
    }
    if (out != cloud.end()) cloud.erase(out, cloud.end());
}

}  // namespace ly_sensing::ros
