#include "terrain_conversion.hpp"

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

TerrainPoints readTerrainCloud(const PointCloud2 & message) {
    TerrainPoints cloud;
    if (message.width == 0 || message.height == 0) return cloud;
    const auto x = fieldOffset(message, "x");
    const auto y = fieldOffset(message, "y");
    const auto z = fieldOffset(message, "z");
    if (uint64_t{message.width} * message.point_step > message.row_step ||
        uint64_t{message.height} * message.row_step > message.data.size()) {
        throw std::invalid_argument("inconsistent PointCloud2 width, height, point_step, row_step or data length");
    }
    const bool swap = message.is_bigendian != hostBigEndian();
    cloud.reserve(static_cast<std::size_t>(message.width) * message.height);
    for (uint32_t row = 0; row < message.height; ++row) {
        const auto * point = message.data.data() + static_cast<std::size_t>(row) * message.row_step;
        for (uint32_t col = 0; col < message.width; ++col, point += message.point_step) {
            TerrainPosition sample{fieldValue(point + x, swap), fieldValue(point + y, swap),
                fieldValue(point + z, swap)};
            if (!sample.allFinite()) continue;
            cloud.push_back(sample);
        }
    }
    return cloud;
}

}  // namespace ly_sensing::ros
