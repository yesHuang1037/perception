#include "terrain_cloud.hpp"

#include <sensor_msgs/msg/point_field.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>

namespace ly_sensing::ros {
namespace {
using sensor_msgs::msg::PointField;
constexpr std::uint32_t point_step = 24;
constexpr std::uint32_t ground_valid_offset = 20, step_valid_offset = 21;

PointField field(const char * name, std::uint32_t offset, std::uint8_t type) {
    PointField result;
    result.name = name;
    result.offset = offset;
    result.datatype = type;
    result.count = 1;
    return result;
}
}  // namespace

sensor_msgs::msg::PointCloud2 terrainCloud(const TerrainGrid & grid, const std_msgs::msg::Header & header) {
    sensor_msgs::msg::PointCloud2 message;
    message.header = header;
    message.width = static_cast<std::uint32_t>(grid.width);
    message.height = static_cast<std::uint32_t>(grid.height);
    message.fields = {field("x", 0, PointField::FLOAT32), field("y", 4, PointField::FLOAT32),
        field("z", 8, PointField::FLOAT32), field("slope_deg", 12, PointField::FLOAT32),
        field("step_height_m", 16, PointField::FLOAT32),
        field("ground_valid", ground_valid_offset, PointField::UINT8),
        field("step_valid", step_valid_offset, PointField::UINT8)};
    const std::uint16_t endian = 1;
    message.is_bigendian = *reinterpret_cast<const unsigned char *>(&endian) == 0;
    message.point_step = point_step;
    message.row_step = message.width * point_step;
    message.is_dense = true;
    message.data.resize(grid.cells.size() * point_step);
    for (std::size_t y = 0; y < grid.height; ++y) {
        for (std::size_t x = 0; x < grid.width; ++x) {
            const std::size_t i = y * grid.width + x;
            const auto & cell = grid.cells[i];
            const float values[]{static_cast<float>(grid.origin_x + (x + 0.5) * grid.resolution_m),
                static_cast<float>(grid.origin_y + (y + 0.5) * grid.resolution_m),
                static_cast<float>(cell.ground_z), static_cast<float>(cell.slope_deg),
                static_cast<float>(cell.step_height_m)};
            static_assert(sizeof(values) == ground_valid_offset);
            auto * p = message.data.data() + i * point_step;
            std::memcpy(p, values, sizeof(values));
            p[ground_valid_offset] = cell.ground_valid;
            p[step_valid_offset] = cell.step_valid;
            if (!cell.ground_valid || !cell.step_valid) message.is_dense = false;
        }
    }
    return message;
}

sensor_msgs::msg::PointCloud2 terrainSurfacesCloud(const std::vector<TerrainSurface> & surfaces,
    const std_msgs::msg::Header & header) {
    sensor_msgs::msg::PointCloud2 message;
    message.header = header;
    message.width = static_cast<std::uint32_t>(surfaces.size());
    message.height = 1;
    message.point_step = 56;
    message.row_step = message.width * message.point_step;
    const std::uint16_t endian = 1;
    message.is_bigendian = *reinterpret_cast<const unsigned char *>(&endian) == 0;
    message.is_dense = true;
    const char * names[]{"x", "y", "z", "normal_x", "normal_y", "normal_z", "slope_deg",
        "thickness_m", "fit_residual_m", "below_free_ratio"};
    for (std::uint32_t i = 0; i < 10; ++i) message.fields.push_back(field(names[i], i * 4, PointField::FLOAT32));
    message.fields.push_back(field("support_columns", 40, PointField::UINT32));
    message.fields.push_back(field("fit_columns", 44, PointField::UINT32));
    message.fields.push_back(field("region_id", 48, PointField::UINT32));
    message.fields.push_back(field("classification", 52, PointField::UINT8));
    message.data.resize(surfaces.size() * message.point_step);
    for (std::size_t i = 0; i < surfaces.size(); ++i) {
        const auto & s = surfaces[i];
        const float values[]{static_cast<float>(s.position.x()), static_cast<float>(s.position.y()),
            static_cast<float>(s.position.z()), static_cast<float>(s.normal.x()),
            static_cast<float>(s.normal.y()), static_cast<float>(s.normal.z()),
            static_cast<float>(s.slope_deg), static_cast<float>(s.thickness_m),
            static_cast<float>(s.fit_residual_m), static_cast<float>(s.below_free_ratio)};
        auto * p = message.data.data() + i * message.point_step;
        std::memcpy(p, values, sizeof(values));
        std::memcpy(p + 40, &s.support_columns, 4);
        std::memcpy(p + 44, &s.fit_columns, 4);
        std::memcpy(p + 48, &s.region_id, 4);
        p[52] = static_cast<std::uint8_t>(s.classification);
        if (!s.normal.allFinite() || !std::isfinite(s.below_free_ratio)) message.is_dense = false;
    }
    return message;
}

}  // namespace ly_sensing::ros
