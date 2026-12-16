#include "rover_perception/cloud_preprocessing.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <set>
#include <stdexcept>

namespace rover_perception {
std::string validate_cloud(const sensor_msgs::msg::PointCloud2 &c, Layout &layout) {
  layout = {};
  if (c.height == 0 || c.point_step == 0) return "invalid_dimensions";
  const auto row_bytes = std::uint64_t(c.width)*c.point_step;
  const auto total_bytes = std::uint64_t(c.row_step)*c.height;
  if (c.row_step < row_bytes || total_bytes != c.data.size()) return "invalid_payload_or_stride";
  const auto count = std::uint64_t(c.width)*c.height;
  if (count > std::numeric_limits<std::size_t>::max()) return "dimensions_overflow";
  layout.count = static_cast<std::size_t>(count);
  std::set<std::string> names;
  std::array<bool, 3> found{};
  for (const auto &f : c.fields) {
    if (!names.insert(f.name).second) return "duplicate_fields";
    std::size_t size = 0;
    using F = sensor_msgs::msg::PointField;
    switch (f.datatype) {
      case F::INT8: case F::UINT8: size = 1; break;
      case F::INT16: case F::UINT16: size = 2; break;
      case F::INT32: case F::UINT32: case F::FLOAT32: size = 4; break;
      case F::FLOAT64: size = 8; break;
      default: return "unsupported_field_type";
    }
    if (f.count == 0 || std::uint64_t(f.offset)+std::uint64_t(f.count)*size > c.point_step)
      return "invalid_field_extent";
    for (std::size_t i = 0; i < 3; ++i) {
      if (f.name != std::array<std::string, 3>{"x", "y", "z"}[i]) continue;
      if (f.datatype != F::FLOAT32 || f.count != 1) return "unsupported_xyz";
      layout.xyz[i] = f.offset;
      found[i] = true;
    }
  }
  if (!std::all_of(found.begin(), found.end(), [](bool b) { return b; })) return "missing_xyz";
  // XYZ byte ranges must be disjoint. Extra attributes may have arbitrary padding.
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = i+1; j < 3; ++j)
      if (layout.xyz[i] < layout.xyz[j]+4 && layout.xyz[j] < layout.xyz[i]+4)
        return "overlapping_xyz";
  return "";
}

static double coordinate(const std::uint8_t *data, bool big_endian) {
  std::uint32_t bits = 0;
  for (unsigned i = 0; i < 4; ++i)
    bits |= std::uint32_t(data[i]) << (8*(big_endian ? 3-i : i));
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

Scan preprocess(const sensor_msgs::msg::PointCloud2 &c,
                const Eigen::Isometry3d &body_from_sensor,
                const std::vector<ResolvedVolume> &volumes,
                double minimum, double maximum, double padding) {
  if (!std::isfinite(minimum) || !std::isfinite(maximum) || minimum <= 0 || maximum <= minimum ||
      !std::isfinite(padding) || padding < 0 || !body_from_sensor.matrix().allFinite())
    throw std::invalid_argument("Invalid preprocessing configuration/transform");
  Scan scan;
  scan.header = c.header;
  scan.sensor_origin_body = body_from_sensor.translation();
  Layout layout;
  scan.reason = validate_cloud(c, layout);
  if (!scan.reason.empty()) return scan;
  scan.counts.input = layout.count;
  if (layout.count == 0) { scan.reason = "empty_raw"; return scan; }
  scan.points.reserve(layout.count);
  std::size_t usable = 0;
  for (std::size_t index = 0; index < layout.count; ++index) {
    const auto offset = (index/c.width)*c.row_step + (index%c.width)*c.point_step;
    Eigen::Vector3d p;
    for (std::size_t i = 0; i < 3; ++i)
      p[i] = coordinate(c.data.data()+offset+layout.xyz[i], c.is_bigendian);
    if (!p.allFinite()) { ++scan.counts.nonfinite; continue; }
    const auto range = p.norm();
    if (range < minimum) { ++scan.counts.below_min; continue; }
    if (range > maximum) { ++scan.counts.above_max; continue; }
    ++usable;
    const Eigen::Vector3d body = body_from_sensor*p;
    if (inside_rover(body, volumes, padding)) { ++scan.counts.self; continue; }
    scan.points.push_back({p, body, index});
  }
  scan.counts.retained = scan.points.size();
  scan.valid = usable > 0;
  scan.reason = scan.valid ? (scan.points.empty() ? "valid_self_only" : "ok") : "no_valid_returns";
  return scan;
}

sensor_msgs::msg::PointCloud2 filtered_cloud(const sensor_msgs::msg::PointCloud2 &raw,
                                           const Scan &scan) {
  if (!scan.valid) throw std::invalid_argument("Cannot publish an invalid scan as observations");
  if (raw.point_step == 0 || scan.points.size() > std::numeric_limits<std::uint32_t>::max()/raw.point_step)
    throw std::overflow_error("Filtered cloud exceeds PointCloud2 row capacity");
  sensor_msgs::msg::PointCloud2 output;
  output.header = scan.header;
  output.fields = raw.fields;
  output.is_bigendian = raw.is_bigendian;
  output.point_step = raw.point_step;
  output.height = 1;
  output.width = static_cast<std::uint32_t>(scan.points.size());
  output.row_step = output.width*output.point_step;
  output.is_dense = true;
  output.data.reserve(output.row_step);
  for (const auto &p : scan.points) {
    const auto offset = (p.source_index/raw.width)*raw.row_step+(p.source_index%raw.width)*raw.point_step;
    output.data.insert(output.data.end(), raw.data.begin()+offset, raw.data.begin()+offset+raw.point_step);
  }
  return output;
}
}  // namespace rover_perception
