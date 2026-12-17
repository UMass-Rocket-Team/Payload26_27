#include "rover_perception/classification.hpp"
#include "rover_perception/cloud_preprocessing.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <unordered_map>

namespace rover_perception {
void validate_classifier(const ClassifierConfig &c) {
  if (!std::isfinite(c.ground_tolerance_m) || !std::isfinite(c.traversable_height_m) ||
      c.ground_tolerance_m < 0 || c.traversable_height_m <= c.ground_tolerance_m ||
      !std::isfinite(c.support_radius_m) || c.support_radius_m <= 0 ||
      !std::isfinite(c.support_radius_m*c.support_radius_m) ||
      c.support_radius_m*c.support_radius_m == 0 || c.minimum_support < 2)
    throw std::invalid_argument("Require 0 <= ground < traversable, positive finite radius and >=2 support");
}

Category height_category(double h, const ClassifierConfig &c) {
  if (!std::isfinite(h)) return Category::Unknown;
  if (h < -c.ground_tolerance_m) return Category::Unknown;
  if (h <= c.ground_tolerance_m) return Category::Ground;
  if (h <= c.traversable_height_m) return Category::Traversable;
  return Category::Unconfirmed;
}

namespace {
using Cell = std::array<std::int64_t,3>;
struct CellHash {
  std::size_t operator()(const Cell &cell) const {
    std::size_t h = 0;
    for (auto v : cell) h ^= std::hash<std::int64_t>{}(v)+0x9e3779b9+(h<<6)+(h>>2);
    return h;
  }
};
Cell cell_for(const Eigen::Vector3d &point, double radius) {
  Cell cell;
  for (int axis=0; axis<3; ++axis) {
    const auto value = std::floor(point[axis]/radius);
    // Reserve room for neighboring cells and avoid undefined numeric casts.
    if (!std::isfinite(value) || std::abs(value) >= std::ldexp(1.,60))
      throw std::invalid_argument("Coordinates exceed support-grid capacity");
    cell[axis] = static_cast<std::int64_t>(value);
  }
  return cell;
}
}  // namespace

Classification classify(const Scan &scan, const ClassifierConfig &c, const std::string &body_frame) {
  validate_classifier(c);
  Classification out;
  out.header = scan.header;
  out.sensor_origin_body = scan.sensor_origin_body;
  if (!scan.valid) { out.reason="invalid_scan"; return out; }
  if (!scan.ground.valid || body_frame.empty() || scan.ground.header.frame_id != body_frame ||
      scan.ground.header.stamp != scan.header.stamp || scan.ground.acquisition_header != scan.header) {
    out.reason="invalid_ground_context"; return out;
  }
  try { scan.ground.signed_height(Eigen::Vector3d::Zero()); }
  catch (const std::invalid_argument &) { out.reason="invalid_ground_plane"; return out; }
  out.labels.reserve(scan.points.size());
  out.support.resize(scan.points.size(),0);
  std::vector<Eigen::Vector3d> unique;
  std::vector<std::size_t> candidate_ids;
  std::map<std::array<double,3>,std::size_t> identities;
  std::unordered_map<Cell,std::vector<std::size_t>,CellHash> grid;
  try {
    for (const auto &point : scan.points) {
      if (!point.body.allFinite()) throw std::invalid_argument("Nonfinite body point");
      const auto h = scan.ground.normal.dot(point.body)+scan.ground.offset;
      if (!std::isfinite(h)) throw std::invalid_argument("Nonfinite signed height");
      const auto label = height_category(h,c);
      out.labels.push_back(label);
      if (label == Category::Unconfirmed) {
        const std::array<double,3> key{point.body.x(),point.body.y(),point.body.z()};
        const auto inserted = identities.emplace(key,unique.size());
        const auto id = inserted.first->second;
        candidate_ids.push_back(id);
        if (inserted.second) {
          unique.push_back(point.body);
          grid[cell_for(point.body,c.support_radius_m)].push_back(id);
        }
      }
    }
    std::vector<std::size_t> counts(unique.size(),0);
    const double radius2 = c.support_radius_m*c.support_radius_m;
    for (std::size_t i=0; i<unique.size(); ++i) {
      const auto center = cell_for(unique[i],c.support_radius_m);
      for (int x=-1; x<=1; ++x) for (int y=-1; y<=1; ++y) for (int z=-1; z<=1; ++z) {
        const auto found = grid.find({center[0]+x,center[1]+y,center[2]+z});
        if (found == grid.end()) continue;
        for (const auto j : found->second)
          if ((unique[i]-unique[j]).squaredNorm() <= radius2) ++counts[i];
      }
    }
    std::size_t candidate=0;
    for (std::size_t i=0; i<out.labels.size(); ++i) {
      auto &label = out.labels[i];
      if (label == Category::Unconfirmed) {
        out.support[i] = counts[candidate_ids[candidate++]];
        if (out.support[i] >= c.minimum_support) label = Category::Obstacle;
      }
      switch (label) {
        case Category::Unknown: ++out.unknown; break;
        case Category::Ground: ++out.ground; break;
        case Category::Traversable: ++out.traversable; break;
        case Category::Unconfirmed: ++out.unconfirmed; break;
        case Category::Obstacle: ++out.obstacles; break;
      }
    }
    out.candidates = candidate_ids.size();
    out.unique_candidates = unique.size();
    out.valid = true;
    out.reason = scan.points.empty() ? "valid_no_retained_points" : "ok";
  } catch (const std::invalid_argument &) {
    out.labels.clear(); out.support.clear();
    out.reason="invalid_classification_geometry";
  }
  return out;
}

sensor_msgs::msg::PointCloud2 classified_cloud(const sensor_msgs::msg::PointCloud2 &raw,
  const Scan &scan, const Classification &result, Category category) {
  if (!scan.valid || !result.valid || result.labels.size() != scan.points.size() ||
      result.header != scan.header || raw.header != scan.header)
    throw std::invalid_argument("Cannot publish an invalid/mismatched classification");
  Scan subset;
  subset.valid = true;
  subset.header = scan.header;
  for (std::size_t i=0; i<scan.points.size(); ++i)
    if (result.labels[i] == category) subset.points.push_back(scan.points[i]);
  return filtered_cloud(raw,subset);
}
}  // namespace rover_perception
