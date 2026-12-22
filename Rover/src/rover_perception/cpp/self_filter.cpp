#include "rover_perception/self_filter.hpp"
#include <cmath>
#include <stdexcept>

namespace rover_perception {
void validate_volume(const Volume &v) {
  const auto &r = v.link_from_volume.linear();
  if (v.frame.empty() || !v.dimensions.allFinite() ||
      !v.link_from_volume.matrix().allFinite() ||
      !(r.transpose()*r).isApprox(Eigen::Matrix3d::Identity(), 1e-9) ||
      std::abs(r.determinant()-1) > 1e-9)
    throw std::invalid_argument("Invalid model volume frame or transform");
  const auto &d = v.dimensions;
  const bool positive = v.shape == Shape::Box ? (d.array() > 0).all() :
    (v.shape == Shape::Cylinder ? d.x() > 0 && d.y() > 0 && d.z() == 0 :
     d.x() > 0 && d.y() == 0 && d.z() == 0);
  if (!positive) throw std::invalid_argument("Invalid model volume dimensions");
}

bool inside_rover(const Eigen::Vector3d &body, const std::vector<ResolvedVolume> &volumes,
                  double padding) {
  for (const auto &v : volumes) {
    const Eigen::Vector3d p = v.volume_from_body * body;
    const auto &d = v.volume.dimensions;
    if (v.volume.shape == Shape::Box) {
      if ((p.cwiseAbs().array() <= (d.array()/2 + padding)).all()) return true;
    } else if (v.volume.shape == Shape::Cylinder) {
      if (std::hypot(p.x(), p.y()) <= d.x()+padding &&
          std::abs(p.z()) <= d.y()/2+padding) return true;
    } else if (p.norm() <= d.x()+padding) return true;
  }
  return false;
}
}  // namespace rover_perception
