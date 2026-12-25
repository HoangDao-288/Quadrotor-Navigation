#pragma once

#include <Eigen/Core>
#include <vector>

namespace quadnav {

/// Geometric path: straight segments between waypoints, with no timing.
struct Path {
  std::vector<Eigen::Vector3d> waypoints;  ///< World frame, m; first is start, last is goal.
};

/// Throws InvalidInput unless there are at least two waypoints, all finite.
void validate(const Path& path);

}  // namespace quadnav
