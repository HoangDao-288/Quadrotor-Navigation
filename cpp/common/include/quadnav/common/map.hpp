#pragma once

#include <Eigen/Core>
#include <vector>

namespace quadnav {

/// Axis-aligned box in the world frame, m.
struct Box3D {
  Eigen::Vector3d min{Eigen::Vector3d::Zero()};
  Eigen::Vector3d max{Eigen::Vector3d::Zero()};
};

struct Obstacle3D {
  Box3D box;
};

/// Known static world. Space outside `bounds` counts as occupied. Obstacles may
/// overlap each other and extend past the bounds.
struct Map3D {
  Box3D bounds;
  std::vector<Obstacle3D> obstacles;
};

/// Throws InvalidInput unless every box is finite with min <= max on each axis,
/// and the bounds have a positive volume.
void validate(const Map3D& map);

}  // namespace quadnav
