#pragma once

#include <Eigen/Core>
#include <memory>
#include <string>

#include "quadnav/common/map.hpp"
#include "quadnav/common/path.hpp"
#include "quadnav/trajectory/core_trajectory.hpp"

namespace quadnav {

struct TrajectoryRequest {
  Path path;
  Eigen::Vector3d initial_velocity{Eigen::Vector3d::Zero()};      ///< World frame, m/s.
  Eigen::Vector3d initial_acceleration{Eigen::Vector3d::Zero()};  ///< World frame, m/s^2.
  double max_speed{0.0};         ///< Limit on the velocity norm, m/s; must be positive.
  double max_acceleration{0.0};  ///< Limit on the acceleration norm, m/s^2; must be positive.
  double clearance{0.0};         ///< Minimum distance to obstacles and map bounds, m.
};

enum class TrajectoryStatus {
  kSuccess,
  kInfeasible,       ///< The limits or boundary conditions cannot be met.
  kCollision,        ///< No trajectory was found that keeps the clearance.
  kNumericalFailure  ///< The solver failed.
};

struct TrajectoryResult {
  TrajectoryStatus status{TrajectoryStatus::kNumericalFailure};
  std::unique_ptr<const CoreTrajectory> trajectory;  ///< Non-null exactly on success.
  std::string message;                               ///< Detail for logs; do not branch on it.
};

/// Turns a geometric path into a trajectory that starts at the first waypoint
/// and comes to rest at the last.
class CoreTrajectoryGenerator {
 public:
  virtual ~CoreTrajectoryGenerator() = default;

  /// The map is needed because smoothing can leave a collision-free path.
  /// Throws InvalidInput if the map or request is malformed. The returned
  /// trajectory refers to neither the arguments nor the generator.
  virtual TrajectoryResult generate(const Map3D& map, const TrajectoryRequest& request) = 0;

 protected:
  CoreTrajectoryGenerator() = default;
  CoreTrajectoryGenerator(const CoreTrajectoryGenerator&) = default;
  CoreTrajectoryGenerator& operator=(const CoreTrajectoryGenerator&) = default;
};

}  // namespace quadnav
