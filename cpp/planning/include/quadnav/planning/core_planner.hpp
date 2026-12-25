#pragma once

#include <Eigen/Core>
#include <string>

#include "quadnav/common/map.hpp"
#include "quadnav/common/path.hpp"

namespace quadnav {

struct PlanRequest {
  Eigen::Vector3d start{Eigen::Vector3d::Zero()};  ///< World frame, m.
  Eigen::Vector3d goal{Eigen::Vector3d::Zero()};   ///< World frame, m.
  /// Minimum distance to obstacles and map bounds, m, along the whole path.
  double clearance{0.0};
};

enum class PlanStatus {
  kSuccess,
  kStartBlocked,  ///< Start lacks the requested clearance.
  kGoalBlocked,   ///< Goal lacks the requested clearance.
  kNoPath,        ///< The search finished without finding a path.
  kLimitReached,  ///< An iteration or time limit stopped the search; a path may exist.
};

struct PlanResult {
  PlanStatus status{PlanStatus::kNoPath};
  Path path;            ///< Valid only on success; runs exactly from start to goal.
  std::string message;  ///< Detail for logs; do not branch on it.
};

/// Finds a collision-free geometric path. Tuning is given to the implementation's
/// constructor. Not const because planners may hold a random generator or caches.
class CorePlanner {
 public:
  virtual ~CorePlanner() = default;

  /// Throws InvalidInput if the map or request is malformed. Keeps no reference
  /// to its arguments.
  virtual PlanResult plan(const Map3D& map, const PlanRequest& request) = 0;

 protected:
  CorePlanner() = default;
  CorePlanner(const CorePlanner&) = default;
  CorePlanner& operator=(const CorePlanner&) = default;
};

}  // namespace quadnav
