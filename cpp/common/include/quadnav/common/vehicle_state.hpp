#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace quadnav {

/// Rigid-body state. World frame is z-up; body frame is x-forward, y-left, z-up.
struct VehicleState {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};             ///< World frame, m.
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};             ///< World frame, m/s.
  Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};   ///< Unit, rotates body to world.
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};     ///< Body frame, rad/s.
};

/// Throws InvalidInput unless every value is finite and the attitude is a unit quaternion.
void validate(const VehicleState& state);

}  // namespace quadnav
