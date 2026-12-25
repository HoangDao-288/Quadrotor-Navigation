#pragma once

#include <Eigen/Core>

namespace quadnav {

/// Reference at one instant: the quadrotor's flat outputs and their derivatives.
/// Vectors are in the world frame.
struct TrajectoryPoint {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};      ///< m
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};      ///< m/s
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};  ///< m/s^2, excluding gravity
  Eigen::Vector3d jerk{Eigen::Vector3d::Zero()};          ///< m/s^3
  Eigen::Vector3d snap{Eigen::Vector3d::Zero()};          ///< m/s^4
  double yaw{0.0};               ///< rad, about world z; continuous, not wrapped to [-pi, pi]
  double yaw_rate{0.0};          ///< rad/s
  double yaw_acceleration{0.0};  ///< rad/s^2
};

/// Throws InvalidInput unless every value is finite.
void validate(const TrajectoryPoint& point);

}  // namespace quadnav
