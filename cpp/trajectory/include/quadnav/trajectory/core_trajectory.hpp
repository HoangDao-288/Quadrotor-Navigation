#pragma once

#include "quadnav/common/trajectory_point.hpp"

namespace quadnav {

/// Immutable time-parameterised trajectory that owns all of its data.
class CoreTrajectory {
 public:
  virtual ~CoreTrajectory() = default;
  CoreTrajectory(const CoreTrajectory&) = delete;
  CoreTrajectory& operator=(const CoreTrajectory&) = delete;

  /// Finite and non-negative, s.
  virtual double duration() const = 0;

  /// Reference at `time` seconds after the trajectory starts. Defined for all
  /// times: before 0 it returns the point at 0; from duration() onwards,
  /// including +infinity, it returns the final position and yaw at rest.
  /// Throws InvalidInput for NaN.
  virtual TrajectoryPoint sample(double time) const = 0;

 protected:
  CoreTrajectory() = default;
};

}  // namespace quadnav
