#pragma once

#include "quadnav/common/commands.hpp"
#include "quadnav/common/trajectory_point.hpp"
#include "quadnav/common/vehicle_state.hpp"

namespace quadnav {

/// Computes the wrench that tracks a reference. Knows nothing about rotors.
/// May hold state such as integrators, so use one instance per vehicle.
class CoreController {
 public:
  virtual ~CoreController() = default;

  /// Clears internal state. Call before each run.
  virtual void reset() = 0;

  /// `time` is in seconds and strictly increases between calls after reset().
  /// The wrench is not limited to what the rotors can produce.
  /// Throws InvalidInput if an input is malformed or time does not increase.
  virtual WrenchCommand update(double time, const VehicleState& state,
                               const TrajectoryPoint& reference) = 0;

 protected:
  CoreController() = default;
  CoreController(const CoreController&) = default;
  CoreController& operator=(const CoreController&) = default;
};

}  // namespace quadnav
