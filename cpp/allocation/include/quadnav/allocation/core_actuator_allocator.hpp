#pragma once

#include "quadnav/common/commands.hpp"

namespace quadnav {

struct AllocationResult {
  ActuatorCommand command;  ///< Always within the vehicle's rotor speed limits.
  WrenchCommand achieved;   ///< Steady-state wrench the command produces.
  bool saturated{false};    ///< True if limits made `achieved` differ from the request.
};

/// Maps a wrench to rotor speeds. The only core component that knows rotor
/// geometry and limits, which its implementation takes at construction.
class CoreActuatorAllocator {
 public:
  virtual ~CoreActuatorAllocator() = default;

  /// Always returns a usable command: saturation is reported, not thrown.
  /// Throws InvalidInput only if the wrench is not finite.
  virtual AllocationResult allocate(const WrenchCommand& wrench) const = 0;

 protected:
  CoreActuatorAllocator() = default;
  CoreActuatorAllocator(const CoreActuatorAllocator&) = default;
  CoreActuatorAllocator& operator=(const CoreActuatorAllocator&) = default;
};

}  // namespace quadnav
