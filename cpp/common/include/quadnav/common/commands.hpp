#pragma once

#include <Eigen/Core>

namespace quadnav {

/// Force and moment requested from the rotors.
struct WrenchCommand {
  double collective_thrust{0.0};                    ///< Along body +z, N.
  Eigen::Vector3d moment{Eigen::Vector3d::Zero()};  ///< Body frame, N m.
};

/// Rotor speeds, rad/s, in the order of VehicleParameters::rotors.
struct ActuatorCommand {
  Eigen::Vector4d rotor_speeds{Eigen::Vector4d::Zero()};
};

/// Both throw InvalidInput unless every value is finite; rotor speeds must also
/// be non-negative.
void validate(const WrenchCommand& command);
void validate(const ActuatorCommand& command);

}  // namespace quadnav
