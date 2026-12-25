#pragma once

#include <Eigen/Core>
#include <array>

namespace quadnav {

struct Rotor {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< From centre of mass, body frame, m.
  /// Sign (+1 or -1) of the reaction torque on the body about body +z.
  int yaw_torque_sign{1};
};

/// Quadrotor model. Rotor order is the vehicle's own order and is the same in
/// ActuatorCommand; it differs between vehicles, so never assume a layout.
struct VehicleParameters {
  double mass{0.0};                                       ///< kg
  Eigen::Matrix3d inertia{Eigen::Matrix3d::Zero()};       ///< About centre of mass, body frame, kg m^2
  std::array<Rotor, 4> rotors{};
  double thrust_coefficient{0.0};   ///< Rotor thrust = coefficient * speed^2, N/(rad/s)^2
  double torque_coefficient{0.0};   ///< Rotor torque = coefficient * speed^2, N m/(rad/s)^2
  double min_rotor_speed{0.0};      ///< rad/s
  double max_rotor_speed{0.0};      ///< rad/s
  double motor_time_constant{0.0};  ///< First-order lag, s; 0 means instantaneous
  double gravity{9.81};             ///< Magnitude, m/s^2, acting along world -z
};

/// Throws InvalidInput unless the values are finite and physically meaningful,
/// including a symmetric positive definite inertia.
void validate(const VehicleParameters& parameters);

}  // namespace quadnav
