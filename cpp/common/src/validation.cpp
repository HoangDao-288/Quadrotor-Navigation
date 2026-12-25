#include <Eigen/Cholesky>
#include <cmath>
#include <cstdlib>
#include <string>

#include "quadnav/common/commands.hpp"
#include "quadnav/common/errors.hpp"
#include "quadnav/common/map.hpp"
#include "quadnav/common/path.hpp"
#include "quadnav/common/trajectory_point.hpp"
#include "quadnav/common/vehicle_parameters.hpp"
#include "quadnav/common/vehicle_state.hpp"

namespace quadnav {
namespace {

constexpr double kUnitNormTolerance = 1e-6;
constexpr double kSymmetryTolerance = 1e-9;

void require(bool condition, const char* message) {
  if (!condition) throw InvalidInput(message);
}

void validate_box(const Box3D& box, const std::string& name) {
  if (!box.min.allFinite() || !box.max.allFinite()) throw InvalidInput(name + " is not finite");
  if ((box.min.array() > box.max.array()).any()) throw InvalidInput(name + " has min > max");
}

}  // namespace

void validate(const VehicleState& state) {
  require(state.position.allFinite(), "VehicleState.position is not finite");
  require(state.velocity.allFinite(), "VehicleState.velocity is not finite");
  require(state.angular_velocity.allFinite(), "VehicleState.angular_velocity is not finite");
  // Written so that a NaN norm also fails.
  require(std::abs(state.attitude.norm() - 1.0) <= kUnitNormTolerance,
          "VehicleState.attitude is not a unit quaternion");
}

void validate(const Map3D& map) {
  validate_box(map.bounds, "Map3D.bounds");
  require((map.bounds.min.array() < map.bounds.max.array()).all(), "Map3D.bounds has no volume");
  for (std::size_t i = 0; i < map.obstacles.size(); ++i) {
    validate_box(map.obstacles[i].box, "Map3D.obstacles[" + std::to_string(i) + "]");
  }
}

void validate(const Path& path) {
  require(path.waypoints.size() >= 2, "Path needs at least two waypoints");
  for (const auto& waypoint : path.waypoints) {
    require(waypoint.allFinite(), "Path has a waypoint that is not finite");
  }
}

void validate(const TrajectoryPoint& p) {
  require(p.position.allFinite() && p.velocity.allFinite() && p.acceleration.allFinite() &&
              p.jerk.allFinite() && p.snap.allFinite(),
          "TrajectoryPoint has a vector that is not finite");
  require(std::isfinite(p.yaw) && std::isfinite(p.yaw_rate) && std::isfinite(p.yaw_acceleration),
          "TrajectoryPoint has a yaw value that is not finite");
}

void validate(const VehicleParameters& p) {
  const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
  require(positive(p.mass), "VehicleParameters.mass must be positive");
  require(positive(p.gravity), "VehicleParameters.gravity must be positive");
  require(positive(p.thrust_coefficient), "VehicleParameters.thrust_coefficient must be positive");
  require(positive(p.torque_coefficient), "VehicleParameters.torque_coefficient must be positive");
  require(std::isfinite(p.motor_time_constant) && p.motor_time_constant >= 0.0,
          "VehicleParameters.motor_time_constant must not be negative");
  require(std::isfinite(p.min_rotor_speed) && p.min_rotor_speed >= 0.0 &&
              std::isfinite(p.max_rotor_speed) && p.max_rotor_speed > p.min_rotor_speed,
          "VehicleParameters needs 0 <= min_rotor_speed < max_rotor_speed");
  require(p.inertia.allFinite() && p.inertia.isApprox(p.inertia.transpose(), kSymmetryTolerance) &&
              p.inertia.llt().info() == Eigen::Success,
          "VehicleParameters.inertia must be symmetric positive definite");
  for (const auto& rotor : p.rotors) {
    require(rotor.position.allFinite(), "VehicleParameters has a rotor position that is not finite");
    require(std::abs(rotor.yaw_torque_sign) == 1,
            "VehicleParameters has a rotor yaw_torque_sign that is not +1 or -1");
  }
}

void validate(const WrenchCommand& command) {
  require(std::isfinite(command.collective_thrust) && command.moment.allFinite(),
          "WrenchCommand is not finite");
}

void validate(const ActuatorCommand& command) {
  require(command.rotor_speeds.allFinite() && (command.rotor_speeds.array() >= 0.0).all(),
          "ActuatorCommand rotor speeds must be finite and non-negative");
}

}  // namespace quadnav
