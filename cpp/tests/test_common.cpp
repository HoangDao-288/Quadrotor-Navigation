#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <limits>

#include "quadnav/common/commands.hpp"
#include "quadnav/common/errors.hpp"
#include "quadnav/common/map.hpp"
#include "quadnav/common/path.hpp"
#include "quadnav/common/trajectory_point.hpp"
#include "quadnav/common/vehicle_parameters.hpp"
#include "quadnav/common/vehicle_state.hpp"
#include "quadnav/common/version.hpp"

namespace quadnav {
namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

TEST(Version, IsSet) { EXPECT_FALSE(version().empty()); }

// RotorPy quaternions are [x, y, z, w]. Eigen stores coefficients in that order
// but its four-scalar constructor takes w first; the bindings depend on this.
TEST(EigenConventions, QuaternionCoefficientsAreXyzw) {
  const Eigen::Quaterniond q(/*w=*/1.0, /*x=*/2.0, /*y=*/3.0, /*z=*/4.0);
  EXPECT_EQ(q.coeffs(), Eigen::Vector4d(2.0, 3.0, 4.0, 1.0));
}

TEST(VehicleStateValidation, RejectsNonFiniteAndNonUnitValues) {
  EXPECT_NO_THROW(validate(VehicleState{}));
  VehicleState state;
  state.velocity.y() = kInf;
  EXPECT_THROW(validate(state), InvalidInput);
  state = {};
  state.attitude.coeffs() *= 1.01;
  EXPECT_THROW(validate(state), InvalidInput);
  state.attitude.w() = kNan;
  EXPECT_THROW(validate(state), InvalidInput);
}

TEST(MapValidation, RejectsMalformedBoxes) {
  Map3D map;
  EXPECT_THROW(validate(map), InvalidInput);  // no volume
  map.bounds.max = {1.0, 1.0, 1.0};
  EXPECT_NO_THROW(validate(map));
  map.obstacles.push_back({{{0.5, 0.5, 0.5}, {0.4, 0.6, 0.6}}});
  EXPECT_THROW(validate(map), InvalidInput);
  map.obstacles[0].box.max.x() = kNan;
  EXPECT_THROW(validate(map), InvalidInput);
}

TEST(PathValidation, NeedsTwoFiniteWaypoints) {
  Path path{{{0.0, 0.0, 0.0}}};
  EXPECT_THROW(validate(path), InvalidInput);
  path.waypoints.emplace_back(1.0, 0.0, 0.0);
  EXPECT_NO_THROW(validate(path));
  path.waypoints[1].z() = kNan;
  EXPECT_THROW(validate(path), InvalidInput);
}

TEST(TrajectoryPointValidation, RejectsNonFiniteValues) {
  EXPECT_NO_THROW(validate(TrajectoryPoint{}));
  TrajectoryPoint point;
  point.yaw_rate = kNan;
  EXPECT_THROW(validate(point), InvalidInput);
  point = {};
  point.snap.x() = kInf;
  EXPECT_THROW(validate(point), InvalidInput);
}

TEST(CommandValidation, RejectsNonFiniteAndNegativeSpeeds) {
  EXPECT_THROW(validate(WrenchCommand{kNan, Eigen::Vector3d::Zero()}), InvalidInput);
  EXPECT_NO_THROW(validate(ActuatorCommand{}));
  EXPECT_THROW(validate(ActuatorCommand{{1.0, 1.0, -1.0, 1.0}}), InvalidInput);
  EXPECT_THROW(validate(ActuatorCommand{{1.0, 1.0, kInf, 1.0}}), InvalidInput);
}

class VehicleParametersValidation : public ::testing::Test {
 protected:
  VehicleParametersValidation() {
    p.mass = 0.03;
    p.inertia = Eigen::Vector3d(1.43e-5, 1.43e-5, 2.89e-5).asDiagonal();
    p.thrust_coefficient = 2.3e-8;
    p.torque_coefficient = 7.8e-10;
    p.max_rotor_speed = 2500.0;
  }
  VehicleParameters p;
};

TEST_F(VehicleParametersValidation, AcceptsCrazyflieScaleValues) { EXPECT_NO_THROW(validate(p)); }

TEST_F(VehicleParametersValidation, RejectsUnsetParameters) {
  EXPECT_THROW(validate(VehicleParameters{}), InvalidInput);
}

TEST_F(VehicleParametersValidation, RejectsBadInertia) {
  p.inertia(0, 1) = 1e-6;  // not symmetric
  EXPECT_THROW(validate(p), InvalidInput);
  p.inertia(1, 0) = 1e-6;
  EXPECT_NO_THROW(validate(p));
  p.inertia(2, 2) = -1e-5;  // not positive definite
  EXPECT_THROW(validate(p), InvalidInput);
}

TEST_F(VehicleParametersValidation, RejectsBadRotorData) {
  p.rotors[2].yaw_torque_sign = 0;
  EXPECT_THROW(validate(p), InvalidInput);
  p.rotors[2].yaw_torque_sign = -1;
  p.min_rotor_speed = p.max_rotor_speed;
  EXPECT_THROW(validate(p), InvalidInput);
}

}  // namespace
}  // namespace quadnav
