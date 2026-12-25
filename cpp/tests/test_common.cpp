#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include "quadnav/common/version.hpp"

TEST(Version, IsSet) { EXPECT_FALSE(quadnav::version().empty()); }

// RotorPy quaternions are [x, y, z, w]. Eigen stores coefficients in that order
// but its four-scalar constructor takes w first; the bindings depend on this.
TEST(EigenConventions, QuaternionCoefficientsAreXyzw) {
  const Eigen::Quaterniond q(/*w=*/1.0, /*x=*/2.0, /*y=*/3.0, /*z=*/4.0);
  EXPECT_EQ(q.coeffs(), Eigen::Vector4d(2.0, 3.0, 4.0, 1.0));
}
