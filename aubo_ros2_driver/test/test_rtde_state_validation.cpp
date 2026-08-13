#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "rtde_state_validation.h"

namespace
{

using aubo_driver::validateRtdeJointState;

TEST(RtdeStateValidation, AcceptsExactlySixFinitePositionsAndVelocities)
{
  const std::vector<double> position(6, 1.0);
  const std::vector<double> velocity(6, 0.0);

  const auto result = validateRtdeJointState(position, velocity);
  EXPECT_TRUE(result.position_valid);
  EXPECT_TRUE(result.velocity_valid);
  EXPECT_TRUE(result.valid());
}

TEST(RtdeStateValidation, RejectsMalformedVectorSizesIndependently)
{
  EXPECT_FALSE(
    validateRtdeJointState(
      std::vector<double>(5, 0.0),
      std::vector<double>(6, 0.0))
    .position_valid);
  EXPECT_FALSE(
    validateRtdeJointState(
      std::vector<double>(6, 0.0),
      std::vector<double>(7, 0.0))
    .velocity_valid);
}

TEST(RtdeStateValidation, RejectsNonFiniteValuesIndependently)
{
  std::vector<double> position(6, 0.0);
  std::vector<double> velocity(6, 0.0);
  position[2] = std::numeric_limits<double>::quiet_NaN();
  velocity[4] = std::numeric_limits<double>::infinity();

  const auto result = validateRtdeJointState(position, velocity);
  EXPECT_FALSE(result.position_valid);
  EXPECT_FALSE(result.velocity_valid);
  EXPECT_FALSE(result.valid());
}

}  // namespace
