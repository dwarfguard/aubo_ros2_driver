#ifndef AUBO_DRIVER_RTDE_STATE_VALIDATION_H
#define AUBO_DRIVER_RTDE_STATE_VALIDATION_H

#include <algorithm>
#include <cmath>
#include <vector>

namespace aubo_driver {

  struct RtdeJointStateValidation
  {
    bool position_valid {false};
    bool velocity_valid {false};

    bool valid() const {return position_valid && velocity_valid;}
  };

  inline RtdeJointStateValidation validateRtdeJointState(
    const std::vector < double > & position, const std::vector < double > & velocity)
  {
    const auto six_finite = [] (const std::vector < double > &values) {
      return values.size() == 6 &&
             std::all_of(
        values.begin(), values.end(), [] (double value) {
        return std::isfinite(value);
      });
    };
    return {six_finite(position), six_finite(velocity)};
  }

}  // namespace aubo_driver

#endif  // AUBO_DRIVER_RTDE_STATE_VALIDATION_H
