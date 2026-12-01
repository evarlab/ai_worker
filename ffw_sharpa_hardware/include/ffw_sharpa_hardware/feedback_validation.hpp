#ifndef FFW_SHARPA_HARDWARE__FEEDBACK_VALIDATION_HPP_
#define FFW_SHARPA_HARDWARE__FEEDBACK_VALIDATION_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace ffw_sharpa_hardware
{
inline bool valid_joint_positions(const std::vector<float> & angles, std::size_t expected)
{
  return angles.size() == expected &&
         std::all_of(angles.begin(), angles.end(), [](float value) {return std::isfinite(value);});
}
}  // namespace ffw_sharpa_hardware
#endif
