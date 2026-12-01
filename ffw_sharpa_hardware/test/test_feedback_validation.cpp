#include "ffw_sharpa_hardware/feedback_validation.hpp"
#include <limits>
#include <vector>

int main()
{
  using ffw_sharpa_hardware::valid_joint_positions;
  for (std::size_t count = 0; count <= 23; ++count) {
    if (valid_joint_positions(std::vector<float>(count, 0.1f), 22) != (count == 22)) {
      return 1;
    }
  }
  for (float invalid : {std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()})
  {
    for (std::size_t joint = 0; joint < 22; ++joint) {
      std::vector<float> angles(22, 0.1f);
      angles[joint] = invalid;
      if (valid_joint_positions(angles, 22)) {return 2;}
    }
  }
  return 0;
}
