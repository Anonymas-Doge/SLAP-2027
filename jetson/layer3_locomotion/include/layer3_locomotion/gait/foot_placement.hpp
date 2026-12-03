#pragma once

#include "layer3_locomotion/quadruped_types.hpp"
#include "layer3_locomotion/gait/gait_params.hpp"

namespace quadruped::locomotion {


// Touchdown point P3 = stance start (s = 0)
[[nodiscard]] Vector3f computeTouchdownPosition(const Twist2D& cmd,
                                        const GaitParams& params,
                                        LegIndex index);


} // namespace quadruped::locomotion