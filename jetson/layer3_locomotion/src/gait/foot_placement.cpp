#include "layer3_locomotion/gait/stance_trajectory.hpp"
#include "layer3_locomotion/gait/foot_placement.hpp"


namespace quadruped::locomotion {


Vector3f computeTouchdownPosition(const Twist2D &cmd, const GaitParams &params, const LegIndex index) {
    return computeStanceTarget(cmd, params, index, 0.0f).position;
}


} // namespace quadruped::locomotion