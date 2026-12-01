#include <stdexcept>

#include "layer3_locomotion/gait/gait_params.hpp"

namespace quadruped::locomotion {


void validateGaitParams(const GaitParams& params) {

    if (params.period <= 0) { throw std::invalid_argument("Period must be positive"); }
    if (params.dutyFactor <= 0 || params.dutyFactor >= 1) {
        throw std::invalid_argument("Duty factor must be between 0 and 1");
    }
    if (params.stepHeight <= 0) { throw std::invalid_argument("Step height must be positive"); }
    if (params.maxVx <= 0) { throw std::invalid_argument("Max Vx must be positive"); }
    if (params.maxVy <= 0) { throw std::invalid_argument("Max Vy must be positive"); }
    if (params.maxOmegaZ <= 0) { throw std::invalid_argument("Max Omega Z must be positive"); }
    if (params.maxLinearAccel <= 0) { throw std::invalid_argument("Max Linear Accel must be positive"); }
    if (params.maxAngularAccel <= 0) { throw std::invalid_argument("Max Angular Accel must be positive"); }


    for (size_t i = 0; i < NUM_LEGS; ++i) {
        if (params.offsets[i] < 0 || params.offsets[i] >= 1) {
            throw std::invalid_argument("Offset must be between 0 and 1");
        }
    }
}


} // namespace quadruped::locomotion