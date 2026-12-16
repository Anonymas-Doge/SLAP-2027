#pragma once

#include <array>

#include "layer3_locomotion/gait/phase_clock.hpp"
#include "layer3_locomotion/quadruped_types.hpp"
#include "layer3_locomotion/gait/gait_params.hpp"

namespace quadruped::locomotion {


enum class GaitStatus {
    STANDING,
    WALKING
};


struct LegState {
    Vector3f p0;
    Vector3f lastPosition;
    bool holding = false; // Stopping: skip this swing and stay planted until the leg's next stance
};


class GaitGenerator {

public:

    explicit GaitGenerator(const GaitParams &params);
    [[nodiscard]] FootTargetsArray update(float deltaT, const Twist2D& cmd);
    [[nodiscard]] GaitStatus getStatus() const;
    void reset(); // Resets clock, filteredCmd, legStatus, and GaitStatus


private:
    GaitParams params;
    PhaseClock clock;
    Twist2D filteredCmd;
    std::array<LegState, NUM_LEGS> legMem;
    GaitStatus status = GaitStatus::STANDING;
};




} // namespace quadruped::locomotion