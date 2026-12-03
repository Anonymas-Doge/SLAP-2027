#include <algorithm>
#include <cmath>

#include "layer3_locomotion/gait/gait_generator.hpp"

#include "layer3_locomotion/gait/foot_placement.hpp"
#include "layer3_locomotion/gait/stance_trajectory.hpp"
#include "layer3_locomotion/gait/swing_trajectory.hpp"


namespace quadruped::locomotion {


// Commands with every axis inside this band count as "stopped"
static constexpr float kStandDeadband = 1e-3f;


// Limits each axis of the command to the configured max speeds
static Twist2D clampCommand(const GaitParams& params, const Twist2D& cmd) {
    return {std::clamp(cmd.vx, -params.maxVx, +params.maxVx),
            std::clamp(cmd.vy, -params.maxVy, +params.maxVy),
            std::clamp(cmd.omega_z, -params.maxOmegaZ, +params.maxOmegaZ)};
}


// Moves filteredCmd toward target, each axis limited by the max acceleration
static void filterCommand(const GaitParams& params, const Twist2D& target, Twist2D& filteredCmd, const float deltaT) {
    filteredCmd.vx += std::clamp(target.vx-filteredCmd.vx, -params.maxLinearAccel*deltaT, +params.maxLinearAccel*deltaT);
    filteredCmd.vy += std::clamp(target.vy-filteredCmd.vy, -params.maxLinearAccel*deltaT, +params.maxLinearAccel*deltaT);
    filteredCmd.omega_z += std::clamp(target.omega_z-filteredCmd.omega_z, -params.maxAngularAccel*deltaT, +params.maxAngularAccel*deltaT);
}


// True if any axis is outside the deadband (magnitude, so negative velocities count)
static bool isMoving(const Twist2D& cmd) {
    return std::abs(cmd.vx) > kStandDeadband ||
           std::abs(cmd.vy) > kStandDeadband ||
           std::abs(cmd.omega_z) > kStandDeadband;
}


GaitGenerator::GaitGenerator(const GaitParams& params) : params{params}, clock{params} {
    validateGaitParams(params);
    reset();
}


FootTargetsArray GaitGenerator::update(const float deltaT, const Twist2D &cmd) {
    FootTargetsArray outputs;

    // Smooth and Clamp input
    const Twist2D target = clampCommand(params, cmd);
    filterCommand(params, target, filteredCmd, deltaT);

    // Decide STANDING or WALKING
    const bool moving = isMoving(target) || isMoving(filteredCmd);

    // Active swing = in the air and not skipped by holding (read before advancing the clock)
    bool anySwing = false;
    for (size_t i = 0; i < NUM_LEGS; ++i) {
        if (!clock.getLegState(static_cast<LegIndex>(i)).inStance && !legMem[i].holding) { anySwing = true; }
    }

    if (status == GaitStatus::STANDING && moving)  {
        clock.reset();
        for (LegState& leg : legMem) { leg.holding = false; }
        status = GaitStatus::WALKING;
    }
    else if (status == GaitStatus::WALKING && !moving && !anySwing) {
        status = GaitStatus::STANDING;
        filteredCmd = {0.0f, 0.0f, 0.0f};
    }
    if (status == GaitStatus::STANDING) {
        return {{
            FootTarget{legMem[0].lastPosition, {0.0f, 0.0f, 0.0f}, true},
            FootTarget{legMem[1].lastPosition, {0.0f, 0.0f, 0.0f}, true},
            FootTarget{legMem[2].lastPosition, {0.0f, 0.0f, 0.0f}, true},
            FootTarget{legMem[3].lastPosition, {0.0f, 0.0f, 0.0f}, true}
        }};
    }

    // Stopping: still walking, but no new swings start; swings in the air finish normally
    const bool stopping = !moving;

    // Advance Clock
    clock.advance(deltaT);

    for (size_t i = 0; i < NUM_LEGS; ++i) {
        FootTarget footTarget;
        const auto leg = static_cast<LegIndex>(i);
        const LegPhaseState state = clock.getLegState(leg);

        // Holding only lasts for the skipped swing; the leg rejoins at its next stance
        if (state.inStance) { legMem[i].holding = false; }
        if (stopping && state.liftOff) { legMem[i].holding = true; }

        if (legMem[i].holding) {
            footTarget = FootTarget{legMem[i].lastPosition, {0.0f, 0.0f, 0.0f}, true};
        }
        else if (state.inStance) {
            footTarget = computeStanceTarget(filteredCmd, params, leg, state.progress);
        }
        else {
            if (state.liftOff) { legMem[i].p0 = legMem[i].lastPosition; }
            const Vector3f p3 = computeTouchdownPosition(filteredCmd, params, leg);
            footTarget = computeSwingTarget(params, legMem[i].p0, p3, state.progress);
        }

        legMem[i].lastPosition = footTarget.position;
        outputs.feet[i] = footTarget;
    }

    return outputs;
}


GaitStatus GaitGenerator::getStatus() const {
    return status;
}


void GaitGenerator::reset() {
    clock.reset();
    filteredCmd = {0.0f, 0.0f, 0.0f};
    status = GaitStatus::STANDING;

    for (size_t i = 0; i < NUM_LEGS; ++i) {
        legMem[i].p0 = params.neutralPositions[i];
        legMem[i].lastPosition = params.neutralPositions[i];
        legMem[i].holding = false;
    }
}


} // namespace quadruped::locomotion