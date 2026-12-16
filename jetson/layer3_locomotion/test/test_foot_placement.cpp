// foot_placement.hpp is included first on purpose: if it compiles here,
// the header is self-contained (doesn't rely on earlier includes)
#include "layer3_locomotion/gait/foot_placement.hpp"

#include <gtest/gtest.h>

#include "layer3_locomotion/gait/stance_trajectory.hpp"
#include "layer3_locomotion/gait/swing_trajectory.hpp"

using namespace quadruped::locomotion;
using quadruped::LegIndex;
using quadruped::NUM_LEGS;
using quadruped::Twist2D;
using quadruped::Vector3f;

// Expected values below are hand-calculated from:
//   P3 = neutral + v_leg × T_stance × 0.5,   T_stance = β × T
//   v_leg = (vx − ωz·ry, vy + ωz·rx),        r = hip + neutral
static constexpr float TOL = 1e-6f;

// Default walk: T = 1.0, β = 0.75 → T_stance = 0.75 s, neutral = (0, 0, −0.20)
static const GaitParams walkParams{};

static void expectVectorNear(const Vector3f& actual, const Vector3f& expected) {
    EXPECT_NEAR(actual.x, expected.x, TOL);
    EXPECT_NEAR(actual.y, expected.y, TOL);
    EXPECT_NEAR(actual.z, expected.z, TOL);
}


// ============================================================================
// CHECK QUESTIONS (A5)
// ============================================================================

TEST(FootPlacementTest, ForwardLandsHalfStepAhead) {
    // Q1: vx = 0.2 → P3.x = 0.2 × 0.75 × 0.5 = +0.075
    expectVectorNear(computeTouchdownPosition(Twist2D{0.2f, 0.0f, 0.0f}, walkParams, LegIndex::FL),
                     Vector3f{0.075f, 0.0f, -0.20f});
}

TEST(FootPlacementTest, TurnInPlaceIncludesRotation) {
    // Q2: ωz = 0.5, FL r = (0.15, 0.08) → v_leg = (−0.04, 0.075)
    //     P3 = v_leg × 0.375 = (−0.015, +0.028125)  (same as the stance turning start)
    expectVectorNear(computeTouchdownPosition(Twist2D{0.0f, 0.0f, 0.5f}, walkParams, LegIndex::FL),
                     Vector3f{-0.015f, 0.028125f, -0.20f});
}

TEST(FootPlacementTest, SwingCoversExactlyOneStepLength) {
    // Q3: P0 = stance end = −0.075, P3 = +0.075 → swing distance 0.15 = L = 0.2 × 0.75
    const Twist2D cmd{0.2f, 0.0f, 0.0f};
    const Vector3f p0 = computeStanceTarget(cmd, walkParams, LegIndex::FL, 1.0f).position;
    const Vector3f p3 = computeTouchdownPosition(cmd, walkParams, LegIndex::FL);
    EXPECT_NEAR(p0.x, -0.075f, TOL);
    EXPECT_NEAR(p3.x - p0.x, 0.15f, TOL);
}

TEST(FootPlacementTest, ZeroVelocityLandsAtNeutral) {
    // Q4: no motion → land back where it lifted (stepping in place)
    for (std::size_t i = 0; i < NUM_LEGS; ++i) {
        const auto leg = static_cast<LegIndex>(i);
        expectVectorNear(computeTouchdownPosition(Twist2D{}, walkParams, leg), walkParams.neutralPositions[i]);
    }
}


// ============================================================================
// CONSISTENCY WITH STANCE & SWING
// ============================================================================

TEST(FootPlacementTest, MatchesStanceStartForEveryLegAndCommand) {
    // Single source of truth: P3 is exactly stance at s = 0
    for (const Twist2D& cmd : {Twist2D{0.2f, 0.0f, 0.0f}, Twist2D{0.0f, -0.1f, 0.0f},
                               Twist2D{0.1f, 0.05f, 0.4f}, Twist2D{0.0f, 0.0f, -0.6f}}) {
        for (std::size_t i = 0; i < NUM_LEGS; ++i) {
            const auto leg = static_cast<LegIndex>(i);
            expectVectorNear(computeTouchdownPosition(cmd, walkParams, leg),
                             computeStanceTarget(cmd, walkParams, leg, 0.0f).position);
        }
    }
}

TEST(FootPlacementTest, SwingToStanceIsSeamless) {
    // A full step: stance end → swing → next stance start, with no position jump at touchdown
    const Twist2D cmd{0.15f, 0.05f, 0.3f};
    for (std::size_t i = 0; i < NUM_LEGS; ++i) {
        const auto leg = static_cast<LegIndex>(i);
        const Vector3f p0 = computeStanceTarget(cmd, walkParams, leg, 1.0f).position;
        const Vector3f p3 = computeTouchdownPosition(cmd, walkParams, leg);

        const Vector3f swingEnd = computeSwingTarget(walkParams, p0, p3, 1.0f).position;
        const Vector3f nextStanceStart = computeStanceTarget(cmd, walkParams, leg, 0.0f).position;
        expectVectorNear(swingEnd, nextStanceStart);
    }
}


// ============================================================================
// PARAMETERS
// ============================================================================

TEST(FootPlacementTest, ScalesWithStanceTime) {
    // Trot T = 0.5, β = 0.5 → T_stance = 0.25 → P3.x = 0.2 × 0.25 × 0.5 = +0.025
    GaitParams trot;
    trot.period = 0.5f;
    trot.dutyFactor = 0.5f;
    expectVectorNear(computeTouchdownPosition(Twist2D{0.2f, 0.0f, 0.0f}, trot, LegIndex::FL),
                     Vector3f{0.025f, 0.0f, -0.20f});
}

TEST(FootPlacementTest, OffsetFromEachLegsNeutral) {
    // RR neutral (−0.01, −0.02, −0.22), vy = 0.1 → P3 = neutral + (0, 0.1 × 0.375)
    GaitParams params;
    params.neutralPositions[static_cast<std::size_t>(LegIndex::RR)] = Vector3f{-0.01f, -0.02f, -0.22f};
    expectVectorNear(computeTouchdownPosition(Twist2D{0.0f, 0.1f, 0.0f}, params, LegIndex::RR),
                     Vector3f{-0.01f, 0.0175f, -0.22f});
}
