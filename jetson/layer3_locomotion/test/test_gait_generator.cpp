#include "layer3_locomotion/gait/gait_generator.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace quadruped::locomotion;
using quadruped::FootTarget;
using quadruped::FootTargetsArray;
using quadruped::LegIndex;
using quadruped::NUM_LEGS;
using quadruped::Twist2D;
using quadruped::Vector3f;

// Default walk: T = 1.0 s, β = 0.75 (swing 0.25 s), lift-off order RL → FL → RR → FR
// Limits: maxVx 0.3 m/s, maxLinearAccel 0.5 m/s² → one tick of 0.01 s changes vx by 0.005
static const GaitParams walkParams{};
static constexpr float DT = 0.01f;
static constexpr float TOL = 1e-5f;

// Largest allowed foot movement in one tick. Real motion at these speeds stays under ~1.5 cm;
// a "teleport" (wrong P0, unsmoothed command) would be several cm.
static constexpr float MAX_STEP_PER_TICK = 0.02f;

static constexpr std::size_t idx(LegIndex leg) { return static_cast<std::size_t>(leg); }

static float distance(const Vector3f& a, const Vector3f& b) {
    return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

static void expectVectorNear(const Vector3f& actual, const Vector3f& expected, float tol = TOL) {
    EXPECT_NEAR(actual.x, expected.x, tol);
    EXPECT_NEAR(actual.y, expected.y, tol);
    EXPECT_NEAR(actual.z, expected.z, tol);
}

// Runs n ticks with a constant command and returns the last output
static FootTargetsArray run(GaitGenerator& gen, const Twist2D& cmd, int ticks) {
    FootTargetsArray out{};
    for (int t = 0; t < ticks; ++t) { out = gen.update(DT, cmd); }
    return out;
}

// Runs until STANDING (or the tick limit) and returns how many ticks it took
static int ticksUntilStanding(GaitGenerator& gen, int limit) {
    for (int t = 1; t <= limit; ++t) {
        static_cast<void>(gen.update(DT, Twist2D{}));
        if (gen.getStatus() == GaitStatus::STANDING) { return t; }
    }
    return -1;
}


// ============================================================================
// STARTUP & STANDING
// ============================================================================

TEST(GaitGeneratorTest, StartsStandingAtNeutral) {
    GaitGenerator gen{walkParams};
    EXPECT_EQ(gen.getStatus(), GaitStatus::STANDING);

    const FootTargetsArray out = gen.update(DT, Twist2D{});
    EXPECT_EQ(gen.getStatus(), GaitStatus::STANDING);
    for (std::size_t i = 0; i < NUM_LEGS; ++i) {
        expectVectorNear(out.feet[i].position, walkParams.neutralPositions[i]);
        expectVectorNear(out.feet[i].velocity, Vector3f{0.0f, 0.0f, 0.0f});
        EXPECT_TRUE(out.feet[i].is_stance) << "leg index " << i;
    }
}

TEST(GaitGeneratorTest, ZeroCommandNeverMoves) {
    GaitGenerator gen{walkParams};
    const FootTargetsArray out = run(gen, Twist2D{}, 300);
    EXPECT_EQ(gen.getStatus(), GaitStatus::STANDING);
    for (std::size_t i = 0; i < NUM_LEGS; ++i) {
        expectVectorNear(out.feet[i].position, walkParams.neutralPositions[i]);
    }
}

TEST(GaitGeneratorTest, InvalidParamsThrow) {
    GaitParams bad = walkParams;
    bad.maxVx = 0.0f;
    EXPECT_THROW(GaitGenerator gen{bad}, std::invalid_argument);
}


// ============================================================================
// STARTING TO WALK
// ============================================================================

TEST(GaitGeneratorTest, CommandStartsWalkingWithRearLeft) {
    // First walking tick: RL lifts off (from neutral), the others stay planted
    GaitGenerator gen{walkParams};
    const FootTargetsArray out = gen.update(DT, Twist2D{0.2f, 0.0f, 0.0f});

    EXPECT_EQ(gen.getStatus(), GaitStatus::WALKING);
    EXPECT_FALSE(out.feet[idx(LegIndex::RL)].is_stance);
    EXPECT_TRUE(out.feet[idx(LegIndex::FL)].is_stance);
    EXPECT_TRUE(out.feet[idx(LegIndex::FR)].is_stance);
    EXPECT_TRUE(out.feet[idx(LegIndex::RR)].is_stance);

    // RL's swing starts at neutral: after one tick it has barely moved
    EXPECT_LT(distance(out.feet[idx(LegIndex::RL)].position, walkParams.neutralPositions[idx(LegIndex::RL)]),
              MAX_STEP_PER_TICK);
}

TEST(GaitGeneratorTest, BackwardRightAndTurnRightAllWalk) {
    // Negative velocities must count as moving (magnitude, not sign)
    for (const Twist2D& cmd : {Twist2D{-0.2f, 0.0f, 0.0f}, Twist2D{0.0f, -0.1f, 0.0f}, Twist2D{0.0f, 0.0f, -0.5f}}) {
        GaitGenerator gen{walkParams};
        static_cast<void>(gen.update(DT, cmd));
        EXPECT_EQ(gen.getStatus(), GaitStatus::WALKING)
            << "cmd (" << cmd.vx << ", " << cmd.vy << ", " << cmd.omega_z << ")";
    }
}

TEST(GaitGeneratorTest, BackwardStanceFootSlidesForward) {
    // vx = −0.2 (reached after 0.4 s of smoothing) → a stance foot's velocity is +0.2
    GaitGenerator gen{walkParams};
    const FootTargetsArray out = run(gen, Twist2D{-0.2f, 0.0f, 0.0f}, 100);
    for (std::size_t i = 0; i < NUM_LEGS; ++i) {
        if (out.feet[i].is_stance) { EXPECT_NEAR(out.feet[i].velocity.x, 0.2f, TOL) << "leg index " << i; }
    }
}


// ============================================================================
// COMMAND PROCESSING
// ============================================================================

TEST(GaitGeneratorTest, CommandIsSmoothed) {
    // Step to vx = 0.3: filtered rises by maxLinearAccel × DT = 0.005 per tick.
    // FL is in stance for the first 25 ticks, so its velocity shows the filtered command.
    GaitGenerator gen{walkParams};
    FootTargetsArray out = gen.update(DT, Twist2D{0.3f, 0.0f, 0.0f});
    EXPECT_NEAR(out.feet[idx(LegIndex::FL)].velocity.x, -0.005f, TOL);

    out = run(gen, Twist2D{0.3f, 0.0f, 0.0f}, 9);  // 10 ticks total
    EXPECT_NEAR(out.feet[idx(LegIndex::FL)].velocity.x, -0.05f, TOL);
}

TEST(GaitGeneratorTest, CommandIsClampedToMaxSpeed) {
    // vx = 5.0 is clamped to maxVx = 0.3; after 2 s every stance foot slides at −0.3
    GaitGenerator gen{walkParams};
    const FootTargetsArray out = run(gen, Twist2D{5.0f, 0.0f, 0.0f}, 200);
    for (std::size_t i = 0; i < NUM_LEGS; ++i) {
        if (out.feet[i].is_stance) { EXPECT_NEAR(out.feet[i].velocity.x, -walkParams.maxVx, TOL) << "leg " << i; }
    }
}


// ============================================================================
// CONTINUITY (no foot ever jumps between ticks)
// ============================================================================

TEST(GaitGeneratorTest, NoJumpsWithChangingCommands) {
    // Start, speed up, sudden reversal, sidestep, turn, curve, stop, restart
    const Twist2D script[] = {
        {0.2f, 0.0f, 0.0f}, {0.3f, 0.0f, 0.0f}, {-0.3f, 0.0f, 0.0f}, {0.0f, 0.15f, 0.0f},
        {0.0f, 0.0f, 0.8f}, {0.2f, -0.1f, -0.5f}, {0.0f, 0.0f, 0.0f}, {0.1f, 0.05f, 0.3f},
    };

    GaitGenerator gen{walkParams};
    FootTargetsArray prev = gen.update(DT, Twist2D{});
    for (const Twist2D& cmd : script) {
        for (int t = 0; t < 150; ++t) {
            const FootTargetsArray out = gen.update(DT, cmd);
            for (std::size_t i = 0; i < NUM_LEGS; ++i) {
                ASSERT_LT(distance(out.feet[i].position, prev.feet[i].position), MAX_STEP_PER_TICK)
                    << "leg " << i << " jumped with cmd (" << cmd.vx << ", " << cmd.vy << ", " << cmd.omega_z << ")";
            }
            prev = out;
        }
    }
}

TEST(GaitGeneratorTest, EachLegSwingsOncePerCycle) {
    // Steady walking: over one full period (100 ticks) every leg lifts off exactly once
    GaitGenerator gen{walkParams};
    FootTargetsArray prev = run(gen, Twist2D{0.2f, 0.0f, 0.0f}, 100);

    std::array<int, NUM_LEGS> liftOffs{};
    for (int t = 0; t < 100; ++t) {
        const FootTargetsArray out = gen.update(DT, Twist2D{0.2f, 0.0f, 0.0f});
        for (std::size_t i = 0; i < NUM_LEGS; ++i) {
            if (prev.feet[i].is_stance && !out.feet[i].is_stance) { ++liftOffs[i]; }
        }
        prev = out;
    }
    for (std::size_t i = 0; i < NUM_LEGS; ++i) { EXPECT_EQ(liftOffs[i], 1) << "leg index " << i; }
}

TEST(GaitGeneratorTest, NeverMoreThanOneFootInTheAir) {
    // Walk keeps three feet down (static stability), including while stopping
    GaitGenerator gen{walkParams};
    for (const Twist2D& cmd : {Twist2D{0.2f, 0.0f, 0.3f}, Twist2D{}}) {
        for (int t = 0; t < 200; ++t) {
            const FootTargetsArray out = gen.update(DT, cmd);
            int airborne = 0;
            for (const FootTarget& foot : out.feet) { airborne += foot.is_stance ? 0 : 1; }
            ASSERT_LE(airborne, 1) << "tick " << t;
        }
    }
}


// ============================================================================
// STOPPING & RESTARTING
// ============================================================================

TEST(GaitGeneratorTest, StopsWithinBoundedTime) {
    // vx 0.2 decays in 0.2 / 0.5 = 0.4 s, then at most one swing (0.25 s) finishes → ≤ ~0.7 s
    GaitGenerator gen{walkParams};
    static_cast<void>(run(gen, Twist2D{0.2f, 0.0f, 0.0f}, 200));

    const int ticks = ticksUntilStanding(gen, 200);
    ASSERT_GT(ticks, 0) << "never stopped";
    EXPECT_LE(ticks, 70);
}

TEST(GaitGeneratorTest, StandsStillAtNeutralAfterStopping) {
    GaitGenerator gen{walkParams};
    static_cast<void>(run(gen, Twist2D{0.2f, 0.0f, 0.3f}, 200));
    ASSERT_GT(ticksUntilStanding(gen, 200), 0);

    const FootTargetsArray settled = gen.update(DT, Twist2D{});
    const FootTargetsArray later = run(gen, Twist2D{}, 100);
    for (std::size_t i = 0; i < NUM_LEGS; ++i) {
        // Feet glided back with the decaying command: within a few mm of neutral
        expectVectorNear(settled.feet[i].position, walkParams.neutralPositions[i], 0.005f);
        // And nothing moves while standing
        expectVectorNear(later.feet[i].position, settled.feet[i].position);
        EXPECT_TRUE(later.feet[i].is_stance);
    }
}

TEST(GaitGeneratorTest, RestartAfterStoppingBeginsWithRearLeft) {
    GaitGenerator gen{walkParams};
    static_cast<void>(run(gen, Twist2D{0.2f, 0.0f, 0.0f}, 137));
    ASSERT_GT(ticksUntilStanding(gen, 200), 0);

    const FootTargetsArray out = gen.update(DT, Twist2D{0.2f, 0.0f, 0.0f});
    EXPECT_EQ(gen.getStatus(), GaitStatus::WALKING);
    EXPECT_FALSE(out.feet[idx(LegIndex::RL)].is_stance);
    EXPECT_TRUE(out.feet[idx(LegIndex::FL)].is_stance);
}

TEST(GaitGeneratorTest, RecommandWhileStoppingResumesAllLegs) {
    // Release, then press again before fully standing: no leg may stay stuck holding
    GaitGenerator gen{walkParams};
    static_cast<void>(run(gen, Twist2D{0.2f, 0.0f, 0.0f}, 200));
    static_cast<void>(run(gen, Twist2D{}, 45));  // decaying / stopping, not yet standing

    std::array<bool, NUM_LEGS> swung{};
    for (int t = 0; t < 200; ++t) {
        const FootTargetsArray out = gen.update(DT, Twist2D{0.2f, 0.0f, 0.0f});
        for (std::size_t i = 0; i < NUM_LEGS; ++i) { swung[i] = swung[i] || !out.feet[i].is_stance; }
    }
    for (std::size_t i = 0; i < NUM_LEGS; ++i) { EXPECT_TRUE(swung[i]) << "leg " << i << " stuck"; }
}


// ============================================================================
// RESET & ZERO TIME STEP
// ============================================================================

TEST(GaitGeneratorTest, ResetReturnsToStandingAtNeutral) {
    GaitGenerator gen{walkParams};
    static_cast<void>(run(gen, Twist2D{0.2f, 0.1f, 0.4f}, 150));
    gen.reset();

    EXPECT_EQ(gen.getStatus(), GaitStatus::STANDING);
    const FootTargetsArray out = gen.update(DT, Twist2D{});
    for (std::size_t i = 0; i < NUM_LEGS; ++i) {
        expectVectorNear(out.feet[i].position, walkParams.neutralPositions[i]);
    }
}

TEST(GaitGeneratorTest, ZeroTimeStepChangesNothing) {
    GaitGenerator gen{walkParams};
    const FootTargetsArray before = run(gen, Twist2D{0.2f, 0.0f, 0.0f}, 130);
    const FootTargetsArray after = gen.update(0.0f, Twist2D{0.2f, 0.0f, 0.0f});
    for (std::size_t i = 0; i < NUM_LEGS; ++i) {
        expectVectorNear(after.feet[i].position, before.feet[i].position);
        EXPECT_EQ(after.feet[i].is_stance, before.feet[i].is_stance);
    }
}
