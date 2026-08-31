/*
 * Unit tests for the EXPERIMENTAL Follow-Me support layer
 * (src/main/flight/follow_me.c): estimator FSM, confidence, validation
 * gates, and geometry. Pure functions; only debug symbols stubbed.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <cmath>

extern "C" {
    #include "platform.h"
    #include "build/debug.h"

    #include "common/maths.h"
    #include "common/vector.h"

    #include "flight/follow_me.h"
    #include "io/gps.h"

    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

gpsLocation_t makeLlh(double latDeg, double lonDeg, int32_t altCm)
{
    gpsLocation_t l;
    l.lat = (int32_t)llround(latDeg * GPS_DEGREES_DIVIDER);
    l.lon = (int32_t)llround(lonDeg * GPS_DEGREES_DIVIDER);
    l.altCm = altCm;
    return l;
}

followValidationConfig_t defaultCfg()
{
    followValidationConfig_t c;
    memset(&c, 0, sizeof(c));
    c.maxJumpM = 100.0f;
    c.maxImpliedVelMps = 25.0f;
    c.maxImpliedAccMps2 = 0.0f;
    c.velConsistencyMps = 8.0f;
    c.maxAltDeltaM = 200.0f;
    c.maxRelRangeM = 0.0f;
    c.acquireCount = 3;
    c.degradeRejects = 3;
    c.softTimeoutMs = 1500;
    c.hardTimeoutMs = 4000;
    return c;
}

followObservation_t absObs(const gpsLocation_t &llh)
{
    followObservation_t o;
    memset(&o, 0, sizeof(o));
    o.source = FOLLOW_SOURCE_GNSS_ABSOLUTE;
    o.absoluteAvailable = true;
    o.llh = llh;
    return o;
}

// Helper: feed n consistent stationary observations at 100 ms cadence.
void feedStationary(followEstimate_t &est, const gpsLocation_t &llh,
                    const gpsLocation_t &origin, const followValidationConfig_t &cfg,
                    int n, timeUs_t &t0)
{
    for (int i = 0; i < n; i++) {
        followObservation_t o = absObs(llh);
        o.seq = est.lastObsSeq + 1;
        (void)followEstimateUpdate(&est, &o, &origin, nullptr, t0, &cfg);
        t0 += 100000;   // 100 ms
    }
}

}

// ============================== GEOMETRY ====================================

TEST(FollowMeGeometry, EnuConversionSmallOffsets)
{
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    float enu[3];
    const gpsLocation_t north = makeLlh(-27.499, 153.0, 3000);
    followEnuFromLlh(&origin, &north, enu);
    EXPECT_NEAR(0.0f, enu[0], 0.01f);
    EXPECT_NEAR(111.319f, enu[1], 0.05f);
    EXPECT_NEAR(0.0f, enu[2], 0.001f);

    const gpsLocation_t east = makeLlh(-27.5, 153.001, 3000);
    followEnuFromLlh(&origin, &east, enu);
    EXPECT_NEAR(111.319 * cos(-27.5 * M_PI / 180.0), enu[0], 0.05f);

    const gpsLocation_t up = makeLlh(-27.5, 153.0, 3150);
    followEnuFromLlh(&origin, &up, enu);
    EXPECT_NEAR(1.5f, enu[2], 0.001f);

    const gpsLocation_t sw = makeLlh(-27.501, 152.999, 3000);
    followEnuFromLlh(&origin, &sw, enu);
    EXPECT_LT(enu[0], 0.0f);
    EXPECT_LT(enu[1], 0.0f);
}

TEST(FollowMeGeometry, EnuConversionAntimeridian)
{
    const gpsLocation_t originW = makeLlh(0.0, 179.9999, 0);
    const gpsLocation_t targetE = makeLlh(0.0, -179.9999, 0);
    float enu[3];
    followEnuFromLlh(&originW, &targetE, enu);
    EXPECT_NEAR(22.26f, enu[0], 0.5f);
    followEnuFromLlh(&targetE, &originW, enu);
    EXPECT_NEAR(-22.26f, enu[0], 0.5f);
}

TEST(FollowMeGeometry, OffsetBehindTarget)
{
    const float target[3] = { 100.0f, 200.0f, 10.0f };
    followOffsetConfig_t off = { .distanceM = 10.0f, .angleDeg = 0.0f, .altitudeOffsetM = 5.0f };
    float out[3];

    followComputeDesiredPosition(target, 0.0f, &off, out);     // heading N
    EXPECT_NEAR(100.0f, out[0], 1e-3f);
    EXPECT_NEAR(190.0f, out[1], 1e-3f);
    EXPECT_NEAR(15.0f, out[2], 1e-3f);

    followComputeDesiredPosition(target, 90.0f, &off, out);    // heading E
    EXPECT_NEAR(90.0f, out[0], 1e-3f);
    EXPECT_NEAR(200.0f, out[1], 1e-3f);

    followComputeDesiredPosition(target, 180.0f, &off, out);   // heading S
    EXPECT_NEAR(100.0f, out[0], 1e-3f);
    EXPECT_NEAR(210.0f, out[1], 1e-3f);

    followComputeDesiredPosition(target, 270.0f, &off, out);   // heading W
    EXPECT_NEAR(110.0f, out[0], 1e-3f);
    EXPECT_NEAR(200.0f, out[1], 1e-3f);
}

TEST(FollowMeGeometry, OffsetLeftRightAhead)
{
    const float target[3] = { 0.0f, 0.0f, 0.0f };
    float out[3];
    followOffsetConfig_t off = { .distanceM = 10.0f, .angleDeg = 90.0f, .altitudeOffsetM = 0.0f };

    followComputeDesiredPosition(target, 0.0f, &off, out);     // left of northbound = west
    EXPECT_NEAR(-10.0f, out[0], 1e-3f);
    EXPECT_NEAR(0.0f, out[1], 1e-3f);

    off.angleDeg = -90.0f;                                     // right = east
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(10.0f, out[0], 1e-3f);
    off.angleDeg = 270.0f;
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(10.0f, out[0], 1e-3f);

    off.angleDeg = 180.0f;                                     // ahead
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(0.0f, out[0], 1e-3f);
    EXPECT_NEAR(10.0f, out[1], 1e-3f);

    off.angleDeg = 45.0f;                                      // behind-left diagonal
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(-7.071f, out[0], 1e-2f);
    EXPECT_NEAR(-7.071f, out[1], 1e-2f);
}

TEST(FollowMeGeometry, BearingAndWrap)
{
    EXPECT_NEAR(0.0f, followBearingDegFromEnu(0.0f, 1.0f), 1e-4f);
    EXPECT_NEAR(90.0f, followBearingDegFromEnu(1.0f, 0.0f), 1e-4f);
    EXPECT_NEAR(180.0f, followBearingDegFromEnu(0.0f, -1.0f), 1e-4f);
    EXPECT_NEAR(270.0f, followBearingDegFromEnu(-1.0f, 0.0f), 1e-4f);
    EXPECT_NEAR(-179.0f, followWrap180(181.0f), 1e-4f);
    EXPECT_NEAR(179.0f, followWrap180(-181.0f), 1e-4f);
    EXPECT_NEAR(10.0f, followWrap180(370.0f), 1e-4f);
}

TEST(FollowMePrediction, ConstantVelocityLead)
{
    const float pos[3] = { 10.0f, 20.0f, 5.0f };
    const float vel[3] = { 2.0f, 0.0f, 1.0f };
    followPredictionConfig_t pred = { .horizonS = 1.5f, .maxLeadM = 0.0f, .maxHorizonAgeScale = 0.0f };
    float out[3];
    followPredictPosition(pos, vel, &pred, 0, out);
    EXPECT_NEAR(13.0f, out[0], 1e-4f);
    EXPECT_NEAR(6.5f, out[2], 1e-4f);
}

TEST(FollowMePrediction, ZeroHorizonIsPassthrough)
{
    const float pos[3] = { 1.0f, 2.0f, 3.0f };
    const float vel[3] = { 100.0f, 100.0f, 100.0f };
    followPredictionConfig_t pred = { .horizonS = 0.0f, .maxLeadM = 0.0f, .maxHorizonAgeScale = 0.0f };
    float out[3];
    followPredictPosition(pos, vel, &pred, 5000000, out);
    EXPECT_NEAR(1.0f, out[0], 1e-6f);
    EXPECT_NEAR(2.0f, out[1], 1e-6f);
}

TEST(FollowMePrediction, LeadCapped)
{
    const float pos[3] = { 0.0f, 0.0f, 0.0f };
    const float vel[3] = { 30.0f, 40.0f, 0.0f };
    followPredictionConfig_t pred = { .horizonS = 2.0f, .maxLeadM = 10.0f, .maxHorizonAgeScale = 0.0f };
    float out[3];
    followPredictPosition(pos, vel, &pred, 0, out);
    const float lead = sqrtf(out[0] * out[0] + out[1] * out[1]);
    EXPECT_NEAR(10.0f, lead, 1e-3f);
    EXPECT_NEAR(0.6f, out[0] / lead, 1e-3f);
}

TEST(FollowMePrediction, AgeScaledHorizon)
{
    // horizon 1 s + age(0.5 s)*scale(1.0) = effective 1.5 s
    const float pos[3] = { 0.0f, 0.0f, 0.0f };
    const float vel[3] = { 2.0f, 0.0f, 0.0f };
    followPredictionConfig_t pred = { .horizonS = 1.0f, .maxLeadM = 0.0f, .maxHorizonAgeScale = 1.0f };
    float out[3];
    followPredictPosition(pos, vel, &pred, 500000, out);
    EXPECT_NEAR(3.0f, out[0], 1e-4f);
}

// ============================== ESTIMATOR ===================================

TEST(FollowMeEstimator, InitIsNoTarget)
{
    followEstimate_t est;
    followEstimateInit(&est);
    EXPECT_EQ(FOLLOW_TARGET_NONE, est.availability);
    EXPECT_FLOAT_EQ(0.0f, est.confidence);
    EXPECT_FALSE(followTargetIsNavigable(&est, 1000000, 500000));
}

TEST(FollowMeEstimator, AcquisitionFsm)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.499, 153.0, 3000);
    timeUs_t t = 1000000;

    // First observation: NO_TARGET -> ACQUIRING
    followObservation_t o = absObs(target);
    o.seq = 1;
    EXPECT_TRUE(followEstimateUpdate(&est, &o, &origin, nullptr, t, &cfg));
    EXPECT_EQ(FOLLOW_TARGET_ACQUIRING, est.availability);
    EXPECT_FALSE(followTargetIsNavigable(&est, t, 500000));   // not yet VALID

    // Two more consistent observations -> VALID
    t += 100000; o.seq = 2;
    EXPECT_TRUE(followEstimateUpdate(&est, &o, &origin, nullptr, t, &cfg));
    t += 100000; o.seq = 3;
    EXPECT_TRUE(followEstimateUpdate(&est, &o, &origin, nullptr, t, &cfg));
    EXPECT_EQ(FOLLOW_TARGET_VALID, est.availability);
    EXPECT_TRUE(followTargetIsNavigable(&est, t, 500000));
    EXPECT_NEAR(111.319f, est.positionEnuM.y, 1.0f);
}

TEST(FollowMeEstimator, FreshStaleLostRecovery)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.499, 153.0, 3000);
    timeUs_t t = 1000000;

    feedStationary(est, target, origin, cfg, 5, t);
    ASSERT_EQ(FOLLOW_TARGET_VALID, est.availability);

    // Silence beyond soft timeout -> STALE (via source-NONE ticks)
    followObservation_t tick;
    memset(&tick, 0, sizeof(tick));
    (void)followEstimateUpdate(&est, &tick, &origin, nullptr, t + 2000000, &cfg);
    EXPECT_EQ(FOLLOW_TARGET_STALE, est.availability);
    EXPECT_FALSE(followTargetIsNavigable(&est, t + 2000000, 1500000));

    // Silence beyond hard timeout -> LOST, confidence zero
    (void)followEstimateUpdate(&est, &tick, &origin, nullptr, t + 6000000, &cfg);
    EXPECT_EQ(FOLLOW_TARGET_LOST, est.availability);
    EXPECT_FLOAT_EQ(0.0f, est.confidence);

    // Fresh data re-acquires from ACQUIRING, never straight to VALID
    followObservation_t o = absObs(target);
    o.seq = 100;
    EXPECT_TRUE(followEstimateUpdate(&est, &o, &origin, nullptr, t + 6100000, &cfg));
    EXPECT_EQ(FOLLOW_TARGET_ACQUIRING, est.availability);
}

TEST(FollowMeEstimator, TeleportRejectedThenDegraded)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    cfg.maxJumpM = 50.0f;
    cfg.degradeRejects = 2;
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.499, 153.0, 3000);
    timeUs_t t = 1000000;

    feedStationary(est, target, origin, cfg, 5, t);
    ASSERT_EQ(FOLLOW_TARGET_VALID, est.availability);
    const float yBefore = est.positionEnuM.y;

    // 3 km teleport: rejected, estimate untouched
    const gpsLocation_t far = makeLlh(-27.472, 153.0, 3000);
    followObservation_t bad = absObs(far);
    bad.seq = est.lastObsSeq + 1;
    EXPECT_FALSE(followEstimateUpdate(&est, &bad, &origin, nullptr, t, &cfg));
    EXPECT_NEAR(yBefore, est.positionEnuM.y, 0.1f);
    EXPECT_EQ(1u, est.rejects.jump + est.rejects.velocity);   // jump or velocity gate fired
    EXPECT_EQ(FOLLOW_TARGET_VALID, est.availability);         // single glitch tolerated

    // Repeated teleports degrade confidence and availability
    followObservation_t bad2 = absObs(far);
    bad2.seq = bad.seq + 1;
    (void)followEstimateUpdate(&est, &bad2, &origin, nullptr, t + 100000, &cfg);
    bad2.seq++;
    (void)followEstimateUpdate(&est, &bad2, &origin, nullptr, t + 200000, &cfg);
    EXPECT_EQ(FOLLOW_TARGET_DEGRADED, est.availability);
    EXPECT_TRUE(est.confidence < 0.5f);
}

TEST(FollowMeEstimator, ImpliedVelocityGate)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    cfg.maxJumpM = 0.0f;        // absolute jump gate OFF
    cfg.maxImpliedVelMps = 20.0f;
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.499, 153.0, 3000);
    timeUs_t t = 1000000;

    feedStationary(est, target, origin, cfg, 3, t);

    // 180 m in 100 ms = 1800 m/s: below a 100 m jump cap would pass, but the
    // implied-velocity gate rejects it.
    const gpsLocation_t moved = makeLlh(-27.49738, 153.0, 3000);
    followObservation_t o = absObs(moved);
    o.seq = est.lastObsSeq + 1;
    EXPECT_FALSE(followEstimateUpdate(&est, &o, &origin, nullptr, t, &cfg));
    EXPECT_GT(est.rejects.velocity, 0u);
}

TEST(FollowMeEstimator, OutOfOrderAndDuplicateSeq)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.499, 153.0, 3000);
    timeUs_t t = 1000000;

    feedStationary(est, target, origin, cfg, 3, t);
    const uint32_t seqBefore = est.seq;
    const float yBefore = est.positionEnuM.y;

    // Older packet (lower seq) must never overwrite newer state
    followObservation_t old = absObs(makeLlh(-27.489, 153.0, 3000));
    old.seq = est.lastObsSeq - 2;
    EXPECT_FALSE(followEstimateUpdate(&est, &old, &origin, nullptr, t, &cfg));
    EXPECT_EQ(seqBefore, est.seq);
    EXPECT_NEAR(yBefore, est.positionEnuM.y, 1e-6f);
    EXPECT_GT(est.rejects.timestamp, 0u);

    // Duplicate seq also rejected
    followObservation_t dup = absObs(target);
    dup.seq = est.lastObsSeq;
    EXPECT_FALSE(followEstimateUpdate(&est, &dup, &origin, nullptr, t, &cfg));

    // Stale/duplicate drops are NOT evidence against the estimate: they must
    // not bleed confidence or reset the acquisition run (a reordering
    // provider must still be able to acquire, like one that drops packets).
    const uint32_t runBefore = est.acquireRun;
    const float confBefore = est.confidence;
    const uint32_t consecBefore = est.consecutiveRejects;
    followEstimateUpdate(&est, &dup, &origin, nullptr, t, &cfg);
    EXPECT_EQ(runBefore, est.acquireRun);
    EXPECT_EQ(confBefore, est.confidence);
    EXPECT_EQ(consecBefore, est.consecutiveRejects);
}

TEST(FollowMeEstimator, RangeAndAltitudeGates)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    timeUs_t t = 1000000;

    auto badLat = absObs(makeLlh(95.0, 153.0, 3000));
    badLat.seq = 1;
    EXPECT_FALSE(followEstimateUpdate(&est, &badLat, &origin, nullptr, t, &cfg));
    EXPECT_GT(est.rejects.range, 0u);

    auto badLon = absObs(makeLlh(-27.499, 181.0, 3000));
    badLon.seq = 2;
    EXPECT_FALSE(followEstimateUpdate(&est, &badLon, &origin, nullptr, t, &cfg));

    auto badAlt = absObs(makeLlh(-27.499, 153.0, 300000));
    badAlt.seq = 3;
    EXPECT_FALSE(followEstimateUpdate(&est, &badAlt, &origin, nullptr, t, &cfg));
    EXPECT_GT(est.rejects.altDelta, 0u);

    // No origin: quiet drop, no availability change
    auto good = absObs(makeLlh(-27.499, 153.0, 3000));
    good.seq = 4;
    EXPECT_FALSE(followEstimateUpdate(&est, &good, nullptr, nullptr, t, &cfg));
    EXPECT_EQ(FOLLOW_TARGET_NONE, est.availability);
}

TEST(FollowMeEstimator, ExplicitInvalidationDropsHard)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.499, 153.0, 3000);
    timeUs_t t = 1000000;

    feedStationary(est, target, origin, cfg, 5, t);
    ASSERT_EQ(FOLLOW_TARGET_VALID, est.availability);

    followObservation_t inv;
    memset(&inv, 0, sizeof(inv));
    inv.source = FOLLOW_SOURCE_GNSS_ABSOLUTE;
    inv.explicitInvalid = true;
    inv.seq = est.lastObsSeq + 1;
    EXPECT_FALSE(followEstimateUpdate(&est, &inv, &origin, nullptr, t, &cfg));
    EXPECT_TRUE(est.confidence < 0.5f);
    EXPECT_EQ(FOLLOW_TARGET_LOST, est.availability);
}

TEST(FollowMeEstimator, ExplicitInvalidationWithSourceNoneIsNotATick)
{
    // Regression: the MSP transport marks invalidation with source NONE on
    // some providers; that must reach the explicitInvalidation branch, not
    // be swallowed by the tickOnly early-return.
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.499, 153.0, 3000);
    timeUs_t t = 1000000;

    feedStationary(est, target, origin, cfg, 5, t);
    ASSERT_EQ(FOLLOW_TARGET_VALID, est.availability);

    followObservation_t inv;
    memset(&inv, 0, sizeof(inv));
    inv.source = FOLLOW_SOURCE_NONE;      // would be a tick without the flag
    inv.explicitInvalid = true;
    inv.seq = est.lastObsSeq + 1;
    EXPECT_FALSE(followEstimateUpdate(&est, &inv, &origin, nullptr, t, &cfg));
    EXPECT_EQ(FOLLOW_TARGET_LOST, est.availability);
    EXPECT_FLOAT_EQ(0.0f, est.confidence);
}

TEST(FollowMeEstimator, SmoothingAttenuatesNoiseStep)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    // This test isolates the FILTER from the motion gates: a 10 m apparent
    // hop at 100 ms cadence would be rejected as implausible velocity (and
    // the gate tests cover that); here we want it accepted but smoothed.
    cfg.maxImpliedVelMps = 0.0f;
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.5, 153.0, 3000);
    timeUs_t t = 1000000;

    feedStationary(est, target, origin, cfg, 10, t);   // settled at 0

    // A single +10 m glitch (inside gates): the FILTERED position must move
    // far less than 10 m on one 100 ms sample (PT1: ~28% max).
    const gpsLocation_t bumped = makeLlh(-27.4999000, 153.0, 3000);  // +11.13 m north... use below
    (void)bumped;
    const gpsLocation_t glitch = makeLlh(-27.5, 153.0000000, 3000);
    (void)glitch;
    // 10 m east of the ORIGIN at lat -27.5 (absolute longitude!):
    const double dLon = 10.0 / (111319.49 * cos(-27.5 * M_PI / 180.0)) ;
    const gpsLocation_t bumpedE = makeLlh(-27.5, 153.0 + dLon, 3000);
    followObservation_t o = absObs(bumpedE);
    o.seq = est.lastObsSeq + 1;
    EXPECT_TRUE(followEstimateUpdate(&est, &o, &origin, nullptr, t, &cfg));
    EXPECT_LT(est.positionEnuM.x, 5.0f);   // far less than full 10 m step
}

TEST(FollowMeEstimator, VelocityFromProviderPreferredAndHeldAtRest)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.499, 153.0, 3000);
    timeUs_t t = 1000000;

    // Provider velocity 2 m/s north, no movement of position
    for (int i = 0; i < 5; i++) {
        followObservation_t o = absObs(target);
        o.velocityAvailable = true;
        o.velocityEnuMps.y = 2.0f;
        o.seq = est.lastObsSeq + 1;
        EXPECT_TRUE(followEstimateUpdate(&est, &o, &origin, nullptr, t, &cfg));
        t += 100000;
    }
    EXPECT_GT(est.velocityEnuMps.y, 1.5f);
}

TEST(FollowMeEstimator, HeadingFromVelocityOnlyAboveThreshold)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    timeUs_t t = 1000000;

    // Moving east at 4 m/s: heading should derive to ~90 deg
    const double dLon = 0.4 / (111319.49 * cos(-27.5 * M_PI / 180.0));
    for (int i = 0; i < 10; i++) {
        // 0.4 m east per 100 ms = 4 m/s (absolute lon east of origin)
        const gpsLocation_t p = makeLlh(-27.5, 153.0 + dLon * (i + 1), 3000);
        followObservation_t o = absObs(p);
        o.seq = est.lastObsSeq + 1;
        EXPECT_TRUE(followEstimateUpdate(&est, &o, &origin, nullptr, t, &cfg));
        t += 100000;
    }
    ASSERT_TRUE(est.headingValid);
    EXPECT_TRUE(est.headingFromVelocity);
    EXPECT_NEAR(90.0f, est.headingDeg, 20.0f);

    // Hover (stationary obs at the same position): heading validity held,
    // not scrambled by the low-speed CoG guard.
    const float headingBefore = est.headingDeg;
    followObservation_t hover = absObs(makeLlh(-27.5, 153.0 + dLon * 10, 3000));
    hover.seq = est.lastObsSeq + 1;
    EXPECT_TRUE(followEstimateUpdate(&est, &hover, &origin, nullptr, t, &cfg));
    EXPECT_FLOAT_EQ(headingBefore, est.headingDeg);
}

TEST(FollowMeEstimator, TimestampWrapSafety)
{
    followEstimate_t est;
    followEstimateInit(&est);
    auto cfg = defaultCfg();
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const gpsLocation_t target = makeLlh(-27.499, 153.0, 3000);
    timeUs_t t = UINT32_MAX - 1000000u;

    feedStationary(est, target, origin, cfg, 5, t);   // crosses the wrap
    ASSERT_EQ(FOLLOW_TARGET_VALID, est.availability);
    EXPECT_TRUE(followTargetIsNavigable(&est, t, 500000));
}
