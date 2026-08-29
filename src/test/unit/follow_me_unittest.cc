/*
 * Unit tests for the experimental Follow-Me support layer
 * (src/main/flight/follow_me.c). Pure functions, no firmware stubs needed
 * beyond debug symbols referenced by common headers.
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

// Brisbane test site (same neighbourhood as the SITL harness home)
gpsLocation_t makeLlh(double latDeg, double lonDeg, int32_t altCm)
{
    gpsLocation_t l;
    l.lat = (int32_t)llround(latDeg * GPS_DEGREES_DIVIDER);
    l.lon = (int32_t)llround(lonDeg * GPS_DEGREES_DIVIDER);
    l.altCm = altCm;
    return l;
}

followTargetInput_t makeInput(bool valid, double latDeg, double lonDeg, int32_t altCm,
                              float vE, float vN, float vU, bool velValid,
                              int16_t headingDd, bool headingValid)
{
    followTargetInput_t in;
    memset(&in, 0, sizeof(in));
    in.valid = valid;
    in.llh = makeLlh(latDeg, lonDeg, altCm);
    in.velocityNEU[0] = vE;
    in.velocityNEU[1] = vN;
    in.velocityNEU[2] = vU;
    in.velValid = velValid;
    in.headingDeciDeg = headingDd;
    in.headingValid = headingValid;
    return in;
}

}

// --- ENU conversion ----------------------------------------------------------

TEST(FollowMeGeometry, EnuConversionSmallOffsets)
{
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);   // 30 m alt

    // 0.001 deg north = ~111.319 m
    float enu[3];
    const gpsLocation_t north = makeLlh(-27.499, 153.0, 3000);
    followTargetEnuFromLlh(&origin, &north, enu);
    EXPECT_NEAR(0.0f, enu[0], 0.01f);
    EXPECT_NEAR(111.319f, enu[1], 0.05f);
    EXPECT_NEAR(0.0f, enu[2], 0.001f);

    // 0.001 deg east at lat -27.5 -> 111.319 * cos(27.5)
    const gpsLocation_t east = makeLlh(-27.5, 153.001, 3000);
    followTargetEnuFromLlh(&origin, &east, enu);
    EXPECT_NEAR(111.319 * cos(-27.5 * M_PI / 180.0), enu[0], 0.05f);
    EXPECT_NEAR(0.0f, enu[1], 0.01f);

    // Altitude delta: +150 cm = +1.5 m
    const gpsLocation_t up = makeLlh(-27.5, 153.0, 3150);
    followTargetEnuFromLlh(&origin, &up, enu);
    EXPECT_NEAR(1.5f, enu[2], 0.001f);

    // South and west are negative
    const gpsLocation_t sw = makeLlh(-27.501, 152.999, 3000);
    followTargetEnuFromLlh(&origin, &sw, enu);
    EXPECT_LT(enu[0], 0.0f);
    EXPECT_LT(enu[1], 0.0f);
}

TEST(FollowMeGeometry, EnuConversionAntimeridian)
{
    // Convention: moving EAST across the dateline takes lon +179.9999 -> -179.9999.
    // Origin just WEST of 180, target just EAST of it: short path is EASTWARD
    // (+22 m), NOT ~360 degrees westward.
    const gpsLocation_t originW = makeLlh(0.0, 179.9999, 0);
    const gpsLocation_t targetE = makeLlh(0.0, -179.9999, 0);
    float enu[3];
    followTargetEnuFromLlh(&originW, &targetE, enu);
    EXPECT_NEAR(22.26f, enu[0], 0.5f);    // 0.0002 deg * 111.319 km/deg eastward
    EXPECT_NEAR(0.0f, enu[1], 0.01f);

    // Reverse: origin east of the dateline, target west -> westward negative
    followTargetEnuFromLlh(&targetE, &originW, enu);
    EXPECT_NEAR(-22.26f, enu[0], 0.5f);
}

// --- offset geometry ---------------------------------------------------------

TEST(FollowMeGeometry, OffsetBehindTarget)
{
    const float target[3] = { 100.0f, 200.0f, 10.0f };
    followOffsetConfig_t off = { .distanceM = 10.0f, .angleDeg = 0.0f, .altitudeOffsetM = 5.0f };
    float out[3];

    // Heading north (0): behind = south of target
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(100.0f, out[0], 1e-3f);
    EXPECT_NEAR(190.0f, out[1], 1e-3f);
    EXPECT_NEAR(15.0f, out[2], 1e-3f);

    // Heading east (90): behind = west of target
    followComputeDesiredPosition(target, 90.0f, &off, out);
    EXPECT_NEAR(90.0f, out[0], 1e-3f);
    EXPECT_NEAR(200.0f, out[1], 1e-3f);

    // Heading south (180): behind = north
    followComputeDesiredPosition(target, 180.0f, &off, out);
    EXPECT_NEAR(100.0f, out[0], 1e-3f);
    EXPECT_NEAR(210.0f, out[1], 1e-3f);

    // Heading west (270): behind = east
    followComputeDesiredPosition(target, 270.0f, &off, out);
    EXPECT_NEAR(110.0f, out[0], 1e-3f);
    EXPECT_NEAR(200.0f, out[1], 1e-3f);
}

TEST(FollowMeGeometry, OffsetLeftRightAhead)
{
    const float target[3] = { 0.0f, 0.0f, 0.0f };
    float out[3];

    // Heading north, +90 deg (target's left) = drone to the west (-x)?
    // Target moving north, its left hand points WEST in world (pilot vocab:
    // left of a northbound subject is west). Verify.
    followOffsetConfig_t off = { .distanceM = 10.0f, .angleDeg = 90.0f, .altitudeOffsetM = 0.0f };
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(-10.0f, out[0], 1e-3f);
    EXPECT_NEAR(0.0f, out[1], 1e-3f);

    // Right (-90 / 270) = east
    off.angleDeg = -90.0f;
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(10.0f, out[0], 1e-3f);
    off.angleDeg = 270.0f;
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(10.0f, out[0], 1e-3f);

    // 180 = ahead (north for northbound target)
    off.angleDeg = 180.0f;
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(0.0f, out[0], 1e-3f);
    EXPECT_NEAR(10.0f, out[1], 1e-3f);

    // Rotates with heading: heading east, behind = west
    off.angleDeg = 0.0f;
    followComputeDesiredPosition(target, 90.0f, &off, out);
    EXPECT_NEAR(-10.0f, out[0], 1e-3f);
    EXPECT_NEAR(0.0f, out[1], 1e-3f);

    // Diagonal: heading north, 45 deg between behind and left -> (-sin135?..)
    // = direction (-1,-1)/sqrt2 * 10
    off.angleDeg = 45.0f;
    followComputeDesiredPosition(target, 0.0f, &off, out);
    EXPECT_NEAR(-7.071f, out[0], 1e-2f);
    EXPECT_NEAR(-7.071f, out[1], 1e-2f);
}

TEST(FollowMeGeometry, BearingFromEnu)
{
    EXPECT_NEAR(0.0f, followBearingDegFromEnu(0.0f, 1.0f), 1e-4f);      // north
    EXPECT_NEAR(90.0f, followBearingDegFromEnu(1.0f, 0.0f), 1e-4f);     // east
    EXPECT_NEAR(180.0f, followBearingDegFromEnu(0.0f, -1.0f), 1e-4f);   // south
    EXPECT_NEAR(270.0f, followBearingDegFromEnu(-1.0f, 0.0f), 1e-4f);   // west
    EXPECT_NEAR(45.0f, followBearingDegFromEnu(1.0f, 1.0f), 1e-4f);
    EXPECT_NEAR(315.0f, followBearingDegFromEnu(-1.0f, 1.0f), 1e-4f);
}

TEST(FollowMeGeometry, Wrap180)
{
    EXPECT_NEAR(0.0f, followWrap180(0.0f), 1e-4f);
    EXPECT_NEAR(-179.0f, followWrap180(181.0f), 1e-4f);
    EXPECT_NEAR(179.0f, followWrap180(-181.0f), 1e-4f);
    EXPECT_NEAR(10.0f, followWrap180(370.0f), 1e-4f);
    EXPECT_NEAR(-10.0f, followWrap180(-370.0f), 1e-4f);
    // multiple wraps
    EXPECT_NEAR(0.0f, fabsf(followWrap180(720.0f)), 1e-3f);
}

// --- prediction --------------------------------------------------------------

TEST(FollowMePrediction, ConstantVelocityLead)
{
    const float pos[3] = { 10.0f, 20.0f, 5.0f };
    const float vel[3] = { 2.0f, 0.0f, 1.0f };
    followPredictionConfig_t pred = { .horizonS = 1.5f, .maxLeadM = 0.0f };
    float out[3];
    followPredictPosition(pos, vel, &pred, out);
    EXPECT_NEAR(13.0f, out[0], 1e-4f);
    EXPECT_NEAR(20.0f, out[1], 1e-4f);
    EXPECT_NEAR(6.5f, out[2], 1e-4f);
}

TEST(FollowMePrediction, ZeroHorizonIsPassthrough)
{
    const float pos[3] = { 1.0f, 2.0f, 3.0f };
    const float vel[3] = { 100.0f, 100.0f, 100.0f };
    followPredictionConfig_t pred = { .horizonS = 0.0f, .maxLeadM = 0.0f };
    float out[3];
    followPredictPosition(pos, vel, &pred, out);
    EXPECT_NEAR(1.0f, out[0], 1e-6f);
    EXPECT_NEAR(2.0f, out[1], 1e-6f);
    EXPECT_NEAR(3.0f, out[2], 1e-6f);
}

TEST(FollowMePrediction, LeadCapped)
{
    const float pos[3] = { 0.0f, 0.0f, 0.0f };
    const float vel[3] = { 30.0f, 40.0f, 0.0f };  // 50 m/s
    followPredictionConfig_t pred = { .horizonS = 2.0f, .maxLeadM = 10.0f };  // would be 100 m uncapped
    float out[3];
    followPredictPosition(pos, vel, &pred, out);
    const float lead = sqrtf(out[0] * out[0] + out[1] * out[1]);
    EXPECT_NEAR(10.0f, lead, 1e-3f);
    // direction preserved
    EXPECT_NEAR(0.6f, out[0] / lead, 1e-3f);
    EXPECT_NEAR(0.8f, out[1] / lead, 1e-3f);
}

// --- target state / freshness ------------------------------------------------

TEST(FollowMeTarget, InitIsInvalid)
{
    followTargetState_t t;
    followTargetInit(&t);
    EXPECT_FALSE(t.valid);
    EXPECT_EQ(0u, t.seq);
    EXPECT_FALSE(followTargetIsFresh(&t, 1000000, 500000));
    EXPECT_EQ(UINT32_MAX, followTargetAgeUs(&t, 1000000));
}

TEST(FollowMeTarget, AcceptValidUpdateAndSequence)
{
    followTargetState_t t;
    followTargetInit(&t);
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);

    auto in = makeInput(true, -27.499, 153.0, 3000, 1.0f, 2.0f, 0.0f, true, 900, true);
    EXPECT_TRUE(followTargetUpdate(&t, &in, &origin, 1000000, 200.0f));
    EXPECT_TRUE(t.valid);
    EXPECT_EQ(1u, t.seq);
    EXPECT_NEAR(111.319f, t.positionEnuM[1], 0.1f);
    EXPECT_NEAR(2.0f, t.velocityNEU[1], 1e-5f);   // source velocity used
    EXPECT_FALSE(t.velocityEstimated);
    EXPECT_TRUE(t.headingValid);
    EXPECT_NEAR(90.0f, t.headingDeg, 1e-4f);

    // Fresh at +0.4 s with 500 ms timeout; stale at +0.6 s
    EXPECT_TRUE(followTargetIsFresh(&t, 1400000, 500000));
    EXPECT_FALSE(followTargetIsFresh(&t, 1600001, 500000));
    EXPECT_EQ(400000u, followTargetAgeUs(&t, 1400000));
}

TEST(FollowMeTarget, InvalidPacketClearsValidity)
{
    followTargetState_t t;
    followTargetInit(&t);
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    auto good = makeInput(true, -27.499, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_TRUE(followTargetUpdate(&t, &good, &origin, 1000000, 200.0f));
    auto bad = makeInput(false, -27.499, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_FALSE(followTargetUpdate(&t, &bad, &origin, 1100000, 200.0f));
    EXPECT_FALSE(t.valid);
    EXPECT_FALSE(followTargetIsFresh(&t, 1100000, 500000));
    EXPECT_EQ(1u, t.dropCount);

    // Recovery: a new valid packet restores state
    EXPECT_TRUE(followTargetUpdate(&t, &good, &origin, 1200000, 200.0f));
    EXPECT_TRUE(t.valid);
}

TEST(FollowMeTarget, RejectsNullOriginAndGarbageCoords)
{
    followTargetState_t t;
    followTargetInit(&t);
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    auto in = makeInput(true, -27.499, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_FALSE(followTargetUpdate(&t, &in, nullptr, 1000000, 200.0f));
    EXPECT_EQ(0u, t.seq);

    auto badLat = makeInput(true, 95.0, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_FALSE(followTargetUpdate(&t, &badLat, &origin, 1000000, 200.0f));
    auto badLon = makeInput(true, -27.499, 181.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_FALSE(followTargetUpdate(&t, &badLon, &origin, 1000000, 200.0f));
    // Absurd altitude delta (> 200 m)
    auto badAlt = makeInput(true, -27.499, 153.0, 300000, 0, 0, 0, false, 0, false);
    EXPECT_FALSE(followTargetUpdate(&t, &badAlt, &origin, 1000000, 200.0f));
    EXPECT_EQ(4u, t.dropCount);   // null origin + bad lat + bad lon + bad alt
}

TEST(FollowMeTarget, TeleportJumpRejected)
{
    followTargetState_t t;
    followTargetInit(&t);
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    auto a = makeInput(true, -27.499, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_TRUE(followTargetUpdate(&t, &a, &origin, 1000000, 200.0f));

    // Jump ~1.1 km north — must be rejected with a 200 m limit
    auto b = makeInput(true, -27.489, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_FALSE(followTargetUpdate(&t, &b, &origin, 1100000, 200.0f));
    EXPECT_EQ(1u, t.seq);              // previous fix retained
    EXPECT_TRUE(t.valid);              // stale-ness is what the timeout decides
    EXPECT_NEAR(111.319f, t.positionEnuM[1], 0.1f);

    // Limit 0 disables the jump gate
    EXPECT_TRUE(followTargetUpdate(&t, &b, &origin, 1200000, 0.0f));
    EXPECT_EQ(2u, t.seq);
}

TEST(FollowMeTarget, VelocityDifferentiationWhenSourceSilent)
{
    followTargetState_t t;
    followTargetInit(&t);
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    auto a = makeInput(true, -27.5000, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_TRUE(followTargetUpdate(&t, &a, &origin, 1000000, 0.0f));
    EXPECT_FALSE(t.velocityEstimated);
    EXPECT_NEAR(0.0f, t.velocityNEU[1], 1e-6f);

    // Moves 11.1319 m north in 1 s -> +11.13 m/s estimated
    auto b = makeInput(true, -27.4999, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_TRUE(followTargetUpdate(&t, &b, &origin, 2000000, 0.0f));
    EXPECT_TRUE(t.velocityEstimated);
    EXPECT_NEAR(11.1319f, t.velocityNEU[1], 0.05f);
}

TEST(FollowMeTarget, FutureTimestampTreatedStale)
{
    followTargetState_t t;
    followTargetInit(&t);
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    auto a = makeInput(true, -27.499, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_TRUE(followTargetUpdate(&t, &a, &origin, 1000000, 0.0f));
    // Clock now BEFORE last update (e.g. micros wrap vs stored) => stale, age unknown
    EXPECT_FALSE(followTargetIsFresh(&t, 500000, 500000));
    EXPECT_EQ(UINT32_MAX, followTargetAgeUs(&t, 500000));
}

TEST(FollowMeTarget, WrapNearMaxUintTimestamp)
{
    // micros() near wrap: last update at UINT32_MAX-1s, now = 1s after wrap
    followTargetState_t t;
    followTargetInit(&t);
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    const timeUs_t nearWrap = UINT32_MAX - 1000000u;
    auto a = makeInput(true, -27.499, 153.0, 3000, 0, 0, 0, false, 0, false);
    EXPECT_TRUE(followTargetUpdate(&t, &a, &origin, nearWrap, 0.0f));
    const timeUs_t afterWrap = 500000u;   // (2^32-1-1e6) -> 5e5 wraps at age 1,500,001 us
    EXPECT_TRUE(followTargetIsFresh(&t, afterWrap, 2000000));
    EXPECT_EQ(1500001u, followTargetAgeUs(&t, afterWrap));
}

TEST(FollowMeTarget, HeadingWrapNormalize)
{
    followTargetState_t t;
    followTargetInit(&t);
    const gpsLocation_t origin = makeLlh(-27.5, 153.0, 3000);
    // 3600 deci-deg = 360 deg -> normalise to 0
    auto a = makeInput(true, -27.499, 153.0, 3000, 0, 0, 0, false, 3600, true);
    EXPECT_TRUE(followTargetUpdate(&t, &a, &origin, 1000000, 0.0f));
    EXPECT_NEAR(0.0f, t.headingDeg, 1e-4f);
    // negative heading normalises into [0,360)
    auto b = makeInput(true, -27.499, 153.0, 3000, 0, 0, 0, false, -900, true);
    EXPECT_TRUE(followTargetUpdate(&t, &b, &origin, 1100000, 0.0f));
    EXPECT_NEAR(270.0f, t.headingDeg, 1e-4f);
}
