/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "flight/follow_me.h"

#include "common/maths.h"
#include "common/vector.h"

// Signed 32-bit timestamp comparison (upstream cmp32 convention, time.h)
static inline bool followTimeAfter(timeUs_t a, timeUs_t b) { return (int32_t)(a - b) > 0; }

// Elevation-angle sanity window for external altitudes (baro/GPS garbage
// filter): reject altitudes further than this from the origin.
#define FOLLOW_ALT_LIMIT_M 200.0f

void followTargetInit(followTargetState_t *t)
{
    memset(t, 0, sizeof(*t));
    t->lastUpdateUs = 0;    // "never" — callers must check valid/age, not zero
}

void followTargetEnuFromLlh(const gpsLocation_t *origin, const gpsLocation_t *llh, float enuM[3])
{
    // Linearised model matching upstream GPS_distance2d (gps.c): equirectangular
    // with cos(lat) longitude scaling — but with the longitude delta wrapped in
    // 64-bit first, which makes it correct across the 180-degree meridian
    // (upstream's int32 delta overflows for deltas beyond ~193 degrees).
    int64_t deltaLon = (int64_t)llh->lon - (int64_t)origin->lon;
    const int64_t deg360 = 360LL * GPS_DEGREES_DIVIDER;
    while (deltaLon > deg360 / 2) {
        deltaLon -= deg360;
    }
    while (deltaLon <= -deg360 / 2) {
        deltaLon += deg360;
    }
    // EARTH_ANGLE_TO_CM converts deg*1e-7 steps to cm at unit latitude scale.
    const float cosLat = cos_approx(DEGREES_TO_RADIANS((float)origin->lat / GPS_DEGREES_DIVIDER));
    enuM[0] = (float)deltaLon * cosLat * EARTH_ANGLE_TO_CM * 0.01f;        // East, m
    enuM[1] = (float)(llh->lat - origin->lat) * EARTH_ANGLE_TO_CM * 0.01f;  // North, m
    enuM[2] = (float)(llh->altCm - origin->altCm) * 0.01f;                  // Up, m
}

bool followTargetUpdate(followTargetState_t *t, const followTargetInput_t *in,
                        const gpsLocation_t *origin, timeUs_t nowUs, float jumpLimitM)
{
    if (!in->valid) {
        // Explicit invalidation: state goes bad immediately so
        // followTargetIsFresh() fails from this instant.
        t->valid = false;
        t->dropCount++;
        return false;
    }
    if (!origin) {
        t->dropCount++;
        return false;   // no arm-point origin yet — cannot build ENU
    }

    // Range gates on raw geodetic fields (catches garbage before math).
    if (llabs(in->llh.lat) > 90L * GPS_DEGREES_DIVIDER ||
        llabs(in->llh.lon) > 180L * GPS_DEGREES_DIVIDER) {
        t->dropCount++;
        return false;
    }

    float enu[3];
    followTargetEnuFromLlh(origin, &in->llh, enu);
    if (!isfinite(enu[0]) || !isfinite(enu[1]) || !isfinite(enu[2])) {
        t->dropCount++;
        return false;
    }
    if (fabsf(enu[2]) > FOLLOW_ALT_LIMIT_M) {
        t->dropCount++;
        return false;
    }

    if (in->velValid) {
        if (!isfinite(in->velocityNEU[0]) || !isfinite(in->velocityNEU[1]) || !isfinite(in->velocityNEU[2])) {
            t->dropCount++;
            return false;
        }
    }

    // Jump/teleport rejection against the previously accepted fix.
    // Distance is computed in the local ENU plane (valid for the short
    // intervals between packets at any sane target speed).
    if (t->valid && jumpLimitM > 0.0f) {
        const float dx = enu[0] - t->positionEnuM[0];
        const float dy = enu[1] - t->positionEnuM[1];
        const float horizJump = sqrtf(dx * dx + dy * dy);
        if (horizJump > jumpLimitM) {
            t->dropCount++;
            return false;
        }
    }

    // Velocity: prefer source-provided; otherwise differentiate positions
    // when we have a previous fix with an earlier timestamp.
    bool velocityEstimated = false;
    float vel[3] = { 0.0f, 0.0f, 0.0f };
    if (in->velValid) {
        vel[0] = in->velocityNEU[0];
        vel[1] = in->velocityNEU[1];
        vel[2] = in->velocityNEU[2];
    } else if (t->valid && followTimeAfter(nowUs, t->lastUpdateUs)) {
        const float dtS = (nowUs - t->lastUpdateUs) * 1e-6f;
        if (dtS > 0.0f) {
            vel[0] = (enu[0] - t->positionEnuM[0]) / dtS;
            vel[1] = (enu[1] - t->positionEnuM[1]) / dtS;
            vel[2] = (enu[2] - t->positionEnuM[2]) / dtS;
            velocityEstimated = true;
        }
    }

    t->llh = in->llh;
    t->positionEnuM[0] = enu[0];
    t->positionEnuM[1] = enu[1];
    t->positionEnuM[2] = enu[2];
    t->velocityNEU[0] = vel[0];
    t->velocityNEU[1] = vel[1];
    t->velocityNEU[2] = vel[2];
    t->velocityEstimated = velocityEstimated;
    if (in->headingValid) {
        float heading = (float)in->headingDeciDeg * 0.1f;
        heading = fmodf(heading, 360.0f);
        if (heading < 0.0f) {
            heading += 360.0f;
        }
        t->headingDeg = heading;
        t->headingValid = true;
    }
    t->lastUpdateUs = nowUs;
    t->valid = true;
    t->seq++;
    return true;
}

bool followTargetIsFresh(const followTargetState_t *t, timeUs_t nowUs, timeUs_t timeoutUs)
{
    if (!t->valid || t->seq == 0) {
        return false;
    }
    // Guard against a bogus timestamp ordering; treat as stale.
    if (followTimeAfter(t->lastUpdateUs, nowUs)) {
        return false;
    }
    const timeUs_t ageUs = nowUs - t->lastUpdateUs;
    return ageUs <= timeoutUs;
}

timeUs_t followTargetAgeUs(const followTargetState_t *t, timeUs_t nowUs)
{
    if (t->seq == 0 || followTimeAfter(t->lastUpdateUs, nowUs)) {
        return UINT32_MAX;
    }
    return nowUs - t->lastUpdateUs;
}

void followPredictPosition(const float positionEnuM[3], const float velocityNEU[3],
                           const followPredictionConfig_t *pred, float outEnuM[3])
{
    outEnuM[0] = positionEnuM[0];
    outEnuM[1] = positionEnuM[1];
    outEnuM[2] = positionEnuM[2];

    if (!pred || pred->horizonS <= 0.0f) {
        return;
    }

    float leadX = velocityNEU[0] * pred->horizonS;
    float leadY = velocityNEU[1] * pred->horizonS;

    if (pred->maxLeadM > 0.0f) {
        const float lead = sqrtf(leadX * leadX + leadY * leadY);
        if (lead > pred->maxLeadM && lead > 0.0f) {
            const float scale = pred->maxLeadM / lead;
            leadX *= scale;
            leadY *= scale;
        }
    }

    outEnuM[0] += leadX;
    outEnuM[1] += leadY;
    outEnuM[2] += velocityNEU[2] * pred->horizonS;
}

void followComputeDesiredPosition(const float targetEnuM[3], float headingDeg,
                                  const followOffsetConfig_t *offset, float outEnuM[3])
{
    // Compass convention: heading 0 = North (+y ENU), 90 = East (+x ENU),
    // CW-positive. Unit forward vector in ENU: (sin h, cos h).
    //
    // Relative offset angle convention (pilot/shot vocabulary, PX4-style):
    //   0   = drone directly BEHIND the target's tail (at target - forward*d)
    //   90  = drone to the target's LEFT  (target's left = (-cos h, +sin h)*d)
    //   180 = drone ahead of the target
    //   270 (-90) = drone to the target's RIGHT
    //
    // A relative angle a places the drone's *station* direction, measured
    // clockwise from "straight behind" as seen from above:
    //   behind vector b = -(sin h, cos h)
    //   rotate b by a clockwise in world = CW rotation of a heading-frame
    //   vector:  (b' = R_cw(a) b) with R_cw(a) = [[ cos a, sin a],
    //                                              [-sin a, cos a]]
    // Derivation + worked examples in docs/follow-me/geometry.md.
    const float h = DEGREES_TO_RADIANS(headingDeg);
    const float a = DEGREES_TO_RADIANS(offset->angleDeg);

    float sinH, cosH, sinA, cosA;
    sincosf_approx(h, &sinH, &cosH);
    sincosf_approx(a, &sinA, &cosA);

    // behind vector (unit)
    const float bx = -sinH;
    const float by = -cosH;

    // clockwise rotation of (bx, by) by angle a
    const float dirX = cosA * bx + sinA * by;
    const float dirY = -sinA * bx + cosA * by;

    outEnuM[0] = targetEnuM[0] + dirX * offset->distanceM;
    outEnuM[1] = targetEnuM[1] + dirY * offset->distanceM;
    outEnuM[2] = targetEnuM[2] + offset->altitudeOffsetM;
}

float followBearingDegFromEnu(float dxEast, float dyNorth)
{
    // atan2(east, north) -> compass bearing.
    float deg = RADIANS_TO_DEGREES(atan2f(dxEast, dyNorth));
    if (deg < 0.0f) {
        deg += 360.0f;
    }
    return deg;
}

float followWrap180(float angleDeg)
{
    float a = fmodf(angleDeg + 540.0f, 360.0f);
    if (a < 0.0f) {
        a += 360.0f;
    }
    return a - 180.0f;
}
