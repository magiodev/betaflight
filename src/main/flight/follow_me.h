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

/*
 * FOLLOW_ME — experimental GPS moving-target following support (EXPERIMENTAL).
 *
 * Pure support layer: target state model, validity/staleness rules,
 * ENU conversion, prediction and follow-offset geometry.
 * NO side effects, no global firmware coupling — everything takes its
 * inputs explicitly so the whole module is host-unit-testable.
 *
 * Coordinate frames (see docs/follow-me/architecture-decision.md):
 *  - llh         : lat/lon int32 degrees * 1e7, altCm   (gpsLocation_t, upstream convention)
 *  - ENU origin  : arm-point GPS fix (positionEstimatorGetGpsOrigin), metres
 *  - ENU         : x=East, y=North, z=Up, metres        (positionNav convention)
 *  - angles      : degrees; heading is compass (0=N, CW-positive)
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/time.h"
#include "common/vector.h"
#include "io/gps.h"

// Follow-Me safety state machine (docs/follow-me/safety-model.md)
typedef enum {
    FOLLOW_STATE_IDLE = 0,       // mode not requested (MANUAL)
    FOLLOW_STATE_PENDING,        // requested, waiting for GPS fix + origin + valid fresh target
    FOLLOW_STATE_ACTIVE,         // navigating to follow position
    FOLLOW_STATE_TARGET_LOST,    // was active, target stale/invalid -> hover, await recovery or exit
    FOLLOW_STATE_GPS_INVALID,    // GPS/estimator invalid -> hover, exit to pilot
} followState_e;

// External moving-target update, as delivered by a transport (Phase B/C) or
// the synthetic harness (Phase A). All fields optional except llh when valid.
typedef struct followTargetInput_s {
    gpsLocation_t llh;        // target lat/lon (deg*1e7) / altCm
    float velocityNEU[3];     // m/s, ENU frame. Set velValid=false if unknown.
    bool velValid;
    int16_t headingDeciDeg;   // target heading, compass degrees *10 (0..3599); valid only when headingValid
    bool headingValid;        // true when headingDeciDeg is meaningful
    bool valid;               // source explicitly invalidates with false
} followTargetInput_t;

// Filtered/validated target state maintained by the module.
typedef struct followTargetState_s {
    bool valid;               // passes all validity gates right now (see followTargetIsFresh())
    gpsLocation_t llh;        // last raw fix
    float positionEnuM[3];    // last raw fix converted to ENU metres (relative to origin)
    float velocityNEU[3];     // m/s ENU (from input when velValid, else differentiated)
    bool velocityEstimated;   // true when velocity came from differentiation, not the source
    float headingDeg;         // degrees, compass; only meaningful when headingValid
    bool headingValid;
    timeUs_t lastUpdateUs;    // micros() timestamp of last accepted packet
    uint32_t seq;             // accepted packet counter (monotonic; duplicates/invalid dropped)
    uint32_t dropCount;       // packets rejected since init (diagnostics)
    float hAccM;              // optional horizontal accuracy estimate, metres (0 = unknown)
} followTargetState_t;

// Offset of the desired drone position behind/beside the target, rotated by
// target heading when available, else by drone heading (headingless mode).
typedef struct followOffsetConfig_s {
    float distanceM;          // horizontal offset magnitude, metres (>= 0)
    float angleDeg;           // relative angle: 0 = directly behind target, +90 = target's left, 180 = ahead, -90/270 = right
    float altitudeOffsetM;    // drone altitude above target, metres (positive = higher)
} followOffsetConfig_t;

typedef struct followPredictionConfig_s {
    float horizonS;           // lookahead time, seconds (0 disables prediction)
    float maxLeadM;           // cap on |vel|*horizon, metres (0 = uncapped)
} followPredictionConfig_t;

// --- target state -----------------------------------------------------------

// Initialise/reset the target state container.
void followTargetInit(followTargetState_t *t);

// Ingest one packet. Returns true if accepted (seq incremented).
// Rejected when: input invalid, origin unavailable, non-finite values,
// implausible jump from previous fix (jumpLimitM, 0 disables the check),
// or no new position (same lat/lon) when already valid — timestamp refresh
// still applies to identical packets because they may carry new velocity.
// lastUpdateUs must be the caller's micros() timestamp (injected for testability).
bool followTargetUpdate(followTargetState_t *t, const followTargetInput_t *in,
                        const gpsLocation_t *origin, timeUs_t nowUs,
                        float jumpLimitM);

// Freshness gate: state valid AND last accepted packet newer than timeoutUs
// measured against nowUs.
bool followTargetIsFresh(const followTargetState_t *t, timeUs_t nowUs, timeUs_t timeoutUs);

// Age of the last accepted packet in microseconds; UINT32_MAX when never updated.
timeUs_t followTargetAgeUs(const followTargetState_t *t, timeUs_t nowUs);

// --- geometry ---------------------------------------------------------------

// Convert target lat/lon/alt to ENU metres relative to origin, using the same
// linearised equirectangular model as upstream GPS_distance2d (equirectangular
// with cos(lat) longitude scaling and 180-degree meridian wrap).
void followTargetEnuFromLlh(const gpsLocation_t *origin, const gpsLocation_t *llh,
                            float enuM[3]);

// Predicted horizontal target position: pos + vel_xy * horizon, lead capped by
// cfg->maxLeadM. Vertical uses vel_z un-capped with the same horizon.
void followPredictPosition(const float positionEnuM[3], const float velocityNEU[3],
                           const followPredictionConfig_t *pred,
                           float outEnuM[3]);

// Desired drone position = predicted target + rotate(heading, offset).
// headingDeg: compass heading used to rotate the relative angle
//   (compass cw degrees; ENU vector for heading h: (-sin h, +cos h) is forward...
//   careful: compass "north" = +East/North frame +y; "behind" means the drone sits
//   at target - headingVector*distance for angle 0).
// Reference: docs/follow-me/geometry.md. Output ENU metres relative to origin.
void followComputeDesiredPosition(const float targetEnuM[3], float headingDeg,
                                  const followOffsetConfig_t *offset,
                                  float outEnuM[3]);

// Compass bearing (degrees 0..360) from ENU vector (dx east, dy north).
float followBearingDegFromEnu(float dxEast, float dyNorth);

// Shortest signed angular difference a-b normalised to (-180, +180].
float followWrap180(float angleDeg);
