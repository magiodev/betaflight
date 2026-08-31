/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Betaflight is distributed in the hope that it will be useful,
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
 * FOLLOW_ME — generic moving-target support layer (EXPERIMENTAL).
 *
 * The feature is FOLLOW_ME driven by a MOVING TARGET. A target provider
 * (first implementation: external/phone GNSS; future: CRSF feed, ESP32
 * companion, UWB, vision companion) emits OBSERVATIONS. Observations are
 * NOT truth: they are validated, smoothed and tracked into an ESTIMATE with
 * an explicit availability state and confidence. Only the estimate drives
 * navigation. Loss of confidence reduces autonomy. See
 * docs/follow-me/architecture-decision.md + error-budget.md.
 *
 * Data flow:
 *
 *   provider -> followObservation_t
 *            -> validation (range, plausibility, monotonicity, motion gates)
 *            -> smoothing (PT1 position / velocity, outlier-gated)
 *            -> followEstimate_t {availability, confidence, state}
 *            -> prediction (latency compensation)
 *            -> follow offset -> Betaflight navigation
 *
 * Coordinate frames:
 *  - llh        : lat/lon int32 degrees * 1e7, altCm (gpsLocation_t)
 *  - origin     : arm-point GPS fix; anchor of the ENU frame (absolute obs)
 *  - ENU        : x=East, y=North, z=Up, metres (positionNav convention)
 *  - relative   : vector from the DRONE to the target, ENU-aligned metres
 *                 (future relative providers: UWB/vision; absolute-only today)
 *  - angles     : degrees; heading is compass (0=N, CW-positive)
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/time.h"
#include "common/vector.h"
#include "io/gps.h"

// ---------------------------------------------------------------------------
// Source & availability
// ---------------------------------------------------------------------------

typedef enum {
    FOLLOW_SOURCE_NONE = 0,
    FOLLOW_SOURCE_GNSS_ABSOLUTE,   // lat/lon/alt from any GNSS receiver (phone, tracker, MSP)
    FOLLOW_SOURCE_RELATIVE_ENU,    // future: UWB / vision relative vector (unsupported yet)
    FOLLOW_SOURCE_SYNTHETIC,       // test harness
    FOLLOW_SOURCE_COUNT
} followSource_e;

// Target availability state machine (docs/follow-me/safety-model.md):
//
//   NO_TARGET --first plausible obs--> ACQUIRING
//   ACQUIRING --N consistent obs-->   VALID
//   ACQUIRING --hard stale-->         NO_TARGET
//   VALID     --low conf / rejects--> DEGRADED
//   VALID     --soft timeout-->       STALE
//   DEGRADED  --recovered-->          VALID
//   DEGRADED  --soft timeout-->       STALE
//   STALE     --fresh obs-->          ACQUIRING (re-acquire, never straight to VALID)
//   ANY       --hard timeout-->       LOST
//   LOST      --fresh obs-->          ACQUIRING
typedef enum {
    FOLLOW_TARGET_NONE = 0,
    FOLLOW_TARGET_ACQUIRING,
    FOLLOW_TARGET_VALID,
    FOLLOW_TARGET_DEGRADED,
    FOLLOW_TARGET_STALE,
    FOLLOW_TARGET_LOST,
} followAvailability_e;

// Follow-Me flight-mode safety states (runtime; see follow_me_runtime.c)
typedef enum {
    FOLLOW_STATE_IDLE = 0,       // mode not requested (MANUAL)
    FOLLOW_STATE_PENDING,        // requested, waiting for GPS/origin/valid target
    FOLLOW_STATE_ACTIVE,         // navigating to follow position
    FOLLOW_STATE_TARGET_LOST,    // was active, target unavailable -> hover, await recovery or exit
    FOLLOW_STATE_GPS_INVALID,    // drone GPS/estimator invalid -> hover, exit to pilot
} followState_e;

// ---------------------------------------------------------------------------
// Observation (raw provider packet)
// ---------------------------------------------------------------------------

typedef struct followObservation_s {
    followSource_e source;

    // Absolute position (FOLLOW_SOURCE_GNSS_ABSOLUTE / SYNTHETIC)
    gpsLocation_t llh;
    // Relative position, ENU-aligned metres from the drone (future providers).
    // Used when absoluteAvailable is false; requires relativeAvailable.
    vector3_t relativeEnuM;

    bool absoluteAvailable;
    bool relativeAvailable;

    // Velocity (ENU m/s). Optional — the estimator differentiates position
    // when absent, and cross-checks reported vs implied velocity.
    vector3_t velocityEnuMps;
    bool velocityAvailable;

    // Target heading, compass decidegrees (0..3599). Optional.
    int16_t headingDeciDeg;
    bool headingAvailable;

    // Optional quality hints from the provider; 0 = unknown.
    float hAccM;            // horizontal position accuracy (e.g. GNSS hAcc)
    float velAccMps;        // velocity accuracy
    float headingAccDeg;    // heading accuracy

    // Provider sequence number for ordering (0 = provider does not sequence).
    // Non-zero seqs must strictly increase; older/equal seqs are dropped.
    uint32_t seq;

    // true = provider explicitly says it has no target (invalidates state).
    bool explicitInvalid;
} followObservation_t;

// ---------------------------------------------------------------------------
// Validation configuration (static, from PG at runtime; testable)
// ---------------------------------------------------------------------------

typedef struct followValidationConfig_s {
    float maxJumpM;           // absolute cap on single-packet position jump (metres)
    float maxImpliedVelMps;   // implied velocity between packets above which the packet is rejected
    float maxImpliedAccMps2;  // implied acceleration (implied-vel change) reject cap; 0 disables
    float velConsistencyMps;  // |reported vel - implied vel| above which confidence degrades (0 disables)
    float maxAltDeltaM;       // altitude sanity vs origin
    float maxRelRangeM;       // relative-observation range cap
    uint8_t acquireCount;     // accepted consistent observations required ACQUIRING -> VALID
    uint8_t degradeRejects;   // consecutive rejects (while VALID) before DEGRADED
    uint16_t softTimeoutMs;   // fresh -> STALE (no active navigation beyond this)
    uint16_t hardTimeoutMs;   // -> LOST, confidence 0
} followValidationConfig_t;

// ---------------------------------------------------------------------------
// Estimate
// ---------------------------------------------------------------------------

// Per-reason reject counters — forensics for "why is it not following".
typedef struct followRejectCounters_s {
    uint16_t invalid;        // explicit invalid / bad source
    uint16_t range;          // lat/lon/alt out of range
    uint16_t jump;           // position jump gate
    uint16_t velocity;       // implied velocity gate
    uint16_t accel;          // implied acceleration gate
    uint16_t timestamp;      // non-monotonic / duplicate / out-of-order
    uint16_t altDelta;       // altitude delta gate
    uint16_t relRange;       // relative range gate
} followRejectCounters_t;

typedef struct followEstimate_s {
    followAvailability_e availability;
    followSource_e source;            // source of the current estimate

    // Filtered state (ENU metres / m/s relative to origin for absolute obs;
    // for relative obs the estimate is the drone+vector, same frame).
    vector3_t positionEnuM;
    vector3_t velocityEnuMps;         // filtered or differentiated
    float headingDeg;                 // meaningful when headingValid
    bool headingValid;
    bool headingFromVelocity;         // true = derived from motion, not provider heading

    float confidence;                 // 0..1 — trust in the CURRENT estimate
    float posUncertaintyM;            // modelled position uncertainty (from acc hints + rejects)
    bool positionValid;               // estimate carries a usable position

    timeUs_t lastAcceptedUs;          // monotonic timestamp of last accepted obs
    timeUs_t lastObsUs;               // timestamp of last observation SEEN (valid or not)
    uint16_t acceptedCount;           // total accepted observations (never reset)
    uint8_t acquireRun;               // consecutive accepted obs (acquire gate, reset on reject/loss)
    uint32_t seq;                     // accepted sequence number (monotonic)
    uint32_t lastObsSeq;              // last observed provider seq (out-of-order gate)

    followRejectCounters_t rejects;
    uint8_t consecutiveRejects;
    float velConsistencyMps;          // last reported-vs-implied velocity disagreement (diagnostics)
} followEstimate_t;

// ---------------------------------------------------------------------------
// API
// ---------------------------------------------------------------------------

// Initialise/reset an estimate.
void followEstimateInit(followEstimate_t *est);

// Ingest one observation. nowUs = caller micros(). dronePosEnuM may be NULL
// when the drone estimate is unavailable (relative obs then cannot be
// anchored; absolute path unaffected). Returns true when the observation was
// accepted into the estimate. The estimate (availability/confidence/counters)
// is updated on every call, including rejects and staleness progression.
bool followEstimateUpdate(followEstimate_t *est,
                          const followObservation_t *obs,
                          const gpsLocation_t *origin,
                          const vector3_t *dronePosEnuM,
                          timeUs_t nowUs,
                          const followValidationConfig_t *cfg);

// Availability helpers
bool followTargetIsNavigable(const followEstimate_t *est, timeUs_t nowUs, timeUs_t softTimeoutUs);
timeUs_t followTargetAgeUs(const followEstimate_t *est, timeUs_t nowUs);

// ---------------------------------------------------------------------------
// Geometry (unchanged, unit-proven)
// ---------------------------------------------------------------------------

// Convert target lat/lon/alt to ENU metres relative to origin (equirectangular,
// cos(lat) longitude scaling, 64-bit antimeridian-safe wrap).
void followEnuFromLlh(const gpsLocation_t *origin, const gpsLocation_t *llh, float enuM[3]);

// Offset of the desired drone position relative to the (predicted) target,
// rotated by target heading when available, else by drone heading (headingless).
typedef struct followOffsetConfig_s {
    float distanceM;          // horizontal offset magnitude (>= 0)
    float angleDeg;           // 0 = behind target, +90 = target's left, 180 = ahead, -90 = right
    float altitudeOffsetM;    // drone altitude relative to target (positive = higher)
} followOffsetConfig_t;

typedef struct followPredictionConfig_s {
    float horizonS;           // lookahead time (0 disables prediction)
    float maxLeadM;           // cap on |vel|*horizon (0 = uncapped)
    float maxHorizonAgeScale; // effective horizon scales with obs age: horizon + age*this (0 = fixed)
} followPredictionConfig_t;

// Predicted target position: pos + vel * effective horizon (lead capped).
// obsAgeUs optionally extends the horizon for latency compensation (Level 4).
void followPredictPosition(const float positionEnuM[3], const float velocityEnuMps[3],
                           const followPredictionConfig_t *pred,
                           timeUs_t obsAgeUs,
                           float outEnuM[3]);

// Desired drone position = predicted target + rotate(heading, offset).
void followComputeDesiredPosition(const float targetEnuM[3], float headingDeg,
                                  const followOffsetConfig_t *offset,
                                  float outEnuM[3]);

float followBearingDegFromEnu(float dxEast, float dyNorth);
float followWrap180(float angleDeg);
