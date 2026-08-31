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
 * EXPERIMENTAL FOLLOW_ME runtime. See docs/follow-me/architecture-decision.md
 *
 * FOLLOW_ME is a CLIENT of the existing Betaflight navigation pipeline,
 * exactly like flight_plan_nav (AUTOPILOT mode). No PID-loop changes: the
 * estimated follow position becomes an ENU setpoint handed to positionNav,
 * which the existing positionControl() (TASK_POSHOLD, via POS_HOLD_MODE)
 * turns into autopilotAngle[] / yaw / altitude targets consumed by pid.c.
 *
 * Provider-agnostic data path (follow_me.h documents the layers):
 *
 *   provider obs -> followEstimateUpdate (validate, smooth, confidence,
 *                    availability FSM) -> [ACTIVE?] prediction -> offset
 *                 -> positionNav -> Betaflight control -> drone
 *
 * Navigation-level safety state machine (target availability FSM lives in
 * the estimator; this maps it + drone-side health onto mode behaviour):
 *
 *   IDLE --------(switch on, armed)------------> PENDING
 *   PENDING -----(drone ok + target navigable)-> ACTIVE
 *   ACTIVE ------(target not navigable)-------> TARGET_LOST   (mode off, pilot)
 *   ACTIVE ------(drone GPS/estimator bad)----> GPS_INVALID   (mode off)
 *   TARGET_LOST -(target navigable again)-----> ACTIVE        (switch still on)
 *   GPS_INVALID -(drone ok)-------------------> PENDING
 *   ANY ---------(switch off / rescue / failsafe)-----------> IDLE / GPS_INVALID
 *
 * "Hover" = FOLLOW_ME_MODE off: the craft falls back to the pilot's
 * remaining modes (angle, or poshold if separately switched). Confidence
 * loss reduces autonomy — never increases it. No autonomous search/recovery.
 */

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "platform.h"

#ifndef USE_WING
#ifdef USE_FOLLOW_ME

#include "build/debug.h"
#include "common/maths.h"
#include "common/time.h"
#include "common/vector.h"

#include "drivers/time.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "flight/follow_me.h"
#include "flight/follow_me_runtime.h"
#include "flight/imu.h"
#include "flight/position_estimator.h"
#include "flight/position_nav.h"
#include "io/gps.h"
#include "pg/follow_me.h"
#include "sensors/sensors.h"

// Sentinel acceptance radius: positionNav never self-completes a follow leg
// (same mechanism as flight_plan_nav carrot legs).
#define FOLLOW_NO_ARRIVAL_M      -1.0f

// Hard ceiling for the nav cruise speed handed to positionNav, bounding
// garbage config values (the real cap is follow_me_max_speed).
#define FOLLOW_SPEED_CEILING_CMS 2500

typedef struct followMeRuntimeState_s {
    followState_e state;
    bool modeWasActive;
    bool navTargetActive;

    // diagnostics (debug/blackbox/MSP)
    float desiredEnuM[3];
    float distanceToTargetM;
    float distanceErrorM;      // |desired - current|, metres
    uint32_t updateCount;
} followMeRuntimeState_t;

static followMeRuntimeState_t followState;
static followEstimate_t followEstimate;

static void validationConfig(followValidationConfig_t *cfg)
{
    const followMeConfig_t *c = followMeConfig();
    cfg->maxJumpM = (float)c->jumpLimitM;
    cfg->maxImpliedVelMps = c->maxImpliedSpeedCms * 0.01f;
    cfg->maxImpliedAccMps2 = c->maxImpliedAccCms2 * 0.01f;
    cfg->velConsistencyMps = c->velConsistencyCms * 0.01f;
    cfg->maxAltDeltaM = 200.0f;
    cfg->maxRelRangeM = (float)c->maxRelRangeM;
    cfg->acquireCount = 3;
    cfg->degradeRejects = 3;
    cfg->softTimeoutMs = c->targetTimeoutMs;
    cfg->hardTimeoutMs = c->hardTimeoutMs;
}

static bool droneNavHealthy(void)
{
    // Same shape as the AUTOPILOT activation gate in core.c, plus the
    // estimator requirements Follow-Me works against.
    if (!sensors(SENSOR_GPS) || !STATE(GPS_FIX)) {
        return false;
    }
    if (gpsSol.numSat < followMeConfig()->minSats) {
        return false;
    }
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    return est->isValidXY;
}

static bool targetNavigable(timeUs_t nowUs)
{
    const followMeConfig_t *c = followMeConfig();
    if (followEstimate.confidence * 100.0f < (float)c->minConfidencePct) {
        return false;
    }
    const timeUs_t softUs = (timeUs_t)c->targetTimeoutMs * 1000U;
    return followTargetIsNavigable(&followEstimate, nowUs, softUs);
}

static void followClearNavTarget(void)
{
    if (followState.navTargetActive) {
        positionNavClearTarget();
        followState.navTargetActive = false;
    }
}

void followMeInit(void)
{
    memset(&followState, 0, sizeof(followState));
    followEstimateInit(&followEstimate);
    followState.state = FOLLOW_STATE_IDLE;
}

void followMeSetObservation(const followObservation_t *obs, timeUs_t nowUs)
{
    static gpsLocation_t originCopy;
    const gpsLocation_t *origin = positionEstimatorGetGpsOrigin(&originCopy) ? &originCopy : NULL;

    vector3_t droneEnu;
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    vector3_t *drone = NULL;
    if (est->isValidXY) {
        // estimator cm ENU -> metres
        droneEnu.x = est->position.v[ENU_E] * 0.01f;
        droneEnu.y = est->position.v[ENU_N] * 0.01f;
        droneEnu.z = est->position.v[ENU_U] * 0.01f;
        drone = &droneEnu;
    }

    followValidationConfig_t vcfg;
    validationConfig(&vcfg);
    (void)followEstimateUpdate(&followEstimate, obs, origin, drone, nowUs, &vcfg);
}

followState_e followMeGetState(void)
{
    return followState.state;
}

void followMeRun(timeUs_t currentTimeUs)
{
    const followMeConfig_t *cfg = followMeConfig();
    const bool wantActive = ARMING_FLAG(ARMED) && IS_RC_MODE_ACTIVE(BOXFOLLOWME);

    // Switch off: drop out cleanly.
    if (!wantActive) {
        if (followState.modeWasActive) {
            followClearNavTarget();
            followState.state = FOLLOW_STATE_IDLE;
            followState.modeWasActive = false;
        }
        return;
    }
    followState.modeWasActive = true;

    // GPS Rescue and active failsafe always outrank Follow-Me (core.c
    // priority structure); stand down.
    if (FLIGHT_MODE(GPS_RESCUE_MODE) || failsafeIsActive()) {
        if (followState.state != FOLLOW_STATE_GPS_INVALID) {
            followClearNavTarget();
            followState.state = FOLLOW_STATE_GPS_INVALID;
        }
        return;
    }

    // Drive the estimator timeout/confidence machinery every cycle.
    {
        followValidationConfig_t vcfg;
        validationConfig(&vcfg);
        static const followObservation_t noObs;   // all-zero = "saw nothing this cycle"
        followEstimateUpdate(&followEstimate, &noObs, NULL, NULL, currentTimeUs, &vcfg);
    }

    const bool droneOk = droneNavHealthy();
    const bool navigable = targetNavigable(currentTimeUs);

    switch (followState.state) {
    case FOLLOW_STATE_IDLE:
        followState.state = FOLLOW_STATE_PENDING;
        break;

    case FOLLOW_STATE_PENDING:
        if (!droneOk || !navigable) {
            break;   // cannot engage yet; the mode bit simply never turns on
        }
        followState.state = FOLLOW_STATE_ACTIVE;
        break;

    case FOLLOW_STATE_ACTIVE:
        if (!droneOk) {
            followClearNavTarget();
            followState.state = FOLLOW_STATE_GPS_INVALID;
            break;
        }
        if (!navigable) {
            followClearNavTarget();
            followState.state = FOLLOW_STATE_TARGET_LOST;
            break;
        }
        // Separation guardrail: refuse to chase across a field.
        if (cfg->maxDistanceM > 0 && followEstimate.positionValid) {
            const positionEstimate3d_t *est = positionEstimatorGetEstimate();
            const float dx = followEstimate.positionEnuM.x - est->position.v[ENU_E] * 0.01f;
            const float dy = followEstimate.positionEnuM.y - est->position.v[ENU_N] * 0.01f;
            const float sepM = sqrtf(sq(dx) + sq(dy));
            if (sepM > (float)cfg->maxDistanceM) {
                followClearNavTarget();
                followState.state = FOLLOW_STATE_TARGET_LOST;
                break;
            }
        }
        break;

    case FOLLOW_STATE_TARGET_LOST:
        // Not navigating (mode off). Auto-recover when the estimate is
        // navigable again while the switch stays on.
        if (droneOk && navigable) {
            followState.state = FOLLOW_STATE_ACTIVE;
        }
        break;

    case FOLLOW_STATE_GPS_INVALID:
        if (droneOk) {
            followState.state = FOLLOW_STATE_PENDING;
        }
        break;
    }

    if (followState.state != FOLLOW_STATE_ACTIVE) {
        return;
    }

    // ----- ACTIVE: compute the follow setpoint and drive navigation --------

    // Sensor-safety floor: never command a station closer than the minimum
    // follow distance (independent consumer-GNSS relative bias, see
    // error-budget.md).
    const float distanceM = fmaxf(cfg->distanceDm * 0.1f, cfg->minDistanceDm * 0.1f);

    // Heading source: estimate heading (provider or velocity-derived when
    // moving), else (config) drone yaw; else north-referenced.
    float headingDeg = 0.0f;
    if (followEstimate.headingValid) {
        headingDeg = followEstimate.headingDeg;
    } else if (cfg->headinglessUseYaw) {
        headingDeg = attitude.values.yaw * 0.1f;
    }

    // Prediction (Level 1 passthrough when horizon == 0; Level 4 scales the
    // lookahead with observation age for latency compensation).
    const followPredictionConfig_t pred = {
        .horizonS = cfg->predHorizonDd * 0.1f,
        .maxLeadM = cfg->predMaxLeadDm * 0.1f,
        .maxHorizonAgeScale = cfg->predAgeScalePct * 0.01f,
    };
    const timeUs_t obsAgeUs = followTargetAgeUs(&followEstimate, currentTimeUs);
    float predictedEnuM[3];
    followPredictPosition(&followEstimate.positionEnuM.v[0],
                          &followEstimate.velocityEnuMps.v[0],
                          &pred, obsAgeUs, predictedEnuM);

    const followOffsetConfig_t offset = {
        .distanceM = distanceM,
        .angleDeg = cfg->angleDd * 0.1f,
        .altitudeOffsetM = cfg->altitudeOffsetDm * 0.1f,
    };
    followComputeDesiredPosition(predictedEnuM, headingDeg, &offset, followState.desiredEnuM);

    // Hand to the shared navigation primitive. Altitude is coupled through
    // ALT_HOLD_MODE's nav-target consumption (alt_hold_multirotor.c), exactly
    // like AUTOPILOT missions — no direct altitudeControl call here.
    vector3_t desired;
    desired.v[ENU_E] = followState.desiredEnuM[0];
    desired.v[ENU_N] = followState.desiredEnuM[1];
    desired.v[ENU_U] = followState.desiredEnuM[2];

    const float cruiseMps = constrainf(cfg->maxSpeedCms * 0.01f, 0.0f, FOLLOW_SPEED_CEILING_CMS * 0.01f);

    if (!followState.navTargetActive || !positionNavHasActiveTarget()) {
        // (Re-)issue the command. positionControl()/posHold re-initialisation
        // wipes the nav command (positionNavReset) exactly like the mission
        // engagement race documented in flight_plan_nav.c — re-arm whenever
        // the dispatched target has been lost, not just on first engage.
        positionNavSetTargetEf(&desired, cruiseMps, FOLLOW_NO_ARRIVAL_M, 0.0f, true, NULL, NULL);
        positionNavSetAutoClearOnReach(false);
        followState.navTargetActive = true;
    } else {
        // Moving-target re-aim: preserves the velocity ramp (the primitive
        // built for continuously moving carrots).
        positionNavMoveTargetEf(&desired);
    }

    // Diagnostics
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    const float ddx = followEstimate.positionEnuM.x - est->position.v[ENU_E] * 0.01f;
    const float ddy = followEstimate.positionEnuM.y - est->position.v[ENU_N] * 0.01f;
    followState.distanceToTargetM = sqrtf(sq(ddx) + sq(ddy));
    const float ex = desired.v[ENU_E] - est->position.v[ENU_E] * 0.01f;
    const float ey = desired.v[ENU_N] - est->position.v[ENU_N] * 0.01f;
    followState.distanceErrorM = sqrtf(sq(ex) + sq(ey));
    followState.updateCount++;

    DEBUG_SET(DEBUG_FOLLOW_ME, 0, lrintf(followState.distanceToTargetM * 10.0f));
    DEBUG_SET(DEBUG_FOLLOW_ME, 1, lrintf(followState.distanceErrorM * 10.0f));
    DEBUG_SET(DEBUG_FOLLOW_ME, 2, (int16_t)followState.state);
    DEBUG_SET(DEBUG_FOLLOW_ME, 3, lrintf(headingDeg * 10.0f));
    DEBUG_SET(DEBUG_FOLLOW_ME, 4, (int16_t)(obsAgeUs == UINT32_MAX ? -1 : (int32_t)(obsAgeUs / 1000)));  // ms
    DEBUG_SET(DEBUG_FOLLOW_ME, 5, lrintf(followEstimate.velocityEnuMps.y * 10.0f));
    DEBUG_SET(DEBUG_FOLLOW_ME, 6, lrintf(followEstimate.velocityEnuMps.x * 10.0f));
    DEBUG_SET(DEBUG_FOLLOW_ME, 7, (int16_t)(followEstimate.confidence * 100.0f));
}

const followMeDiagnostics_t *followMeGetDiagnostics(void)
{
    static followMeDiagnostics_t diag;
    const timeUs_t age = followTargetAgeUs(&followEstimate, micros());
    diag.state = followState.state;
    diag.availability = followEstimate.availability;
    diag.distanceToTargetM = followState.distanceToTargetM;
    diag.distanceErrorM = followState.distanceErrorM;
    diag.confidence = followEstimate.confidence * 100.0f;
    diag.targetAgeMs = (age == UINT32_MAX) ? 0 : age / 1000;
    diag.targetSeq = followEstimate.seq;
    diag.dropCount = followEstimate.rejects.invalid + followEstimate.rejects.range +
                     followEstimate.rejects.jump + followEstimate.rejects.velocity +
                     followEstimate.rejects.accel + followEstimate.rejects.timestamp +
                     followEstimate.rejects.altDelta + followEstimate.rejects.relRange;
    diag.posUncertaintyDm = (uint8_t)constrain(followEstimate.posUncertaintyM * 10.0f, 0, 255);
    return &diag;
}

#endif // USE_FOLLOW_ME
#endif // !USE_WING
