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
 * EXPERIMENTAL GPS Follow-Me runtime. See docs/follow-me/architecture-decision.md
 *
 * Position within the stack: a CLIENT of the existing navigation pipeline,
 * exactly like flight_plan_nav (AUTOPILOT mode). No PID-loop changes: the
 * computed ENU setpoint is handed to positionNav, which the existing
 * positionControl() (TASK_POSHOLD, via POS_HOLD_MODE) turns into
 * autopilotAngle[] / yaw-rate / altitude targets consumed by pid.c — the
 * same path GPS Rescue and AUTOPILOT fly.
 *
 * FOLLOW_ME_MODE owns its own flight-mode bit; core.c additionally enables
 * POS_HOLD_MODE + ALT_HOLD_MODE while it is ACTIVE (mirroring the
 * AUTOPILOT_MODE wiring at the same place), so pilot stick-override (poshold
 * deadband blending) and nav-coupled altitude hold are inherited, not
 * reimplemented.
 *
 * Safety state machine:
 *
 *   IDLE ----------(mode switch on, armed)-----> PENDING
 *   PENDING -------(gps ok + origin + fresh)--> ACTIVE
 *   ACTIVE --------(target stale/invalid)-----> TARGET_LOST   (mode off, pilot controls)
 *   ACTIVE --------(GPS/estimator invalid)----> GPS_INVALID   (mode off)
 *   TARGET_LOST ---(fresh target + switch on)-> ACTIVE (auto-recover)
 *   GPS_INVALID ---(GPS ok)-------------------> PENDING
 *   ANY -----------(switch off / failsafe)---> IDLE (nav target cleared)
 *
 * On exit the nav target is cleared; the craft reverts to whatever the
 * pilot's remaining modes do (angle mode, or poshold if separately
 * switched). Follow-Me never attempts autonomous recovery manoeuvres —
 * predictable return of control is the failsafe behaviour, by design.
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
static followTargetState_t followTarget;

static bool followGpsAndEstimatorOk(void)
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
    followTargetInit(&followTarget);
    followState.state = FOLLOW_STATE_IDLE;
}

void followMeSetTarget(const followTargetInput_t *in, timeUs_t nowUs)
{
    const gpsLocation_t *origin = NULL;
    static gpsLocation_t originCopy;
    if (positionEstimatorGetGpsOrigin(&originCopy)) {
        origin = &originCopy;
    }
    (void)followTargetUpdate(&followTarget, in, origin, nowUs,
                             (float)followMeConfig()->jumpLimitM);
}

followState_e followMeGetState(void)
{
    return followState.state;
}

void followMeRun(timeUs_t currentTimeUs)
{
    const followMeConfig_t *cfg = followMeConfig();
    const bool wantActive = ARMING_FLAG(ARMED) && IS_RC_MODE_ACTIVE(BOXFOLLOWME);

    // Switch off (or mode-blocked): drop out cleanly, remember the intent went away.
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
    // priority structure); stand down to a safe hover.
    if (FLIGHT_MODE(GPS_RESCUE_MODE) || failsafeIsActive()) {
        if (followState.state != FOLLOW_STATE_GPS_INVALID) {
            followClearNavTarget();
            followState.state = FOLLOW_STATE_GPS_INVALID;
        }
        return;
    }

    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    const timeUs_t timeoutUs = (timeUs_t)cfg->targetTimeoutMs * 1000U;
    const bool targetFresh = followTargetIsFresh(&followTarget, currentTimeUs, timeoutUs);

    switch (followState.state) {
    case FOLLOW_STATE_IDLE:
        followState.state = FOLLOW_STATE_PENDING;
        break;

    case FOLLOW_STATE_PENDING:
        if (!followGpsAndEstimatorOk() || !targetFresh) {
            break;   // cannot engage yet; pilot sees the mode not engaging
        }
        followState.state = FOLLOW_STATE_ACTIVE;
        break;

    case FOLLOW_STATE_ACTIVE:
        if (!followGpsAndEstimatorOk()) {
            followClearNavTarget();
            followState.state = FOLLOW_STATE_GPS_INVALID;
            break;
        }
        if (!targetFresh) {
            followClearNavTarget();
            followState.state = FOLLOW_STATE_TARGET_LOST;
            break;
        }
        // Distance guardrail: refuse to chase across a field.
        if (cfg->maxDistanceM > 0) {
            const float dx = followTarget.positionEnuM[0] - est->position.v[ENU_E] * 0.01f;
            const float dy = followTarget.positionEnuM[1] - est->position.v[ENU_N] * 0.01f;
            const float sepM = sqrtf(sq(dx) + sq(dy));
            if (sepM > (float)cfg->maxDistanceM) {
                followClearNavTarget();
                followState.state = FOLLOW_STATE_TARGET_LOST;
                break;
            }
        }
        break;

    case FOLLOW_STATE_TARGET_LOST:
        // Not navigating (mode bit off in core.c); auto-recover when a fresh
        // target returns while the switch is still on and GPS healthy.
        if (!followGpsAndEstimatorOk()) {
            followState.state = FOLLOW_STATE_GPS_INVALID;
            break;
        }
        if (targetFresh) {
            followState.state = FOLLOW_STATE_ACTIVE;
        }
        break;

    case FOLLOW_STATE_GPS_INVALID:
        if (followGpsAndEstimatorOk()) {
            followState.state = FOLLOW_STATE_PENDING;
        }
        break;
    }

    if (followState.state != FOLLOW_STATE_ACTIVE) {
        return;
    }

    // ----- ACTIVE: compute the follow setpoint and drive navigation --------

    // Heading source: the target's own heading when available, else (config)
    // the drone yaw so the offset sits behind the direction of travel.
    float headingDeg = 0.0f;
    if (followTarget.headingValid) {
        headingDeg = followTarget.headingDeg;
    } else if (cfg->headinglessUseYaw) {
        headingDeg = attitude.values.yaw * 0.1f;
    }

    // Velocity prediction (Level 1 passthrough when horizon == 0)
    const followPredictionConfig_t pred = {
        .horizonS = cfg->predHorizonDd * 0.1f,
        .maxLeadM = cfg->predMaxLeadDm * 0.1f,
    };
    float predictedEnuM[3];
    followPredictPosition(followTarget.positionEnuM, followTarget.velocityNEU, &pred, predictedEnuM);

    const followOffsetConfig_t offset = {
        .distanceM = cfg->distanceDm * 0.1f,
        .angleDeg = cfg->angleDd * 0.1f,
        .altitudeOffsetM = cfg->altitudeOffsetDm * 0.1f,
    };
    followComputeDesiredPosition(predictedEnuM, headingDeg, &offset, followState.desiredEnuM);

    // Hand to the shared navigation primitive. Altitude is coupled through
    // ALT_HOLD_MODE's nav-target consumption (alt_hold_multirotor.c) exactly
    // like AUTOPILOT missions — no direct altitudeControl call here.
    vector3_t desired;
    desired.v[ENU_E] = followState.desiredEnuM[0];
    desired.v[ENU_N] = followState.desiredEnuM[1];
    desired.v[ENU_U] = followState.desiredEnuM[2];

    const float cruiseMps = constrainf(cfg->maxSpeedCms * 0.01f, 0.0f, FOLLOW_SPEED_CEILING_CMS * 0.01f);

    if (!followState.navTargetActive) {
        positionNavSetTargetEf(&desired, cruiseMps, FOLLOW_NO_ARRIVAL_M, 0.0f, true, NULL, NULL);
        positionNavSetAutoClearOnReach(false);
        followState.navTargetActive = true;
    } else {
        // Moving-target re-aim: preserves the velocity ramp (this is the
        // primitive built for continuously moving carrots).
        positionNavMoveTargetEf(&desired);
    }

    // Diagnostics
    const float ddx = followTarget.positionEnuM[0] - est->position.v[ENU_E] * 0.01f;
    const float ddy = followTarget.positionEnuM[1] - est->position.v[ENU_N] * 0.01f;
    followState.distanceToTargetM = sqrtf(sq(ddx) + sq(ddy));
    const float ex = desired.v[ENU_E] - est->position.v[ENU_E] * 0.01f;
    const float ey = desired.v[ENU_N] - est->position.v[ENU_N] * 0.01f;
    followState.distanceErrorM = sqrtf(sq(ex) + sq(ey));
    followState.updateCount++;

    DEBUG_SET(DEBUG_FOLLOW_ME, 0, lrintf(followState.distanceToTargetM * 10.0f));
    DEBUG_SET(DEBUG_FOLLOW_ME, 1, lrintf(followState.distanceErrorM * 10.0f));
    DEBUG_SET(DEBUG_FOLLOW_ME, 2, (int16_t)followState.state);
    DEBUG_SET(DEBUG_FOLLOW_ME, 3, lrintf(headingDeg * 10.0f));
    DEBUG_SET(DEBUG_FOLLOW_ME, 4, lrintf(followTargetAgeUs(&followTarget, currentTimeUs) / 1000));  // ms
    DEBUG_SET(DEBUG_FOLLOW_ME, 5, lrintf(followTarget.velocityNEU[1]));
    DEBUG_SET(DEBUG_FOLLOW_ME, 6, lrintf(followTarget.velocityNEU[0]));
    DEBUG_SET(DEBUG_FOLLOW_ME, 7, (int16_t)(followTarget.seq & 0x7FFF));
}

const followMeDiagnostics_t *followMeGetDiagnostics(void)
{
    static followMeDiagnostics_t diag;
    diag.state = followState.state;
    diag.distanceToTargetM = followState.distanceToTargetM;
    diag.distanceErrorM = followState.distanceErrorM;
    diag.targetAgeMs = followTargetAgeUs(&followTarget, micros()) / 1000;
    diag.targetSeq = followTarget.seq;
    diag.dropCount = followTarget.dropCount;
    return &diag;
}

#endif // USE_FOLLOW_ME
#endif // !USE_WING
