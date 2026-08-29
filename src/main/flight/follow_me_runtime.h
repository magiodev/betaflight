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
 * EXPERIMENTAL GPS Follow-Me runtime interface. See docs/follow-me/.
 */

#pragma once

#include "common/time.h"
#include "flight/follow_me.h"

// Initialise runtime state (called from fc init sequence).
void followMeInit(void);

// Ingest an external target packet (from MSP handler / synthetic harness).
// nowUs must be the current micros() timestamp.
void followMeSetTarget(const followTargetInput_t *in, timeUs_t nowUs);

// Per-cycle state machine + navigation driver. Call from processRxModes()
// once per RC frame (same cadence as flightPlanNavUpdate).
void followMeRun(timeUs_t currentTimeUs);

// Current safety state (OSD / MSP / arming checks).
followState_e followMeGetState(void);

typedef struct followMeDiagnostics_s {
    followState_e state;
    float distanceToTargetM;
    float distanceErrorM;
    uint32_t targetAgeMs;
    uint32_t targetSeq;
    uint32_t dropCount;
} followMeDiagnostics_t;

const followMeDiagnostics_t *followMeGetDiagnostics(void);
