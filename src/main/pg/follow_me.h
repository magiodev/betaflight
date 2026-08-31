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
 * EXPERIMENTAL FOLLOW_ME configuration. See docs/follow-me/.
 */

#pragma once

#include <stdint.h>

#include "pg/pg.h"

typedef struct followMeConfig_s {
    // --- follow geometry ----------------------------------------------------
    uint16_t distanceDm;        // follow offset distance, decimetres (1 = 0.1 m)
    int16_t angleDd;            // relative offset angle, decidegrees: 0 = behind, +90 = left, 180 = ahead, -90 = right
    int16_t altitudeOffsetDm;   // drone altitude above target, decimetres (positive = higher)
    uint16_t minDistanceDm;     // minimum follow distance, decimetres — sensor-safety floor vs GNSS relative error
    // --- limits ---------------------------------------------------------------
    uint16_t maxSpeedCms;       // hard horizontal speed cap, cm/s
    uint16_t maxDistanceM;      // separation guardrail: exit follow beyond this, metres (0 disables)
    // --- target validation (estimator gates) ---------------------------------
    uint16_t targetTimeoutMs;   // soft timeout: fresh -> STALE, cm/s*0 unused; ms
    uint16_t hardTimeoutMs;     // -> LOST (confidence 0, re-acquire required)
    uint16_t jumpLimitM;        // absolute single-packet position-jump reject, metres (0 disables)
    uint16_t maxImpliedSpeedCms; // implied velocity between packets above which rejected, cm/s
    uint16_t maxImpliedAccCms2;  // implied acceleration reject, cm/s^2 (0 disables)
    uint16_t velConsistencyCms;  // reported-vs-implied velocity disagreement degrade threshold, cm/s (0 disables)
    uint16_t maxRelRangeM;       // relative-provider range cap, metres (0 disables relative obs)
    uint8_t minConfidencePct;    // minimum target confidence (%) required to engage/stay ACTIVE
    uint8_t minSats;             // minimum drone GPS satellites for activation
    uint8_t headinglessUseYaw;   // 1: target heading unknown -> rotate offset by drone yaw instead of north-referenced
    // --- prediction -----------------------------------------------------------
    uint16_t predHorizonDd;     // velocity-prediction lookahead, deciseconds (0 disables, Level 1)
    uint16_t predMaxLeadDm;     // cap on predicted horizontal lead, decimetres (0 uncapped)
    uint16_t predAgeScalePct;   // Level 4: horizon += obsAge * pct/100 (latency compensation, 0 disables)
} followMeConfig_t;

PG_DECLARE(followMeConfig_t, followMeConfig);
