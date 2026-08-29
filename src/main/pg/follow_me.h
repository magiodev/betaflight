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
    uint16_t distanceDm;        // follow offset distance, decimetres (1 = 0.1 m) behind/around the target
    int16_t angleDd;            // relative offset angle, decidegrees: 0 = behind target, +90 = target's left, 180 = ahead, -90 = right
    int16_t altitudeOffsetDm;   // drone altitude above target, decimetres (positive = higher)
    uint16_t maxSpeedCms;       // hard horizontal speed cap, cm/s
    uint16_t targetTimeoutMs;   // target packet age past which Follow-Me declares TARGET_LOST
    uint16_t jumpLimitM;        // teleport rejection radius between consecutive target packets, metres (0 disables)
    uint16_t maxDistanceM;      // guardrail: if drone-target distance exceeds this, refuse/exit follow, metres (0 disables)
    uint16_t predHorizonDd;     // velocity-prediction lookahead, deciseconds (0 disables prediction)
    uint16_t predMaxLeadDm;     // cap on predicted horizontal lead, decimetres (0 uncapped)
    uint8_t minSats;            // minimum satellites for activation (independent of GPS rescue's value)
    uint8_t headinglessUseYaw;  // 1: when target heading unknown, rotate offset by drone yaw instead of holding north-referenced offset
} followMeConfig_t;

PG_DECLARE(followMeConfig_t, followMeConfig);
