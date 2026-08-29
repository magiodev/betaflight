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

#include "platform.h"

#ifndef USE_WING

#ifdef USE_FOLLOW_ME

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "follow_me.h"

PG_REGISTER_WITH_RESET_TEMPLATE(followMeConfig_t, followMeConfig, PG_FOLLOW_ME_CONFIG, 0);

PG_RESET_TEMPLATE(followMeConfig_t, followMeConfig,
    .distanceDm = 50,          // 5 m behind target
    .angleDd = 0,              // directly behind
    .altitudeOffsetDm = 10,    // 1 m above target
    .maxSpeedCms = 1000,       // 10 m/s
    .targetTimeoutMs = 2000,   // 2 s without a packet -> TARGET_LOST
    .jumpLimitM = 100,         // >100 m hop between packets is rejected
    .maxDistanceM = 200,       // follow exits past 200 m separation
    .predHorizonDd = 0,        // prediction disabled by default (Level 1)
    .predMaxLeadDm = 0,        // uncapped
    .minSats = 8,
    .headinglessUseYaw = 1,
);

#endif // USE_FOLLOW_ME

#endif // !USE_WING
