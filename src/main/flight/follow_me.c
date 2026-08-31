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

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "flight/follow_me.h"

#include "common/maths.h"
#include "common/vector.h"

// Signed 32-bit timestamp comparison (upstream cmp32 convention, time.h)
static inline bool timeAfter(timeUs_t a, timeUs_t b) { return (int32_t)(a - b) > 0; }
static inline float sqf(float x) { return x * x; }

// ---------------------------------------------------------------------------
// Smoothing constants (Level 2: PT1 with outlier gating. A Kalman filter is
// deliberately NOT used yet — see ADR; every complexity step must show
// measured benefit in the benchmark suite first.)
// ---------------------------------------------------------------------------

// Position filter time constant, seconds. At 5-10 Hz provider rates this
// smooths consumer-GNSS noise without visibly lagging a walking target.
#define FOLLOW_POS_TAU_S         0.30f
// Velocity filter time constant (velocity estimate smoothing).
#define FOLLOW_VEL_TAU_S         1.0f
// Outlier gate: a packet accepted past this multiple of the modelled
// uncertainty still updates, but less than 3x never fights the filter; the
// hard reject is maxJumpM. Between gate and reject the filter keeps its
// trust and confidence dips.
#define FOLLOW_OUTLIER_SCALE     3.0f

// Confidence dynamics
#define FOLLOW_CONF_ACCEPT       0.20f   // gain per accepted observation
#define FOLLOW_CONF_REJECT       0.10f   // loss per rejected observation
#define FOLLOW_CONF_DECAY_S      0.02f   // loss per second without observations
#define FOLLOW_CONF_STALE_CAP    0.40f   // DEGRADED cap when rejects pile up
#define FOLLOW_ACQUIRE_CONF      0.60f   // minimum confidence to reach VALID

// Distance-from-filter gate beyond which an accepted outlier snaps the filter
#define FOLLOW_SNAP_DIST_M       30.0f

// Confidence hit for a teleported/jumped observation (implausible motion is
// worse evidence than a plain bad packet)
#define FOLLOW_CONF_TELEPORT     0.30f

// ---------------------------------------------------------------------------
// Estimate lifecycle
// ---------------------------------------------------------------------------

void followEstimateInit(followEstimate_t *est)
{
    memset(est, 0, sizeof(*est));
    est->availability = FOLLOW_TARGET_NONE;
    est->confidence = 0.0f;
}

static float confConstrain(float c)
{
    return c < 0.0f ? 0.0f : (c > 1.0f ? 1.0f : c);
}

static void degrade(followEstimate_t *est, const followValidationConfig_t *cfg, float confLoss)
{
    est->confidence = confConstrain(est->confidence - confLoss);
    // A single glitch stays survivable (confidence dips, availability holds);
    // it takes degradeRejects consecutive rejects to flip VALID -> DEGRADED.
    if (est->availability == FOLLOW_TARGET_VALID &&
        est->consecutiveRejects >= cfg->degradeRejects) {
        est->availability = FOLLOW_TARGET_DEGRADED;
    }
}

bool followEstimateUpdate(followEstimate_t *est,
                          const followObservation_t *obs,
                          const gpsLocation_t *origin,
                          const vector3_t *dronePosEnuM,
                          timeUs_t nowUs,
                          const followValidationConfig_t *cfg)
{
    // Record "saw something" for the confidence-decay timer. A source-NONE
    // observation is a pure tick: only the staleness/decay machinery above
    // applies, no reject accounting (the FC calls this every control cycle
    // even when no packets arrive).
    const bool tickOnly = (obs->source == FOLLOW_SOURCE_NONE);
    if (!tickOnly) {
        est->lastObsUs = nowUs;
    }

    // ---- staleness / timeout progression (runs every call) ---------------
    if (est->availability != FOLLOW_TARGET_NONE && est->acceptedCount > 0) {
        const timeUs_t ageUs = timeAfter(nowUs, est->lastAcceptedUs) ? (nowUs - est->lastAcceptedUs) : 0;
        const timeUs_t softUs = (timeUs_t)cfg->softTimeoutMs * 1000U;
        const timeUs_t hardUs = (timeUs_t)cfg->hardTimeoutMs * 1000U;
        if (ageUs > hardUs) {
            if (est->availability != FOLLOW_TARGET_LOST) {
                est->availability = FOLLOW_TARGET_LOST;
                est->confidence = 0.0f;
            }
        } else if (ageUs > softUs &&
                   (est->availability == FOLLOW_TARGET_VALID || est->availability == FOLLOW_TARGET_DEGRADED)) {
            est->availability = FOLLOW_TARGET_STALE;
            est->confidence = confConstrain(fminf(est->confidence, FOLLOW_CONF_STALE_CAP));
        }
        // confidence bleeds toward uncertainty while unobserved
        if (timeAfter(nowUs, est->lastObsUs)) {
            const float dt = (nowUs - est->lastObsUs) * 1e-6f;
            est->confidence = confConstrain(est->confidence - dt * FOLLOW_CONF_DECAY_S);
        }
    }

    // ---- explicit invalidation -------------------------------------------
    // The provider positively states it has no target — trusted signal, not
    // a glitch: drop straight to LOST with zero confidence. Re-acquisition
    // from ACQUIRING is required before navigation resumes. Checked BEFORE
    // the tickOnly early-return: source NONE must remain a pure tick, so a
    // provider that invalidates with source NONE must not be swallowed.
    if (tickOnly && !obs->explicitInvalid) {
        return false;
    }
    if (obs->explicitInvalid) {
        est->consecutiveRejects++;
        est->acquireRun = 0;
        est->rejects.invalid++;
        est->confidence = 0.0f;
        if (est->availability != FOLLOW_TARGET_NONE) {
            est->availability = FOLLOW_TARGET_LOST;
        }
        return false;
    }

    // ---- source checks ----------------------------------------------------
    const bool hasAbs = obs->absoluteAvailable;
    const bool hasRel = obs->relativeAvailable;
    if (!hasAbs && !hasRel) {
        est->rejects.invalid++;
        est->consecutiveRejects++;
        est->acquireRun = 0;
        degrade(est, cfg, FOLLOW_CONF_REJECT);
        return false;
    }
    if (hasRel && !obs->absoluteAvailable && cfg->maxRelRangeM <= 0.0f) {
        // relative providers unsupported while no absolute anchor exists
        est->rejects.invalid++;
        est->consecutiveRejects++;
        est->acquireRun = 0;
        degrade(est, cfg, FOLLOW_CONF_REJECT);
        return false;
    }

    // ---- sequence ordering (out-of-order / duplicate protection) ---------
    // A stale/duplicate packet is not evidence against the estimate — the
    // newer observation it lost to is already ingested. Drop and count it
    // (replay visibility) but do NOT touch confidence or the acquisition
    // run: a provider that reorders must still be able to acquire and stay
    // navigable, exactly like one that silently drops packets.
    if (obs->seq != 0) {
        if (est->lastObsSeq != 0 && (int32_t)(obs->seq - est->lastObsSeq) <= 0) {
            est->rejects.timestamp++;
            return false;
        }
    }
    est->lastObsSeq = obs->seq;

    // ---- project observation into the ENU frame ---------------------------
    float posEnu[3];
    if (hasAbs) {
        if (!origin) {
            // Cannot build ENU without arm origin: stay NO_TARGET quietly.
            est->rejects.range++;
            est->consecutiveRejects++;
            est->acquireRun = 0;
            return false;
        }
        if (llabs(obs->llh.lat) > 90L * GPS_DEGREES_DIVIDER ||
            llabs(obs->llh.lon) > 180L * GPS_DEGREES_DIVIDER) {
            est->rejects.range++;
            est->consecutiveRejects++;
            est->acquireRun = 0;
            degrade(est, cfg, FOLLOW_CONF_REJECT);
            return false;
        }
        followEnuFromLlh(origin, &obs->llh, posEnu);
        if (!isfinite(posEnu[0]) || !isfinite(posEnu[1]) || !isfinite(posEnu[2])) {
            est->rejects.range++;
            est->consecutiveRejects++;
            est->acquireRun = 0;
            degrade(est, cfg, FOLLOW_CONF_REJECT);
            return false;
        }
        if (fabsf(posEnu[2]) > cfg->maxAltDeltaM) {
            est->rejects.altDelta++;
            est->consecutiveRejects++;
            est->acquireRun = 0;
            degrade(est, cfg, FOLLOW_CONF_REJECT);
            return false;
        }
    } else {
        // Relative-only observation: anchor at the drone.
        if (!dronePosEnuM) {
            est->rejects.relRange++;
            est->consecutiveRejects++;
            est->acquireRun = 0;
            return false;
        }
        const float range = sqrtf(sqf(obs->relativeEnuM.x) + sqf(obs->relativeEnuM.y) + sqf(obs->relativeEnuM.z));
        if (cfg->maxRelRangeM > 0.0f && range > cfg->maxRelRangeM) {
            est->rejects.relRange++;
            est->consecutiveRejects++;
            est->acquireRun = 0;
            degrade(est, cfg, FOLLOW_CONF_REJECT);
            return false;
        }
        posEnu[0] = dronePosEnuM->x + obs->relativeEnuM.x;
        posEnu[1] = dronePosEnuM->y + obs->relativeEnuM.y;
        posEnu[2] = dronePosEnuM->z + obs->relativeEnuM.z;
    }

    // ---- motion-plausibility gates ----------------------------------------
    const bool hadState = est->positionValid && timeAfter(nowUs, est->lastAcceptedUs);
    if (hadState) {
        const float dtS = (nowUs - est->lastAcceptedUs) * 1e-6f;
        const float dx = posEnu[0] - est->positionEnuM.x;
        const float dy = posEnu[1] - est->positionEnuM.y;
        const float jump = sqrtf(sqf(dx) + sqf(dy));

        if (cfg->maxJumpM > 0.0f && jump > cfg->maxJumpM) {
            est->rejects.jump++;
            est->consecutiveRejects++;
            est->acquireRun = 0;
            degrade(est, cfg, FOLLOW_CONF_TELEPORT);   // implausible motion hurts trust extra
            return false;
        }
        if (dtS > 0.001f && cfg->maxImpliedVelMps > 0.0f) {
            const float impliedVel = jump / dtS;
            if (impliedVel > cfg->maxImpliedVelMps) {
                est->rejects.velocity++;
                est->consecutiveRejects++;
                est->acquireRun = 0;
                degrade(est, cfg, FOLLOW_CONF_TELEPORT);
                return false;
            }
            if (cfg->maxImpliedAccMps2 > 0.0f && est->acceptedCount > 1) {
                const float dvel = sqrtf(sqf(obs->velocityEnuMps.x - est->velocityEnuMps.x) +
                                         sqf(obs->velocityEnuMps.y - est->velocityEnuMps.y));
                if (dvel / dtS > cfg->maxImpliedAccMps2) {
                    est->rejects.accel++;
                    est->consecutiveRejects++;
                    est->acquireRun = 0;
                    degrade(est, cfg, FOLLOW_CONF_REJECT);
                    return false;
                }
            }
        }
    }

    // ---- ACCEPT -------------------------------------------------------------
    est->consecutiveRejects = 0;
    est->acquireRun++;
    est->source = obs->source;

    // Keep the raw previous accepted position for implied-velocity maths
    // (est->positionEnuM is smoothed in place below).
    float prevEnu[3] = { est->positionEnuM.x, est->positionEnuM.y, est->positionEnuM.z };

    // Position: PT1 smooth, snap when far (boot, or legitimate fast target
    // after a long drop-out — the filter must not crawl 30 m).
    if (!est->positionValid) {
        est->positionEnuM.x = posEnu[0];
        est->positionEnuM.y = posEnu[1];
        est->positionEnuM.z = posEnu[2];
        est->positionValid = true;
    } else {
        const float dtS = timeAfter(nowUs, est->lastAcceptedUs) ? (nowUs - est->lastAcceptedUs) * 1e-6f : 0.0f;
        const float dx = posEnu[0] - prevEnu[0];
        const float dy = posEnu[1] - prevEnu[1];
        const float dist = sqrtf(sqf(dx) + sqf(dy));
        if (dist > FOLLOW_SNAP_DIST_M) {
            est->positionEnuM.x = posEnu[0];
            est->positionEnuM.y = posEnu[1];
            est->positionEnuM.z = posEnu[2];
        } else {
            const float alpha = dtS > 0.0f ? 1.0f - expf(-dtS / FOLLOW_POS_TAU_S) : 1.0f;
            est->positionEnuM.x += alpha * dx;
            est->positionEnuM.y += alpha * (posEnu[1] - prevEnu[1]);
            est->positionEnuM.z += alpha * (posEnu[2] - prevEnu[2]);
        }
    }

    // Velocity: provider velocity wins (GNSS Doppler beats differencing);
    // implied velocity otherwise; cross-check both when available.
    const bool dtOk = timeAfter(nowUs, est->lastAcceptedUs);
    const float dtS2 = dtOk ? (nowUs - est->lastAcceptedUs) * 1e-6f : 0.0f;
    float velRaw[3] = { est->velocityEnuMps.x, est->velocityEnuMps.y, est->velocityEnuMps.z };
    if (obs->velocityAvailable) {
        velRaw[0] = obs->velocityEnuMps.x;
        velRaw[1] = obs->velocityEnuMps.y;
        velRaw[2] = obs->velocityEnuMps.z;
        if (dtOk && cfg->velConsistencyMps > 0.0f && est->acceptedCount > 0) {
            const float implied[3] = {
                (posEnu[0] - prevEnu[0]) / dtS2,
                (posEnu[1] - prevEnu[1]) / dtS2,
                (posEnu[2] - prevEnu[2]) / dtS2,
            };
            const float dis = sqrtf(sqf(velRaw[0] - implied[0]) + sqf(velRaw[1] - implied[1]));
            est->velConsistencyMps = dis;
            if (dis > cfg->velConsistencyMps) {
                // disagreement: trust neither fully, bleed confidence
                est->confidence = confConstrain(est->confidence - 0.05f);
            }
        }
    } else if (dtOk && dtS2 > 0.05f && est->acceptedCount > 0) {
        // Implied velocity requires a genuine previous fix: differentiating
        // the FIRST accepted position against the zero initial would inject
        // an enormous bogus velocity when the target is far from the origin.
        velRaw[0] = (posEnu[0] - prevEnu[0]) / dtS2;
        velRaw[1] = (posEnu[1] - prevEnu[1]) / dtS2;
        velRaw[2] = (posEnu[2] - prevEnu[2]) / dtS2;
    }
    {
        const float alphaV = dtS2 > 0.0f ? 1.0f - expf(-dtS2 / FOLLOW_VEL_TAU_S) : 1.0f;
        est->velocityEnuMps.x += alphaV * (velRaw[0] - est->velocityEnuMps.x);
        est->velocityEnuMps.y += alphaV * (velRaw[1] - est->velocityEnuMps.y);
        est->velocityEnuMps.z += alphaV * (velRaw[2] - est->velocityEnuMps.z);
    }

    // Heading: provider heading wins; else derive from velocity when moving.
    // GPS course-over-ground is meaningless near standstill (see
    // heading-magnetometer.md); below the threshold keep the previous value.
    if (obs->headingAvailable) {
        float h = (float)obs->headingDeciDeg * 0.1f;
        h = fmodf(h, 360.0f);
        if (h < 0.0f) h += 360.0f;
        est->headingDeg = h;
        est->headingValid = true;
        est->headingFromVelocity = false;
    } else {
        const float speed = sqrtf(sqf(est->velocityEnuMps.x) + sqf(est->velocityEnuMps.y));
        if (speed > 1.0f) {   // m/s; below this CoG is noise
            float h = fmodf(RADIANS_TO_DEGREES(atan2f(est->velocityEnuMps.x, est->velocityEnuMps.y)), 360.0f);
            if (h < 0.0f) h += 360.0f;
            est->headingDeg = h;
            est->headingValid = true;
            est->headingFromVelocity = true;
        }
        // else: hold last heading (validity unchanged)
    }

    // Uncertainty model: provider hint, floored by reject pressure; decays
    // back toward the hint as observations keep agreeing.
    float targetUnc = obs->hAccM > 0.0f ? obs->hAccM : 5.0f;   // default consumer-GNSS guess
    targetUnc = fmaxf(targetUnc, est->consecutiveRejects * 2.0f);
    est->posUncertaintyM += 0.2f * (targetUnc - est->posUncertaintyM);

    est->lastAcceptedUs = nowUs;
    est->seq++;
    est->acceptedCount++;
    est->confidence = confConstrain(est->confidence + FOLLOW_CONF_ACCEPT);

    // Availability transitions
    switch (est->availability) {
    case FOLLOW_TARGET_NONE:
    case FOLLOW_TARGET_LOST:
        est->availability = FOLLOW_TARGET_ACQUIRING;
        break;
    case FOLLOW_TARGET_ACQUIRING:
        if (est->acquireRun >= cfg->acquireCount && est->confidence >= FOLLOW_ACQUIRE_CONF) {
            est->availability = FOLLOW_TARGET_VALID;
        }
        break;
    case FOLLOW_TARGET_STALE:
        // Fresh data re-acquires; VALID requires a fresh confirm run.
        est->availability = FOLLOW_TARGET_ACQUIRING;
        break;
    case FOLLOW_TARGET_DEGRADED:
        if (est->confidence >= FOLLOW_ACQUIRE_CONF) {
            est->availability = FOLLOW_TARGET_VALID;
        }
        break;
    case FOLLOW_TARGET_VALID:
    default:
        break;
    }

    return true;
}

bool followTargetIsNavigable(const followEstimate_t *est, timeUs_t nowUs, timeUs_t softTimeoutUs)
{
    if (est->availability != FOLLOW_TARGET_VALID && est->availability != FOLLOW_TARGET_DEGRADED) {
        return false;
    }
    if (!est->positionValid) {
        return false;
    }
    if (!timeAfter(nowUs, est->lastAcceptedUs)) {
        return true;    // same-timestamp acceptance
    }
    return (nowUs - est->lastAcceptedUs) <= softTimeoutUs;
}

timeUs_t followTargetAgeUs(const followEstimate_t *est, timeUs_t nowUs)
{
    if (est->seq == 0 || timeAfter(est->lastAcceptedUs, nowUs)) {
        return UINT32_MAX;
    }
    return nowUs - est->lastAcceptedUs;
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

void followEnuFromLlh(const gpsLocation_t *origin, const gpsLocation_t *llh, float enuM[3])
{
    // Linearised model matching upstream GPS_distance2d (gps.c): equirectangular
    // with cos(lat) longitude scaling — with the longitude delta wrapped in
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
    const float cosLat = cos_approx(DEGREES_TO_RADIANS((float)origin->lat / GPS_DEGREES_DIVIDER));
    enuM[0] = (float)deltaLon * cosLat * EARTH_ANGLE_TO_CM * 0.01f;
    enuM[1] = (float)(llh->lat - origin->lat) * EARTH_ANGLE_TO_CM * 0.01f;
    enuM[2] = (float)(llh->altCm - origin->altCm) * 0.01f;
}

void followPredictPosition(const float positionEnuM[3], const float velocityEnuMps[3],
                           const followPredictionConfig_t *pred,
                           timeUs_t obsAgeUs,
                           float outEnuM[3])
{
    outEnuM[0] = positionEnuM[0];
    outEnuM[1] = positionEnuM[1];
    outEnuM[2] = positionEnuM[2];

    if (!pred || pred->horizonS <= 0.0f) {
        return;
    }

    // Level 4: effective horizon grows with observation age (latency comp)
    float horizon = pred->horizonS;
    if (pred->maxHorizonAgeScale > 0.0f) {
        horizon += obsAgeUs * 1e-6f * pred->maxHorizonAgeScale;
    }

    float leadX = velocityEnuMps[0] * horizon;
    float leadY = velocityEnuMps[1] * horizon;

    if (pred->maxLeadM > 0.0f) {
        const float lead = sqrtf(sqf(leadX) + sqf(leadY));
        if (lead > pred->maxLeadM && lead > 0.0f) {
            const float scale = pred->maxLeadM / lead;
            leadX *= scale;
            leadY *= scale;
        }
    }

    outEnuM[0] += leadX;
    outEnuM[1] += leadY;
    outEnuM[2] += velocityEnuMps[2] * horizon;
}

void followComputeDesiredPosition(const float targetEnuM[3], float headingDeg,
                                  const followOffsetConfig_t *offset,
                                  float outEnuM[3])
{
    // Compass convention: heading 0 = North (+y ENU), 90 = East (+x ENU),
    // CW-positive. Relative offset angle: 0 = drone behind target,
    // +90 = drone to target's LEFT, 180 = ahead, -90/270 = right.
    // Derivation + worked examples: docs/follow-me/geometry.md.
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
