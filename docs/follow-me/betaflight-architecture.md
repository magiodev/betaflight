# Betaflight Architecture Analysis — Follow-Me Integration Points

Fork: `magiodev/betaflight` branch `feature/follow-me`
Upstream: `betaflight/betaflight` @ `002df80f278c` (2026-08-29, version string `2026.12.0-alpha`, tag base 4.5.0+)
Analysis date: 2026-08-28. All findings verified against this source tree, not memory.

## Headline finding

Upstream master already ships a **unified navigation stack** that a GPS Follow-Me
mode can ride on directly:

- `positionNav` (`src/main/flight/position_nav.c`) is a **generic "fly to an
  arbitrary ENU target with velocity feedforward, accel limits, arrival
  detection"** module — exactly the "generalized navigation target" the
  Follow-Me concept needs.
- `flight_plan_nav.c` (waypoint missions, AUTOPILOT mode) and GPS Rescue (via
  `ENABLE_RESCUE_PLAN`, default-on) are both **clients** of it.
- The plant interface is narrow: navigation produces `autopilotAngle[]`
  (roll/pitch setpoints, degrees) + a yaw rate + an altitude/velocity target.
  `pid.c` consumes them in the angle loop. **No PID-loop changes are required
  for Follow-Me.**

The MVP is therefore: a moving-target state module + a FOLLOW_ME mode
activation policy + a per-cycle client that converts target→ENU setpoint and
drives `positionNav` through the existing autopilot/pos-hold pipeline.

---

## 1. Navigation subsystem

### 1.1 `positionNav` — the reusable navigation primitive

File: `src/main/flight/position_nav.{c,h}` (~243 lines)

Key structure `positionNavCommand_t`:
- `targetPosEfM` — `vector3_t`, **metres, ENU** (`ENU_E/ENU_N/ENU_U`), relative
  to the **GPS origin captured at arm point**
- `includeAltitude` — 2D vs 3D nav; when false `ENU_U` ignored everywhere
- `cruiseSpeedMps`, `acceptanceRadiusM`, `completionSpeedMps`
- `maxAccelMps2`, `maxDecelMps2` — trapezoidal velocity ramp toward the target
- `autoClearOnReach`, `altitudeArrivalRequired`, reached-callback

API (verified call sites):
- `positionNavSetTargetEf(...)` — set a new target (flight_plan_nav.c:428/433)
- `positionNavMoveTargetEf(&carrot)` — **re-aim a moving target without
  disturbing the velocity ramp** — purpose-built for continuously moving
  targets ("hold pattern carrots", flight_plan_nav.c:797/1143). This is the
  exact primitive Follow-Me needs for a walking target.
- `positionNavUpdate(dt, est)` — called once per control cycle from
  `positionControl()` (autopilot_multirotor.c:706)
- `positionNavGetTargetVelocityCmS()` — velocity feedforward, cm/s ENU

Relevance to Follow-Me: **this IS the navigation controller.** Follow-Me sets
`targetPosEfM` = predicted target position + follow offset (ENU),
`cruiseSpeedMps` = follow speed cap, and calls `positionNavMoveTargetEf()`
every cycle. Zero new navigation math required for MVP beyond offset
generation and prediction.

### 1.2 Position estimator

File: `src/main/flight/position_estimator.{c,h}`

`positionEstimate3d_t`:
- `position` / `velocity` — `vector3_t` **cm, cm/s, ENU, zeroed at arm point**
- `trustXY` / `trustZ` — 0–1 from Kalman covariance
- `isValidXY` / `isValidZ`

- `positionEstimatorGetGpsOrigin(gpsLocation_t *out)` — the GPS fix captured
  when XY estimation started (arm point). All ENU coordinates are relative to
  this. Follow-Me **must** convert target lat/lon into this frame (see 1.4).
- `positionEstimatorIsHeadingRequired()` — true when GPS-assisted (no optical
  flow): heading validity gates engagement.
- Fusion is Kalman-based; `positionEstimatorEnableXY()` auto-managed by
  armed state / sensors / modes.

### 1.3 The control pipeline (attitude path)

Call chain per cycle (verified):

```
scheduler TASK_POSHOLD (100 Hz, TASK_PRIORITY_LOW)
  → updatePosHold()                     pos_hold_multirotor.c:93
      guards: FLIGHT_MODE(POS_HOLD_MODE | GPS_RESCUE_MODE), sensorsOk()
      → positionControl()               autopilot_multirotor.c:671
          reads positionEstimatorGetEstimate()
          positionNavUpdate(dt, est)    (navigation → target velocity/pos)
          position/velocity PID in ENU  → tilt vector
          autopilotAngle[AI_ROLL/PITCH] (degrees)   autopilot_multirotor.c:977-978
          updateYawControl()            → apYawRateDps (deg/s)
          altitudeControl()             → collective/throttle

pid.c updateAngleProcess (angle loop, ~500 Hz/1 kHz)
  if FLIGHT_MODE(GPS_RESCUE_MODE)      → angleTarget = autopilotAngle[axis]  pid.c:586
  if FLIGHT_MODE(POS_HOLD_MODE) && isAutopilotInControl()
                                       → angleTarget = autopilotAngle[axis]  pid.c:596
  angleTarget = constrainf(angleTarget, -angleLimit, angleLimit)

rc.c (~50 Hz)
  if FLIGHT_MODE(AUTOPILOT_MODE) && autopilotYawControlActive()
     && stick yaw < deadband           → yaw setpoint = autopilotGetYawRate()  rc.c:658-662
```

Key facts:
- `isAutopilotInControl()` (pos_hold_multirotor.c:127) = `posHold.isEnabled &&
  isControlOk && areSensorsOk` — the "autopilot owns the sticks" gate.
- **Pilot override is built in**: `sticksSetTargetVelocity()` — when RC
  deflection exceeds `posHoldConfig()->deadband`, the autopilot blends to
  pilot-commanded velocity and re-anchors the fence
  (autopilot_multirotor.c:~1195-1210, posHoldCheckSticks).
- `altitudeControl(targetAltitudeCm, taskIntervalS, targetAltitudeVelCmS,
  velLimitCmS)` is the shared altitude interface
  (autopilot_multirotor.h; used by gps_rescue_multirotor.c:297).
- Throttle: `autopilotGetEffectiveHoverThrottlePwm()` /
  `AP_HOVER_THROTTLE_DEFAULT 1275` handle collective; Follow-Me does not
  touch throttle directly.

**Conclusion:** if FOLLOW_ME activates POS_HOLD_MODE + ALT_HOLD_MODE (the way
AUTOPILOT_MODE does — core.c:1176-1199 shows AUTOPILOT activating both), the
existing pipeline flies it. The new code is a *client*, not a new stack.

### 1.4 GPS / geodesy

File: `src/main/io/gps.{c,h}` (~3078 lines gps.c)

- `gpsLocation_t` — lat/lng `int32_t` in **degrees × 10^7**, `altCm int16_t`
- `gpsSol` (`gpsSolutionData_t`): `llh`, `numSat`, `groundSpeed` (cm/s),
  `groundCourse` (deg×10), `velned` (cm/s, ublox), `acc.hAcc/vAcc` (mm),
  `dop`, `speed3d` (cm/s)
- `GPS_home_llh` — home location; `GPS_distanceToHome/Cm`,
  `GPS_directionToHome` (deg×10) — recomputed on every GPS fix
- `GPS_distance_cm_bearing(from, to, dist3d, &dist, &bearing)` — geodesic
  distance (cm) + bearing (deg×10) between two `gpsLocation_t`
- `GPS_distance2d(from, to, vector2_t *distance)` — **lat/lon → ENU cm vector
  relative to `from`** (EF_EAST/EF_NORTH axes). Used by flight_plan_nav.c:285
  to convert waypoints into the arm-point ENU frame. This is the canonical
  lat/lon→ENU conversion for Follow-Me target coordinates.
- Fix validity: `STATE(GPS_FIX)` (set in gps.c:3051 on valid fix, cleared on
  staleness/invalidity 1563/2602/2618); `gpsSol.numSat` vs
  `gpsRescueConfig()->minSats`; `gpsData.lastNavMessage` freshness.
- **External GPS injection already exists**: `MSP_SET_RAW_GPS` (msp.c:4083)
  and `MSP_SET_GPS` (msp.c:4080) set `GPS_update |= GPS_MSP_UPDATE`; gps.c
  consumes it at gps.c:1513. A companion device can already push a moving GPS
  position into the FC over MSP today — Phase C target transport can reuse
  this exact path.
- `USE_VIRTUAL_GPS` (SITL target.h:118) + `io/gps_virtual.c`: synthetic GPS
  driven by FDM packet position (`position_xyz` lon/lat/alt,
  `velocity_xyz` ENU m/s) — used by the SITL harness.

### 1.5 GPS Rescue (closest existing behavior)

File: `src/main/flight/gps_rescue_multirotor.c` (legacy controller, 751 lines)

- Runs on `TASK_GPS_RESCUE_RATE_HZ` (100 Hz, 0.01 s interval)
- Destination: **HOME only** (`GPS_home_llh`); distance/bearing via
  `GPS_distance_cm_bearing`; yaw-steers toward bearing (`errorAngleDeg × yawP`,
  line ~264); velocity `targetVelocityCmS = gpsRescueConfig()->groundSpeedCmS ×
  attenuators`; altitude via `altitudeControl()` (line 297).
- Its assumption "destination == static home" is baked into state
  (`distanceToHomeCm` etc.) — **generalizing the legacy controller is NOT
  necessary**: the modern path (ENABLE_RESCUE_PLAN) already re-implements
  rescue as a flight-plan mission through positionNav, and Follow-Me follows
  the same client pattern instead.
- `gps_rescue_wing.c` exists for fixed wing; MVP scope = multirotor.

### 1.6 flight_plan_nav — the template for a positionNav client

File: `src/main/flight/flight_plan_nav.c` (1635 lines)

State machine: `FP_NAV_IDLE → TARGETING → HOLDING → COMPLETE / LANDING /
ABORTED`; abort reasons: `FP_ABORT_ESTIMATOR` (estimator invalid),
`FP_ABORT_STALLED`, `FP_ABORT_FLYAWAY` (distance grew past margin),
`FP_ABORT_HEADING`, `FP_ABORT_MAG_FAULT`.

Patterns to copy for Follow-Me:
- `waypointToEnuM()` (line ~273): `GPS_distance2d(&origin, &wpLoc, &enuCm)` →
  ENU metres; altitude relative to origin `altCm` + `zBiasM`.
- Leg dispatch (lines ~342-433): compute remaining leg, set nav target with
  accel limits, `positionNavSetTargetEf`.
- Hold-pattern carrot (lines ~1097-1143): continuously re-aim a moving target
  with `positionNavMoveTargetEf` — exactly the Follow-Me loop shape.
- Rescue-plan synthesis (`flightPlanNavStageRescuePlan`) — precedent for
  synthesising a plan at runtime from current state; Follow-Me failsafe could
  stage a home rescue plan on target loss (later phase).

### 1.7 Mode registration (what a new mode needs)

Verified list of touch points for a new `FOLLOW_ME` mode:

1. `src/main/fc/runtime_config.h` — `FOLLOW_ME_MODE = (1 << 13)` flight-mode
   bit (bits 0–12 used; 1<<4, 1<<9 are dead slots) + `BOXID_TO_FLIGHT_MODE_MAP_INITIALIZER`
   entry `[BOXFOLLOWME] = LOG2(FOLLOW_ME_MODE)`.
2. `src/main/msp/msp_box.c` — `{ .boxId = BOXFOLLOWME, .boxName = "FOLLOW ME",
   .permanentId = 58 }` (57 = BOXWPCAPTURE is the current max) +
   `BME(BOXFOLLOWME)` registration in the box-mode-eligibility function
   (msp_box.c ~208-260) gated on the feature.
3. `boxId_e` enum (msp_box.h / `mspmacros`-style list) — add `BOXFOLLOWME`.
4. `src/main/fc/core.c` `processModeFlags`-region (~1070-1200) — activation
   policy: arm state, GPS fix, estimator valid, target valid/fresh,
   `wasThrottleRaised()`, priority vs GPS_RESCUE_MODE; enable/disable
   FOLLOW_ME_MODE + POS_HOLD_MODE + ALT_HOLD_MODE (mirroring the AUTOPILOT
   block at core.c:1144-1162).
5. `src/main/fc/rc.c:658` — yaw override condition: include FOLLOW_ME_MODE
   (or reuse AUTOPILOT_MODE being enabled alongside).
6. Config group `pg/follow_me.h` + `config/master_calltable`/`config.c`
   registration; CLI section; `parameter_names.h` entry.
7. Arming-disable bit is optional (`ARMING_DISABLED_AUTOPILOT` precedent,
   runtime_config.h:71, next free 1<<30) — NOT needed if activation policy
   refuses the mode instead (preferred for MVP: mode simply won't activate).
8. OSD element + blackbox/`DEBUG` fields (`build/debug.h`
   `DEBUG_FOLLOW_ME` entry) — development observability.

### 1.8 Config & observability conventions

- Config: `PG_DECLARE` structs in `src/main/pg/*.h`, groups registered in the
  master call table, CLI print/save in `src/main/cli/cli.c`. Example to copy:
  `pg/pos_hold.h`, `pg/autopilot.h`, `pg/gps.h` (gpsRescueConfig).
- Debug: `DEBUG_SET(DEBUG_X, field, value)` + `debugMode_e` entry; CLI `set
  debug_mode=...`. Blackbox logs already log `autopilotAngle`-derived attitude
  and GPS via standard frames (`src/main/blackbox/`).
- Telemetry: LTM already reserves a "FollowMe" nav-type enum value
  (telemetry/ltm.c:164) — cosmetic, no work needed.

### 1.9 Failsafe & arming

- `src/main/flight/failsafe.c` — phase machine (RX loss stages, `failsafePhase()`
  consulted by core.c for autopilot). Follow-Me MVP: on RX loss, defer to
  existing failsafe (FOLLOW_ME yields to `failsafeIsActive()` like AUTOPILOT
  does); on target loss, disengage FOLLOW_ME → POS_HOLD hover (pilot-visible,
  predictable). Complex rescue-on-target-loss is a later phase.
- Arming guards flow through `ARMING_DISABLED_*` (core.c:376-379 sets
  `ARMING_DISABLED_AUTOPILOT` from BOXAUTOPILOT — the precedent for a
  Follow-Me pre-arm check if wanted).

### 1.10 Scheduler & rates

- `src/main/fc/tasks.c`: `TASK_POSHOLD` 100 Hz (pos_hold_multirotor.h:25),
  `TASK_ALTITUDE` 100 Hz (position.h:24), GPS task per receiver rate
  (5–100 Hz typical; ublox 11 Hz default port rate), attitude loop 500–1000 Hz.
- `positionNavUpdate` inherits the 100 Hz POSHOLD cadence — suitable for GPS
  target updates at 5–50 Hz.
- `getTaskDeltaTimeUs(TASK_SELF)` provides real dt — no fixed-step assumptions.

### 1.11 Testing infrastructure

- Unit tests: `src/test/unit/*_unittest.cc` (90 files), GoogleTest, per-test
  source lists in `src/test/Makefile`. Directly relevant existing tests:
  `position_nav_unittest.cc`, `poshold_unittest.cc`,
  `position_estimator_unittest.cc`, `gps_conversion_unittest.cc`,
  `flight_plan_nav_unittest.cc`, `maths_unittest.cc`. Run:
  `make test-representative` (all) or `make test_<name>-representative`.
- **SITL**: `src/platform/SIMULATOR` builds `betaflight_SITL.elf` (x86 host,
  verified build: 438 KB text, builds in ~2 min with gcc 13, no cross-compiler
  needed). UDP interfaces (harness `src/test/sitl/sitl_harness.py`, 1631
  lines): FDM :9003 (18 doubles: quat, ENU vel/pos, virtual-GPS lon/lat/alt),
  RC :9004 (50 Hz rc_packet), MSP TCP :5761, PWM out :9002, telemetry JSON
  :9005.
- The harness ships a **closed-loop motion model** (`MotionModel`, line 144:
  motor outputs → body rates → attitude → thrust-vector accel with drag) and
  15 scenario functions (mission flight/yaw/orbit/figure8/land/takeoff,
  rx-loss policies, geofence, rescue A/B). **Follow-Me benchmarks can be built
  directly on this**: synthetic target trajectory → MSP_SET_GPS/telemetry →
  measure drift between craft ground-truth and target+offset from :9003 JSON.

## 2. Data-flow summary (target → motors)

```
external target (lat/lon/alt/vel/heading, timestamp)      [Phase B/C transport]
        │  freshness/validity gates (followMeValidate)
        ▼
followTargetState_t  (raw + filtered + predicted; ENU m via GPS_distance2d from arm origin)
        │  target state machine: PENDING/ACTIVE/LOST/GPS_INVALID
        ▼
follow position  =  predicted target ENU  +  R(heading)·offset(distance, angle, alt)
        │
        ▼  positionNavMoveTargetEf() / positionNavSetTargetEf()  [100 Hz, TASK_POSHOLD]
positionNav velocity ramp + P-position feedback (ENU)
        │
        ▼  autopilotAngle[roll,pitch], yaw rate, altitudeControl()
pid.c angle loop (500–1000 Hz) → rate loop → mixer → ESCs
```

## 3. Risks / watch items

- `ENABLE_RESCUE_PLAN` default-on means BOXGPSRESCUE now flies via
  flight_plan_nav, not the legacy controller — Follow-Me must interact with
  the *autopilot* path for rescue handoff, and both binaries should be
  harness-tested (the A/B harness scenarios do exactly this).
- The arm-point ENU origin means a target lat/lon must be converted against
  `positionEstimatorGetGpsOrigin()` — if the estimator has no origin yet,
  Follow-Me must stay PENDING (flight_plan_nav dispatch-retry precedent,
  flight_plan_nav.h engage comment).
- `autopilotAngle` comment says centidegrees in one header line but pid.c
  treats it as **degrees** (gps rescue writes degrees, constrains with
  `maxAngle` degrees). Trust the code path (degrees), not the stale comment.
- SITL virtual GPS: position enters via FDM packet, so SITL cannot inject an
  *independent* target GPS through the normal FDM path — the synthetic target
  must enter via `MSP_SET_RAW_GPS`/`MSP_SET_GPS` or a dedicated debug hook.
  Verified GPS_MSP_UPDATE path exists (gps.c:1513); harness-side feasibility
  to be confirmed in Phase A implementation.
- Wing targets (`gps_rescue_wing`, pos_hold_wing) out of MVP scope; guard the
  mode with `!USE_WING`.
