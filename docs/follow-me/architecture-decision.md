# Architecture Decision Record — Follow-Me Integration Strategy

Date: 2026-08-28 · Status: **ACCEPTED**
Repo state: `magiodev/betaflight@feature/follow-me`, upstream
`002df80f278c` (2026.12.0-alpha).

## Context

We want an experimental GPS-based moving-target Follow-Me flight mode in a
Betaflight fork. Three candidate architectures were required to be evaluated
against actual source evidence (see `betaflight-architecture.md`).

## Options considered

### Option A — Native FOLLOW_ME mode riding the existing positionNav client pattern

A new `FOLLOW_ME_MODE` behaves exactly like `AUTOPILOT_MODE` does in
`fc/core.c`: when the pilot activates `BOXFOLLOWME` and safety conditions
pass, it enables `POS_HOLD_MODE` + `ALT_HOLD_MODE`, then a per-cycle client
(`follow_me.c`) converts the external target state into an ENU setpoint and
feeds it to `positionNav` via `positionNavMoveTargetEf()`.

Evidence this works with zero changes to the fast loops:
- `positionNavMoveTargetEf()` exists specifically for *continuously moving
  targets* and re-aims without disturbing the velocity ramp
  (`position_nav.h`; used by hold-pattern carrots in `flight_plan_nav.c:797,1143`).
- `positionControl()` (`autopilot_multirotor.c:671`) already consumes
  `positionNav` output, produces `autopilotAngle[]` + yaw rate +
  `altitudeControl()` targets; `pid.c:586-596` consumes those when
  POS_HOLD/GPS_RESCUE modes are on. **The PID loop needs no changes.**
- Pilot override is native: stick deflection beyond the pos-hold deadband
  hands velocity command back to the pilot (`sticksSetTargetVelocity`,
  `posHoldCheckSticks`), and the sanity fence follows the craft.
- Mode registration cost is small and well-paved: one flight-mode bit, one
  BOX id (permanentId 58), `BME()` entry, one activation block in core.c.

### Option B — Generalize GPS Rescue from "navigate to home"

Investigated and **rejected**. The legacy `gps_rescue_multirotor.c` controller
bakes `GPS_home_llh` into every state variable (`distanceToHomeCm`,
`bearingToHomeDeg`, proximity attenuators) and duplicates geodesy the
estimator already provides. More importantly, upstream has **deprecated its
role**: `ENABLE_RESCUE_PLAN` (default-on, `common_post.h:899`) already flies
GPS Rescue as a synthesised flight-plan mission through the same
`positionNav` client path Option A uses. Generalizing the legacy controller
would fight upstream direction and risk the one code path we must not break
(emergency RTH). The "generalized navigation target" abstraction **already
exists** — it's `positionNavCommand_t.targetPosEfM`. Re-inventing it inside
GPS Rescue would duplicate it.

### Option C — External controller via RC/MSP-override injection

A companion computer computes attitude/RC commands and injects them via
`BOXMSPOVERRIDE`/`rxMsp` channels (`rx/msp_override.c`). Feasible today, and
is what `ledvina421/bf-ts` effectively does. **Rejected as the primary path**:
- it bypasses Betaflight's position estimator and navigation entirely
  (re-implementing them off-board = "building a separate autopilot",
  explicitly out of philosophy),
- control quality depends entirely on an external loop over the radio, and
- it cannot participate in Betaflight failsafes/arming/OSD semantics as a
  first-class mode.
Retained as the fallback only if native integration were blocked — it isn't.

## Decision

**Option A: native FOLLOW_ME mode, multirotor-only, as a positionNav client.**

```
target source (Phase A: synthetic → Phase B/C: MSP v2 message)
      │ followTargetState_t {valid, lat/lon/alt, vel, heading, ts, accuracy}
      ▼
safety state machine (MANUAL/PENDING/ACTIVE/LOST/GPS_INVALID)   follow_me.c
      │ target age/validity gates; ENU conversion via GPS_distance2d(origin)
      │ prediction: pos + vel·(horizon)     [Level 1–4, progressive]
      ▼
desired follow position = predicted target + R(target heading)·offset
      │ positionNavSetTargetEf (engage) / positionNavMoveTargetEf (100 Hz)
      ▼
existing positionNav → positionControl() → autopilotAngle/yaw/alt → PID → motors
```

Key properties:
- **GPS Rescue untouched.** We add a sibling client, we do not fork its logic.
- **Failsafe story is Betaflight's own.** FOLLOW_ME yields to
  `failsafeIsActive()` and GPS_RESCUE_MODE exactly like AUTOPILOT_MODE
  (core.c ordering); target loss → clean disengage to POS_HOLD hover.
- **Pilot override is a precondition, not a feature.** Inherited from pos-hold
  stick blending; verified in SITL harness tests.
- **Units:** external target lat/lon deg×1e7 (gpsLocation_t), internal ENU
  metres for nav commands (positionNav convention), estimator cm — three
  documented frames, converted in exactly one place (`follow_me.c`).

## Consequences

- New files: `src/main/flight/follow_me.{c,h}`, `src/main/pg/follow_me.h`,
  unit test `follow_me_unittest.cc`, SITL follow scenarios in the harness.
- Touched files (surgical): `runtime_config.h`, `rc_modes.h`, `msp_box.c`,
  `fc/core.c`, `pg/config` registration, CLI, debug ids. All additive, all
  `#ifdef USE_FOLLOW_ME` guarded (default off in `common_post.h` for the
  fork; enabled on SITL target) so stock behavior is bit-identical.
- MVP scope: multirotor (`!USE_WING`), synthetic target first, one
  configurable heading-relative offset, Level-1/2 filtering, then benchmark
  the Gauntlet Loop on SITL before any transport work.
- Risk to manage: mode-priority interactions in `processModeFlags` (rescue >
  autopilot > follow-me ordering) — covered by dedicated harness scenarios.
