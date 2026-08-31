# Follow-Me — How It Works & IRL Test Guide

Status: **ready for supervised testing, not ready for unsupervised or
close-proximity use.** Read the safety envelope before arming.
Companion analysis: `error-budget.md` (numbers cited below come from it and
from `bench-history.json`).

## How it works, end to end

```
[target provider: phone / companion app / second GNSS]
        │  MSP2_SET_FOLLOW_TARGET (0x3100) @ ~10 Hz
        ▼
FC: validation gates → PT1 smoothing → estimate {availability, confidence}
        │  availability FSM: NONE→ACQUIRING→VALID⇄DEGRADED→STALE→LOST
        ▼
predicted target − follow offset (distance/angle/altitude)
        │  positionNavSetTargetEf / MoveTargetEf  (same client as AUTOPILOT)
        ▼
POS_HOLD + ALT_HOLD → existing PID stack → motors
```

- The FC is a **consumer**. It commands nothing to the target; it navigates
  to (target − offset). GPS Rescue untouched; pilot stick authority,
  failsafes and mode priorities are inherited Betaflight behaviour.
- Compile-time: `USE_FOLLOW_ME` is auto-enabled on any multirotor target
  with GPS + position hold (`common_post.h`). Flight mode + mode box
  (permanentId **58**) map to `FOLLOW_ME_MODE`.
- **Nothing flies unless the mode box is active AND the target estimate is
  VALID with confidence ≥ `follow_me_min_confidence`.** Anything else
  leaves the craft in whatever the pilot's other switches say.

### FC settings that matter (CLI)

| Setting | Default | Test-floor recommendation | Why |
|---|---|---|---|
| `follow_me_distance` | 50 (5 m) | **150+ (15 m)** | Loop droop eats ~1 m per 1 m/s of target speed (P-loop, Kp=1.0). 5 m station at 3 m/s target = real ~1.5 m gap. |
| `follow_me_min_distance` | 30 (3 m) | 100+ (10 m) | Station-keeping floor, independent of GNSS bias |
| `follow_me_max_speed` | 1000 (10 m/s) | 500 (5 m/s) | Bounds catch-up energy while learning the behaviour |
| `follow_me_min_confidence` | 40 | 60 | Stricter engage gate for first flights |
| `follow_me_max_distance` | 200 m | 100 | Separation guardrail → TARGET_LOST |
| `follow_me_target_timeout` / `hard_timeout` | 1500/4000 ms | keep | Stale→bleed→LOST ladder |
| `follow_me_pred_horizon` | 0 (off) | keep 0 | Prediction untested IRL with real latency |
| `follow_me_min_sats` | 8 | 10 | First flights only need the good stuff |

Assign FOLLOW ME (box 58) to an AUX you can flip blindfolded, via
`aux` CLI or Configurator Mode tab.

### Failure behaviour (what makes it safe)

| Event | FC reaction |
|---|---|
| AUX off | Mode exits instantly, nav target cleared — pilot/poshold resumes |
| Target packets stop > 1.5 s | STALE, confidence bleeds; at hard timeout/low conf → TARGET_LOST, mode off |
| Provider says invalid (valid=0) | Immediate LOST (trusted signal) |
| Teleport/implausible motion | Packet rejected, confidence hit, bounded response (bench: single glitch rejected in 1 pkt; 2 s burst → TARGET_LOST, no chase) |
| Drone GPS lost | Mode drops (GPS_INVALID), standard GPS failsafe applies |
| Failsafe / GPS Rescue active | Follow-Me stands down, always |

Exit always degrades **toward the pilot**, never toward autonomy.

## External hardware you need

1. **Drone side:** multirotor FC this fork is flashed to, with a **good GPS**
   (72-channel u-blox-class, clear sky view; magnetometer fine but not
   required by the follow logic — heading comes from the target provider or
   velocity). 5" class or bigger airframe; do NOT start on the whoop.
2. **Bidirectional MSP link** to the FC (carries the target packets at
   10 Hz, ~40 B/s — anything works):
   - *Easiest IRL:* ELRS TX module with **Backpack** + ELRS RX with Backpack
     (msp-lite transparent bridge), or
   - WiFi telemetry bridge (ESP32 `MSP2TCP`-style) near the field, or
   - UART/USB cable for bench (Service port, MSP).
3. **Target position source** (the provider) — pick one:
   - **Android phone + small provider app / Termux script** running the
     bench's packet encoder against the phone's GNSS (`fix` lat/lon/vel →
     27-byte payload, seq++). This is the real Phase-C deliverable; the
     SITL `TargetFeed` in `src/test/sitl/follow_me_bench.py` is a working
     reference encoder.
   - **Laptop ground station**: USB/BT GPS (u-blox Neo + `cgps`/`gpsd`) or
     a phone hotspotting NMEA, running the same encoder and shipping
     packets over the MSP bridge. Deterministic, best for controlled tests
     (you can even inject scripted paths with no walker at all).
4. **Radio** with the FOLLOW ME AUX switch + your existing arm/poshold/
   failsafe switches (keep them independent channels!).
5. Nice to have: telemetry display showing `MSP2_FOLLOW_TARGET_STATE`
   (state/confidence/age) — or log `debug_mode = FOLLOW_ME` to blackbox
   (ports: 0 dist·10, 1 err·10, 2 state, 3 heading·10, 4 age ms,
   5/6 target vel N/E·10, 7 confidence).

## IRL test plan (gate each phase before the next)

### Phase 1 — Bench, props OFF (1 evening)
FC on bench + GPS (or SITL if lazy, already covered). Inject a synthetic
target walking a 10 m circle from the ground station. Verify without
motors: mode engages on AUX, `MSP2_FOLLOW_TARGET_STATE` = ACTIVE/conf≈99,
debug ports track the moving target, kill AUX → target cleared, pull GPS →
mode drops. **Exit criteria: 10 min of fault-free engage/kill/fault
injection, no watchdog reboots.**

### Phase 2 — Air, nobody in the fall line (first flights)
Open field, ≥ 100 m clearance, **target = scripted path from ground
station, no person involved** (the drone follows a ghost). Recommended:
`follow_me_distance 150`, `max_speed 500`, `min_confidence 60`,
`min_distance 100`, pred off.
- Engage at hover, 10 m up, target 20 m away. Expect the catch-up run
  (~15 s) then station keeping with the documented ~1 m per 1 m/s droop.
- Walk the ghost straight, circle, stop-start. Then inject the faults you
  trust the bench with: kill MSP stream (STALE→LOST→hover), teleport
  (rejects, bounded), flip AUX off mid-follow (instant hand-back).
- **Exit criteria:** 3 flights, station RMS within bench×2, every fault
  injection behaved, blackbox shows no confidence oscillation.

### Phase 3 — Moving person as the target (the actual feature)
Only after Phase 2 exits clean. One person walks the target path at
walking pace (≤ 1.5 m/s) with the provider phone; **the pilot is a second
person with the drone, and the walker never stands between drone and
obstacles**. Station ≥ 15 m, `max_distance 100`, `min_confidence 60`,
visual observer watching the drone, not the walker. Test the honest
failure the error budget predicts: walker stops → drone converges;
under tree canopy → watch STALE/LOST dropouts and confirm it never
chases a glitch.
- **Exit criteria:** 10 min walk, no uncommanded behaviour, dropouts
  always resolve to hover/pilot, never to motion.

### Phase 4 — Edge battery (only if 1–3 boring)
Variable speeds to 5 m/s max, latency via deliberate link (long cable /
Wi-Fi attenuation), battery-low while following, and the one that matters:
**mid-follow GPS rescue activation** — Follow-Me must stand down cleanly.

## Known limits (do not "test" these, they're documented failures)

- **No obstacle avoidance, ever.** A tree between station and target is
  accepted and hit. The mode owns horizontal intent inside its nav fence
  and nothing else.
- Station error is **directional**: droop is toward the target. That's why
  every distance number above is conservative — see error-budget.md.
- Provider heading from a phone compass while slow-walking is the least
  trustworthy input in the system; prefer `headingValid=0` + velocity
  heading (the estimator does this automatically) or send `valid=0`… i.e.
  don't send compass heading, send velocity.
- Provider app is not shipped yet — Phase-3 hardware is a scripting job
  (the reference encoder + 27-byte layout is in the bench file and PR
  description).
- Bench measured consumer-grade everything with noiseless SITL GNSS; real
  multipath will be worse. Keep the person-distance floors.

## Go/no-go answer, plain

Ready: bench + tethered bench + ghost-target flight testing, today, with
the config and distances above. Not ready: flying after a human at default
5 m station, beyond visual line of sight, near people/property, or with
anyone's hand on the "trust" button instead of the AUX.
