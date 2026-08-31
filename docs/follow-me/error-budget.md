# Follow-Me Error Budget

Date: 2026-08-31 · Experimental fork feature (`USE_FOLLOW_ME`).
Purpose: quantify every position/velocity error term between the real target
and where the drone actually flies, and derive the safety floors and tuning
limits from them. Numbers marked **(bench)** are measured from the SITL
benchmark (`src/test/sitl/follow_me_bench.py`, results appended below when
run); **(spec)** are vendor/consumer-GNSS datasheet-class figures;
**(code)** are constants in this tree.

## The error chain

```
 real target
   │  e_provider   provider own-position error (GNSS, absolute obs)
   ▼
 provider fix
   │  e_transport  packet loss/latency/reordering → observation age
   ▼
 FC observation
   │  e_filter     PT1 smoothing + snap          (follow_me.c)
   ▼
 follow estimate
   │  e_predict    dead-reckoning over obs age   (Level ≥2 prediction)
   ▼
 predicted target
   │  e_offset     fixed follow offset (distance/angle/alt) — by design
   ▼
 desired station
   │  e_loop       positionNav P-loop droop + pos estimate error
   ▼
 actual drone position
```

Total horizontal error at the station is bounded by the sum of magnitudes;
the design goal is that the *worst plausible* sum stays well inside
`follow_me_min_distance` so the drone cannot be steered into the target or
its handler by error alone.

## Term-by-term

### e_provider — target GNSS (absolute providers)
- Consumer GNSS at the target: 2–5 m CEP (phone/handheld), ~0.3–1 m for
  good receivers. Differential between target and drone cancels the common
  part only when both use the same constellation/orbit error — do **not**
  count on it across vendors, devices or time. Budget **5 m**.
- Provider-reported `hAcc` (when present) bounds it per-observation;
  gates treat a suspiciously low `hAcc` as unverified, not as free truth.

### e_transport — loss, latency, reordering
- Latency τ does not bias position (packets carry positions, not deltas)
  but *ages* them: without prediction the station lags by v_target·τ.
  At 3 m/s and 500 ms that is 1.5 m; at 25 m/s it is 12.5 m.
  **(bench)** `follow_latency` holds RMS 3.4 m at 3 m/s / 500 ms.
- Reordering/duplicates are removed by the sequence gate before the
  filter (rejects.timestamp); they cost freshness, never correctness.
- Loss beyond `target_timeout` → STALE → confidence bleed; beyond hard
  timeout / below `min_confidence` → TARGET_LOST, navigation off. Autonomy
  decreases monotonically with transport quality — by design.

### e_filter — smoothing and snap
- PT1 (τ = 0.3 s **(code)**) against an accelerating target adds a lag
  ≈ τ·v_rel across the pass; small (≤1 m at 3 m/s) and it is *behind*,
  i.e. toward the drone — it shortens the gap, never lengthens it toward
  the target.
- Snap threshold 30 m **(code)**: after a long drop-out the estimate may
  be off by up to (drop time × max plausible target speed) before it
  snaps; the jump/velocity/acceleration gates bound what is accepted, so
  worst-case pre-snap error is `max_implied_speed × drop_duration`.

### e_predict — prediction (Level ≥2)
- Dead-reckoning error ≈ ½·a_target·age². A walker (~0.5 m/s², age 0.5 s):
  0.06 m. A cyclist braking hard (2 m/s², age 1 s): 1 m. `pred_max_lead`
  caps the lookahead in metres regardless, and `pred_age_scale` (Level 4)
  shrinks the horizon as observations age. Budget **max_lead** as the
  hard ceiling: default lead caps keep prediction inside the station.

### e_offset — the follow offset is intentional
`follow_me_distance` behind the target along heading (plus angle/altitude
offsets). Its geometry is exact; its *reference* heading is the budget
item: with provider heading the station is ±(d·sin θ_err) lateral
(5 m station, 10° heading error → 0.9 m). Headingless (velocity-derived)
heading is only trusted while moving; stationary headingless falls back to
north-referenced or drone yaw (`follow_me_headingless_yaw`).

**Heading & the magnetometer (owed investigation, summary):** the *drone's*
magnetometer does not enter this chain — the offset is built in ENU from
target-side or velocity-derived heading, and positionNav steers in ENU.
Compass error affects the drone only through yaw-referenced modes we do
not engage differently than AUTOPILOT does. What remains open is whether a
provider heading derived from a *magnetometer* (phone compass while
walking slowly) deserves its own distrust band; until measured, velocity
heading while moving is the preferred source (`headingValid=0` from the
provider triggers exactly that path).

### e_loop — navigation droop and drone GNSS
- positionNav commands velocity = Kp·error with Kp = 1.0 s⁻¹
  **(code, `POS_TO_VEL_KP`)**: steady-state droop ≈ v_target/Kp, i.e.
  **1 m per 1 m/s of target speed**. **(bench)** straight: lag converges
  to 3.2–3.5 m at 3 m/s target, RMS 3.6 m; circle RMS 2.5 m; stop/start
  RMS 2.8 m. This is the dominant error term in normal flight — larger
  than all provider terms at walking pace.
- Drone position estimate: same-class GNSS error as e_provider (2–5 m),
  partially filtered by the in-tree position estimator.
- Cruise cap `follow_me_max_speed` bounds engagement overshoot; SITL
  max speeds 7.5–7.8 m/s under an 8 m/s cap, no overshoot events.

## Derived floors

| Quantity | Derivation | Value |
|---|---|---|
| Minimum station distance | e_provider 5 + e_filter 1 + e_predict ≤ cap + e_loop (v/Kp, 3 @ 3 m/s) + drone GNSS 5 ≈ 14 m at 3 m/s | `follow_me_min_distance` default **30 dm (3 m)**: a *station-keeping* floor (never command a point closer than this to the target), not the full budget sum — the budget sum says operators should not run stations below ~15 m with consumer GNSS; ship default stays conservative and the config is the operator's call |
| `min_confidence` | engage/remain gate; must fail before age reaches hard timeout | default **40 %** |
| Jump / implied-speed gates | bound e_filter snap; must exceed max plausible Δ over 1 packet interval | defaults: jump 100 m, implied speed 25 m/s (accel gate off pending bench data) |
| Station vs. person | worst-case station error (budget sum) crossing the commanded station toward the target | at the 5 m default station the loop error alone (3 m at 3 m/s) already consumes most of the gap; the real protections are the TARGET_LOST hysteresis and pilot authority, not geometry — documented limitation for v0 |

## Standing assumptions
- Errors are summed as magnitudes (worst case); consumer GNSS errors are
  treated as uncorrelated between target and drone.
- Any provider may lie or glitch; only the gates and confidence FSM stand
  between a bad observation and the nav target (SITL `gps_glitch`/
  `glitch_burst`: single teleport rejected in 1 packet; 2 s teleport burst
  → TARGET_LOST, confidence floor, bounded response, no chase).
- The bench history file (`--out`) is the regression record; re-run
  `--scenario all` after any change to estimator, runtime, or nav gates
  and compare against the last recorded run before merging.
