# Prior Art — GPS Follow-Me in Betaflight and Adjacent Stacks

Researched 2026-08-28 against live GitHub + web. Every claim below is from a
fetched page or repo listing, not memory.

## Direct Betaflight follow attempts

### 1. ledvina421/bf-ts — "Betaflight Follow Framework"
- URL: https://github.com/ledvina421/bf-ts
- Status: **active** (pushed 2026-07/08, non-fork repo, patch-set model)
- What it is: a **patch-set + closed prebuilt `.a` per-target delivery**
  framework that adds "follow-shot" capability to Betaflight-based aircraft.
- Architecture (README + headers read):
  - External image algorithm (vision!) → tracker/companion → **serial/CRSF
    frames** → follow runtime inside Betaflight tasks → **CRSF channel
    interception injecting RC overrides** into the normal receiver pipeline.
  - `include/follow/follow_types.h` inspected: alpha/beta filter state
    (`followAlphaBetaFilter_t`), CRSF header/channel structs, launch-status
    state machine (`PRE_ARMED → ARMED_PRE_LAUNCH → TAKEOFF → GUIDANCE`).
- What it actually implements: camera-pointing/shot-assist following driven by
  an **external vision tracker**, injecting RC-channel overrides. Not GPS
  position following: no target lat/lon state; no use of GPS Rescue or the
  position controller.
- Code quality: professional layering (config/protocol/runtime/hook), but
  **binary-only delivery** (per-target `.a` archives) — cannot audit the core,
  cannot upstream, coupling is via its own patch scripts against specific BF
  versions.
- Relevance: high as a **transport and packaging precedent** (CRSF tunnel +
  companion bridge workflow); its alpha/beta filter naming suggests an
  error-state follow controller on the camera axis.
- Why it can't solve this project: vision-centric, RC-injection architecture;
  no GPS target-state model, no ENU navigation, no Betaflight-native mode
  integration, closed binaries. Our objective is GPS moving-target following
  integrated natively.

### 2. Betaflight upstream: no Follow-Me mode exists
- `gh search repos "betaflight follow"` → no repos; issue search for
  "follow me" → no matches in issue tracker (feature requests live in
  Discussions).
- Discussion #11759 "Position hold via GPS" — community asking for INAV-style
  nav modes; the upstream answer in practice became GPS Rescue → PosHold →
  AltHold → the 2026 AUTOPILOT/flight-plan engine (see architecture doc).
- Issue #4327 (closed 2017) "Feature request: GPS flight modes" — historical:
  GPS rescue came first, pos hold later, waypoint mode only recently
  (BOXAUTOPILOT/BOXWPCAPTURE exist in current master).
- **Conclusion: no upstream or fork currently provides GPS moving-target
  following.** The nav primitives now exist to build one cleanly.

### 3. INAV
- No "follow me" moving-target mode either (mode list: WP, POSHOLD, RTH, CRUISE,
  SURFACE, POI). POI (point-of-interest) is the closest: orbits a **static**
  point. No moving-target semantics in mission protocol.
- Reusable idea: INAV mission protocol carries absolute lat/lon waypoints over
  MSP; Betaflight's flight-plan work mirrors that. A Follow-Me "target = one
  continuously-updated waypoint" trick would also work over MSP, but the native
  `positionNav` client path is cleaner.

## Adjacent autopilot stacks (semantics reference)

### 4. PX4 Follow-Me (MAVSDK / `FLIGHT_MODE: Follow Me`, `MAV_CMD_NAV_FOLLOW`)
- Docs fetched (MAVSDK guide). Target state = **phone lat/lon/alt streamed via
  `MAVLink GLOBAL_POSITION_INT`/follow-me plugin `set_target_location()`**;
  vehicle **yaws to face the user** and holds a configurable relative position.
- Config semantics worth copying: `min_height_m`, `follow_distance_m`,
  `follow_direction ∈ {BEHIND, FRONT, LEFT, RIGHT, CENTRE}`,
  `responsiveness` 0–1 (their default 0.2 → smoothness dial).
- Known footgun documented by MAVSDK: **two position sources streaming
  simultaneously (QGC GCS position stream + Follow Me) → unpredictable
  behaviour.** Lesson: explicit single-owner arbitration of the target;
  stale-target timeout; mode refuses to run on ambiguous source state.
- Not portable: MAVLink stack absent from Betaflight; controller is PX4's.

### 5. ArduPilot Copter `FOLLOW` mode + `FOLLOW_TARGET` (MAV_CMD 149 / msg 144)
- Implements target fusion from **`FOLLOW_TARGET` messages carrying both
  position AND velocity plus a timestamp**, with `MUST_CALL` semantics and
  estimated-target-latency compensation; the follower can use the target's
  velocity directly instead of differentiating positions.
- `plane_follow.md` applet: target-on-another-vehicle via Lua + MAVLink —
  demonstrates a **minimal serial protocol** shape (lat/lon/alt/heading/vel +
  seq) matching our §18 message concept.
- Reusable ideas:
  1. Carry **velocity + timestamp in the target message** (don't differentiate
     noisy GPS at the FC).
  2. Latency compensation: predict target forward by (now − timestamp) × vel.
  3. "GCS failsafe" concept: follow degrades to Loiter on stream loss —
     mirrors our TARGET_LOST → POS_HOLD hover.
- Not portable: AP ModeFollow (~1k lines) depends on AP_Mission/AP_Proximity
  infra and MAVLink channel plumbing.

### 6. DJI "Follow Me" (reference behavior, not code)
- Closed source. Behavior spec: GPS follow with course lock; subject lost →
  hovers, attempts reacquire; no obstacle sensing below ActiveTrack-class
  systems. Confirms MVP scope (GPS-only, pilot-supervised) is the sane
  baseline and matches user-facing expectations.

## Community/hardware fragments
- ELRS backpack/MAVLink tunneling exists (ELRS 3.x supports MAVLink via
  ESP32 backpack / serial passthrough) — precedent for §17 transport:
  CRSF tunnel already carries arbitrary serial (MSP/MAVLink) on the RC link.
- Betaflight `MSP_SET_RAW_GPS`/`MSP_SET_GPS` exist and feed `gpsSol`
  directly (verified in source) — external target can masquerade as GPS
  today, but that **overwrites the drone's own position** — wrong channel;
  target needs its own state object.
- u-blox M10/M10Q FPV modules: 10 Hz, multi-constellation, ~2.5 m CEP
  open-sky; M10-F9P-class RTT variants higher. Ground station for the
  **person being followed** needs 5–10 Hz updates — standard FPV GPS is
  sufficient for the target side.

## Synthesis — what we adopt

| Source | Adopt | Reject |
|---|---|---|
| bf-ts | serial frame + companion-bridge transport idea; RC-triggered workflow | vision core, CRSF RC injection, closed binaries |
| PX4 Follow-Me | follow_direction/distance/responsiveness config vocabulary; multi-source arbitration warning | MAVLink dependency |
| ArduPilot FOLLOW | velocity+timestamp in target msg; latency-compensated prediction; stream-loss → hover | MAVLink/AP infra |
| Betaflight master | positionNav as navigation primitive; flight_plan_nav client pattern; MSP_GPS injection precedent; SITL harness | — |
| INAV | — (no moving-target mode exists) | — |

**Gap confirmed:** nobody has done GPS moving-target following as a native
Betaflight mode on the current nav stack. This project fills it.
