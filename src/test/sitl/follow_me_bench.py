#!/usr/bin/env python3
"""Follow-Me closed-loop SITL benchmark (EXPERIMENTAL fork feature).

Drives magiodev/betaflight SITL with synthetic moving targets injected via
MSP2_SET_FOLLOW_TARGET (0x3100, v2-over-v1) and scores tracking from the
harness ground-truth telemetry fan-out, plus FC-side state read back with
MSP2_FOLLOW_TARGET_STATE (0x3101).

Scenarios (deterministic; trajectory time base == FdmFeed clock, so scoring
compares like with like):
  follow_straight     target walks north at 3 m/s
  follow_circle       target orbits r=20 m at ~3.3 m/s
  follow_stopstart    6 s moving / 6 s stopped, repeated
  follow_packetloss   deterministic every-7th-packet drop
  follow_latency      constant 500 ms transport delay
  follow_out_of_order consecutive packets swapped on the wire (must not
                      overwrite newer state)
  follow_gps_glitch   one 300 m teleport: rejected, no violent response
  follow_glitch_burst teleported packets for 2 s: confidence degrades,
                      behaviour stays bounded
  follow_target_loss  provider invalidates mid-flight -> TARGET_LOST, hover
  follow_drone_gps_loss drone GPS goes dark -> follow stops navigating

Usage:
  follow_me_bench.py --binary obj/main/betaflight_SITL.elf --scenario all
  follow_me_bench.py --binary ... --scenario follow_straight -v
"""

import argparse
import json
import math
import os
import shutil
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sitl_harness import (  # noqa: E402
    HOME_LAT, HOME_LON, HOME_ALT_M, M_PER_DEG,
    RC_MID, RC_LOW, RC_HIGH,
    BOX_ARM,
    RcFeed, FdmFeed, MotorFeed, Sitl, StatusPoller, base_config,
    wait_for, log, debug,
    TELEMETRY_PORT,
)

BOX_FOLLOWME = 58
MSP2_SET_FOLLOW_TARGET = 0x3100
MSP2_FOLLOW_TARGET_STATE = 0x3101

FOLLOW_STATE_NAMES = {0: "IDLE", 1: "PENDING", 2: "ACTIVE", 3: "TARGET_LOST", 4: "GPS_INVALID"}
AVAIL_NAMES = {0: "NONE", 1: "ACQUIRING", 2: "VALID", 3: "DEGRADED", 4: "STALE", 5: "LOST"}


def crc8_dvb_s2(data, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def msp2_frame(cmd, payload=b""):
    """MSPv2-over-v1 command frame: $M< [len] [255] [v2hdr: flags,cmd16,size16] [payload] [crc8] [xor]
    (v1 header is size-then-cmd; cmd 255 marks the v2 wrapper)"""
    v2hdr = bytes([0]) + struct.pack("<HH", cmd, len(payload))
    inner = v2hdr + payload
    crc = crc8_dvb_s2(inner)
    # v1 size covers v2 header + payload + the crc8 byte
    body = bytes([(len(inner) + 1) & 0xFF, 255]) + inner + bytes([crc])
    chk = 0
    for b in body:
        chk ^= b
    return b"$M<" + body + bytes([chk])


def target_packet(east_m, north_m, alt_m, vE, vN, vU, heading_deg, seq,
                  valid=True, hacc_m=0.0, heading_valid=True):
    """MSP2_SET_FOLLOW_TARGET payload (27 bytes little-endian):
    u8 valid, i32 lat, i32 lon, i16 altCm, i16 velE, i16 velN, i16 velU (cm/s),
    u8 velValid, u16 headingDeciDeg, u8 headingValid, u16 hAccDm, u32 seq"""
    lat = int(round((HOME_LAT + north_m / M_PER_DEG) * 1e7))
    lon = int(round((HOME_LON + east_m / (M_PER_DEG * math.cos(math.radians(HOME_LAT)))) * 1e7))
    payload = struct.pack(
        "<BiihhhhBHBHI",
        1 if valid else 0, lat, lon, int(round(alt_m * 100)),
        int(vE * 100), int(vN * 100), int(vU * 100),
        1,
        int((heading_deg % 360.0) * 10) & 0xFFFF,
        1 if heading_valid else 0,
        int(round(hacc_m * 10)) & 0xFFFF,
        seq & 0xFFFFFFFF,
    )
    assert len(payload) == 27
    return msp2_frame(MSP2_SET_FOLLOW_TARGET, payload)


def read_v2_payload(buf, want_cmd):
    """Extract the payload of the next v2 reply — native ($X>) or v2-over-v1
    ($M> with the 255 marker, which is how the FC echoes our framing).
    Returns (payload, buf)."""
    while True:
        xn = buf.find(b"$X>")
        mn = buf.find(b"$M>")
        idx = xn if mn < 0 else (mn if xn < 0 else min(xn, mn))
        if idx < 0:
            return None, buf
        if buf[idx:idx + 3] == b"$X>":
            # native: $X> flags cmd16 size16 payload crc
            if len(buf) < idx + 9:
                return None, buf
            cmd = buf[idx + 5] | (buf[idx + 6] << 8)
            size = buf[idx + 7] | (buf[idx + 8] << 8)
            end = idx + 9 + size + 1
            if len(buf) < end:
                return None, buf
            payload = buf[idx + 9: idx + 9 + size]
            buf = buf[end:]
        else:
            # v1 or v2-over-v1: $M> size cmd [payload] xor
            if len(buf) < idx + 5:
                return None, buf
            size = buf[idx + 3]
            cmd = buf[idx + 4]
            end = idx + 5 + size + 1
            if len(buf) < end:
                return None, buf
            body = buf[idx + 5: idx + 5 + size]
            buf = buf[end:]
            if cmd == 255 and len(body) >= 6:   # v2-over-v1 wrapper
                cmd = body[1] | (body[2] << 8)
                v2size = body[3] | (body[4] << 8)
                payload = body[5:5 + v2size]
            else:
                payload = body
        if cmd == want_cmd:
            return payload, buf


def follow_state(sitl):
    """Read MSP2_FOLLOW_TARGET_STATE diagnostics from the FC.

    The status poller shares the connection and may consume our reply while
    waiting for its own frames, so re-request a few times under the lock.
    """
    with sitl.msp.lock:
        for attempt in range(4):
            deadline = time.monotonic() + 1.5
            sitl.sock.sendall(msp2_frame(MSP2_FOLLOW_TARGET_STATE))
            while time.monotonic() < deadline:
                payload, sitl.msp.buf = read_v2_payload(sitl.msp.buf, MSP2_FOLLOW_TARGET_STATE)
                if payload is not None:
                    # FC writes: u8 state, u8 availability, u8 confidence,
                    # u8 posUncertaintyDm, u32 seq, u32 drops, u32 ageMs,
                    # u16 distDm, u16 errDm  -> 21 bytes
                    (state, avail, conf, unc, seq, drops, age,
                     dist_dm, err_dm) = struct.unpack_from("<BBBBIIIHH", payload, 0)
                    return {"state": state, "availability": avail, "confidence": conf,
                            "uncertainty_dm": unc, "seq": seq, "drops": drops, "age_ms": age,
                            "dist_m": dist_dm * 0.1, "err_m": err_dm * 0.1}
                sitl.msp._fill(deadline)
    raise TimeoutError("no MSP2_FOLLOW_TARGET_STATE reply")


class TargetFeed(threading.Thread):
    """Sends target packets at `interval` s from gen(t)->tuple, t on the fdm clock.

    gen(t) returns (east, north, alt, vE, vN, vU, heading_deg, valid); when
    heading_valid=False packets are sent with headingValid=0 and the estimator
    derives heading from motion. Sequence numbers increase per packet.
      packet_filter(n) -> bool : deterministic drop (e.g. every 7th)
      delay_s                  : constant transport latency queue
      swap                     : emit each pair out of order (stale-over-newer)
    """

    def __init__(self, sitl, fdm, gen, interval=0.1, packet_filter=None,
                 delay_s=0.0, swap=False, heading_valid=True):
        super().__init__(daemon=True)
        self.sitl = sitl
        self.fdm = fdm
        self.gen = gen
        self.interval = interval
        self.packet_filter = packet_filter or (lambda n: True)
        self.delay_s = delay_s
        self.swap = swap
        self.heading_valid = heading_valid
        self.running = True
        self.sent = 0
        self.filtered = 0
        self._delayed = []
        self._lock = threading.Lock()

    def _packet(self, t, n):
        e, n_, alt, vE, vN, vU, hdg, valid = self.gen(t)
        return target_packet(e, n_, alt, vE, vN, vU, hdg, n + 1, valid=valid,
                             heading_valid=self.heading_valid)

    def _send(self, pkt):
        # The harness Msp client exposes request() only; write the raw frame
        # under its lock so the status poller's request/reply pairs stay sane.
        try:
            with self.sitl.msp.lock:
                self.sitl.sock.sendall(pkt)
            self.sent += 1
        except (OSError, RuntimeError):
            pass

    def run(self):
        n = 0
        while self.running:
            t = time.monotonic() - self.fdm.t0
            try:
                if self.swap:
                    if self.packet_filter(n):
                        self._send(self._packet(t, n + 1))     # newer first
                        if self.packet_filter(n + 1):
                            self._send(self._packet(t, n))     # stale second (rejected)
                        n += 2
                    else:
                        self.filtered += 1
                        n += 1
                else:
                    if self.packet_filter(n):
                        if self.delay_s > 0:
                            with self._lock:
                                self._delayed.append((time.monotonic() + self.delay_s, self._packet(t, n)))
                        else:
                            self._send(self._packet(t, n))
                        n += 1
                    else:
                        self.filtered += 1
                        n += 1
                with self._lock:
                    due = [p for p in self._delayed if p[0] <= time.monotonic()]
                    self._delayed = [p for p in self._delayed if p[0] > time.monotonic()]
                for _, pkt in due:
                    self._send(pkt)
            except Exception as exc:   # a broken generator must hang nothing
                debug(f"target feed gen error: {exc}")
            time.sleep(self.interval)

    def shutdown(self):
        self.running = False


class TelemetryLogger(threading.Thread):
    """Receives the harness ground-truth JSON fan-out at ~50 Hz."""

    def __init__(self):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", TELEMETRY_PORT))
        self.sock.settimeout(0.5)
        self.samples = []   # (t, east, north, up, ve, vn) on the fdm clock
        self.running = True

    def run(self):
        while self.running:
            try:
                data, _ = self.sock.recvfrom(4096)
                j = json.loads(data)
                self.samples.append((j["t"], j["pos"][0], j["pos"][1], j["pos"][2],
                                     j["vel"][0], j["vel"][1]))
            except socket.timeout:
                pass
            except (OSError, ValueError, KeyError):
                if not self.running:
                    return

    def shutdown(self):
        self.running = False
        try:
            self.sock.close()
        except OSError:
            pass


def follow_config_extra():
    return base_config([
        "set ap_yaw_mode = FIXED",
        "set follow_me_distance = 50",          # 5 m behind
        "set follow_me_altitude_offset = 0",    # level with target
        "set follow_me_min_distance = 10",      # bench floor (real default is 30)
        "set follow_me_max_speed = 800",        # 8 m/s
        "set follow_me_target_timeout = 1000",  # soft
        "set follow_me_hard_timeout = 4000",
        "set follow_me_max_distance = 300",
        "set follow_me_min_confidence = 40",
        "set follow_me_min_sats = 5",
        "set follow_me_pred_horizon = 0",       # Level 1 baseline
        "aux 4 58 4 1700 2100 0 0",             # FOLLOW ME (permanentId 58) on AUX5
    ])


def boot_follow(sitl, rc, fdm):
    """Boot, GPS, arm, climb to ~10 m under ALTHOLD-ish control. No AUTOPILOT."""
    rc.start()
    fdm.start()
    wait_for("arming flags clear", lambda: sitl.status()["arming_flags"] == 0, timeout=40)
    sitl.acc_calibrate()
    time.sleep(2.0)
    wait_for("recalibration complete", lambda: sitl.status()["arming_flags"] == 0, timeout=20)
    for attempt in range(3):
        rc.set(4, RC_HIGH)
        try:
            wait_for("armed", lambda: BOX_ARM in sitl.modes(), timeout=8)
            break
        except AssertionError:
            if attempt == 2:
                raise
            rc.set(4, RC_LOW)
            time.sleep(1.0)
    rc.set(2, 1650)
    time.sleep(3.0)
    wait_for("airborne", lambda: fdm.model.pos[2] > 5.0, timeout=20)
    rc.set(2, 1500)     # collective hover band in the SITL model


def engage(sitl, rc, feed):
    feed.start()
    time.sleep(0.6)
    rc.set(8, RC_HIGH)  # AUX5 -> channel index 8
    wait_for("FOLLOW_ME mode active", lambda: BOX_FOLLOWME in sitl.modes(), timeout=15)


def settle(t, engage_t, secs):
    return t >= engage_t + secs


def score_station(samples, station_fn, t0, window):
    """Station-keeping error vs analytic desired position station_fn(t)->(e,n)."""
    errs = [math.hypot(e - de, n - dn)
            for (t, e, n, u, ve, vn) in samples
            if t0 <= t and (window is None or t <= t0 + window)
            for (de, dn) in [station_fn(t)]]
    if not errs:
        return None
    n = len(errs)
    rms = math.sqrt(sum(x * x for x in errs) / n)
    return {"n": n, "rms_m": round(rms, 2), "max_m": round(max(errs), 2),
            "mean_m": round(sum(errs) / n, 2), "final_m": round(errs[-1], 2)}


def max_speed(samples, t0, window=None):
    vels = [math.hypot(ve, vn) for (t, e, n, u, ve, vn) in samples
            if t >= t0 and (window is None or t <= t0 + window)]
    return round(max(vels), 2) if vels else None


def state_is(sitl, names):
    st = follow_state(sitl)
    return st and FOLLOW_STATE_NAMES.get(st["state"]) in names


def state_wait(sitl, names, timeout=6.0):
    return wait_for(f"follow state in {names}", lambda: state_is(sitl, names),
                    timeout=timeout, interval=0.2)


# --- scenarios ---------------------------------------------------------------

def _straight_gen(speed, n0, start_t, heading_valid=True):
    def gen(t):
        north = n0 + speed * max(0.0, t - start_t)
        return (0.0, north, None, 0.0, speed, 0.0, 0.0, True)   # alt patched by caller
    return gen


def sc_straight(sitl, rc, fdm, tel):
    boot_follow(sitl, rc, fdm)
    alt = HOME_ALT_M + fdm.model.pos[2]
    speed, n0 = 3.0, 20.0

    def gen(t):
        north = n0 + speed * t
        return (0.0, north, alt, 0.0, speed, 0.0, 0.0, True)

    feed = TargetFeed(sitl, fdm, gen, interval=0.1)
    engage(sitl, rc, feed)
    engage_t = time.monotonic() - fdm.t0
    time.sleep(35)
    feed.shutdown()

    st = follow_state(sitl)
    assert FOLLOW_STATE_NAMES.get(st["state"]) == "ACTIVE", \
        f"expected ACTIVE, got {FOLLOW_STATE_NAMES.get(st['state'])} avail={AVAIL_NAMES.get(st['availability'])}"
    assert st["confidence"] >= 90, f"low confidence after 35 s: {st['confidence']}"

    def station(t):   # 5 m behind a northbound target
        return (0.0, n0 + speed * t - 5.0)

    # Engagement transient (catch-up from hover to station) takes ~15 s at the
    # 8 m/s cap; score the steady-state window only. Expected steady-state lag
    # is v/Kp ~= target speed metres (positionNav POS_TO_VEL_KP = 1.0; P-loop
    # droop, same as AUTOPILOT missions — no feedforward in the primitive).
    m = score_station(tel.samples, station, engage_t + 18.0, 15.0)
    ms = max_speed(tel.samples, engage_t + 8.0, 25.0)
    log(f"tracking: {m} max_speed {ms} m/s")
    assert m and ms is not None, "no telemetry samples"
    assert m["rms_m"] < 4.5, f"RMS station error {m['rms_m']} m"
    assert ms < 9.5, "overspeed"
    return {"tracking": m, "max_speed_mps": ms, "fc": st}


def _circular(speed, radius, alt):
    omega = speed / radius

    def gen(t):
        a = omega * t
        e, n = radius * math.sin(a), radius * (1 - math.cos(a))
        return (e, n, alt, speed * math.cos(a), speed * math.sin(a), 0.0,
                math.degrees(a) % 360.0, True)
    return gen


def sc_circle(sitl, rc, fdm, tel):
    boot_follow(sitl, rc, fdm)
    alt = HOME_ALT_M + fdm.model.pos[2]
    feed = TargetFeed(sitl, fdm, _circular(3.3, 20.0, alt), interval=0.1, heading_valid=False)
    engage(sitl, rc, feed)
    engage_t = time.monotonic() - fdm.t0
    time.sleep(40)
    feed.shutdown()
    st = follow_state(sitl)
    assert FOLLOW_STATE_NAMES.get(st["state"]) == "ACTIVE", "not ACTIVE on circle"

    speed, radius = 3.3, 20.0
    omega = speed / radius

    def station(t):
        a = omega * t
        tx, ty = radius * math.sin(a), radius * (1 - math.cos(a))
        # 5 m behind along the (unit) velocity
        vx, vy = math.cos(a), math.sin(a)
        return (tx - 5.0 * vx, ty - 5.0 * vy)

    m = score_station(tel.samples, station, engage_t + 18.0, 20.0)
    ms = max_speed(tel.samples, engage_t + 10.0, 25.0)
    log(f"circle: {m} max_speed {ms}")
    assert m and ms is not None, "no telemetry samples"
    assert m["rms_m"] < 6.5, f"circle RMS {m}"
    assert ms < 9.5, "overspeed"
    return {"tracking": m, "max_speed_mps": ms, "fc": st}


def sc_stopstart(sitl, rc, fdm, tel):
    boot_follow(sitl, rc, fdm)
    alt = HOME_ALT_M + fdm.model.pos[2]
    speed = 3.0

    def gen(t):
        phase = t % 12.0
        moving = phase < 6.0
        n_ = speed * (t - 6.0 * math.floor(t / 12.0) - max(0.0, phase - 6.0) * 0)  # advance only while moving
        # integral of moving time:
        cycles, rem = divmod(t, 12.0)
        moved = cycles * 6.0 + min(rem, 6.0)
        return (0.0, 20.0 + speed * moved, alt, 0.0, speed if moving else 0.0, 0.0, 0.0, True)

    feed = TargetFeed(sitl, fdm, gen, interval=0.1, heading_valid=False)
    engage(sitl, rc, feed)
    engage_t = time.monotonic() - fdm.t0
    time.sleep(40)
    feed.shutdown()
    st = follow_state(sitl)
    assert FOLLOW_STATE_NAMES.get(st["state"]) == "ACTIVE", "not ACTIVE on stop/start"

    def moved_dist(t):
        cycles, rem = divmod(t, 12.0)
        return speed * (cycles * 6.0 + min(rem, 6.0))

    def station(t):
        return (0.0, 20.0 + moved_dist(t) - 5.0)

    m = score_station(tel.samples, station, engage_t + 18.0, 20.0)
    ms = max_speed(tel.samples, engage_t + 10.0, 28.0)
    log(f"stopstart: {m} max_speed {ms}")
    assert m and m["rms_m"] < 5.5, f"stopstart RMS {m}"
    return {"tracking": m, "max_speed_mps": ms, "fc": st}


def _packetloss_common(sitl, rc, fdm, tel, every=7):
    boot_follow(sitl, rc, fdm)
    alt = HOME_ALT_M + fdm.model.pos[2]
    speed = 3.0
    gen = lambda t: (0.0, 20.0 + speed * t, alt, 0.0, speed, 0.0, 0.0, True)
    feed = TargetFeed(sitl, fdm, gen, interval=0.1,
                      packet_filter=lambda n: (n % every) != (every - 1))
    engage(sitl, rc, feed)
    engage_t = time.monotonic() - fdm.t0
    time.sleep(30)
    feed.shutdown()
    st = follow_state(sitl)
    assert FOLLOW_STATE_NAMES.get(st["state"]) == "ACTIVE", "lost follow under packet loss"

    def station(t):
        return (0.0, 20.0 + speed * t - 5.0)

    # steady-state window only (see sc_straight comment on the transient)
    m = score_station(tel.samples, station, engage_t + 18.0, 12.0)
    ms = max_speed(tel.samples, engage_t + 8.0, 20.0)
    log(f"packetloss: {m} max_speed {ms} (dropped {feed.filtered} at FC link)")
    assert m and m["rms_m"] < 4.0, f"packetloss RMS {m}"
    return {"tracking": m, "max_speed_mps": ms, "fc": st, "filtered": feed.filtered}


def sc_packetloss(sitl, rc, fdm, tel):
    return _packetloss_common(sitl, rc, fdm, tel, every=7)


def sc_latency(sitl, rc, fdm, tel):
    boot_follow(sitl, rc, fdm)
    alt = HOME_ALT_M + fdm.model.pos[2]
    speed = 3.0
    gen = lambda t: (0.0, 20.0 + speed * t, alt, 0.0, speed, 0.0, 0.0, True)
    feed = TargetFeed(sitl, fdm, gen, interval=0.1, delay_s=0.5)
    engage(sitl, rc, feed)
    engage_t = time.monotonic() - fdm.t0
    time.sleep(30)
    feed.shutdown()
    st = follow_state(sitl)
    assert FOLLOW_STATE_NAMES.get(st["state"]) == "ACTIVE", "not ACTIVE under 500 ms latency"
    assert st["age_ms"] <= 1000, f"obs age {st['age_ms']} ms exceeds soft timeout"

    # Steady-state station lags by (latency + loop response): measure bounded
    # station keeping relative to the DELAYED target, not the live one.
    def station(t):
        return (0.0, 20.0 + speed * (t - 0.5) - 5.0)

    m = score_station(tel.samples, station, engage_t + 18.0, 12.0)
    ms = max_speed(tel.samples, engage_t + 8.0, 20.0)
    log(f"latency: {m} max_speed {ms} fc_age {st['age_ms']} ms")
    assert m and m["rms_m"] < 4.0, f"latency RMS {m}"
    return {"tracking": m, "max_speed_mps": ms, "fc": st}


def sc_out_of_order(sitl, rc, fdm, tel):
    boot_follow(sitl, rc, fdm)
    alt = HOME_ALT_M + fdm.model.pos[2]
    speed = 3.0
    gen = lambda t: (0.0, 20.0 + speed * t, alt, 0.0, speed, 0.0, 0.0, True)
    feed = TargetFeed(sitl, fdm, gen, interval=0.14, swap=True)   # pairs swapped
    engage(sitl, rc, feed)
    engage_t = time.monotonic() - fdm.t0
    time.sleep(30)
    feed.shutdown()
    st = follow_state(sitl)
    assert FOLLOW_STATE_NAMES.get(st["state"]) == "ACTIVE", "not ACTIVE with swapped pairs"
    # Roughly half the packets are stale-by-seq and must be rejected
    ts_rejects_ok = st["drops"] >= feed.sent // 4
    log(f"out_of_order: fc drops {st['drops']} of {feed.sent} sent")
    assert ts_rejects_ok, f"stale packets not rejected (drops={st['drops']})"
    assert st["confidence"] >= 60, "confidence collapsed under reordering"
    return {"fc": st, "sent": feed.sent}


def _glitch_common(sitl, rc, fdm, tel, glitch_after, glitch_dur):
    boot_follow(sitl, rc, fdm)
    alt = HOME_ALT_M + fdm.model.pos[2]
    speed = 3.0

    engage_t = {"t": None}

    def gen(t):
        if engage_t["t"] is not None and \
           glitch_after <= t - engage_t["t"] < glitch_after + glitch_dur:
            return (0.0, 20.0 + speed * t + 300.0, alt, 0.0, speed, 0.0, 0.0, True)  # teleport
        return (0.0, 20.0 + speed * t, alt, 0.0, speed, 0.0, 0.0, True)

    feed = TargetFeed(sitl, fdm, gen, interval=0.1)
    engage(sitl, rc, feed)
    engage_t["t"] = time.monotonic() - fdm.t0
    time.sleep(glitch_after - 1.0)
    drops_before = follow_state(sitl)["drops"]
    time.sleep(3.0)
    st = follow_state(sitl)
    # keep flying post-glitch so recovery samples exist for scoring
    time.sleep(glitch_dur + 12.0)
    feed.shutdown()

    def station(t):
        return (0.0, 20.0 + speed * t - 5.0)

    glitch_t = engage_t["t"] + glitch_after
    ms = max_speed(tel.samples, glitch_t - 1.0, glitch_dur + 3.0)
    m = score_station(tel.samples, station, glitch_t + glitch_dur + 2.0, 10.0)
    log(f"glitch(dur={glitch_dur}): drops {drops_before}->{st['drops']}, "
        f"state {FOLLOW_STATE_NAMES.get(st['state'])} conf {st['confidence']}, "
        f"max_speed {ms}, post RMS {m}")
    assert st["drops"] > drops_before, "glitch packets were not rejected"
    assert ms is not None and ms < 9.6, f"violent response to GPS glitch: {ms} m/s"
    return {"fc": st, "max_speed_mps": ms, "post_tracking": m}


def sc_gps_glitch(sitl, rc, fdm, tel):
    return _glitch_common(sitl, rc, fdm, tel, glitch_after=8.0, glitch_dur=0.12)


def sc_glitch_burst(sitl, rc, fdm, tel):
    return _glitch_common(sitl, rc, fdm, tel, glitch_after=8.0, glitch_dur=2.0)


def sc_target_loss(sitl, rc, fdm, tel):
    boot_follow(sitl, rc, fdm)
    alt = HOME_ALT_M + fdm.model.pos[2]
    speed = 3.0
    gen = lambda t: (0.0, 20.0 + speed * t, alt, 0.0, speed, 0.0, 0.0, True)
    feed = TargetFeed(sitl, fdm, gen, interval=0.1)

    # explicit invalidation after 15 s: wrap the gen via a mutable flag
    invalidate = {"on": False}
    base_gen = gen

    def gen2(t):
        if invalidate["on"]:
            e, n, a, vE, vN, vU, h, _ = base_gen(t)
            return (e, n, a, vE, vN, vU, h, False)   # valid=0 -> explicit invalid
        return base_gen(t)

    feed.gen = gen2   # type: ignore[assignment]
    engage(sitl, rc, feed)
    engage_t = time.monotonic() - fdm.t0
    time.sleep(15)
    invalidate["on"] = True
    # soft timeout 1 s: TARGET_LOST must arrive within ~3 s
    state_wait(sitl, ("TARGET_LOST",), timeout=5.0)
    # recovery: valid packets resume -> auto re-acquire -> ACTIVE again
    invalidate["on"] = False
    state_wait(sitl, ("ACTIVE",), timeout=10.0)
    feed.shutdown()
    return {"recovery": True, "fc": follow_state(sitl)}


def sc_drone_gps_loss(sitl, rc, fdm, tel):
    boot_follow(sitl, rc, fdm)
    alt = HOME_ALT_M + fdm.model.pos[2]
    speed = 3.0
    gen = lambda t: (0.0, 20.0 + speed * t, alt, 0.0, speed, 0.0, 0.0, True)
    feed = TargetFeed(sitl, fdm, gen, interval=0.1)
    engage(sitl, rc, feed)
    time.sleep(15)

    fdm.gps_valid = False
    # The estimator goes invalid (and RX/GPS failsafe follows); Follow-Me must
    # stop navigating: mode bit off within a few seconds.
    wait_for("FOLLOW_ME mode off after drone GPS loss",
             lambda: BOX_FOLLOWME not in sitl.modes(), timeout=8.0)
    fdm.gps_valid = True
    feed.shutdown()
    return {"fc": follow_state(sitl)}


SCENARIOS = {
    "follow_straight": sc_straight,
    "follow_circle": sc_circle,
    "follow_stopstart": sc_stopstart,
    "follow_packetloss": sc_packetloss,
    "follow_latency": sc_latency,
    "follow_out_of_order": sc_out_of_order,
    "follow_gps_glitch": sc_gps_glitch,
    "follow_glitch_burst": sc_glitch_burst,
    "follow_target_loss": sc_target_loss,
    "follow_drone_gps_loss": sc_drone_gps_loss,
}


def run_scenario(name, binary, workdir):
    scenario_dir = os.path.join(workdir, name)
    shutil.rmtree(scenario_dir, ignore_errors=True)
    os.makedirs(scenario_dir)

    log(f"=== scenario: {name}")
    sitl = Sitl(binary, scenario_dir)
    sitl.provision(follow_config_extra())
    rc = RcFeed()
    tel = TelemetryLogger()
    tel.start()
    result = {"scenario": name, "pass": False}
    motors = None
    fdm = None
    try:
        sitl.start()
        poller = StatusPoller(sitl)
        motors = MotorFeed()
        fdm = FdmFeed(motors, status=poller)
        poller.fdm = fdm
        poller.start()
        motors.start()
        metrics = SCENARIOS[name](sitl, rc, fdm, tel)
        result.update({"pass": True, "metrics": metrics})
        log(f"=== PASS: {name}")
    except (AssertionError, RuntimeError, TimeoutError, OSError) as exc:
        result["error"] = str(exc)
        log(f"=== FAIL: {name}: {exc}")
    finally:
        for th in (rc, fdm, motors, tel):
            try:
                th.shutdown()
            except Exception:
                pass
        sitl.stop()
        time.sleep(1.0)
    return result


def main():
    ap = argparse.ArgumentParser(description="Follow-Me SITL benchmark")
    ap.add_argument("--binary", required=True)
    ap.add_argument("--scenario", default="follow_straight",
                    choices=["all"] + list(SCENARIOS))
    ap.add_argument("--workdir", default="/tmp/followme_bench")
    ap.add_argument("--out", default="", help="write JSON results to this file")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    if args.verbose:
        import sitl_harness
        sitl_harness.VERBOSE = True

    os.makedirs(args.workdir, exist_ok=True)
    names = list(SCENARIOS) if args.scenario == "all" else [args.scenario]
    results = [run_scenario(nm, args.binary, args.workdir) for nm in names]

    log("--- summary")
    for r in results:
        log(f"{'PASS' if r['pass'] else 'FAIL'}  {r['scenario']}")
    if args.out:
        with open(args.out, "w") as f:
            json.dump(results, f, indent=2)
    sys.exit(0 if all(r["pass"] for r in results) else 1)


if __name__ == "__main__":
    main()
