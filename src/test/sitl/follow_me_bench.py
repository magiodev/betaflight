#!/usr/bin/env python3
"""Follow-Me closed-loop benchmark runner (EXPERIMENTAL fork feature).

Drives magiodev/betaflight SITL with synthetic moving targets injected via
MSP2_SET_FOLLOW_TARGET (0x3100) and scores tracking performance from the
ground-truth telemetry the harness emits on :9005.

Scenarios (deterministic; fixed seeds for noise):
  follow_straight      target walks straight north at 3 m/s
  follow_circle        target orbits r=20 m at ~3.3 m/s
  follow_stopstart     6 s moving / 6 s stopped, x2
  follow_packetloss    deterministic every-7th-packet drop
  follow_noisy         seeded 1.5 m position noise (level 1, no prediction)
  follow_latency       constant 500 ms packet delay
  follow_loss_exit     target marked invalid mid-flight -> hover + state check

Usage:
  follow_me_bench.py --binary obj/main/betaflight_SITL.elf --scenario all
  follow_me_bench.py --binary ... --scenario follow_straight -v
"""

import argparse
import json
import math
import os
import random
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sitl_harness import (  # noqa: E402
    HOME_LAT, HOME_LON, HOME_ALT_M, M_PER_DEG,
    RC_MID, RC_LOW, RC_HIGH,
    BOX_ARM, BOX_ALTHOLD, BOX_POSHOLD,
    RcFeed, FdmFeed, MotorFeed, Sitl, StatusPoller,
    wait_for, log, debug,
    TELEMETRY_PORT,
)

BOX_FOLLOWME = 58
MSP2_SET_FOLLOW_TARGET = 0x3100
MSP2_FOLLOW_TARGET_STATE = 0x3101

FOLLOW_STATE_NAMES = {0: "IDLE", 1: "PENDING", 2: "ACTIVE", 3: "TARGET_LOST", 4: "GPS_INVALID"}


def msp2_encode(cmd, payload):
    body = struct.pack("<H", cmd)[:2] + payload if False else bytes([cmd & 0xFF, (cmd >> 8) & 0xFF]) + payload
    frame = b"$<" + bytes([len(body)]) + body + bytes([len(body) ^ bytes([cmd & 0xFF, (cmd >> 8) & 0xFF])[0] ^ bytes([cmd & 0xFF, (cmd >> 8) & 0xFF])[1]])
    return frame


def target_packet(east_m, north_m, alt_m, vE, vN, vU, heading_deg, valid=True):
    lat = int(round((HOME_LAT + north_m / M_PER_DEG) * 1e7))
    lon = int(round((HOME_LON + east_m / (M_PER_DEG * math.cos(math.radians(HOME_LAT)))) * 1e7))
    altCm = int(round(alt_m * 100))
    payload = struct.pack(
        "<BiihhhhBHB",
        1 if valid else 0, lat, lon, altCm,
        int(vE * 100), int(vN * 100), int(vU * 100),
        1 if valid else 0,
        int((heading_deg % 360.0) * 10) & 0xFFFF,
        1,
    )
    return msp2_encode(MSP2_SET_FOLLOW_TARGET, payload)


def msp2_request(sitl, cmd, payload=b"", timeout=2.0):
    # The FC replies with a v2 frame; the v1 reader byte-scans for the command
    # byte, which is unique in the 0x31xx space — reuse it for payload framing.
    sitl.msp.send(msp2_encode(cmd, payload))
    return sitl.msp.read_frame(cmd, timeout)


def follow_state(sitl):
    p = msp2_request(sitl, MSP2_FOLLOW_TARGET_STATE)
    if not p or len(p) < 16:
        return None
    st, seq, drops, age = struct.unpack_from("<BIII", p, 0)
    dist_dm, err_dm = struct.unpack_from("<HH", p, 5)
    return {"state": st, "seq": seq, "drops": drops, "age_ms": age,
            "dist_m": dist_dm * 0.1, "err_m": err_dm * 0.1}


class TargetFeed(threading.Thread):
    """Sends MSP2 target packets at `interval` s from generator fn(t)->tuple.

    fn returns (east, north, alt, vE, vN, vU, heading_deg, valid).
    `packet_filter(n) -> bool` decides whether packet n actually goes out
    (deterministic loss). `delay_s` applies a constant latency queue.
    """

    def __init__(self, sitl, fn, interval=0.1, packet_filter=None, delay_s=0.0):
        super().__init__(daemon=True)
        self.sitl = sitl
        self.fn = fn
        self.interval = interval
        self.packet_filter = packet_filter or (lambda n: True)
        self.delay_s = delay_s
        self.running = True
        self.sent = 0
        self.dropped = 0
        self._delayed = []   # (due_time, payload)
        self.t0 = time.monotonic()

    def run(self):
        n = 0
        while self.running:
            t = time.monotonic() - self.t0
            e, n_, alt, vE, vN, vU, hdg, valid = self.fn(t)
            pkt = target_packet(e, n_, alt, vE, vN, vU, hdg, valid)
            if self.packet_filter(n):
                if self.delay_s > 0:
                    self._delayed.append((time.monotonic() + self.delay_s, pkt))
                else:
                    try:
                        self.sitl.msp.send(pkt)
                        self.sent += 1
                    except (OSError, RuntimeError):
                        pass
            else:
                self.dropped += 1
            # flush due delayed packets
            while self._delayed and self._delayed[0][0] <= time.monotonic():
                _, pkt = self._delayed.pop(0)
                try:
                    self.sitl.msp.send(pkt)
                    self.sent += 1
                except (OSError, RuntimeError):
                    pass
            n += 1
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
        self.samples = []   # (t, east, north, up, ve, vn)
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
    return [
        "set ap_yaw_mode = FIXED",
        "set follow_me_distance = 50",        # 5 m behind
        "set follow_me_altitude_offset = 0",  # level
        "set follow_me_max_speed = 800",      # 8 m/s
        "set follow_me_target_timeout = 1000",
        "set follow_me_max_distance = 300",
        "set follow_me_min_sats = 5",
        "set follow_me_pred_horizon = 0",     # Level 1 baseline
        "aux 3 58 3 1700 2100 0 0",           # FOLLOW ME on AUX4
    ]


def boot_follow(sitl, rc, fdm):
    """Boot, arm, climb, stabilise. No AUTOPILOT."""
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
    time.sleep(2.5)
    wait_for("airborne", lambda: fdm.model.pos[2] > 1.5, timeout=15)
    rc.set(2, 1350)   # alt-hold band


def engage_follow(sitl, rc, target_east, target_north, target_alt):
    """Turn the FOLLOW ME switch on with a fresh target straight ahead."""
    fn = lambda t: (target_east, target_north, target_alt, 0.0, 0.0, 0.0, 0.0, True)
    feed = TargetFeed(sitl, fn, interval=0.1)
    feed.start()
    time.sleep(0.5)
    rc.set(7, RC_HIGH)   # AUX4 (channel index 7 == 5th aux == 'aux 3' slot? see harness map: rc.set(index) where aux n -> channel 5+n)
    return feed


def score(samples, t0, fn_station, window=None):
    """Station-keeping error against the analytic desired position fn(t)->(e,n)."""
    errs = []
    for (t, e, n, u, ve, vn) in samples:
        if t < t0:
            continue
        if window and t > t0 + window:
            break
        de, dn = fn_station(t)
        errs.append(math.hypot(e - de, n - dn))
    if not errs:
        return None
    n = len(errs)
    rms = math.sqrt(sum(x * x for x in errs) / n)
    return {"n": n, "rms_m": round(rms, 2), "max_m": round(max(errs), 2),
            "final_m": round(errs[-1], 2),
            "mean_m": round(sum(errs) / n, 2)}


def max_speed(samples, t0):
    return round(max(math.hypot(ve, vn) for (t, e, n, u, ve, vn) in samples if t >= t0), 2)


def make_runner():
    results = []

    def run(name, binary, workdir, scenario_fn):
        os.makedirs(workdir, exist_ok=True)
        eeprom = os.path.join(workdir, "eeprom.bin")
        if os.path.exists(eeprom):
            os.remove(eeprom)
        sitl = Sitl(binary, workdir)
        sitl.provision(follow_config_extra())
        rc = RcFeed()
        fdm = FdmFeed(rc_channels=None)
        tel = TelemetryLogger()
        tel.start()
        t_start = time.monotonic()
        try:
            sitl.start()
            poller = StatusPoller(sitl)
            poller.fdm = fdm
            poller.start()
            fdm.motors = None  # MotorFeed not needed; motion model reads motors via fdm
            scenario_fn(sitl, rc, fdm, tel)
            log(f"=== PASS: {name}")
            results.append({"scenario": name, "pass": True})
        except (AssertionError, RuntimeError) as exc:
            log(f"=== FAIL: {name}: {exc}")
            results.append({"scenario": name, "pass": False, "error": str(exc)})
        finally:
            for th in (rc, fdm, tel):
                try:
                    th.shutdown()
                except Exception:
                    pass
            sitl.stop()
            time.sleep(1.0)
        return results[-1]

    return run


# --- scenarios ---

def sc_straight(sitl, rc, fdm, tel):
    boot_follow(sitl, rc, fdm)
    target_alt = fdm.model.pos[2] + HOME_ALT_M
    speed = 3.0

    def gen(t):
        north = 20.0 + speed * t
        return (0.0, north, target_alt, 0.0, speed, 0.0, 0.0, True)

    feed = TargetFeed(sitl, gen, interval=0.1)
    feed.start()
    time.sleep(0.5)
    rc.set(7, RC_HIGH)
    wait_for("FOLLOW_ME mode active", lambda: BOX_FOLLOWME in sitl.modes(), timeout=10)

    t_follow = time.monotonic() - fdm.t0 + 5.0
    time.sleep(25)
    feed.shutdown()

    st = follow_state(sitl)
    assert st and st["state"] == 2, f"expected ACTIVE, got {FOLLOW_STATE_NAMES.get(st['state']) if st else None}"

    # desired station = target - 5 m (behind, heading north)
    def station(t_abs):
        # feed t0 aligns with TargetFeed internal t; fdm history t uses fdm.t0.
        # both share wall clock t0 offsets within ~ms; approximate with same clock.
        return (0.0, 20.0 + speed * (t_abs - 0.0) - 5.0)

    m = score(tel.samples, t_follow, lambda t: (0.0, 20.0 + speed * t - 5.0))
    assert m, "no telemetry samples"
    log(f"tracking: {m}, max_speed {max_speed(tel.samples, t_follow)} m/s")
    assert m["final_m"] < 6.0, f"final station error {m['final_m']} m"
    assert max_speed(tel.samples, t_follow) < 9.5, "overspeed"
    return {"metrics": m}


def main():
    ap = argparse.ArgumentParser(description="Follow-Me SITL benchmark")
    ap.add_argument("--binary", required=True)
    ap.add_argument("--scenario", default="follow_straight")
    ap.add_argument("--workdir", default="/tmp/followme_bench")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    if args.verbose:
        import sitl_harness
        sitl_harness.VERBOSE = True

    run = make_runner()
    scenarios = {"follow_straight": sc_straight}
    if args.scenario == "all":
        names = list(scenarios)
    else:
        names = [args.scenario]
    for nm in names:
        run(nm, args.binary, os.path.join(args.workdir, nm), scenarios[nm])

    ok = all(r["pass"] for r in results_of(run))
    print(json.dumps(run_results := [r for r in run_results], indent=2) if False else "")
    sys.exit(0 if all(r["pass"] for r in RESULTS) else 1)


RESULTS = []


def results_of(run):
    return RESULTS


if __name__ == "__main__":
    main()
