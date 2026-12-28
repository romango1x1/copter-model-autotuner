#!/usr/bin/env python3
"""
Model-based PID autotuner for ArduCopter over MAVLink.

How it works:
  1. The vehicle flies a short maneuver.
  2. A model of each axis (torque, lag, noise) is fitted to the record.
  3. Thousands of candidates are tried on the model, not in the air.
  4. The best one is flown and kept only if it is better than the old gains.

Start here (the simulator is running):
    python3 autotune.py --setup      prepare the vehicle
    python3 autotune.py --demo       show the whole tuning
    python3 autotune.py --help       all options

Tested in the simulator only, not on a real vehicle.
Real vehicle, Raspberry Pi, payload and log analysis: see docs/documentation.en.pdf
"""
import argparse
import csv
import glob
import json
import math
import os
import platform
import socket
import struct
import sys
import threading
import time
import zlib
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from pymavlink import mavutil
from pymavlink.quaternion import QuaternionBase

try:
    import numba
    from scipy import signal
    from scipy.optimize import differential_evolution, least_squares
except ImportError:
    print("[X] Missing libraries:  pip install numba scipy --break-system-packages")
    sys.exit(1)

# ---------------- SETTINGS ----------------
TARGET_ALT = 15.0        # m, altitude of the tests
MIN_ALT = 5.0            # m, below this the test is aborted
CMD_HZ = 50              # Hz, ATTITUDE telemetry rate
ABORT_DEG = 45.0         # roll/pitch angle that aborts a test

NOISE_LEVELS = {
    "off":    {"SIM_GYR1_RND": 0,  "SIM_GYR2_RND": 0,  "SIM_WIND_SPD": 0, "SIM_WIND_TURB": 0},
    "medium": {"SIM_GYR1_RND": 20, "SIM_GYR2_RND": 20, "SIM_WIND_SPD": 3, "SIM_WIND_TURB": 1.5},
    "high":   {"SIM_GYR1_RND": 40, "SIM_GYR2_RND": 40, "SIM_WIND_SPD": 6, "SIM_WIND_TURB": 3},
}
OS_WEIGHT = 2.0          # weight of overshoot in the step error (track); for the yaw search see AXES["yaw"]["os_w"]

# Axis settings.  step/hold/back: angle step; P…ACC: search bounds (the model refines the upper ACC bound).
AXES = {
    "roll": {"code": "RLL", "acc": "R", "angle": "roll", "rate": "rollspeed",
             "step": 15.0, "hold": 1.0, "back": 1.5, "tune_d": True,
             "P": (0.03, 0.50), "I_RATIO": (0.3, 10.0), "D": (0.0002, 0.02), "ANG_P": (3.0, 45.0), "ACC": (300.0, 30000.0)},
    "pitch": {"code": "PIT", "acc": "P", "angle": "pitch", "rate": "pitchspeed",
              "step": 15.0, "hold": 1.0, "back": 1.5, "tune_d": True,
              "P": (0.03, 0.50), "I_RATIO": (0.3, 10.0), "D": (0.0002, 0.02), "ANG_P": (3.0, 45.0), "ACC": (300.0, 30000.0)},
    "yaw": {"code": "YAW", "acc": "Y", "angle": "yaw", "rate": "yawspeed",
            "step": 30.0, "hold": 2.5, "back": 2.5, "tune_d": False, "os_w": 4.0,
            "P": (0.05, 2.5), "I_RATIO": (0.03, 5.0), "ANG_P": (1.0, 20.0), "ACC": (60.0, 5000.0)},
}

MSG_ATTITUDE = 30
MSG_LOCAL_POS = 32
MSG_GLOBAL_POS = 33
MSG_SERVO_OUTPUT = 36
NAN = float("nan")


# ---------------- AUTOPILOT TIME ----------------
# All pauses and timeouts follow the autopilot time (time_boot_ms), not the computer
# clock. That is why SITL can run with --speedup N: a test takes the same number of
# "flight seconds" but N times less real time. On a real vehicle the autopilot time
# runs like the real one, so nothing changes.
class SimClock:
    def __init__(self):
        self.mav = None
        self.offset = None   # offset from time_boot_ms to the script's scale
        self.sim = 0.0       # latest autopilot time (s) on the script's scale
        self.wall_last = 0.0
        self.returned = 0.0  # now() never goes back

    def attach(self, mav):
        self.mav = mav
        orig = mav.post_message

        def post(msg):
            self.feed(msg)
            return orig(msg)
        mav.post_message = post

    def feed(self, msg):
        ms = getattr(msg, "time_boot_ms", None)
        if ms is None or msg.get_srcSystem() != getattr(self.mav, "target_system", msg.get_srcSystem()):
            return
        t = ms / 1000.0
        if self.offset is None:              # first message: continue the current scale
            self.offset = max(self.returned, time.monotonic()) - t
        v = t + self.offset
        if v < self.sim - 0.5:               # the autopilot rebooted, time_boot_ms was reset
            self.offset += self.sim - v
            v = self.sim
        self.sim = max(self.sim, v)
        self.wall_last = time.monotonic()

    def now(self):
        if self.offset is None:
            t = time.monotonic()
        else:
            # with no messages for > 1 s (reboot, lost link) time follows the
            # computer clock, so that timeouts still work
            gap = time.monotonic() - self.wall_last
            t = self.sim + max(0.0, gap - 1.0)
        self.returned = max(self.returned, t)
        return self.returned


CLOCK = SimClock()


def now():
    """Current autopilot time, s (monotonic)."""
    return CLOCK.now()


def sim_sleep(seconds):
    """Pause in autopilot seconds; messages are read all the time (the buffer does not go stale)."""
    if CLOCK.mav is None:
        time.sleep(seconds)
        return
    end = now() + seconds
    while now() < end:
        CLOCK.mav.recv_match(blocking=True, timeout=0.05)


def measure_speedup(mav, seconds=3.0):
    """How many autopilot seconds pass per real second (1.0 on a real vehicle)."""
    t_sim0, t_wall0 = now(), time.monotonic()
    sim_sleep(seconds)
    return (now() - t_sim0) / max(1e-6, time.monotonic() - t_wall0)


# ---------------- MAVLINK HELPERS ----------------
def find_vehicle():
    """Address of the simulator (port 5762 here or on Windows when we are in WSL) or of the only serial port."""
    hosts = ["127.0.0.1"]
    if "microsoft" in platform.release().lower():
        with open("/proc/net/route") as f:
            hosts += [socket.inet_ntoa(struct.pack("<L", int(r.split()[2], 16))) for r in f if r.split()[1] == "00000000"]
    for h in hosts:
        try:
            socket.create_connection((h, 5762), 1).close()
            time.sleep(1)      # SITL has to notice that the probe connection was closed
            return f"tcp:{h}:5762"
        except OSError:
            pass
    ports = [p.device for p in mavutil.auto_detect_serial(
        preferred_list=["*FTDI*", "*3D_Robotics*", "*USB_to_UART*", "*CP210*", "*PX4*", "*FMU*", "*ArduPilot*", "*Pixhawk*", "*CubePilot*"])
             if not p.device.startswith("/dev/ttyS")]      # built-in Linux ports always exist, even without a vehicle
    if len(ports) == 1:
        return ports[0]
    raise SystemExit("[X] No vehicle found: the simulator is not running, port 5762 is closed, there are no serial ports." if not ports else
                     "[X] Several ports, choose yours: " + "  or  ".join(f"--connect {p}" for p in ports))


def connect(addr, hz=CMD_HZ, baud=57600):
    print(f"Connecting to {addr} ...")
    mav = mavutil.mavlink_connection(addr, source_system=254, baud=baud)
    # wait for a heartbeat from the autopilot itself, not from another ground station
    while True:
        hb = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=10)
        if hb is None:
            raise RuntimeError("No HEARTBEAT for 10 s: check the address/port.")
        if hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            mav.target_system = hb.get_srcSystem()
            mav.target_component = hb.get_srcComponent()
            break
    print(f"[OK] Autopilot: system {mav.target_system}")
    CLOCK.attach(mav)
    for msg_id, hz in ((MSG_ATTITUDE, hz), (MSG_SERVO_OUTPUT, hz),
                      (MSG_LOCAL_POS, min(hz, 10)), (MSG_GLOBAL_POS, min(hz, 10)),
                      (74, 5)):  # 74 = VFR_HUD (throttle)
        mav.mav.command_long_send(
            mav.target_system, mav.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)
    k = measure_speedup(mav, 2.0)
    if k > 1.3:
        print(f"SITL speed ≈ ×{k:.1f}: all tests follow the autopilot time")
    if k > 6.0:
        print("   ! above ×6 the scores shift slightly (≈ +1% at ×10) and get noisier; ×5 is recommended")
    return mav


def drain(mav):
    while mav.recv_match(blocking=False) is not None:
        pass


def wait_msg(mav, mtype, timeout=5.0):
    msg = mav.recv_match(type=mtype, blocking=True, timeout=timeout)
    if msg is None:
        raise RuntimeError(f"No {mtype} within {timeout} s")
    return msg


def set_mode(mav, name, timeout=8.0, rc=False):
    """rc: hold the sticks centred with RC override (needed for LOITER and AUTOTUNE)."""
    mode_id = mav.mode_mapping()[name]
    t0 = now()
    while now() - t0 < timeout:
        if rc:
            rc_center(mav)
        mav.set_mode(mode_id)
        hb = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=0.3)
        if hb and hb.get_srcSystem() == mav.target_system and hb.custom_mode == mode_id:
            return
    raise RuntimeError(f"Could not switch to {name}")


def read_param(mav, name, retries=3):
    for _ in range(retries):
        mav.mav.param_request_read_send(mav.target_system, mav.target_component,
                                        name.encode(), -1)
        t0 = now()
        while now() - t0 < 2.0:
            m = mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if m and m.param_id.rstrip("\x00") == name:
                return float(m.param_value)
    raise RuntimeError(f"Could not read {name}")


def write_param(mav, name, value, retries=3):
    for _ in range(retries):
        mav.mav.param_set_send(mav.target_system, mav.target_component, name.encode(),
                               float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        t0 = now()
        while now() - t0 < 2.0:
            m = mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if m and m.param_id.rstrip("\x00") == name:
                if abs(m.param_value - value) <= 1e-4 + 1e-3 * abs(value):
                    return
    raise RuntimeError(f"Write not confirmed: {name}={value}")


def rel_alt(mav):
    return wait_msg(mav, "GLOBAL_POSITION_INT").relative_alt / 1000.0


# ---------------- FLIGHT ----------------
def arm_and_takeoff(mav, alt):
    drain(mav)
    if rel_alt(mav) > 2.0:
        print("Already in the air, skipping takeoff.")
        set_mode(mav, "GUIDED")
        return
    # Wait until the EKF has an absolute horizontal position (needed for GUIDED).
    # After a SITL start this can take up to a minute.
    print("Waiting for GPS/EKF...")
    mav.mav.command_long_send(mav.target_system, mav.target_component,
                              mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                              193, 200000, 0, 0, 0, 0, 0)  # EKF_STATUS_REPORT, 5 Hz
    t0 = now()
    while True:
        m = mav.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=2)
        if m and (m.flags & mavutil.mavlink.EKF_POS_HORIZ_ABS) and \
                (m.flags & mavutil.mavlink.EKF_PRED_POS_HORIZ_ABS):
            break
        if now() - t0 > 180:
            raise RuntimeError("EKF not ready after 180 s")
    set_mode(mav, "GUIDED")
    print("Arming...")
    t0 = now()
    last_reason = ""
    while not mav.motors_armed():
        if now() - t0 > 60:
            raise RuntimeError(f"Could not arm for 60 s: {last_reason}")
        mav.arducopter_arm()
        t1 = now()
        while now() - t1 < 1.0:
            m = mav.recv_match(type=["HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=0.5)
            if m and m.get_type() == "STATUSTEXT" and m.text.startswith(("Arm", "PreArm")):
                last_reason = m.text
    print("[OK] Armed")
    print(f"Taking off to {alt:.0f} m...")
    t0 = now()
    t_cmd = 0.0
    while True:
        a = rel_alt(mav)
        print(f"\r   altitude {a:5.1f} m", end="")
        if a >= alt * 0.95:
            break
        # repeat the command until the vehicle really starts to climb
        # (right after arming the autopilot sometimes rejects it)
        if a < 1.0 and now() - t_cmd > 3.0:
            if not mav.motors_armed():
                raise RuntimeError("The vehicle disarmed before takeoff")
            mav.mav.command_long_send(mav.target_system, mav.target_component,
                                      mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                      0, 0, 0, 0, 0, 0, 0, alt)
            t_cmd = now()
        if now() - t0 > 60:
            raise RuntimeError("Takeoff takes more than 60 s")
    print("\n[OK] Altitude reached")
    sim_sleep(2)


def get_xy(mav):
    m = wait_msg(mav, "LOCAL_POSITION_NED")
    return m.x, m.y


def goto_hold(mav, x, y, alt, settle=2.0, timeout=25.0):
    """Returns to (x, y, alt) in GUIDED and waits until the vehicle has really stopped."""
    set_mode(mav, "GUIDED")
    mask = 0b0000110111111000  # position only
    t0 = now()
    while now() - t0 < timeout:
        mav.mav.set_position_target_local_ned_send(
            0, mav.target_system, mav.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
            x, y, -alt, 0, 0, 0, 0, 0, 0, 0, 0)
        m = wait_msg(mav, "LOCAL_POSITION_NED")
        dist = math.hypot(m.x - x, m.y - y)
        speed = math.hypot(m.vx, m.vy)
        if dist < 0.7 and speed < 0.3 and abs(-m.z - alt) < 0.7:
            sim_sleep(settle)
            return
        sim_sleep(0.2)
    print("   ! did not get back in time, continuing")


# ---------------- AXIS PARAMETERS ----------------
_ACC_CACHE = {}


def acc_param(mav, axis):
    """(name, factor) of the max acceleration parameter: °/s² in new firmware, centi-°/s² in old."""
    letter = AXES[axis]["acc"]
    if letter not in _ACC_CACHE:
        # one lost reply must not mean "old firmware": alternate both names
        for name, k in ((f"ATC_ACC_{letter}_MAX", 1.0), (f"ATC_ACCEL_{letter}_MAX", 100.0)) * 3:
            if has_param(mav, name):
                _ACC_CACHE[letter] = (name, k)
                break
        else:
            raise RuntimeError(f"Could not read ATC_ACC_{letter}_MAX")
    return _ACC_CACHE[letter]


def axis_param_names(mav, axis):
    c = AXES[axis]["code"]
    acc_name, acc_scale = acc_param(mav, axis)
    return {"P": (f"ATC_RAT_{c}_P", 1.0), "I": (f"ATC_RAT_{c}_I", 1.0), "D": (f"ATC_RAT_{c}_D", 1.0),
            "ANG_P": (f"ATC_ANG_{c}_P", 1.0), "ACC": (acc_name, acc_scale)}


def read_axis(mav, axis):
    """Current gains of the axis; ACC is always in °/s²."""
    return {k: read_param(mav, n) / s for k, (n, s) in axis_param_names(mav, axis).items()}


def write_axis(mav, axis, values):
    names = axis_param_names(mav, axis)
    for k, v in values.items():
        if k in names and v is not None:
            n, s = names[k]
            write_param(mav, n, v * s)


def fmt_axis(v):
    return (f"P={v['P']:.4f} I={v['I']:.4f} D={v['D']:.5f} "
            f"ANG_P={v['ANG_P']:.2f} ACC={v['ACC']:.0f}°/s²")


# ---------------- TESTS ----------------
def wrap180(x):
    return (x + 180.0) % 360.0 - 180.0


PRE_LEVEL_S = 0.8   # before angle tests: 0.8 s of "level", not scored


def run_command_loop(mav, axis, duration, command_fn, pre_level=0.0):
    """
    Common test loop, synchronised with the onboard clock.
    For every ATTITUDE (50 Hz) send command_fn(...) and record the state.
    SERVO_OUTPUT_RAW (motors) is collected in parallel.
    The yaw angle is the deviation from the heading at the start of the test.
    """
    cfg = AXES[axis]
    drain(mav)
    m = wait_msg(mav, "ATTITUDE")
    yaw0 = m.yaw
    if pre_level > 0:
        # Levelling: while holding position the vehicle leans ±3° into the wind, and without
        # this every test would start from a different state (the main source of score noise).
        t_start = t_att = m.time_boot_ms
        while (t_att - t_start) / 1000.0 < pre_level:
            if m.get_type() == "ATTITUDE":
                t_att = m.time_boot_ms
                send_angle(mav, axis, 0.0, yaw0)
            m = mav.recv_match(type=["ATTITUDE", "SERVO_OUTPUT_RAW", "TIMESYNC"],
                               blocking=True, timeout=1.0)
            if m is None:
                raise RuntimeError("Telemetry lost while levelling")
        while m.get_type() != "ATTITUDE":
            m = wait_msg(mav, "ATTITUDE")
    boot0 = m.time_boot_ms
    d = {"t": [], "cmd": [], "meas_rate": [], "angle": [],
         "st": [], "pwm": [], "delays": [], "aborted": False}
    n_att = 0
    while True:
        typ = m.get_type()
        if typ == "TIMESYNC":
            # autopilot reply: tc1 is its receive time (ns), ts1 is our identifier
            if m.tc1 != 0 and m.ts1 % 1000 == 7:
                d["delays"].append(m.tc1 / 1e9 - (m.ts1 // 1000) / 1e6)
        elif typ == "SERVO_OUTPUT_RAW":
            d["st"].append(((m.time_usec - boot0 * 1000) % 2**32) / 1e6)
            d["pwm"].append([m.servo1_raw, m.servo2_raw, m.servo3_raw, m.servo4_raw])
        else:
            el = (m.time_boot_ms - boot0) / 1000.0
            if el >= duration:
                break
            cmd = command_fn(mav, el, yaw0)
            n_att += 1
            if n_att % 5 == 1:
                # TIMESYNC right after the command: the autopilot returns its receive time,
                # which gives the delay "ATTITUDE measured -> command arrived" in autopilot time
                mav.mav.timesync_send(0, m.time_boot_ms * 1_000_000 + 7)
            d["t"].append(el)
            d["cmd"].append(cmd)
            d["meas_rate"].append(math.degrees(getattr(m, cfg["rate"])))
            a = math.degrees(getattr(m, cfg["angle"]))
            d["angle"].append(wrap180(a - math.degrees(yaw0)) if axis == "yaw" else a)
            if abs(math.degrees(m.roll)) > ABORT_DEG or abs(math.degrees(m.pitch)) > ABORT_DEG:
                d["aborted"] = True
                break
        m = mav.recv_match(type=["ATTITUDE", "SERVO_OUTPUT_RAW", "TIMESYNC"],
                           blocking=True, timeout=1.0)
        if m is None:
            raise RuntimeError("Telemetry lost during the test")
    for k in d:
        if k != "aborted":
            d[k] = np.array(d[k])
    ok = d["delays"][(d["delays"] >= 0) & (d["delays"] < 0.5)]
    d["delay"] = float(np.median(ok)) if len(ok) else 0.0
    return d


def tracking_iae(t, cmd, ang, delay):
    """
    ∫|command − angle| dt, where the command counts from the moment the autopilot RECEIVED it (t + delay)
    and the angle is interpolated on a 1 ms grid. So the link delay (radio, Python, sped-up
    SITL) does not leak into the controller score, and 50 Hz sampling adds no error.
    Before the first command the target is 0 (the vehicle hovers level).
    """
    grid = np.arange(t[0], t[-1], 0.001)
    ang_g = np.interp(grid, t, ang)
    idx = np.searchsorted(t + delay, grid, side="right") - 1
    cmd_g = np.where(idx >= 0, cmd[np.clip(idx, 0, len(cmd) - 1)], 0.0)
    return float(np.sum(np.abs(cmd_g - ang_g)) * 0.001)


def send_angle(mav, axis, angle_rad, yaw0):
    r, p, y = 0.0, 0.0, yaw0
    if axis == "roll":
        r = angle_rad
    elif axis == "pitch":
        p = angle_rad
    else:
        y = yaw0 + angle_rad
    mav.mav.set_attitude_target_send(0, mav.target_system, mav.target_component, 0b00000111,
                                     QuaternionBase([r, p, y]).q, 0, 0, 0, 0.5)


def angle_step_test(mav, axis, step_deg=None):
    """0 -> step (hold) -> 0 (back). step may be negative."""
    c = AXES[axis]
    step = c["step"] if step_deg is None else step_deg

    def cmd(mav, el, yaw0):
        a = step if el < c["hold"] else 0.0
        send_angle(mav, axis, math.radians(a), yaw0)
        return a

    d = run_command_loop(mav, axis, c["hold"] + c["back"], cmd, pre_level=PRE_LEVEL_S)
    d["step"] = step
    return d


def angle_doublet_test(mav, axis):
    """
    Symmetric angle doublet +A (hold) -> −A (hold) -> 0 (back).
    Wind gusts act on both halves, so their effect partly cancels out,
    and three transitions give more useful signal than one step.
    """
    c = AXES[axis]
    A, H = c["step"], c["hold"]

    def cmd(mav, el, yaw0):
        a = A if el < H else (-A if el < 2 * H else 0.0)
        send_angle(mav, axis, math.radians(a), yaw0)
        return a

    d = run_command_loop(mav, axis, 2 * H + c["back"], cmd, pre_level=PRE_LEVEL_S)
    d["doublet"] = True
    return d


PUSH = {"roll": ("X", 40.0), "pitch": ("Y", 40.0), "yaw": ("Z", 4.0)}   # SIM_TWIST_* axis, rad/s²


def push_test(mav, axis, calm=5.0, pushes=((1.0, 300), (-1.0, 300)), recover=1.5):
    """
    Disturbance rejection: calm seconds of level flight (motor jitter is measured here), then pushes:
    external torque SIM_TWIST_* (force factor, duration in ms), recover seconds after each.
    SITL wind creates almost no rotating moment (the angle wanders by ~0.01°), so
    simply holding against the wind does not show disturbance rejection.
    """
    letter, amp = PUSH[axis]
    name = f"SIM_TWIST_{letter}"
    for L in "XYZ":
        write_param(mav, f"SIM_TWIST_{L}", 0.0)
    write_param(mav, name, pushes[0][0] * amp)
    state, sent = {"i": 0, "armed": True}, []

    def cmd(mav, el, yaw0):
        send_angle(mav, axis, 0.0, yaw0)
        i = state["i"]
        if i < len(pushes):
            t_push = calm + i * recover
            if el >= t_push:
                mav.param_set_send("SIM_TWIST_TIME", pushes[i][1])
                sent.append((el, pushes[i][0] * amp, pushes[i][1]))
                state["i"], state["armed"] = i + 1, False
            elif not state["armed"] and el >= t_push - 0.4:   # force of the next push
                mav.param_set_send(name, pushes[i][0] * amp)
                state["armed"] = True
        return 0.0
    try:
        d = run_command_loop(mav, axis, calm + len(pushes) * recover, cmd, pre_level=PRE_LEVEL_S)
    finally:
        write_param(mav, name, 0.0)
    d["calm"], d["pushes"] = calm, sent
    return d


def score_push(d):
    """push: ∫|angle| dt during and after the pushes (°·s), peak: largest deviation (°), jitter: before them."""
    if d["aborted"] or len(d["t"]) < 20:
        return {"push": NAN, "peak": NAN, "jitter": NAN}
    w = d["t"] >= d["calm"]
    a = np.abs(d["angle"][w])
    return {"push": float(np.sum(a[1:] * np.diff(d["t"][w]))), "peak": float(a.max()),
            "jitter": motor_jitter(d, 0.0, d["calm"])}


def motor_jitter(d, t_from, t_to):
    """
    Motor jitter in the calm phase: standard deviation of each motor's PWM
    from its moving average (window of 5 samples = 0.1 s), averaged over
    the motors. Unit: µs of PWM. High P/D amplify gyro noise and the
    motors start to buzz; this is exactly what shows up here.
    """
    st, pwm = np.asarray(d["st"]), np.asarray(d["pwm"], dtype=float)
    if len(st) < 10:
        return NAN
    w = (st >= t_from) & (st < t_to)
    x = pwm[w]
    if len(x) < 10:
        return NAN
    k = np.ones(5) / 5
    res = []
    for j in range(x.shape[1]):
        smooth = np.convolve(x[:, j], k, mode="same")
        res.append(np.sqrt(np.mean((x[2:-2, j] - smooth[2:-2]) ** 2)))
    return float(np.mean(res))


def score_angle(d, axis, os_w=None):
    """
    track = ∫|angle_command − angle| dt / |step| + os_w·(overshoot + undershoot on return)
    It is compared with the RAW command: the speed of the response is exactly what
    the angle P and the max acceleration set.
    """
    c = AXES[axis]
    t, ang, cmd = d["t"], d["angle"], d["cmd"]
    step = d.get("step", c["step"])
    bad = {"track": 10.0, "iae": NAN, "os": NAN, "jitter": NAN}
    if d["aborted"] or len(t) < 20:
        return bad
    s = 1.0 if step >= 0 else -1.0
    A = abs(step)
    H = c["hold"]
    iae = tracking_iae(t, cmd, ang, d.get("delay", 0.0)) / A
    seg1 = t < H
    a_up = s * ang[seg1]
    os_ = max(0.0, float(a_up.max()) - A) / A if seg1.any() else 0.0
    if d.get("doublet"):
        seg2, seg3 = (t >= H) & (t < 2 * H), t >= 2 * H
        os_ += max(0.0, -float(ang[seg2].min()) - A) / A if seg2.any() else 0.0
        os_ += max(0.0, float(ang[seg3].max())) / A if seg3.any() else 0.0
        end = 2 * H + c["back"]
        rest_from = 2 * H + 0.8
    else:
        os_ += max(0.0, -float((s * ang[~seg1]).min())) / A if (~seg1).any() else 0.0
        end = H + c["back"]
        rest_from = H + 0.8
    return {"track": iae + (os_w or c.get("os_w", OS_WEIGHT)) * os_, "iae": iae, "os": os_,
            "jitter": motor_jitter(d, rest_from, end)}


# ---------------- TEST CONDITIONS ----------------
def apply_sim_noise(mav, level):
    """Sets SITL gyro noise and wind."""
    wanted = NOISE_LEVELS[level]
    for name, value in wanted.items():
        write_param(mav, name, value)
    print(f"SITL noise/wind: {level} "
          f"(gyro {wanted['SIM_GYR1_RND']}°/s·throttle, wind {wanted['SIM_WIND_SPD']} m/s, "
          f"gusts {wanted['SIM_WIND_TURB']} m/s)")


def relink(mav, addr):
    """Reconnects if the autopilot does not answer, otherwise nothing can be restored."""
    try:
        read_param(mav, "ATC_RAT_RLL_P")
        return mav
    except Exception:
        print("The autopilot does not answer, reconnecting to restore everything...")
    try:
        mav.close()
        return connect(addr)
    except Exception as e:
        print(f"[X] Could not reconnect: {e}")
        return mav


def land_if_flying(mav):
    if rel_alt(mav) <= 2.0:
        return
    print("Landing...")
    set_mode(mav, "LAND")
    t0 = now()
    while mav.motors_armed():
        if now() - t0 > 90:
            raise RuntimeError("Not landed within 90 s")
        mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1)


def hold_position(mav):
    """
    "Hold position" stays active after the script exits. Without it, after angle commands
    the autopilot only levels the vehicle and the wind carries it away.
    """
    try:
        if rel_alt(mav) > 2.0:
            goto_hold(mav, *get_xy(mav), TARGET_ALT, settle=0)
            print(f"Holding position at {TARGET_ALT:.0f} m (GUIDED mode)")
    except Exception as e:
        print(f"[X] Could not hold position ({e}). Switch to LOITER or LAND in Mission Planner!")


def end_tests(mav, guard):
    """
    The vehicle holds position. The guard is on and the noise is off, always, not "as it was": after a killed
    run "as it was" would mean the guard is off. guard: is Lua present.
    """
    values = dict(NOISE_LEVELS["off"])
    if guard:
        values["PGRD_ENABLE"] = 1
    for name, value in values.items():
        try:
            write_param(mav, name, value)
        except Exception:
            print(f"[X] Could not write {name}={value}, set it by hand in Mission Planner!")
    hold_position(mav)


# ---------------- PAYLOAD, PID TABLE, LUA ----------------
GRIP_RELEASE, GRIP_GRAB = 0, 1
LUA_NAME = "pid_guard.lua"


def has_param(mav, name):
    try:
        read_param(mav, name, retries=1)
        return True
    except RuntimeError:
        return False


def require_sim(mav):
    """Test maneuvers are dangerous for a real vehicle. Call BEFORE writing any parameter."""
    if not has_param(mav, "SIM_TWIST_TIME"):
        raise SystemExit("[X] No SIM_TWIST_TIME: this is not SITL or it is outdated. Flight cancelled.")


def require_payload(mav):
    """Without a configured gripper, "loaded" would silently fly without the payload."""
    if any(read_param(mav, n) != 1 for n in ("GRIP_ENABLE", "SIM_GRPS_ENABLE")):
        raise SystemExit("[X] The gripper with a payload is not configured. Run --setup-sitl first.")


def load_defaults(mav, axes):
    """
    Default axis parameters from the autopilot itself (MAVFTP), not the current ones: those could
    be left over from Lua, a "y" answer or an interrupted run.
    """
    from pymavlink import mavftp
    ftp, got = mavftp.MAVFTP(mav, mav.target_system, mav.target_component), []
    ftp.cmd_get(["@PARAM/param.pck?withdefaults=1"], callback=lambda fh: got.append(fh.read() if fh else b""))
    ftp.process_ftp_reply("getparams", timeout=60)
    data = mavftp.MAVFTP.ftp_param_decode(got[0]) if got else None
    if data is None:
        raise SystemExit("[X] Could not read the default parameters over MAVFTP. Try again.")
    dflt = {name.decode(): float(v) for name, v, _ in data.defaults}
    out = {}
    for a in axes:
        acc, k = acc_param(mav, a)
        code = AXES[a]["code"]
        out[a] = {"values": {**{t: dflt[f"ATC_RAT_{code}_{t}"] for t in "PID"},
                             "ANG_P": dflt[f"ATC_ANG_{code}_P"], "ACC": dflt[acc] / k},
                  "extras": {n: dflt[n] for n in (f"ATC_RAT_{code}_{x}" for x in EXTRA_SUFFIXES) if n in dflt}}
    return out


def gripper_cmd(mav, action):
    mav.mav.command_long_send(mav.target_system, mav.target_component,
                              mavutil.mavlink.MAV_CMD_DO_GRIPPER, 0, 1, action, 0, 0, 0, 0, 0)


def hover_throttle(mav, seconds=3.0):
    """Average throttle (%, from VFR_HUD): shows whether the payload is attached."""
    vals, t0 = [], now()
    while now() - t0 < seconds:
        m = mav.recv_match(type="VFR_HUD", blocking=True, timeout=1)
        if m:
            vals.append(m.throttle)
    return float(np.mean(vals)) if vals else NAN


def set_guard(mav, enabled, wait_s=15.0):
    """Turns pid_guard.lua on/off. False: it is not there. Lua does not start at once, so wait up to wait_s seconds."""
    t0 = now()
    while not has_param(mav, "PGRD_ENABLE"):
        if now() - t0 > wait_s:
            return False
        sim_sleep(1)
    write_param(mav, "PGRD_ENABLE", 1.0 if enabled else 0.0)
    return True


def reboot_and_reconnect(mav, addr, baud=57600):
    print("Rebooting the autopilot...")
    mav.mav.command_long_send(mav.target_system, mav.target_component,
                              mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
    time.sleep(1)   # not sim_sleep: it reads the connection that is about to close
    try:
        mav.close()
    except Exception:
        pass
    for _ in range(30):
        time.sleep(2)
        try:
            return connect(addr, baud=baud)
        except Exception:
            pass
    raise RuntimeError("Could not reconnect after the reboot")


def restart_lua(mav):
    """Restart only the Lua scripts: the ground station stays connected. False: xtune.lua did not report a start."""
    print("Restarting the Lua scripts...")
    mav.mav.command_int_send(mav.target_system, mav.target_component, 0, mavutil.mavlink.MAV_CMD_SCRIPTING, 0, 0,
                             mavutil.mavlink.SCRIPTING_CMD_STOP_AND_RESTART, 0, 0, 0, 0, 0, 0)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15:
        m = mav.recv_match(type="STATUSTEXT", blocking=True, timeout=0.5)
        if m and m.text.startswith("XT: ready"):
            return True
    return False


def setup_sitl(addr):
    """One-time SITL setup: Lua scripts + gripper with a 1 kg payload."""
    mav = connect(addr)
    if not has_param(mav, "SIM_GRPS_ENABLE"):
        print("[X] This is not SITL (no SIM_GRPS_ENABLE). On a real vehicle the gripper is set up by hand.")
        return
    stage1 = {"SCR_ENABLE": 1, "SIM_GRPS_ENABLE": 1, "SIM_GRPS_PIN": 9,
              "SERVO9_FUNCTION": 28, "GRIP_ENABLE": 1}
    stage2 = {"GRIP_TYPE": 1, "GRIP_GRAB": 2000, "GRIP_RELEASE": 1000}  # as in the gripper simulator
    for name, v in stage1.items():
        write_param(mav, name, v)
    mav = reboot_and_reconnect(mav, addr)
    for name, v in stage2.items():
        write_param(mav, name, v)
    mav = reboot_and_reconnect(mav, addr)
    ok = all(abs(read_param(mav, n) - v) < 0.5 for n, v in {**stage1, **stage2}.items())
    print("[OK] SITL is set up: Lua is on, gripper on SERVO9 with a 1 kg payload" if ok
          else "! Not all parameters were applied, check them in Mission Planner")
    print("   Next: --upload-lua, then one more reboot (or restart SITL).")


def upload_lua(mav, local_path, folder=None):
    from pymavlink import mavftp
    if os.path.basename(local_path) != "xtune.lua":
        require_sim(mav)   # the table was found in the simulator, it is dangerous on a real vehicle
    folder = folder or ("scripts" if has_param(mav, "SIM_TWIST_TIME") else "APM/scripts")
    remote = f"{folder}/{os.path.basename(local_path)}"
    print(f"MAVFTP: {local_path} -> {remote}")
    ftp = mavftp.MAVFTP(mav, mav.target_system, mav.target_component)
    ftp.cmd_ftp(["mkdir", folder])
    ftp.process_ftp_reply("CreateDirectory", timeout=5)
    ftp.cmd_ftp(["put", local_path, remote])
    ret = ftp.process_ftp_reply("put", timeout=60)
    if ret.error_code != mavftp.FtpError.Success:
        ret.display_message()
        raise SystemExit("[X] Upload failed. Upload the file by hand (Mission Planner: Config -> MAVFtp).")
    print("[OK] Uploaded")


def demo_drop(args):
    """
    SITL demo: takeoff with the payload -> drop -> pid_guard.lua switches the gain set;
    with --demo-guard oscillating PIDs are also set on purpose, and the guard has to lower them.
    """
    mav = connect(args.connect)
    require_sim(mav)
    require_payload(mav)
    guard = set_guard(mav, True)
    if not guard:
        raise SystemExit("[X] No PGRD_ENABLE: pid_guard.lua is not running (see --upload-lua).")
    t0 = now()

    def show(seconds):
        end = now() + seconds
        while now() < end:
            m = mav.recv_match(type="STATUSTEXT", blocking=True, timeout=0.1)
            if m and ("PIDguard" in m.text or "Gripper" in m.text):
                print(f"   {now() - t0:6.1f} s  {m.text}")

    try:
        apply_sim_noise(mav, args.sim_noise)
        print("Grabbing the payload on the ground...")
        land_if_flying(mav)
        gripper_cmd(mav, GRIP_GRAB)
        show(3)
        arm_and_takeoff(mav, TARGET_ALT)
        home = (*get_xy(mav), TARGET_ALT)
        goto_hold(mav, *home, settle=0.5)
        print(f"   hover throttle with the payload: {hover_throttle(mav):.0f}%")
        show(4)
        print("DROPPING the payload")
        gripper_cmd(mav, GRIP_RELEASE)
        show(8)
        print(f"   hover throttle without the payload: {hover_throttle(mav):.0f}%")
        if args.demo_guard:
            print("Setting oscillating PIDs on purpose (P=I=0.40, D=0.0048): the guard has to react")
            write_axis(mav, "roll", {"P": 0.40, "I": 0.40, "D": 0.0048})
            show(8)
    except KeyboardInterrupt:
        print("\nInterrupted")
    except Exception as e:
        print(f"\n[X] Error: {e}")
    finally:
        mav = relink(mav, args.connect)
        if args.demo_guard:
            # the bad PIDs were also written to permanent memory: restore the defaults, and the guard
            # will set the whole set itself after being turned off and on
            try:
                set_guard(mav, False)
                write_axis(mav, "roll", load_defaults(mav, ["roll"])["roll"]["values"])
                sim_sleep(0.5)
            except Exception as e:
                print(f"[X] COULD NOT restore the roll PID ({e}). Set it by hand in Mission Planner!")
        end_tests(mav, guard)


def save_table(path, condition, axis, vals, meta):
    table = {}
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            table = json.load(f)
    if not meta["significant"] and AXES[axis]["code"] in table.get(condition, {}):
        print(f"The improvement is not significant, keeping the previous entry {condition}/{AXES[axis]['code']}")
        return
    table.setdefault(condition, {})[AXES[axis]["code"]] = {
        **{k: float(vals[k]) for k in ("P", "I", "D", "ANG_P", "ACC")}, **meta}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(table, f, indent=2, ensure_ascii=False)
    print(f"PID table updated: {os.path.abspath(path)}  ({condition}/{AXES[axis]['code']})")


LUA_KEYS = ("P", "I", "D", "ANG_P", "ACC")


def make_lua(table_path, template_path, out_path):
    with open(table_path, encoding="utf-8") as f:
        table = json.load(f)
    missing = [c for c in ("loaded", "unloaded") if c not in table]
    if missing:
        raise SystemExit(f"[X] The table has no conditions: {missing}. Run tuning with --condition first.")
    have = [{ax: {k for k in LUA_KEYS if k in e} for ax, e in table[c].items()} for c in ("loaded", "unloaded")]
    if have[0] != have[1]:
        raise SystemExit("[X] The loaded and unloaded sets have different axes or parameters: after the drop some of them "
                         f"would stay from the loaded set.\n   loaded: {sorted(have[0])}\n   unloaded: {sorted(have[1])}\n"
                         "   Tune the missing ones with --condition.")
    lines = ["local PID_SETS = {"]
    for cond in ("loaded", "unloaded"):
        lines.append(f"  {cond} = {{")
        for code in ("RLL", "PIT", "YAW"):
            if code in table[cond]:
                e = table[cond][code]
                kv = ", ".join(f"{k} = {e[k]:.6g}" for k in LUA_KEYS if k in e)
                lines.append(f"    {code} = {{ {kv} }},")
        lines.append("  },")
    lines.append("}")
    with open(template_path, encoding="utf-8") as f:
        src = f.read()
    begin = src.index("-- ===== BEGIN PID TABLE")
    begin = src.index("\n", begin) + 1
    end = src.index("-- ===== END PID TABLE")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(src[:begin] + "\n".join(lines) + "\n" + src[end:])
    print(f"Generated {os.path.abspath(out_path)}:")
    print("\n".join("   " + ln for ln in lines))


# ---------------- TUNING ----------------
def significance(base, new):
    """(significant?, difference, 2·SE) for two sets of Cost."""
    base, new = np.asarray(base), np.asarray(new)
    diff = float(base.mean() - new.mean())
    n, m = len(base), len(new)
    pooled = math.sqrt(((n - 1) * np.var(base, ddof=1) + (m - 1) * np.var(new, ddof=1)) / (n + m - 2))
    se2 = 2 * pooled * math.sqrt(1 / n + 1 / m)
    return diff > 0 and diff > se2, diff, se2


W_TRACK, W_PUSH, W_JIT = 0.50, 0.25, 0.25   # weights of the criterion
COST_CAP = 3.0       # Cost ceiling: oscillating candidates do not blind the optimiser
MARGIN_GAIN = 1.5    # stability margin: rate PID × 1.5 must not cause oscillation
MS_MAX = 2.0         # margin on the model: sensitivity peak ≤ 2 means at least 6 dB of gain margin and 29° of phase margin
MARGIN_JIT = 4.0     # oscillation = jitter above 4 × the initial value


# ---------------- AXIS MODEL ----------------
# Reproduces the ArduCopter controller for one axis (400 Hz) and a simple frame: torque ∝ PID output
# with motor lag and delay. A candidate takes ~1 ms instead of ~15 s of flight.
SIM_DT = 0.0025          # s, ArduCopter controller step
NOISE = np.random.default_rng(0).normal(size=20000)   # the same "gyro noise" for all candidates
# K: acceleration at full output (rad/s²); tau, delay: motor (s); damp: drag (1/s);
# noise: gyro noise (rad/s); floor: motor jitter that does not depend on the axis (µs)
MODEL_BOUNDS = {"K": (2, 3000), "tau": (0.0005, 0.1), "delay": (0.0005, 0.03),
                "damp": (0.01, 20), "noise": (0.005, 3), "floor": (0.1, 6)}


@numba.njit(cache=True, fastmath=True)
def _sqrt_ctl(e, p, lim, dt):
    d = lim / (p * p)
    if e > d:
        r = math.sqrt(2 * lim * (e - d / 2))
    elif e < -d:
        r = -math.sqrt(2 * lim * (-e - d / 2))
    else:
        r = e * p
    return max(-abs(e) / dt, min(abs(e) / dt, r))


@numba.njit(cache=True, fastmath=True)
def _alpha(hz, dt):
    return dt / (dt + 1 / (2 * math.pi * hz)) if hz > 0 else 1.0


@numba.njit(cache=True, fastmath=True)
def simulate_axis(g, m, cmd, dist, noise):
    """g: P I D ANG_P ACC FLTT FLTE FLTD tc sqrt_lo sqrt_hi gyro_hz (rad); m: model. -> angle (rad), PID output."""
    P, I, D, ang_p, acc, fltt, flte, fltd, tc, lo, hi, gyro_hz = g
    K, tau, delay, damp, nz, _ = m
    dt, sub = SIM_DT, 3
    h = dt / sub
    a_t, a_e, a_d = _alpha(fltt, dt), _alpha(flte, dt), _alpha(fltd, dt)
    o = math.tan(math.pi * gyro_hz * dt)                 # gyro filter (Butterworth, 2 poles)
    c = 1 + math.sqrt(2) * o + o * o
    b0, a1, a2 = o * o / c, 2 * (o * o - 1) / c, (1 - math.sqrt(2) * o + o * o) / c
    z1 = z2 = 0.0
    jerk, kv, lim2 = acc / tc, 1 / tc, max(lo, min(hi, acc / 2))
    tgt = tv = ta = th = w = mot = t_f = err = der = integ = 0.0
    buf, n_del, bi = np.zeros(64), min(63, int(delay / h + 0.5)), 0
    ang, out = np.empty(len(cmd)), np.empty(len(cmd))
    for k in range(len(cmd)):
        tgt += tv * dt                                    # command shaper
        e = cmd[k] - tgt
        v = _sqrt_ctl(e, kv, acc, dt)
        if v * tv > 0:
            v += -tv if abs(e) <= acc / (kv * kv) else -acc / abs(v) * tv / kv
        a = max(-acc, min(acc, (v - tv) * kv))
        ta += max(-jerk * dt, min(jerk * dt, a - ta))
        tv += ta * dt
        x = w + nz * noise[k] - z1 * a1 - z2 * a2         # gyro
        gyro = b0 * (x + 2 * z1 + z2)
        z2, z1 = z1, x
        t_f += a_t * (_sqrt_ctl(tgt - th, ang_p, lim2, dt) + tv - t_f)   # angle loop -> rate PID
        last = err
        err += a_e * (t_f - gyro - err)
        der += a_d * ((err - last) / dt - der)
        if abs(P * err + D * der + integ) < 1 or integ * err < 0:
            integ = max(-0.5, min(0.5, integ + err * I * dt))
        u = max(-1.0, min(1.0, P * err + D * der + integ))
        out[k] = u
        for _s in range(sub):                             # motor and frame
            buf[bi] = u
            mot += h / (tau + h) * (buf[(bi - n_del) & 63] - mot)
            bi = (bi + 1) & 63
            w += h * (K * mot - damp * w + dist[k])
            th += h * w
        ang[k] = th
        if abs(th) > 10:                                  # lost stability
            ang[k:], out[k:] = 10.0, 1.0
            break
    return ang, out


class AxisModel:
    def __init__(self, axis, filters):
        self.axis, self.c = axis, AXES[axis]
        yaw = axis == "yaw"
        self.fixed = [filters["FLTT"], filters["FLTE"], filters["FLTD"], filters["tc"],
                      math.radians(10 if yaw else 40), math.radians(120 if yaw else 720), filters["gyro"]]
        self.p, self.data = None, []     # data: [(gains, doublet d, push d, measured)]

    def _run(self, vals, p, t, cmd, delay, pushes=()):
        """Run with the same commands and time stamps as in flight: (angle °, output) at points t."""
        grid = np.arange(-PRE_LEVEL_S, t[-1] + SIM_DT, SIM_DT)
        idx = np.searchsorted(t + delay, grid, side="right") - 1
        cmd_g = np.where(idx >= 0, cmd[np.clip(idx, 0, len(cmd) - 1)], 0.0)
        dist = np.zeros(len(grid))
        for t0, amp, ms in pushes:
            dist[(grid >= t0 + delay) & (grid < t0 + delay + ms / 1000)] = amp
        g = np.array([vals["P"], vals["I"], vals["D"], vals["ANG_P"], math.radians(vals["ACC"]), *self.fixed])
        ang, out = simulate_axis(g, np.asarray(p, float), np.radians(cmd_g), dist, NOISE[:len(grid)])
        k = np.clip(np.round((t + PRE_LEVEL_S) / SIM_DT).astype(int), 0, len(grid) - 1)
        return np.degrees(ang[k]), out[k]

    def fly(self, vals, p, da, dp, scale=1.0):
        """The same maneuvers as in flight da/dp (step × scale), but on the model -> (score, doublet angle, push angle)."""
        da = {**da, "cmd": da["cmd"] * scale, "step": self.c["step"] * scale}
        a1, u1 = self._run(vals, p, da["t"], da["cmd"], da["delay"])
        a2, u2 = self._run(vals, p, dp["t"], dp["cmd"], dp["delay"], dp["pushes"])
        lim = 360.0 if self.axis == "yaw" else ABORT_DEG
        s = score_angle({**da, "angle": a1, "st": da["t"], "pwm": 500 * u1[:, None],
                         "aborted": np.abs(a1).max() > lim}, self.axis)
        q = score_push({**dp, "angle": a2, "st": dp["t"], "pwm": 500 * u2[:, None], "aborted": np.abs(a2).max() > lim})
        r = {"track": s["track"], "push": q["push"], "jitter": q["jitter"] + p[5]}
        r["bad"] = not all(math.isfinite(v) for v in r.values())
        return r, a1, a2

    def fit(self):
        """Fits the model to all flights of the axis: shape of the angle curves + jitter level."""
        lo, hi = np.log(np.array(list(MODEL_BOUNDS.values())).T)

        def residuals(q):
            p, res = np.exp(q), []
            for vals, da, dp, meas in self.data:
                r, a1, a2 = self.fly(vals, p, da, dp)
                res += [np.clip(a1 - da["angle"], -30, 30) / self.c["step"] / math.sqrt(len(a1)),
                        np.clip(a2 - dp["angle"], -30, 30) / max(1.0, np.abs(dp["angle"]).max()) / math.sqrt(len(a2)),
                        [0.1 * math.log(min(50, max(0.05, r["jitter"] if math.isfinite(r["jitter"]) else 50))
                                        / meas["jitter"])]]
            return np.concatenate(res)
        starts = [np.log(self.p)] if self.p is not None else [
            np.log([k, tau, 0.004, 1.0, 0.1, 1.5]) for k in ((10, 40) if self.axis == "yaw" else (100, 300))
            for tau in (0.003, 0.03)]
        fits = [least_squares(residuals, np.clip(s, lo + 1e-3, hi - 1e-3), bounds=(lo, hi), diff_step=0.02,
                              x_scale=1.0, max_nfev=40) for s in starts]
        best = min(fits, key=lambda f: f.cost)
        self.p = np.exp(best.x)
        return math.sqrt(2 * best.cost / len(self.data))

    def sensitivity(self, v):
        """
        Sensitivity peak Ms = max|1/(1+L)| of the two loops (rate and angle), the worse one.
        Motors are taken 20 % slower than in the model. Ms does not notice a loop that is already unstable:
        such a candidate is rejected by the simulation itself.
        """
        K, tau, delay, damp = self.p[:4]
        fltt, flte, fltd, _, _, _, gyro_hz = self.fixed
        s = 2j * np.pi * np.geomspace(0.05, 100, 300)

        def lpf(hz):
            return 1 / (1 + s / (2 * np.pi * hz)) if hz > 0 else 1.0
        w0 = 2 * np.pi * gyro_hz
        gyro = w0 ** 2 / (s ** 2 + math.sqrt(2) * w0 * s + w0 ** 2)
        pid = lpf(flte) * (v["P"] + v["I"] / s + v["D"] * s * lpf(fltd))
        frame = K * np.exp(-s * (1.2 * delay + SIM_DT)) / ((1.2 * tau * s + 1) * (s + damp))
        rate = pid * frame
        closed = lpf(fltt) * rate / (1 + rate * gyro)
        return float(max(np.max(1 / np.abs(1 + rate * gyro)), np.max(1 / np.abs(1 + v["ANG_P"] / s * closed))))

    def optimize(self, base_vals, bounds, make, seed, ms_max=MS_MAX):
        """Best gains on the model; ms_max limits the stability margin."""
        _, da, dp, _ = self.data[0]
        base = self.fly(base_vals, self.p, da, dp)[0]
        base_half = self.fly(base_vals, self.p, da, dp, 0.5)[0]["track"]

        def cost(q):
            v = make(np.exp(q))
            r = self.fly(v, self.p, da, dp)[0]
            half = self.fly(v, self.p, da, dp, 0.5)[0]["track"]      # small steps must have no overshoot either
            c = full_cost({**r, "track": (r["track"] + half / base_half * base["track"]) / 2}, base)
            if c >= 1.0:
                return c
            return c if self.sensitivity(v) <= ms_max else COST_CAP
        r = differential_evolution(cost, np.log(bounds), popsize=10, maxiter=40, tol=1e-3, seed=seed, polish=False)
        best = make(np.exp(r.x))
        # r.fun ≥ 1: there is nothing better with enough margin, and best may hold a point without it
        return best, r.fun if r.fun >= 1 else full_cost(self.fly(best, self.p, da, dp)[0], base)


# ---------------- TUNING ----------------
def fly_full(mav, axis, home, base=None):
    """
    One evaluation flight: angle doublet + 3 s of calm (jitter) + pushes both ways.
    -> (raw values, doublet record, push record). If the candidate already oscillates
    (needs base), the second part is skipped.
    """
    goto_hold(mav, *home, settle=0.3)
    da, dp = angle_doublet_test(mav, axis), None
    a = score_angle(da, axis)
    r = {"track": a["track"], "os": a["os"], "iae": a["iae"], "push": NAN, "jitter": a["jitter"], "bad": False}
    if math.isnan(a["iae"]) or (base and a["jitter"] > MARGIN_JIT * base["jitter"]):
        r["bad"] = True
    else:
        # no return to the point: after a symmetric doublet the vehicle almost stands still, and it saves ~4 s
        dp = push_test(mav, axis, calm=3.0)
        h = score_push(dp)
        r["push"], r["jitter"] = h["push"], h["jitter"]
        r["bad"] = math.isnan(h["push"]) or bool(base and h["jitter"] > MARGIN_JIT * base["jitter"])
    if rel_alt(mav) < MIN_ALT:
        raise RuntimeError("Altitude below the safe limit")
    return r, da, dp


def full_cost(r, base):
    """Cost = 0.5·step + 0.25·push + 0.25·jitter, each relative to the initial gains (base = 1)."""
    if r["bad"]:
        return COST_CAP
    return min(COST_CAP, W_TRACK * r["track"] / base["track"] + W_PUSH * r["push"] / base["push"]
               + W_JIT * r["jitter"] / base["jitter"])


def read_filters(mav, axis):
    """Controller filters and time constants that the model has to reproduce."""
    code = AXES[axis]["code"]
    f = {k: read_param(mav, f"ATC_RAT_{code}_{k}") for k in ("FLTT", "FLTE", "FLTD")}
    f["tc"] = read_param(mav, "PILOT_Y_RATE_TC" if axis == "yaw" else "ATC_INPUT_TC") or 10 * SIM_DT
    f["gyro"] = read_param(mav, "INS_GYRO_FILTER")
    return f


def tune_axis(mav, axis, orig, home, args, rows):
    """Tunes one axis in flight. -> (found or initial gains, summary)."""
    c, N, t0 = AXES[axis], args.repeats, now()
    base = None

    def fly(phase, vals):
        write_axis(mav, axis, vals)
        r, da, dp = fly_full(mav, axis, home, base)
        cst = full_cost(r, base) if base else 1.0
        rows.append({"n": len(rows) + 1, "axis": axis, "phase": phase, **{k: vals[k] for k in LUA_KEYS}, **r, "cost": cst})
        print(f"   {now() - t0:4.0f} s  {phase:<11} Cost={cst:.3f}  step={r['track']:.3f} push={r['push']:.3f}°·s "
              f"jitter={r['jitter']:.2f} µs{'  ! oscillation' if r['bad'] else ''}")
        return r, da, dp, cst

    print(f"\n{'=' * 20} {axis.upper()} {'=' * 20}\nDefault: {fmt_axis(orig)}")
    model = AxisModel(axis, read_filters(mav, axis))
    first = [fly("default", orig) for _ in range(2)]
    if any(f[0]["bad"] for f in first):
        raise RuntimeError("The initial gains are unstable, tuning is impossible")
    base = {k: float(np.mean([f[0][k] for f in first])) for k in ("track", "push", "jitter")}
    model.data = [(orig, da, dp, r) for r, da, dp, _ in first]

    names = ["P", "I_RATIO", "ANG_P", "ACC"] + (["D"] if c["tune_d"] else [])
    bounds = np.array([c[n] for n in names], float)

    def make(x):
        return {"P": x[0], "I": x[0] * x[1], "D": x[4] if c["tune_d"] else orig["D"], "ANG_P": x[2], "ACC": x[3]}

    # --- model -> candidate -> flight -> more accurate model ---
    best = None
    for it in range(args.rounds):
        err = model.fit()
        bounds[3][1] = max(bounds[3][0] * 2, min(c["ACC"][1], math.degrees(model.p[0])))   # the frame cannot do more
        cand, pred = model.optimize(orig, bounds, make, seed=it)
        print(f"Model: K={model.p[0]:.0f} rad/s², lag {1000 * (model.p[1] + model.p[2]):.0f} ms, "
              f"curve error {100 * err:.1f}%\n   candidate {fmt_axis(cand)}, predicted Cost={pred:.3f}")
        r, da, dp, cst = fly("candidate", cand)
        if not r["bad"]:
            hot = {**cand, **{k: cand[k] * MARGIN_GAIN for k in "PID"}}
            hr = fly(f"margin ×{MARGIN_GAIN}", hot)[0]
            write_axis(mav, axis, orig)
            if not hr["bad"] and (best is None or cst < best[0]):   # cst goes to the A/B check later
                best = (cst, cand)
            r = {**r, "bad": hr["bad"]}
        if r["bad"]:      # the model overestimated stability: the next search uses smaller P and D
            for i in [0] + ([4] if c["tune_d"] else []):
                bounds[i][1] = max(bounds[i][0] * 1.5, 0.7 * cand[names[i]])
            continue
        model.data.append((cand, da, dp, r))
        if cst < pred + 0.1:             # the model is accurate enough, searching further is not worth the time
            break

    chosen, verdict = dict(orig), (False, 0.0, 0.0, 1.0)
    if best is None:
        print("   ! No candidate has enough stability margin, keeping the initial gains")
    else:
        old_c, new_c = [full_cost(f[0], base) for f in first], [best[0]]
        for _ in range(N):      # in turn, so that drifting conditions affect both
            old_c.append(fly("default", orig)[3])
            new_c.append(fly("check", best[1])[3])
        ok, diff, se2 = significance(old_c, new_c)
        verdict = (ok, diff, se2, float(np.mean(old_c)))
        if ok:
            chosen = dict(best[1])
        for n, v, (lo, hi) in zip(names, [best[1]["P"], best[1]["I"] / best[1]["P"], best[1]["ANG_P"],
                                          best[1]["ACC"], best[1]["D"]], bounds):
            if v > hi * 0.97 or v < lo * 1.03:
                print(f"{n} = {v:.4g} is at the edge of the search range [{lo:.4g}, {hi:.4g}]")
    write_axis(mav, axis, orig)
    dur = now() - t0
    pct = verdict[1] / verdict[3] * 100
    print(f"{'[OK] significant' if verdict[0] else '! not significant'}: {pct:+.1f}% (2·SE {verdict[2]:.3f}), {dur:.0f} s of flight\n"
          f"   Found: {fmt_axis(chosen)}")
    return chosen, {"significant": bool(verdict[0]), "improvement_pct": round(pct, 1), "version": 25, "seconds": round(dur),
                    "sim_noise": args.sim_noise, "date": time.strftime("%Y-%m-%d %H:%M")}


def run_tuning(args):
    axes = args.axes
    simulate_axis(np.ones(12), np.array([100, .01, .001, 1, .1, 1.]), np.zeros(9), np.zeros(9), NOISE[:9])  # compile before takeoff
    mav = connect(args.connect)
    require_sim(mav)
    if args.condition == "loaded":
        require_payload(mav)
    orig = {a: d["values"] for a, d in load_defaults(mav, axes).items()}
    if not args.yes:
        input("Press Enter: the vehicle will take off and start the tests (Ctrl+C stops)...")
    outdir = os.path.abspath(f"autotune_{args.condition or 'any'}_{time.strftime('%Y%m%d_%H%M%S')}")
    os.makedirs(outdir)
    rows, found = [], {}
    guard = set_guard(mav, False)
    try:
        apply_sim_noise(mav, args.sim_noise)
        for a in axes:
            write_axis(mav, a, orig[a])
        if args.condition == "loaded":
            land_if_flying(mav)
        if args.condition:
            gripper_cmd(mav, GRIP_GRAB if args.condition == "loaded" else GRIP_RELEASE)
            sim_sleep(2)
        arm_and_takeoff(mav, TARGET_ALT)
        home = (*get_xy(mav), TARGET_ALT)
        goto_hold(mav, *home, settle=0.5)
        print(f"   hover throttle: {hover_throttle(mav):.0f}%")
        t0 = now()
        for a in axes:
            found[a], meta = tune_axis(mav, a, orig[a], home, args, rows)
            if args.condition:
                save_table(args.table, args.condition, a, found[a], meta)
        print(f"\nTuning {', '.join(axes)}: {now() - t0:.0f} s of flight")
    except KeyboardInterrupt:
        print("\nInterrupted by the user")
    except Exception as e:
        print(f"\n[X] Error: {e}")
    finally:
        mav = relink(mav, args.connect)
        for a in axes:
            try:
                write_axis(mav, a, orig[a])
            except Exception as e:
                print(f"[X] COULD NOT restore {a} ({e}). Set it by hand in Mission Planner!")
        end_tests(mav, guard)
        if rows:
            with open(os.path.join(outdir, "tests.csv"), "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
    print(f"Data: {outdir}")
    found = {a: v for a, v in found.items() if v != orig[a]}
    if found and not args.yes and input("Write the found gains to the vehicle? (y/n): ").strip().lower() == "y":
        for a, v in found.items():
            write_axis(mav, a, v)
        print("Written.")


# ---------------- REAL VEHICLE: SYSTEM ID LOG ANALYSIS ----------------
# The script does not connect to the vehicle. The pilot flies in System ID mode, the autopilot writes a log,
# and here a model is built from it and a SMALL step from the current gains is suggested.
FIT_MAX = 0.3            # if the model differs from the flight by more, suggest nothing
REAL_STEP = 1.5          # one pass changes a parameter by at most 1.5 times
REAL_I_MIN = {"roll": 1.0, "pitch": 1.0, "yaw": 0.1}     # I/P not below the ArduPilot rule, otherwise wind holding gets worse
REAL_ANG_P = 12.0        # we do not suggest more on a real frame (unless it is already higher)
SYSID_AXES = {10: "roll", 11: "pitch", 12: "yaw"}      # SID_AXIS: signal straight to the motors


def read_sysid_log(path):
    """.bin -> (parameters, {axis: (t, motor output, gyro rad/s)})."""
    log = mavutil.mavlink_connection(path)
    params, runs, cur, last = {}, {}, None, 0.0
    while True:
        m = log.recv_match(type=["PARM", "SIDS", "SIDD", "RATE"])
        if m is None:
            break
        typ = m.get_type()
        if typ == "PARM":
            if cur is None:                 # parameters the test was flown with
                params[m.Name] = float(m.Value)
        elif typ == "SIDS":
            cur = SYSID_AXES.get(int(m.Ax))
            if cur:
                runs[cur] = []              # a repeated test of the same axis replaces the previous one
        elif typ == "SIDD":
            last = m.TimeUS / 1e6
        elif cur and m.TimeUS / 1e6 - last < 0.1:
            r = {"roll": (m.ROut, m.R), "pitch": (m.POut, m.P), "yaw": (m.YOut, m.Y)}[cur]
            runs[cur].append((m.TimeUS / 1e6, r[0], math.radians(r[1])))
    return params, {a: np.array(d).T for a, d in runs.items() if len(d) > 1000}


def fit_from_record(t, u, gyro, gyro_hz):
    """
    The recorded PID output is fed to the model "motor + frame + gyro filter", and the model is fitted
    so that its gyro curve matches the measured one. -> (AxisModel parameters, relative curve error).
    Slow changes (< 0.4 Hz: wind, trim) are removed from both curves in the same way.
    """
    fs = round(1 / SIM_DT)
    x = np.arange(t[0], t[-1], SIM_DT)
    slow, fast = signal.butter(2, 0.4, "high", fs=fs), signal.butter(2, 10, "high", fs=fs)
    meas = signal.lfilter(*slow, np.interp(x, t, gyro - gyro.mean()))[fs:]
    u = u - u.mean()
    w0, size = 2 * np.pi * gyro_hz, float(np.std(meas))
    if size < 0.01 or np.std(u) < 0.002:
        raise ValueError("too little useful signal in the record")

    def simulate(q):
        k, tau, delay, damp = np.exp(q)
        den = np.polymul(np.polymul([tau, 1], [1, damp]), [1 / w0 ** 2, math.sqrt(2) / w0, 1])
        num, den, _ = signal.cont2discrete(([k], den), SIM_DT, "bilinear")
        return signal.lfilter(*slow, signal.lfilter(num[0], den, np.interp(x - delay - SIM_DT / 2, t, u)))[fs:]
    lo_hi = np.log(np.array([MODEL_BOUNDS[k] for k in ("K", "tau", "delay", "damp")], float)).T
    fits = [least_squares(lambda q: (simulate(q) - meas) / size / math.sqrt(len(meas)), np.log([k, tau, 0.005, 1.0]),
                          bounds=lo_hi, diff_step=0.01) for k in (5, 50, 300) for tau in (0.01, 0.06)]
    best = min(fits, key=lambda r: r.cost)
    # gyro noise: the fast part of the difference, rescaled to the full bandwidth
    hiss = np.std(signal.lfilter(*fast, meas - simulate(best.x))[fs:])
    noise = hiss / math.sqrt(max(0.02, (min(1.11 * gyro_hz, 45) - 10) / (fs / 2)))
    return np.array([*np.exp(best.x), np.clip(noise, *MODEL_BOUNDS["noise"]), 1.0]), math.sqrt(2 * best.cost)


def ideal_maneuvers(axis, push_amp):
    """The same maneuvers as in flight, but on paper: for a search on the model only."""
    c = AXES[axis]
    ta, tp = np.arange(0, 2 * c["hold"] + c["back"], 1 / CMD_HZ), np.arange(0, 6.0, 1 / CMD_HZ)
    cmd = np.where(ta < c["hold"], c["step"], np.where(ta < 2 * c["hold"], -c["step"], 0.0))
    return ({"t": ta, "cmd": cmd, "delay": 0.0, "doublet": True},
            {"t": tp, "cmd": 0 * tp, "delay": 0.0, "calm": 3.0, "pushes": [(3.0, push_amp, 300), (4.5, -push_amp, 300)]})


def small_step(model, now_v):
    """Best gains on the model within safe limits around the current ones. -> (gains, predicted Cost)."""
    axis, c = model.axis, model.c
    da, dp = ideal_maneuvers(axis, 0.15 * model.p[0])
    model.data = [(now_v, da, dp, None)]

    def near(v, lo, hi):
        return [max(lo, v / REAL_STEP), max(lo * 1.01, min(hi, v * REAL_STEP))]
    ratio = near(now_v["I"] / now_v["P"], *c["I_RATIO"])
    ratio = [min(max(ratio[0], REAL_I_MIN[axis]), 0.99 * ratio[1]), ratio[1]]
    bounds = [near(now_v["P"], *c["P"]), ratio,
              near(now_v["ANG_P"], 1.0, max(REAL_ANG_P, now_v["ANG_P"])),
              near(now_v["ACC"], c["ACC"][0], max(now_v["ACC"], 0.5 * math.degrees(model.p[0])))]
    if c["tune_d"]:
        bounds.append(near(now_v["D"], *c["D"]))

    def make(x):
        return {"P": x[0], "I": x[0] * x[1], "D": x[4] if c["tune_d"] else now_v["D"], "ANG_P": x[2], "ACC": x[3]}
    # if the start is already out of limits, one small step cannot reach them: ask for at least 10 % more margin
    return model.optimize(now_v, np.array(bounds, float), make, seed=0, ms_max=max(MS_MAX, 0.9 * model.sensitivity(now_v)))


def tune_from_log(path):
    params, runs = read_sysid_log(path)
    if not runs:
        raise SystemExit("[X] The log has no System ID tests with SID_AXIS = 10, 11 or 12.")
    new, old = {}, {}
    for axis, (t, u, gyro) in runs.items():
        c, code = AXES[axis], AXES[axis]["code"]
        acc_name, acc_k = (f"ATC_ACC_{c['acc']}_MAX", 1.0)
        if acc_name not in params:
            acc_name, acc_k = f"ATC_ACCEL_{c['acc']}_MAX", 100.0
        names = {**{k: f"ATC_RAT_{code}_{k}" for k in "PID"}, "ANG_P": f"ATC_ANG_{code}_P", "ACC": acc_name}
        now_v = {k: params[n] / (acc_k if k == "ACC" else 1) for k, n in names.items()}
        flt = {k: params[f"ATC_RAT_{code}_{k}"] for k in ("FLTT", "FLTE", "FLTD")}
        flt["tc"] = params.get("PILOT_Y_RATE_TC" if axis == "yaw" else "ATC_INPUT_TC", 0) or 10 * SIM_DT
        flt["gyro"] = params["INS_GYRO_FILTER"]
        model = AxisModel(axis, flt)
        try:
            model.p, err = fit_from_record(t, u, gyro, flt["gyro"])
        except ValueError as e:
            print(f"\n{axis.upper()}: ! {e}. Increase SID_MAGNITUDE or SID_T_REC and fly again.")
            continue
        best, pred = small_step(model, now_v)
        print(f"\n{'=' * 20} {axis.upper()} {'=' * 20}\n"
              f"Model from {t[-1] - t[0]:.0f} s of log: K={model.p[0]:.0f} rad/s², motor lag "
              f"{1000 * (model.p[1] + model.p[2]):.0f} ms, curve error {100 * err:.0f}%\n"
              f"   Now        : {fmt_axis(now_v)}")
        if err > FIT_MAX:
            print("   ! The model does not match the log, nothing is suggested. Check vibrations and fly again.")
            continue
        if pred > 0.97:
            print("   [OK] Nothing better within safe limits, keep the current gains.")
            continue
        print(f"   Try        : {fmt_axis(best)}\n   Stability margin Ms: now {model.sensitivity(now_v):.2f}, will be {model.sensitivity(best):.2f} (should be ≤ {MS_MAX:.0f})\n   Prediction on the model: error and jitter together {100 * (pred - 1):+.0f}%")
        for k, n in names.items():
            f = acc_k if k == "ACC" else 1
            new[n], old[n] = best[k] * f, params[n]
    if not new:
        return
    base = os.path.splitext(os.path.basename(path))[0]
    for suffix, vals in (("new", new), ("old", old)):
        with open(f"{base}_{suffix}.param", "w", encoding="utf-8") as f:
            f.writelines(f"{n},{v:.6g}\n" for n, v in vals.items())
    print(f"\n{base}_new.param: to try, {base}_old.param: to go back.\n"
          "   Mission Planner: Config -> Full Parameter List -> Load from file -> Write Params.\n"
          "   This is one small step. First takeoff: low, in STABILIZE. If the motors buzz, shake or get hot,\n"
          "   land at once and load _old back. If all is well, fly System ID again and take the next step.")


# ---------------- PREPARATION: --setup, --check, --restore ----------------
HERE = os.path.dirname(os.path.abspath(__file__))
XT_VERSION = 26          # same as VERSION in xtune.lua: an old script/Lua pair would not understand each other
HEAP = 200000
VIBE_WARN, VIBE_MAX = 30.0, 60.0      # m/s²: limits from the ArduPilot documentation


def param_or(mav, name, default=None):
    try:
        return read_param(mav, name)
    except RuntimeError:
        return default


def ask(mav, msg_id, mtype):
    """One message on request. None: the autopilot did not send it."""
    for _ in range(3):
        mav.mav.command_long_send(mav.target_system, mav.target_component,
                                  mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, msg_id, 0, 0, 0, 0, 0, 0)
        m = mav.recv_match(type=mtype, blocking=True, timeout=2)
        if m:
            return m


def confirm(args, question):
    return args.yes or input(f"{question} (y/n): ").strip().lower() == "y"


def tuning_switch(mav):
    """({channel: RCx_OPTION}, channel of the tuning switch or None)."""
    opts = {ch: param_or(mav, f"RC{ch}_OPTION", 0) for ch in range(5, 13)}
    return opts, next((ch for ch, v in opts.items() if v == 300), None)


def vibration(mav):
    m = ask(mav, mavutil.mavlink.MAVLINK_MSG_ID_VIBRATION, "VIBRATION")
    if not m:
        raise RuntimeError("The autopilot did not report vibration")
    return max(m.vibration_x, m.vibration_y, m.vibration_z)


def check_ready(mav):
    """Prints what is ready and what is not. -> can tuning start."""
    bad = []

    def item(ok, good, fix):
        print(f"   [OK] {good}" if ok else f"   [X]  {fix}")
        if not ok:
            bad.append(fix)

    print("Readiness check")
    t0 = now()
    while not has_param(mav, "XT_STATE") and now() - t0 < 15:      # after a reboot Lua does not start at once
        sim_sleep(1)
    lua = param_or(mav, "XT_STATE") is not None
    item(lua, "xtune.lua is running", "xtune.lua is not running: run --setup")
    if lua:
        item(param_or(mav, "XT_VER") == XT_VERSION, "xtune.lua version is correct", "the autopilot has an old xtune.lua: run --setup")
    item(param_or(mav, "SCR_HEAP_SIZE", 0) >= 150000, "enough memory for Lua", "not enough memory for Lua: run --setup")
    item(not param_or(mav, "PGRD_ENABLE", 0), "pid_guard.lua is not in the way", "pid_guard.lua is on: run --setup or set PGRD_ENABLE=0")
    ch = tuning_switch(mav)[1]
    rc = ask(mav, mavutil.mavlink.MAVLINK_MSG_ID_RC_CHANNELS, "RC_CHANNELS")
    pos = getattr(rc, f"chan{ch}_raw") if rc and ch else 0
    if not ch:
        item(False, "", "no tuning switch: run --setup")
    else:
        item(0 < pos < 1300, f"the switch on channel {ch} is down",
             f"the switch on channel {ch} is up: put it down" if 0 < pos < 65535 else f"no transmitter signal on channel {ch}: turn the transmitter on")
    for a in AXES:
        n = acc_param(mav, a)[0]
        if read_param(mav, n) <= 0:
            item(False, "", f"{n} = 0: set an acceleration (Initial Parameter Setup), otherwise {a} will not be tuned")
    t0, fix = now(), 0
    while fix < 3 and now() - t0 < 40:                 # after a reboot the GPS searches for satellites again
        gps = ask(mav, mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, "GPS_RAW_INT")
        fix = gps.fix_type if gps else 0
        if fix < 3:
            sim_sleep(1)
    item(fix >= 3, "GPS has a fix", "GPS has no fix yet: wait under open sky")
    if mav.motors_armed():
        v = vibration(mav)
        item(v < VIBE_WARN, f"vibrations are normal ({v:.0f} m/s²)", f"vibrations {v:.0f} m/s², should be below {VIBE_WARN:.0f}: check the propellers and the notch filter")
    else:
        t0, why = now(), ["?"]
        while why and now() - t0 < 30:                 # right after a start the sensors and the EKF are still getting ready
            mav.mav.command_long_send(mav.target_system, mav.target_component,
                                      mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS, 0, 0, 0, 0, 0, 0, 0, 0)
            why, t1 = [], now()
            while now() - t1 < 4:
                m = mav.recv_match(type="STATUSTEXT", blocking=True, timeout=0.5)
                if m and m.text.startswith("PreArm") and m.text not in why:
                    why.append(m.text)
        item(not why, "the autopilot is ready to arm", "the autopilot is not ready: " + "; ".join(why))
        print("   - vibrations are visible only in flight: they are checked when tuning starts")
    print("[OK] READY to tune" if not bad else f"[X] NOT READY: fix {len(bad)} and run --check again")
    return not bad


def setup(args):
    """Everything for tuning from the switch in one command: parameters, xtune.lua, reboot, check."""
    mav = connect(args.connect, hz=4, baud=args.baud)
    if mav.motors_armed():
        raise SystemExit("[X] The motors are armed. Land and disarm.")
    if param_or(mav, "SCR_ENABLE") is None:
        raise SystemExit("[X] No SCR_ENABLE: this board or firmware has no Lua, tuning from the switch is impossible.")
    opts, ch = tuning_switch(mav)
    if not ch:
        mode_ch = param_or(mav, "FLTMODE_CH", 5)
        free = [c for c, v in opts.items() if v == 0 and c != mode_ch]
        if not free:
            raise SystemExit("[X] All channels 5-12 are taken. Free one: RCx_OPTION = 0.")
        ch = 7 if 7 in free else free[0]
        while not args.yes:
            answer = input(f"Channel of a free transmitter switch, free: {free} [Enter: {ch}]: ").strip()
            if not answer or answer.isdigit() and int(answer) in free:
                ch = int(answer or ch)
                break
    want = {"SCR_ENABLE": 1, "SCR_HEAP_SIZE": HEAP, f"RC{ch}_OPTION": 300}
    if param_or(mav, "PGRD_ENABLE"):
        want["PGRD_ENABLE"] = 0
    have = {n: param_or(mav, n, 0) for n in want}
    want = {n: v for n, v in want.items() if have[n] != v and not (n == "SCR_HEAP_SIZE" and have[n] >= v)}
    print("Will be changed:" + "".join(f"\n   {n}: {have[n]:g} → {v:g}" for n, v in want.items())
          + "\n   xtune.lua uploaded, " + ("autopilot rebooted" if want else "Lua scripts restarted"))
    if not confirm(args, "Continue?"):
        return
    for n, v in want.items():
        write_param(mav, n, v)
    upload_lua(mav, os.path.join(HERE, "xtune.lua"), args.lua_dir)
    reboot = bool(want) or not restart_lua(mav)        # changed parameters act only after a reboot
    if reboot:
        mav = reboot_and_reconnect(mav, args.connect, args.baud)
    ready = check_ready(mav)
    if reboot:
        print("   Mission Planner may have disconnected after the reboot: press Connect in it.")
    print(f"   Tuning switch: channel {ch}." + (" Next: --assist" if ready else "")
          + (", or --demo without a transmitter" if ready and param_or(mav, "SIM_TWIST_TIME") is not None else ""))


def board_id(mav):
    """Board number: gains of one vehicle must not be restored to another."""
    m = ask(mav, mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, "AUTOPILOT_VERSION")
    if not m:
        raise RuntimeError("The autopilot did not report its board number")
    return f"{zlib.crc32(bytes(m.uid2) + struct.pack('<Q', m.uid)):08x}"


def load_backup(path):
    with open(path, encoding="utf-8") as f:
        return {n: float(v) for n, v in (line.split(",") for line in f if line.strip())}


def backups(board):
    return sorted(glob.glob(os.path.join(HERE, "backups", f"{board}_*.param")))


def backup(mav, orig):
    """Gains from before tuning -> backups/BOARD_DATE.param (the same contents are not written twice)."""
    vals = {n: float(f"{orig[a][k] * s:.6g}") for a in orig for k, (n, s) in axis_param_names(mav, a).items()}
    board = board_id(mav)
    last = backups(board)[-1:]
    if last and load_backup(last[0]) == vals:
        return
    path = os.path.join(HERE, "backups", f"{board}_{time.strftime('%Y%m%d_%H%M%S')}.param")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.writelines(f"{n},{v:.6g}\n" for n, v in vals.items())
    print(f"Old gains saved: {path}  (to go back: --restore)")


def restore(args):
    """Restores the gains from before tuning."""
    mav = connect(args.connect, hz=4, baud=args.baud)
    if mav.motors_armed():
        raise SystemExit("[X] The motors are armed. Land and disarm.")
    board = board_id(mav)
    mine = backups(board)
    if not (args.restore or mine):
        raise SystemExit("[X] There are no saved gains for this vehicle (backups folder).")
    path = args.restore or mine[-1]
    if not os.path.basename(path).startswith(board):
        raise SystemExit(f"[X] {path} is from another vehicle. This one needs {board}_*.param files.")
    old = load_backup(path)
    diff = {n: (read_param(mav, n), v) for n, v in old.items()}
    diff = {n: x for n, x in diff.items() if abs(x[0] - x[1]) > 1e-5 * max(1, abs(x[1]))}
    print(f"{path}" + "".join(f"\n   {n}: {a:.6g} → {b:.6g}" for n, (a, b) in diff.items()))
    if len(mine) > 1:
        print("   Older copies: " + ", ".join(os.path.basename(p) for p in mine[:-1]) + "  (--restore FILE)")
    if not diff:
        print("[OK] The vehicle already has these gains.")
    elif confirm(args, "Restore?"):
        for n, (_, v) in diff.items():
            write_param(mav, n, v)
        print("[OK] Restored and saved in the autopilot.")


# ---------------- REAL VEHICLE: AUTOMATIC, FROM THE TRANSMITTER SWITCH ----------------
# xtune.lua on the autopilot flies the vehicle. Here we only download the maneuver record, build the model and
# write the XT_* parameters; no control commands at all. How the switch works: see the top of xtune.lua.
XT_FILE = "xtune.bin"
XT_FLY, XT_ACCEPT, XT_OSC = 10, 10, 20      # jobs "maneuver", "accept axis" (10 + axis); reply "oscillation" (20 + axis)
XT_IDLE, XT_TUNE, XT_PAUSE, XT_DONE = 0, 1, 2, 3
XT_AXIS = {"roll": 1, "pitch": 2, "yaw": 3}
XT_STEP = {"roll": 15.0, "pitch": 15.0, "yaw": 20.0}     # same as MAN in xtune.lua
XT_LEVEL_S = 1.5         # same as LEVEL_S in xtune.lua: calm at the start of the record
XT_START = {"roll": 1.5, "pitch": 1.5, "yaw": 5.0}      # LEVEL_S + the start from MAN: first step of the axis
XT_REC_S = 14.0          # the maneuver takes 15 s, or 18.5 s with yaw
XT_REC_HZ = 25           # the sweep reaches 12 Hz. Usually 100 samples per second, about 32 in SITL on Windows
XT_TRIES = 3             # how many times a failed maneuver is repeated (wind, SD card)
LINK_S = 45.0            # how long we wait for a lost link; the autopilot waits 60 s for the computer
JIT_REST = 2.5           # µs: the record holds the jitter of one axis only; the rest (1.8–3.4 in SITL altogether) adds up in squares


class TuningStopped(Exception):
    """The pilot or the autopilot stopped tuning; xtune.lua has already restored the old gains."""


class CannotFly(Exception):
    """The maneuver does not work out (wind, SD card). Axes that are already done are kept."""


def reopen(mav):
    """TCP between WSL and Windows sometimes dies silently and does not recover: open the connection again."""
    if not isinstance(mav, mavutil.mavtcp) or time.monotonic() - CLOCK.wall_last < 5:
        return
    try:
        s = socket.create_connection(mav.destination_addr, 5)
    except OSError:
        return
    print("   connection lost, reconnecting")
    s.setblocking(False)
    old, mav.port, mav.fd = mav.port, s, s.fileno()
    old.close()                        # only after this SITL accepts the new connection


def patient(f, *args):
    """f(*args), but a link lost for a few seconds does not break the tuning."""
    end = now() + LINK_S
    while True:
        try:
            return f(*args)
        except RuntimeError as e:
            if now() > end:
                raise RuntimeError(f"No link to the autopilot for {LINK_S:.0f} s ({e})")
            reopen(CLOCK.mav)


def better(new, old):
    """Is the measured (step, jitter) better: same weights as in Cost, but no push: the maneuver has none."""
    return (W_TRACK * new[0] / old[0] + W_JIT * math.hypot(new[1], JIT_REST) / math.hypot(old[1], JIT_REST)
            < W_TRACK + W_JIT)


def parse_record(data):
    """xtune.bin -> {axis: (t s, command °, angle °, gyro rad/s, PID output)}."""
    if len(data) < 28 or (len(data) - 2) % 26:
        raise ValueError(f"corrupted record ({len(data)} bytes)")
    r = np.frombuffer(data[2:], "<i2").reshape(-1, 13) / np.array([1000] + [100, 100, 3000, 30000] * 3)
    if r[-1, 0] < XT_REC_S:
        raise ValueError(f"the record is cut at {r[-1, 0]:.1f} s of 15-18")
    if len(r) / r[-1, 0] < XT_REC_HZ:
        raise ValueError(f"the record is too sparse ({len(r) / r[-1, 0]:.0f} samples per second)")
    return {a: (r[:, 0], *r[:, 4 * i - 3:4 * i + 1].T) for a, i in XT_AXIS.items()}


def score_record(rec, axis):
    """Measured in flight: (step error, motor jitter)."""
    t, cmd, ang, _, u = rec
    c, calm, start = AXES[axis], t < XT_LEVEL_S, XT_START[axis]
    w = (t >= start) & (t < start + 2 * c["hold"] + c["back"])
    track = score_angle({"t": t[w] - start, "cmd": cmd[w], "angle": ang[w], "delay": 0.0, "doublet": True,
                         "step": XT_STEP[axis], "aborted": False, "st": [], "pwm": []}, axis)["track"]
    return track, motor_jitter({"st": t[calm], "pwm": 500 * u[calm, None]}, 0.0, XT_LEVEL_S)


def plan(axis, rec, flt, best):
    """Computation for one axis between maneuvers (in a separate process). -> (model, error, candidate or None, explanation)."""
    try:
        p, err = fit_from_record(rec[0], rec[4], rec[3], flt["gyro"])
    except ValueError as e:
        return np.ones(6), 9.0, None, str(e)
    if err > FIT_MAX:
        return p, err, None, "the model does not match the flight (SITL before 4.8: use speed ×1)"
    model = AxisModel(axis, flt)
    model.p = p
    cand, pred = small_step(model, best)
    if pred > (0.99 if axis == "yaw" else 0.97):         # yaw: overshoot goes down in small steps
        return p, err, None, "nothing better within safe limits"
    return p, err, cand, f"Ms {model.sensitivity(best):.2f} → {model.sensitivity(cand):.2f}"


def prepare():
    """Processes that compute three axes at once; compilation happens before takeoff."""
    if hasattr(os, "nice"):
        os.nice(19)   # if the autopilot runs on the same Raspberry Pi, it is more important
    pool = ProcessPoolExecutor(len(AXES))
    check_speed(pool, quiet=True)
    return pool


SPEED_OK_S = 30


class Assistant:
    def __init__(self, mav):
        self.found = {}      # accepted gains of the axes
        self.mav, self.seq = mav, int(patient(read_param, mav, "XT_SEQ"))

    def state(self):
        return int(patient(read_param, self.mav, "XT_STATE"))

    def order(self, cmd, vals=None):
        """Gives a job and waits for the result. 1 done, 21..23 oscillation, 4 rejected; repeats a job interrupted by a pause."""
        failed = 0
        while True:
            for k, v in (vals or {}).items():
                patient(write_param, self.mav, f"XT_{k}", v)
            patient(write_param, self.mav, "XT_CMD", cmd)
            self.seq = self.seq % 30000 + 1
            patient(write_param, self.mav, "XT_SEQ", self.seq)
            while int(patient(read_param, self.mav, "XT_ACK")) != self.seq:
                st = self.state()
                if cmd in (4, 5) and st in (XT_IDLE, XT_DONE):
                    return 1
                if st in (XT_IDLE, XT_DONE):
                    raise TuningStopped
                sim_sleep(0.3)
            res = int(patient(read_param, self.mav, "XT_RES"))
            if res == 5:
                failed += 1
                print(f"   ! maneuver failed ({failed} of {XT_TRIES}): the wind prevents a hover or the file cannot be written to the SD card")
                if failed == XT_TRIES:
                    raise CannotFly("The maneuver does not work out, see the autopilot messages for the reason (XT: ...)")
                continue
            if res != 3:
                return res
            print("   paused, waiting for the pilot to release the sticks")
            while (st := self.state()) != XT_TUNE:
                if st != XT_PAUSE:
                    raise TuningStopped
                sim_sleep(0.5)

    def record(self):
        from pymavlink import mavftp
        for _ in range(3):
            got, ftp = [], mavftp.MAVFTP(self.mav, self.mav.target_system, self.mav.target_component)
            usual = ftp.ftp_settings.idle_detection_time

            def done(fh):
                ftp.ftp_settings.idle_detection_time = usual   # closing a session in pymavlink waits only 5 s
                got.append(fh.read() if fh else b"")
            ftp.ftp_settings.idle_detection_time = 30   # after 3.7 s pymavlink aborts even a live download, not enough for a radio link
            ftp.cmd_get([XT_FILE], callback=done)
            ftp.process_ftp_reply("get", timeout=40)
            try:
                if got and int.from_bytes(got[0][:2], "little") == self.seq:
                    return parse_record(got[0])
            except ValueError as e:
                print(f"   ! {e}, downloading again")
        raise RuntimeError("Could not download the maneuver record")

    def fly(self, todo):
        """Maneuver on all axes of todo at once -> records. Oscillating or rejected axes disappear from todo."""
        while todo:
            for a, v in list(todo.items()):
                if self.order(XT_AXIS[a], v) != 1:
                    print(f"   {a}: ! the autopilot rejected the gains, the axis is finished")
                    del todo[a]
            res = self.order(XT_FLY) if todo else 0
            if res == 1:
                return self.record()
            for a in [a for a in todo if res == XT_OSC + XT_AXIS[a]] or list(todo):
                print(f"   {a}: oscillation, keeping the previous gains")
                del todo[a]
        return {}

    def tune(self, orig, flt, rounds, pool):
        """Tunes all axes at once; accepted gains go to self.found."""
        t0, todo, first, prev = now(), dict(orig), {}, {}
        for it in range(rounds + 2):
            rec = self.fly(todo)
            for a, cand in list(todo.items()):
                track, jit = new = score_record(rec[a], a)
                print(f"   {now() - t0:4.0f} s  {a}: step={track:.3f} jitter={jit:.1f} µs")
                if a not in first:
                    first[a] = new
                elif not better(new, prev[a]) or jit > max(1.5 * first[a][1], first[a][1] + 2):
                    print(f"   {a}: not better or too much jitter, keeping the previous gains")
                    del todo[a]
                    continue
                elif self.order(XT_ACCEPT + XT_AXIS[a]) != 1:
                    raise RuntimeError("The autopilot did not accept the gains")
                else:
                    self.found[a] = cand
                prev[a] = new
            if it >= rounds:                 # yaw has the longest way from the defaults: one more maneuver for it
                todo = {a: v for a, v in todo.items() if a == "yaw" and it == rounds}
            if not todo:
                break
            plans = {a: pool.submit(plan, a, rec[a], flt[a], self.found.get(a, orig[a])) for a in todo}
            todo = {}
            for a, f in plans.items():
                p, err, cand, why = f.result()
                print(f"   {a}: model K={p[0]:.0f} rad/s², lag {1000 * (p[1] + p[2]):.0f} ms, curve error {100 * err:.0f}%\n"
                      f"   {a}: " + (f"trying {fmt_axis(cand)}  ({why})" if cand else why))
                if cand:
                    todo[a] = cand
        for a, v in self.found.items():
            print(f"[OK] {a}: {fmt_axis(v)}\n   step {first[a][0]:.3f} → {prev[a][0]:.3f}")


def assist(args):
    """Helper for xtune.lua. The pilot (switch) and the autopilot are in control; here we only compute."""
    pool = prepare()
    mav = connect(args.connect, hz=4, baud=args.baud)   # a radio link is narrow, and the maneuver record comes as a file
    if param_or(mav, "XT_VER") != XT_VERSION:
        raise SystemExit("[X] xtune.lua is not running or its version is old. Run --setup.")
    if not mav.motors_armed():
        check_ready(mav)
    print("Take off, switch to Loiter and move the tuning switch up. Waiting... (Ctrl+C to exit)")
    serve(mav, args, pool)


def serve(mav, args, pool):
    """Waits for the switch and runs one tuning. -> ({axis: old}, {axis: new})."""
    a, orig = Assistant(mav), {}
    while a.state() != XT_TUNE:
        sim_sleep(0.5)
    t0, found = now(), a.found
    try:
        orig = {x: patient(read_axis, mav, x) for x in args.axes}
        flt = {x: patient(read_filters, mav, x) for x in args.axes}
        for x, v in orig.items():
            print(f"   {x}: {fmt_axis(v)}")
        backup(mav, orig)
        vibe = patient(vibration, mav)
        if vibe > VIBE_WARN:
            print(f"! Vibrations {vibe:.0f} m/s², should be below {VIBE_WARN:.0f}: check the propellers and the notch filter")
        try:
            if vibe > VIBE_MAX:
                raise CannotFly(f"Vibrations above {VIBE_MAX:.0f} m/s²: the model would be wrong, tuning cancelled")
            a.tune(orig, flt, args.rounds, pool)
        except CannotFly as e:
            print(f"\n! {e}. Finishing with what is already done.")
        a.order(4 if found else 5)
    except TuningStopped:
        print("\nTuning was stopped on the vehicle. The autopilot restored the old gains.")
        return orig, {}
    except (KeyboardInterrupt, Exception) as e:
        print(f"\n[X] {type(e).__name__}: {e}\n   The vehicle holds position with the old gains; in a minute it will switch to Loiter by itself.")
        return orig, {}
    print(f"\n{now() - t0:.0f} s of flight")
    if not found:
        print("No better gains found, keeping the old ones.")
        return orig, {}
    if args.condition:
        for axis, v in found.items():
            save_table(args.table, args.condition, axis, v, {"significant": True, "version": 25, "stages": "assist",
                                                             "date": time.strftime("%Y-%m-%d %H:%M")})
    print("[OK] Done. The vehicle is in Loiter with the OLD gains.\n"
          "   To test the new ones: switch down, then up.\n"
          "   To save: land and disarm with the switch UP. To discard: switch down.")
    return orig, found


def demo(args):
    """The whole way of the pilot in the simulator without a transmitter: takeoff, switch, tuning, test, save. Everything is restored at the end."""
    pool = prepare()
    mav = connect(args.connect, hz=4)
    require_sim(mav)
    ch = tuning_switch(mav)[1]
    if param_or(mav, "XT_VER") != XT_VERSION or not ch:
        raise SystemExit("[X] The simulator is not prepared. Run --setup first.")
    up, landed = threading.Event(), threading.Event()
    pilot = mavutil.mavlink.MAVLink(mav, srcSystem=255)      # RC override is accepted only from "ground station" 255

    def hold_sticks():
        while not landed.wait(0.1):
            rc = [1500] * 4 + [65535] * 8
            rc[ch - 1] = 2000 if up.is_set() else 1000
            pilot.rc_channels_override_send(mav.target_system, mav.target_component, *rc)

    def switch(pos, text):
        print(f"{text}")
        (up.set if pos else up.clear)()
        sim_sleep(3)

    orig, found = {}, {}
    rc_time = read_param(mav, "RC_OVERRIDE_TIME")
    try:
        write_param(mav, "RC_OVERRIDE_TIME", LINK_S)     # here the transmitter goes over TCP too: a lost link must not stop the demo
        arm_and_takeoff(mav, TARGET_ALT)
        threading.Thread(target=hold_sticks, daemon=True).start()
        sim_sleep(1)
        set_mode(mav, "LOITER")
        sim_sleep(3)
        switch(True, "Switch up: tuning")
        orig, found = serve(mav, args, pool)
        if found:
            switch(False, "Switch down")
            switch(True, "Switch up: flying with the new gains")
            sim_sleep(5)
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        if not found:
            up.clear()
        reopen(mav)
        write_param(mav, "RC_OVERRIDE_TIME", rc_time)
        land_if_flying(mav)          # the switch is up, so the new gains are saved
        sim_sleep(2)
        landed.set()
        saved = found and all(math.isclose(v, found[a][k], rel_tol=1e-3) for a in found for k, v in read_axis(mav, a).items())
        for a, v in orig.items():
            write_axis(mav, a, v)
    print(("[OK] The autopilot saved the new gains after landing" if saved else "No new gains were saved")
          + "; demo finished, the original gains are restored.")


def check_speed(pool, quiet=False):
    """Is this computer fast enough: the same computation as between maneuvers, on an artificial record. No vehicle. -> s."""
    t = np.arange(0, 15, 0.01)
    u = 0.05 * signal.chirp(t, 0.5, 15, 12)
    gyro = signal.lsim(([200.0], np.polymul([0.03, 1], [1, 1])), u, t)[1] + np.random.default_rng(0).normal(0, 0.02, len(t))
    flt = {"FLTT": 20.0, "FLTE": 0.0, "FLTD": 20.0, "tc": 0.15, "gyro": 40.0}
    now_v = {"P": 0.135, "I": 0.135, "D": 0.0036, "ANG_P": 4.5, "ACC": 1100.0}
    w0 = time.monotonic()
    for f in [pool.submit(plan, a, (t, u, u, gyro, u), flt, now_v) for a in AXES]:
        f.result()
    took = time.monotonic() - w0
    if not quiet:
        print(f"{'[OK] Fast enough' if took < SPEED_OK_S else '[X] TOO SLOW for --assist'}: three axes in {took:.1f} s, "
              f"the limit is {SPEED_OK_S} s (the autopilot waits 60 s, the rest is for the record download).")
    return took


# ---------------- COMPARISON WITH AUTOTUNE ----------------
EXTRA_SUFFIXES = ("FLTD", "FLTT", "FLTE", "FF")   # filters/FF that AUTOTUNE may change too


def read_extras(mav, axis):
    return {n: read_param(mav, n) for n in (f"ATC_RAT_{AXES[axis]['code']}_{x}" for x in EXTRA_SUFFIXES)}


def rc_center(mav, thr=1500):
    mav.mav.rc_channels_override_send(mav.target_system, mav.target_component,
                                      1500, 1500, thr, 1500, 65535, 65535, 65535, 65535)


def run_autotune(mav, axes):
    """
    Runs the built-in ArduPilot AUTOTUNE on the given axes (SITL):
    takeoff -> LOITER -> AUTOTUNE (sticks centred with RC override) -> Success ->
    landing and disarming in AUTOTUNE mode (this is how the autopilot saves the gains).
    """
    mask = sum({"roll": 1, "pitch": 2, "yaw": 4}[a] for a in axes)
    write_param(mav, "AUTOTUNE_AXES", mask)
    arm_and_takeoff(mav, TARGET_ALT)
    home = (*get_xy(mav), TARGET_ALT)
    goto_hold(mav, *home)
    set_mode(mav, "LOITER", rc=True)
    for _ in range(30):
        rc_center(mav)
        sim_sleep(0.1)
    set_mode(mav, "AUTOTUNE", rc=True)
    print("ArduPilot AUTOTUNE started (Mission Planner shows 'AutoTune: ...')")
    t0, last, ok = now(), 0.0, False
    while now() - t0 < 1800:
        if now() - last > 0.1:
            rc_center(mav)
            last = now()
        m = mav.recv_match(type="STATUSTEXT", blocking=True, timeout=0.1)
        if m and "AutoTune" in m.text:
            if "%" not in m.text:
                print(f"   {now() - t0:5.0f} s  {m.text}")
            if "Success" in m.text:
                ok = True
                break
            if "Failed" in m.text:
                break
    dur = now() - t0
    if not ok:
        raise RuntimeError("AUTOTUNE did not finish successfully")
    print(f"   AUTOTUNE finished in {dur:.0f} s; landing to save the gains...")
    t1 = now()
    while now() - t1 < 120:
        rc_center(mav, 1100)
        m = mav.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=0.2)
        if m and m.relative_alt < 300:
            break
    for _ in range(40):
        rc_center(mav, 1000)
        sim_sleep(0.1)
    for _ in range(20):
        mav.mav.command_long_send(mav.target_system, mav.target_component,
                                  mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)
        mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if not mav.motors_armed():
            break
    mav.mav.rc_channels_override_send(mav.target_system, mav.target_component, 0, 0, 0, 0, 0, 0, 0, 0)
    sim_sleep(2)
    # run + seconds: the time of one run is shared by all its axes
    return {a: {"values": read_axis(mav, a), "extras": read_extras(mav, a),
                "run": "+".join(axes), "seconds": dur} for a in axes}


def write_config(mav, axis, cfg):
    write_axis(mav, axis, cfg["values"])
    for n, v in cfg["extras"].items():
        write_param(mav, n, v)


def benchmark(args):
    axes = args.axes
    cond = args.condition or "unloaded"
    mav = connect(args.connect)
    require_sim(mav)
    if cond == "loaded":
        require_payload(mav)
    orig = load_defaults(mav, axes)
    mav.mav.srcSystem = 255   # RC override (for AUTOTUNE) is accepted only from MAV_GCS_SYSID = 255
    configs = {"Default": orig}

    # --- our tuner: from the table ---
    if os.path.exists(args.table):
        with open(args.table, encoding="utf-8") as f:
            tab = json.load(f).get(cond, {})
        ours = {}
        for a in axes:
            e = tab.get(AXES[a]["code"])
            if e:
                ours[a] = {"values": {k: e.get(k, orig[a]["values"][k]) for k in LUA_KEYS},
                           "extras": orig[a]["extras"]}
        if ours:
            configs["Our tuner"] = ours
    if "Our tuner" not in configs:
        print(f"! {args.table} has no results for '{cond}', comparing without our tuner")

    results = {}
    guard = set_guard(mav, False)
    try:
        apply_sim_noise(mav, args.sim_noise)
        for a in axes:   # AUTOTUNE has to start from the defaults too
            write_config(mav, a, orig[a])
        if cond == "loaded":
            land_if_flying(mav)
            gripper_cmd(mav, GRIP_GRAB)
        else:
            gripper_cmd(mav, GRIP_RELEASE)
        sim_sleep(2)

        # --- AUTOTUNE ArduPilot ---
        at = None
        if args.run_autotune:
            at = run_autotune(mav, axes)
            merged = {}
            if os.path.exists(args.autotune_file):   # keep the results of the other axes
                with open(args.autotune_file, encoding="utf-8") as f:
                    merged = json.load(f)
            merged.setdefault(cond, {}).update(at)
            with open(args.autotune_file, "w", encoding="utf-8") as f:
                json.dump(merged, f, indent=1, ensure_ascii=False)
            for a in axes:   # back to the defaults: we compare it ourselves
                write_config(mav, a, orig[a])
        elif os.path.exists(args.autotune_file):
            with open(args.autotune_file, encoding="utf-8") as f:
                at = json.load(f).get(cond)
            print(f"AUTOTUNE result for '{cond}' taken from {args.autotune_file}" if at else
                  f"! {args.autotune_file} has no AUTOTUNE for '{cond}', add --run-autotune")
        if at:
            configs["AUTOTUNE"] = {a: at[a] for a in axes if a in at}
            runs = {at[a]["run"]: at[a]["seconds"] for a in axes if a in at}
            print("   AUTOTUNE (" + ", ".join(f"{r}: {t:.0f} s" for r, t in runs.items()) + "): " +
                  "; ".join(f"{a}: {fmt_axis(at[a]['values'])}" for a in axes if a in at))

        arm_and_takeoff(mav, TARGET_ALT)
        home = (*get_xy(mav), TARGET_ALT)
        N = args.repeats
        for a in axes:
            c = AXES[a]
            s1, s2 = c["step"] * 2 / 3, -c["step"] * 5 / 3
            names = [cn for cn in configs if a in configs[cn]]
            for cn in names:
                print(f"{a} / {cn}: {fmt_axis(configs[cn][a]['values'])}")
            for rep_i in range(N):
                # configurations take turns in every round (with a shift), so that drifting conditions affect all equally
                for cn in names[rep_i % len(names):] + names[:rep_i % len(names)]:
                    write_config(mav, a, configs[cn][a])
                    goto_hold(mav, *home)
                    r1 = score_angle(angle_step_test(mav, a, s1), a, OS_WEIGHT)
                    goto_hold(mav, *home)
                    r2 = score_angle(angle_step_test(mav, a, s2), a, OS_WEIGHT)
                    goto_hold(mav, *home)
                    # pushes of a different shape than in the tuner: short strong and long weak
                    r3 = score_push(push_test(mav, a, calm=6.0, pushes=((-1.75, 100), (0.6, 800)),
                                              recover=2.0))
                    results.setdefault(a, {}).setdefault(cn, []).append({
                        "step1": r1["track"], "step2": r2["track"], "push": r3["push"], "jitter": r3["jitter"],
                        "os1": r1["os"], "os2": r2["os"], "peak": r3["peak"]})
                print(f"   round {rep_i + 1}/{N}")
            write_config(mav, a, orig[a])
    except KeyboardInterrupt:
        print("\nInterrupted")
    except Exception as e:
        print(f"\n[X] Error: {e}")
    finally:
        mav = relink(mav, args.connect)
        for a in axes:
            try:
                write_config(mav, a, orig[a])
            except Exception:
                print(f"[X] Could not restore the parameters of {a}!")
        end_tests(mav, guard)

    if results:
        report_benchmark(results, configs, cond, args)


BENCH_KEYS = (("step1", "step 1"), ("step2", "step 2"), ("push", "pushes"), ("jitter", "jitter"))


def bench_scores(rows, ref):
    """Total: mean of the four ratios to the defaults (lower is better)."""
    return float(np.mean([np.mean([r[k] for r in rows]) / np.mean([r[k] for r in ref]) for k, _ in BENCH_KEYS]))


def bootstrap_scores(res, n=4000, seed=0):
    """95 % intervals of the total for every configuration and for the difference "ours − AUTOTUNE" (bootstrap over rounds)."""
    rng = np.random.default_rng(seed)
    draws = {cn: [] for cn in res}
    for _ in range(n):
        pick = {cn: [rows[i] for i in rng.integers(0, len(rows), len(rows))] for cn, rows in res.items()}
        for cn in res:
            draws[cn].append(bench_scores(pick[cn], pick["Default"]))
    ci = {cn: [float(v) for v in np.percentile(x, [2.5, 97.5])] for cn, x in draws.items()}
    diff = None
    if "Our tuner" in draws and "AUTOTUNE" in draws:
        dd = np.array(draws["Our tuner"]) - np.array(draws["AUTOTUNE"])
        diff = [float(v) for v in np.percentile(dd, [2.5, 97.5])]
    return ci, diff


def bench_verdict(res, names, repeats, diff):
    """A verdict needs complete data: all rounds done and no flight aborted."""
    unstable = [cn for cn in res if not all(math.isfinite(v) for r in res[cn] for v in r.values())]
    if unstable:
        return "UNSTABLE: " + ", ".join(unstable)
    done = min(len(res.get(cn, [])) for cn in names)
    if done < repeats:
        return f"incomplete data: {done} of {repeats} rounds"
    if not diff:
        return None
    return "ours is better" if diff[1] < 0 else "AUTOTUNE is better" if diff[0] > 0 else "tie"


def report_benchmark(results, configs, cond, args):
    print("\n" + "=" * 78)
    print(f"SUMMARY ({cond}, noise {args.sim_noise}, {args.repeats} rounds requested; lower is better, default = 1)")
    summary = {}
    for a, res in results.items():
        cnames = list(res)
        print(f"\n{a.upper():26}" + "".join(f"{cn:>17}" for cn in cnames))
        for k, label in BENCH_KEYS:
            print(f"{label:26}" + "".join(
                f"{np.mean([r[k] for r in res[cn]]):9.4f} ±{np.std([r[k] for r in res[cn]], ddof=1):6.4f}"
                for cn in cnames))
        for k, label in (("os1", "overshoot 1, %"), ("os2", "overshoot 2, %"), ("peak", "push peak, °")):
            f = 100 if k.startswith("os") else 1
            print(f"  {label:24}" + "".join(f"{f * np.mean([r[k] for r in res[cn]]):17.2f}" for cn in cnames))
        ci, diff = bootstrap_scores(res)
        sc = {cn: bench_scores(res[cn], res["Default"]) for cn in cnames}
        print(f"{'TOTAL':26}" + "".join(f"{sc[cn]:17.3f}" for cn in cnames))
        print(f"{'  95 % interval':26}" + "".join(f"{'%.3f…%.3f' % tuple(ci[cn]):>17}" for cn in cnames))
        verdict = bench_verdict(res, [cn for cn in configs if a in configs[cn]], args.repeats, diff)
        if verdict:
            print((f"ours − AUTOTUNE: {diff[0]:+.3f}…{diff[1]:+.3f}  →  " if diff else "") + verdict)
        summary[a] = {"rounds": {cn: len(rows) for cn, rows in res.items()}, "score": sc, "ci95": ci, "diff_ci95": diff, "verdict": verdict}
    print("=" * 78)
    out = os.path.abspath(args.bench_out)
    with open(out, "w", encoding="utf-8") as f:
        json.dump({"condition": cond, "noise": args.sim_noise, "repeats": args.repeats,
                   "configs": {cn: {a: v["values"] for a, v in cfg.items()}
                               for cn, cfg in configs.items()},
                   "summary": summary, "raw": results}, f, indent=1, ensure_ascii=False)
    print(f"{out}")
    if not args.plot:
        return
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    colors = {"Default": "#9aa0a6", "Our tuner": "#2b6cb0", "AUTOTUNE": "#d97706"}
    fig, axs = plt.subplots(1, len(results), figsize=(5.2 * len(results), 4.4), squeeze=False)
    for ax, (a, res) in zip(axs[0], results.items()):
        sm = summary[a]
        x = np.arange(len(BENCH_KEYS) + 1)
        for i, cn in enumerate(res):
            ys = [np.mean([r[k] for r in res[cn]]) / np.mean([r[k] for r in res["Default"]]) for k, _ in BENCH_KEYS]
            ys.append(sm["score"][cn])
            pos = x + (i - 1) * 0.26
            ax.bar(pos, ys, 0.26, color=colors.get(cn), label=cn)
            lo, hi = sm["ci95"][cn]
            ax.errorbar(pos[-1], ys[-1], yerr=[[max(0, ys[-1] - lo)], [max(0, hi - ys[-1])]], color="k", capsize=3)
        ax.axhline(1.0, color="k", lw=0.6, ls="--")
        ax.set_xticks(x)
        ax.set_xticklabels([lb for _, lb in BENCH_KEYS] + ["TOTAL"], fontsize=8)
        ax.set_title(f"{a}: {sm['verdict'] or ''}", fontsize=10)
    fig.legend(*axs[0][0].get_legend_handles_labels(), fontsize=8, loc="upper right", ncol=3)
    axs[0][0].set_ylabel("relative to default (lower is better)")
    fig.suptitle(f"Independent SITL tests: {cond}, noise {args.sim_noise}, {args.repeats} rounds", fontsize=10)
    fig.tight_layout()
    png = os.path.splitext(out)[0] + ".png"
    fig.savefig(png, dpi=130)
    print(f"{png}")


def main():
    sys.stdout.reconfigure(errors="replace", line_buffering=True)  # Git Bash on Windows
    ap = argparse.ArgumentParser(
        description="Model-based autotuner for ArduCopter: rate PID + angle P + acceleration, roll/pitch/yaw",
        epilog="Order for the payload mode: --setup-sitl -> tuning (--condition) -> --benchmark -> "
               "--make-lua -> --upload-lua -> reboot -> --demo-drop")
    ap.add_argument("--connect", help="tcp:ADDRESS:5762, COM5, /dev/serial0; without it the vehicle is found automatically")
    ap.add_argument("--baud", type=int, default=57600, help="serial port speed")
    ap.add_argument("--lua-dir", help="scripts folder on the autopilot for uploading xtune.lua (Linux autopilot: scripts)")
    ap.add_argument("--axes", "--axis", default="roll,pitch,yaw", help="axes, comma separated")
    ap.add_argument("--rounds", type=int, default=3, help="how many times to refine the model")
    ap.add_argument("--repeats", type=int, default=2, help="default/found pairs in the A/B check; rounds in --benchmark")
    ap.add_argument("--plot", action="store_true", help="PNG chart for --benchmark (tuning writes only tests.csv)")
    ap.add_argument("--yes", action="store_true", help="ask nothing (the usual tuning then does not write the gains)")
    ap.add_argument("--sim-noise", choices=NOISE_LEVELS.keys(), default="medium")
    ap.add_argument("--condition", choices=["loaded", "unloaded"])
    ap.add_argument("--table", default="pid_table.json")
    act = ap.add_mutually_exclusive_group()
    act.add_argument("--setup", action="store_true", help="prepare the vehicle for tuning from the switch: everything in one command")
    act.add_argument("--check", action="store_true", help="is the vehicle ready for tuning")
    act.add_argument("--demo", action="store_true", help="show the whole tuning in the simulator, no transmitter")
    act.add_argument("--restore", nargs="?", const="", metavar="FILE", help="restore the gains from before tuning")
    act.add_argument("--from-log", metavar="FILE.bin", help="real vehicle: gains from a System ID log, no connection")
    act.add_argument("--assist", action="store_true", help="autotuning from the transmitter switch (together with xtune.lua)")
    act.add_argument("--upload-xtune", action="store_true", help="upload xtune.lua to the autopilot")
    act.add_argument("--check-speed", action="store_true", help="is this computer fast enough for --assist (no vehicle)")
    act.add_argument("--setup-sitl", action="store_true")
    act.add_argument("--make-lua", action="store_true")
    act.add_argument("--upload-lua", action="store_true")
    act.add_argument("--demo-drop", action="store_true")
    act.add_argument("--benchmark", action="store_true", help="compare default / our tuner / AUTOTUNE")
    ap.add_argument("--demo-guard", action="store_true")
    ap.add_argument("--run-autotune", action="store_true", help="run ArduPilot AUTOTUNE in --benchmark")
    ap.add_argument("--bench-out", default="benchmark.json", help="where to write the --benchmark result")
    ap.add_argument("--autotune-file", default="autotune_result.json")
    ap.add_argument("--lua-template", default=os.path.join(HERE, LUA_NAME))
    ap.add_argument("--lua-out", default=LUA_NAME)
    args = ap.parse_args()
    args.axes = [a.strip() for a in args.axes.split(",") if a.strip()]
    if not args.axes or not set(args.axes) <= set(AXES) or args.repeats < 2 or args.rounds < 1:
        ap.error("--axes only from roll,pitch,yaw;  --repeats ≥ 2;  --rounds ≥ 1")

    if not (args.connect or args.from_log or args.check_speed or args.make_lua):
        args.connect = find_vehicle()
    if args.from_log:
        tune_from_log(args.from_log)
    elif args.setup:
        setup(args)
    elif args.check:
        raise SystemExit(not check_ready(connect(args.connect, hz=4, baud=args.baud)))
    elif args.demo:
        demo(args)
    elif args.restore is not None:
        restore(args)
    elif args.assist:
        assist(args)
    elif args.check_speed:
        raise SystemExit(check_speed(prepare()) >= SPEED_OK_S)
    elif args.upload_xtune:
        upload_lua(connect(args.connect, hz=4, baud=args.baud), os.path.join(HERE, "xtune.lua"), args.lua_dir)
        print("   Reboot the autopilot")
    elif args.setup_sitl:
        setup_sitl(args.connect)
    elif args.make_lua:
        make_lua(args.table, args.lua_template, args.lua_out)
    elif args.upload_lua:
        mav = connect(args.connect)
        upload_lua(mav, args.lua_out)
        print("   Reboot the autopilot: the messages should show 'PIDguard ... ready'")
    elif args.demo_drop:
        demo_drop(args)
    elif args.benchmark:
        benchmark(args)
    else:
        run_tuning(args)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("\nInterrupted")
    except (RuntimeError, OSError) as e:
        sys.exit(f"\n[X] {e}")
