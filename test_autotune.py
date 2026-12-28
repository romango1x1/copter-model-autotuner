"""Checks without flying: python3 test_autotune.py"""
import contextlib
import io
import json
import math
import os
import tempfile
from argparse import Namespace
from unittest import mock

import lupa            # pip install lupa (needed only for these checks)
import numpy as np

import autotune as A

ok = [{"step1": 1.0, "push": 1.0, "jitter": 1.0}] * 10
bad = ok[:9] + [{"step1": 10.0, "push": float("nan"), "jitter": 1.0}]
N = ["Default", "Our tuner", "AUTOTUNE"]


def V(ours, at, diff, n=10):
    return A.bench_verdict({"Default": ok, "Our tuner": ours, "AUTOTUNE": at}, N, n, diff)


assert V(ok, ok, [-.2, -.1]) == "ours is better"
assert V(ok, ok, [.1, .2]) == "AUTOTUNE is better"
assert V(ok, ok, [-.1, .1]) == "tie"
assert V(ok, bad, [float("nan")] * 2) == "UNSTABLE: AUTOTUNE"
assert V(ok, ok[:9], [-.2, -.1]).startswith("incomplete data: 9 of 10")
assert A.bench_verdict({"Default": ok[:1]}, N, 10, None).startswith("incomplete data: 0")



def report(rows):
    """The full path: raw rounds -> print -> JSON. Returns the verdict from the file."""
    with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
        out = f"{d}/b.json"
        A.report_benchmark({"roll": rows}, {cn: {"roll": {"values": {}}} for cn in N}, "unloaded",
                           Namespace(sim_noise="medium", repeats=10, plot=False, bench_out=out))
        with open(out) as f:
            return json.load(f)["summary"]["roll"]["verdict"]


def flight(step, push):
    return [{"step1": step + i / 1e3, "step2": step, "push": push, "jitter": 1.0, "os1": 0.0, "os2": 0.0, "peak": 1.0}
            for i in range(10)]


good = {"Default": flight(1.0, 1.0), "Our tuner": flight(0.8, 0.2), "AUTOTUNE": flight(0.8, 0.4)}
assert report(good) == "ours is better"
assert report({**good, "Our tuner": good["AUTOTUNE"], "AUTOTUNE": good["Our tuner"]}) == "AUTOTUNE is better"
assert report({cn: r[:4] for cn, r in good.items()}) == "incomplete data: 4 of 10 rounds"
crash = [{**good["AUTOTUNE"][0], "push": float("nan"), "jitter": float("nan")}] + good["AUTOTUNE"][1:]
assert report({**good, "AUTOTUNE": crash}) == "UNSTABLE: AUTOTUNE"

here = os.path.dirname(os.path.abspath(A.__file__))
e = dict(P=1, I=1, D=0, ANG_P=1, ACC=1)
with tempfile.TemporaryDirectory() as d:
    def lua(table):
        with open(f"{d}/t.json", "w") as f:
            json.dump(table, f)
        A.make_lua(f"{d}/t.json", f"{here}/{A.LUA_NAME}", f"{d}/o.lua")
    lua({"loaded": {"RLL": e}, "unloaded": {"RLL": e}})
    for un in ({"RLL": e}, {"RLL": e, "YAW": {"P": 1}}):
        try:
            lua({"loaded": {"RLL": e, "YAW": e}, "unloaded": un})
        except SystemExit:
            continue
        raise AssertionError("an incomplete table was accepted")

# an insignificant result does not overwrite the previous entry but fills an empty place
with tempfile.TemporaryDirectory() as d:
    def saved(p, significant):
        A.save_table(f"{d}/t.json", "loaded", "roll", {**e, "P": p}, {"significant": significant})
        with open(f"{d}/t.json") as f:
            return json.load(f)["loaded"]["RLL"]["P"]
    assert [saved(1, False), saved(2, True), saved(3, False), saved(4, True)] == [1, 2, 2, 4]


def writes(fn, params, *a):
    """Runs a command on a fake vehicle; Enter = Ctrl+C. Returns (exception, writes to the vehicle)."""
    log = []
    patches = {n: mock.Mock(side_effect=lambda *x: log.append(x))
               for n in ("write_param", "write_axis", "set_guard", "apply_sim_noise", "arm_and_takeoff")}
    with mock.patch.multiple(A, connect=mock.Mock(), rel_alt=lambda m: 0.0,
                             has_param=lambda m, n: n in params, read_param=lambda m, n: params[n],
                             load_defaults=lambda m, axes: {ax: {"values": e, "extras": {}} for ax in axes},
                             **patches), mock.patch("builtins.input", side_effect=KeyboardInterrupt):
        try:
            fn(*a)
        except (SystemExit, KeyboardInterrupt) as ex:
            return type(ex), log
    raise AssertionError(f"{fn.__name__} did not stop")


args = Namespace(axes=["roll"], connect="", condition="loaded", repeats=8, yes=False,
                 table="missing", sim_noise="medium", demo_guard=False)
no_grip = {"SIM_TWIST_TIME": 0, "GRIP_ENABLE": 0, "SIM_GRPS_ENABLE": 0}
for fn in (A.run_tuning, A.benchmark, A.demo_drop):
    assert writes(fn, {}, args) == (SystemExit, []), f"{fn.__name__}: not SITL"
    assert writes(fn, no_grip, args) == (SystemExit, []), f"{fn.__name__}: no payload"
with mock.patch("pymavlink.mavftp.MAVFTP") as ftp:
    assert writes(A.upload_lua, {}, None, "x.lua") == (SystemExit, []) and not ftp.called
assert writes(A.run_tuning, {**no_grip, "GRIP_ENABLE": 1, "SIM_GRPS_ENABLE": 1}, args) == (KeyboardInterrupt, [])

with mock.patch.object(A, "prepare"):
    assert writes(A.demo, {}, args) == (SystemExit, []), "demo outside SITL"

# the guard is always turned on if present, even when it was off before the start
for guard, want in ((True, 1), (False, None)):
    with mock.patch.object(A, "write_param") as w, mock.patch.object(A, "hold_position") as held:
        A.end_tests(None, guard)
    assert {c.args[1]: c.args[2] for c in w.call_args_list}.get("PGRD_ENABLE") == want and held.called

# one lost reply must not drop an AUTOTUNE filter from the comparison
asked = []


def lossy(**_):
    asked.append(link.mav.param_request_read_send.call_args.args[2].decode())
    return None if len(asked) <= 5 else mock.Mock(param_id=asked[-1], param_value=20.0)      # the first attempt is silent


link = mock.Mock(recv_match=lossy)
clock = iter(np.arange(0, 1e4, 0.5))
with mock.patch.object(A, "now", lambda: next(clock)):
    assert len(A.read_extras(link, "roll")) == 4 and len(asked) > 5

# model: from a "flight" with known frame parameters the fit has to recover them,
# and the gains found on the model have to beat the defaults and keep the stability margin
true = np.array([250.0, 0.006, 0.004, 1.0, 0.12, 1.5])
m = A.AxisModel("roll", {"FLTT": 20, "FLTE": 0, "FLTD": 20, "tc": 0.1, "gyro": 20})
default = {"P": 0.135, "I": 0.135, "D": 0.0036, "ANG_P": 4.5, "ACC": 1100.0}
ta, tp = np.arange(0, 3.5, 0.02), np.arange(0, 6.0, 0.02)
da = {"t": ta, "cmd": np.where(ta < 1, 15.0, np.where(ta < 2, -15.0, 0.0)), "delay": 0.002, "doublet": True}
dp = {"t": tp, "cmd": 0 * tp, "delay": 0.002, "calm": 3.0, "pushes": [(3.0, 40.0, 300), (4.5, -40.0, 300)]}
meas, a1, a2 = m.fly(default, true, da, dp)
m.data = [(default, {**da, "angle": a1}, {**dp, "angle": a2}, meas)]
m.fit()
assert abs(m.p[0] / true[0] - 1) < 0.1 and abs(m.p[1] + m.p[2] - 0.010) < 0.004, m.p
box = np.array([A.AXES["roll"][n] for n in ("P", "I_RATIO", "ANG_P", "ACC", "D")], float)
v, pred = m.optimize(default, box, lambda x: {"P": x[0], "I": x[0] * x[1], "D": x[4], "ANG_P": x[2], "ACC": x[3]}, 0)
hot = {**v, **{k: v[k] * A.MARGIN_GAIN for k in "PID"}}
assert pred < 0.8 and not m.fly(hot, true, da, dp)[0]["bad"]
assert m.fly({**default, "P": 3.0, "D": 0.1}, true, da, dp)[0]["jitter"] > 10 * meas["jitter"]   # oscillation is visible

# log analysis: a System ID signal through a known frame -> the same frame; a spoiled log -> refusal
def fake_log(k, tau, delay, spoil=0.0):
    fs, n = 400, 400 * 20
    t = np.arange(n) / fs
    u = 0.1 * np.sin(2 * np.pi * (0.5 * t + (25 - 0.5) / 40 * t ** 2))
    motor, w, out = 0.0, 0.0, np.zeros(n)
    for i in range(1, n):
        motor += (u[max(0, i - 1 - round(delay * fs))] - motor) / fs / (tau + 1 / fs)
        w += (k * motor - w) / fs
        out[i] = w
    rng = np.random.default_rng(1)
    return t, u, out * (1 - spoil) + rng.normal(0, 0.02 + spoil * out.std(), n)


for k, tau, delay in ((750, 0.018, 0.0025), (100, 0.08, 0.005)):
    p, err = A.fit_from_record(*fake_log(k, tau, delay), 200)
    assert abs(p[0] / k - 1) < 0.1 and abs(p[1] + p[2] - tau - delay) < 0.15 * (tau + delay) + 0.003 and err < 0.2, (p, err)

prm = {"ATC_RAT_RLL_P": 0.135, "ATC_RAT_RLL_I": 0.135, "ATC_RAT_RLL_D": 0.0036, "ATC_ANG_RLL_P": 4.5, "ATC_ACC_R_MAX": 1100.0,
       "ATC_RAT_RLL_FLTT": 20.0, "ATC_RAT_RLL_FLTE": 0.0, "ATC_RAT_RLL_FLTD": 20.0, "ATC_INPUT_TC": 0.1, "INS_GYRO_FILTER": 40.0}
here_dir = os.getcwd()
with tempfile.TemporaryDirectory() as d:
    os.chdir(d)
    try:
        with mock.patch.object(A, "read_sysid_log", lambda p: (prm, {"roll": fake_log(250, 0.035, 0.005)})):
            A.tune_from_log("x.bin")
        with open("x_new.param") as f:
            new = {n: float(v) for n, v in (ln.strip().split(",") for ln in f)}
        with open("x_old.param") as f:
            assert {n: float(v) for n, v in (ln.strip().split(",") for ln in f)} == {n: prm[n] for n in new}
        for n, v in new.items():      # the step is not larger than REAL_STEP; I = P·ratio, hence squared
            lim = A.REAL_STEP ** (2 if n.endswith("_I") else 1) * 1.001
            assert 1 / lim <= v / prm[n] <= lim, (n, v)
        os.remove("x_new.param")
        with mock.patch.object(A, "read_sysid_log", lambda p: (prm, {"roll": fake_log(250, 0.035, 0.005, spoil=0.9)})):
            try:
                A.tune_from_log("x.bin")
            except SystemExit:
                pass
        assert not os.path.exists("x_new.param"), "advice from a spoiled log"
    finally:
        os.chdir(here_dir)

# silent TCP loss: open a new connection, close the old one; leave a live one alone
import socket
from pymavlink import mavutil
with socket.create_server(("127.0.0.1", 0)) as srv:
    link = mavutil.mavlink_connection(f"tcp:127.0.0.1:{srv.getsockname()[1]}")
    first = srv.accept()[0]
    with mock.patch.object(A.CLOCK, "wall_last", A.time.monotonic()):
        port = link.port
        A.reopen(link)
        assert link.port is port, "a live connection was interrupted"
        A.CLOCK.wall_last -= 10
        A.reopen(link)
    second = srv.accept()[0]
    assert first.recv(1) == b"" and link.fd == link.port.fileno()
    link.write(b"x")
    assert second.recv(1) == b"x"
    link.close(), first.close(), second.close()

# xtune.lua record: parsing and a cut file
def xt_file(hz, dur=15):
    row = [0] + [1500, -300, 3000, -15000] + [500, 200, -3000, 15000] + [0, 100, 0, 30000]
    rows = np.tile(row, (hz * dur, 1))
    rows[:, 0] = np.linspace(0, dur * 1000, hz * dur)
    return (5).to_bytes(2, "little") + rows.astype("<i2").tobytes()


raw = xt_file(32)           # what SITL on Windows gives
rec = A.parse_record(raw)
assert [round(float(x[-1]), 3) for x in rec["roll"]] == [15, 15.0, -3.0, 1.0, -0.5]
assert [round(float(x[-1]), 3) for x in rec["pitch"]] == [15, 5.0, 2.0, -1.0, 0.5]
assert [round(float(x[-1]), 3) for x in rec["yaw"]] == [15, 0, 1.0, 0, 1.0]
for broken in (raw[:-3], b"", xt_file(100, 9), xt_file(20)):   # corrupted, empty, cut, sparse
    try:
        A.parse_record(broken)
    except ValueError:
        continue
    raise AssertionError("a corrupted record was accepted")


# ---------------- xtune.lua on a fake autopilot ----------------
FAKE_FC = '''
collectgarbage=nil          -- ArduPilot Lua does not have it
T=0; armed=true; sw=0; mode=5; sr={0,0,0}; alt=15; yaw=0; yaw_cmd={}; speed=0; msgs={}; saved={}; stick=0
P={PGRD_ENABLE=0,SCR_HEAP_SIZE=200000,ATC_ACC_R_MAX=1100,ATC_ACC_P_MAX=1100,ATC_ACC_Y_MAX=270,RCMAP_ROLL=1,RCMAP_PITCH=2,RCMAP_YAW=4,RCMAP_THROTTLE=3}
for _,c in ipairs{"RLL","PIT","YAW"} do P["ATC_RAT_"..c.."_P"]=.135;P["ATC_RAT_"..c.."_I"]=.135;P["ATC_RAT_"..c.."_D"]=.0036;P["ATC_ANG_"..c.."_P"]=4.5 end
param={add_table=function() return true end,add_param=function(s,k,i,n,v) P["XT_"..n]=v return true end,get=function(s,n) return P[n] end,
 set=function(s,n,v) P[n]=v return true end,set_and_save=function(s,n,v) P[n]=v saved[n]=v return true end}
function Parameter(n) return {get=function() return P[n] end,set=function(s,v) P[n]=v return true end} end
function millis() return {tofloat=function() return T end} end
gcs={send_text=function(s,l,m) msgs[#msgs+1]=m end}
local function loc() return {change_alt_frame=function() return true end,alt=function() return alt*100 end,get_distance=function() return 0 end} end
ahrs={get_roll_rad=function() return 0 end,get_pitch_rad=function() return 0 end,get_yaw_rad=function() return math.rad(yaw) end,get_location=loc,
 get_velocity_NED=function() return {length=function() return speed end} end,get_gyro=function() local f=function() return 0 end return {x=f,y=f,z=f} end}
vehicle={get_mode=function() return mode end,set_mode=function(s,m) mode=m return true end,get_likely_flying=function() return true end,set_target_location=function() return true end,set_target_angle_and_climbrate=function(s,r,p,y) yaw_cmd[#yaw_cmd+1]=y return true end}
arming={is_armed=function() return armed end}
rc={get_aux_cached=function() return sw end,get_channel=function() return {norm_input_dz=function() return stick end,norm_input_ignore_trim=function() return 0 end} end}
local z=function() return 0 end
motors={get_roll=z,get_roll_ff=z,get_pitch=z,get_pitch_ff=z,get_yaw=z,get_yaw_ff=z}
AC_AttitudeControl={get_rpy_srate=function() return sr[1],P.ATC_RAT_PIT_P>0.19 and 60 or sr[2],sr[3] end}
'''


class Drone:
    """The real xtune.lua + an autopilot stub; for Assistant also a link stub."""
    def __init__(self):
        lua = lupa.LuaRuntime()
        lua.execute(FAKE_FC)
        self.g, self.link_down = lua.globals(), 0.0
        with open(os.path.join(os.path.dirname(os.path.abspath(A.__file__)), "xtune.lua"), encoding="utf-8") as f:
            self.step = lua.execute(f.read())[0]
        self.run(100)

    def run(self, ms):
        for _ in range(int(ms) // 10):
            self.g.T += 10
            self.step = self.step()[0]

    def switch(self, up):
        self.g.sw = 2 if up else 0
        self.run(100)

    def order(self, cmd, vals):
        for k, v in vals.items():
            self.g.P[f"XT_{k}"] = v
        self.g.P.XT_CMD, self.g.P.XT_SEQ = cmd, self.g.P.XT_SEQ + 1
        self.run(100)

    def heard(self, text):
        return any(text in m for m in self.g.msgs.values())

    def link(self):
        if self.g.T / 1000 < self.link_down:
            self.run(6000)                      # three attempts of 2 s
            raise RuntimeError("no link")
        self.run(50)

    def read(self, _mav, name):
        self.link()
        return self.g.P[name]

    def write(self, _mav, name, value):
        self.link()
        self.g.P[name] = value

    def assistant(self):
        """Replaces the link and the clock in autotune with this vehicle."""
        return mock.patch.multiple(A, read_param=self.read, write_param=self.write, now=lambda: self.g.T / 1000,
                                   sim_sleep=lambda s: self.run(1000 * s))


tmp = tempfile.TemporaryDirectory()               # xtune.lua writes the record to the current folder
os.chdir(tmp.name)
OLD = {"P": 0.135, "I": 0.135, "D": 0.0036, "ANG_P": 4.5, "ACC": 1100.0}
NEW = {"P": 0.2, "I": 0.2, "D": 0.005, "ANG_P": 6.0, "ACC": 1500.0}


def tested():
    """A vehicle where roll tuning succeeded and the test of the new gains is running."""
    d = Drone()
    d.switch(True)
    d.order(1, NEW)
    d.order(11, {})
    assert d.g.P.XT_RES == 4, "gains that have not flown yet were accepted"
    d.order(10, {})
    d.run(20000)
    assert d.g.P.XT_RES == 1 and d.g.P.ATC_RAT_RLL_P == OLD["P"]
    d.order(11, {})
    d.order(4, {})
    assert d.heard("SUCCESS") and d.g.P.ATC_RAT_RLL_P == OLD["P"]
    d.switch(False)
    d.switch(True)
    assert d.g.P.ATC_RAT_RLL_P == NEW["P"]
    return d


d = tested()                                    # all is well, landed with the switch up -> saved
d.g.armed = False
d.run(50)
assert d.g.saved.ATC_RAT_RLL_P == NEW["P"] and d.heard("SAVED")
d = tested()                                    # oscillation in the test, landed with the switch up -> NOT saved
d.g.sr[1] = 60
d.run(700)
d.g.sr[1], d.g.armed = 0, False
d.run(50)
assert d.g.saved.ATC_RAT_RLL_P is None and d.g.P.ATC_RAT_RLL_P == OLD["P"] and d.heard("old gains kept")

d = Drone()                                     # not enough memory: does not start
d.g.P.SCR_HEAP_SIZE = 100000
d.switch(True)
assert d.g.P.XT_STATE == 0 and d.heard("SCR_HEAP_SIZE")
d = Drone()                                     # too low: does not start
d.g.alt = 7.9
d.switch(True)
assert d.g.P.XT_STATE == 0 and d.g.mode == 5 and d.heard("climb above 8 m")
d = Drone()                                     # pause, descended, released the sticks: does not resume until it climbs back
d.switch(True)
d.g.stick = 0.5
d.run(100)
d.g.stick, d.g.alt = 0, 3
d.run(5000)
assert d.g.P.XT_STATE == 2 and d.g.mode == 5 and [*d.g.msgs.values()].count("XT: climb above 8 m") == 1
d.g.alt = 15
d.run(1000)
assert d.g.P.XT_STATE == 1

d = Drone()                                     # the vehicle turns on the way to the point: waits and takes the new heading instead of jerking back
d.switch(True)
d.order(1, OLD)
d.order(10, {})
for d.g.yaw in range(0, 175, 5):
    d.run(100)
assert len(d.g.yaw_cmd) == 0, "the maneuver started in the middle of a turn"
d.run(1000)
assert abs(d.g.yaw_cmd[1] - d.g.yaw) < 3

d = Drone()                                     # wind: three attempts, not endless
d.switch(True)
d.g.speed = 0.4
with d.assistant(), contextlib.redirect_stdout(io.StringIO()):
    helper = A.Assistant(None)
    try:
        helper.fly({"roll": OLD})
        raise AssertionError("the maneuver must not succeed in the wind")
    except A.CannotFly:
        assert 60 < d.g.T / 1000 < 80 and d.g.P.XT_STATE == 1
d = Drone()                                     # the link was lost for 30 s in the middle of a job: tuning goes on
d.switch(True)
with d.assistant(), contextlib.redirect_stdout(io.StringIO()):
    helper = A.Assistant(None)
    d.link_down = d.g.T / 1000 + 30
    assert helper.order(1, NEW) == 1 and helper.order(4) == 1 and d.heard("SUCCESS")

d = Drone()                                     # three axes together, pitch oscillates: it is dropped, the rest fly again
d.switch(True)
with d.assistant(), contextlib.redirect_stdout(io.StringIO()), \
        mock.patch.object(A.Assistant, "record", lambda self: A.parse_record(open("xtune.bin", "rb").read())):
    helper, todo = A.Assistant(None), {"roll": NEW, "pitch": NEW, "yaw": {**OLD, "ACC": 270.0}}
    rec = helper.fly(todo)
    assert list(todo) == ["roll", "yaw"] and d.heard("oscillation PIT") and d.g.P.ATC_RAT_PIT_P == OLD["P"]
    assert abs(rec["roll"][1]).max() == 15 and abs(rec["yaw"][1]).max() == 20 and not rec["pitch"][1].any()
    for a in todo:                                                # the start of the steps has to be the same in Lua and Python
        assert abs(rec[a][0][np.flatnonzero(rec[a][1])[0]] - A.XT_START[a]) < 0.05
    assert helper.order(12) == 4 and helper.order(11) == 1        # pitch did not finish the flight, it cannot be accepted

# numbers from flights (yaw): a worse step is not accepted, and tiny jitter does not outweigh a better step
assert not A.better((6.116, 0.5), (5.897, 0.4)) and A.better((2.918, 1.1), (3.604, 0.1))

# yaw overshoot weighs more in the search, but the same as other axes in the comparison with AUTOTUNE
t = np.arange(0, 5, 0.02)
over = {"t": t, "cmd": np.where(t < 2.5, 20.0, 0.0), "angle": np.where(t < 2.5, 24.0, 0.0), "step": 20.0, "aborted": False, "st": [], "pwm": []}
search, fair = A.score_angle(over, "yaw"), A.score_angle(over, "yaw", A.OS_WEIGHT)
assert math.isclose(search["track"] - fair["track"], 2 * search["os"]) and math.isclose(search["os"], 0.2)

# after the last round only yaw flies one more maneuver
flown = []
def fake_fly(self, todo):
    flown.append(list(todo))
    return dict.fromkeys(todo, 0)
helper, n = A.Assistant.__new__(A.Assistant), iter(range(100, 0, -1))
helper.found, helper.order = {}, lambda *a: 1
pool = mock.Mock()
pool.submit.return_value.result.return_value = ([1.0] * 6, 0.05, NEW, "")
with mock.patch.object(A.Assistant, "fly", fake_fly), mock.patch.object(A, "score_record", lambda r, a: (next(n), 0.1)), \
        contextlib.redirect_stdout(io.StringIO()):
    helper.tune({"roll": OLD, "yaw": OLD}, {"roll": 0, "yaw": 0}, 3, pool)
assert flown == [["roll", "yaw"]] * 4 + [["yaw"]], flown
print("OK")
