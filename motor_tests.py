"""Stress tests for the motor page (imported by motor_slider.py).

One button starts the whole run; it can be paused, resumed and ended, and every test has its own length.
Everything is supervised: closing the page pauses the run, "Release" ends it.

Safety rules (any of them ends the run and holds the motor, the page shows the reason):
  * temperature above 80 C (when the drive reports it); the drive's own thermal guard stays at its 85 C default
  * stall: more than 10 deg between command and shaft for over 0.5 s in a position test
  * motor current above 95 % of the limit for over 2 s (the speed/acceleration ramps treat it as their end point)
  * no reply from the motor more than 5 times in a row
  * a test running past 1.5x its minutes + 60 s

Note on what is measured: the encoder is on the MOTOR side of the 1:36 gearbox, so gearbox backlash and output-shaft
wear cannot be seen from here, only motor-side behaviour (current, speed, tracking, heat).
"""
from __future__ import annotations

import csv
import html
import json
import math
import threading
import time
from contextlib import contextmanager
from pathlib import Path
from typing import Callable, Optional

from makiina.actuator_console.motion import step_metrics

DEG = math.pi / 180.0

LIMITS = {"temp_c": 80.0, "guard_c": 85.0, "stall_deg": 10.0, "stall_s": 0.5,
          "current_frac": 0.95, "current_s": 2.0, "timeouts": 5}


class Ended(Exception):
    """The user pressed End (or Release)."""


class Aborted(Exception):
    """A safety rule fired."""


# ----------------------------------------------------------------------------------------------------------------
# the catalogue shown on the page: key, name, one line, default minutes per preset
# ----------------------------------------------------------------------------------------------------------------
CATALOGUE = [
    ("baseline", "Baseline check", "Firmware, thermal guard, temperature, idle current.", (0.5, 0.5, 0.5), True),
    ("friction", "Friction vs speed", "Constant speeds 5 to 180 deg/s each way, current at each.", (1.5, 5, 8), False),
    ("repeat", "Repeatability", "Out to +/-90 deg and back to start, error at home (motor side).", (1, 3, 5), False),
    ("steps", "Step responses", "1/5/20/90 deg steps at stock, quiet and firm tuning.", (2, 6, 10), False),
    ("chirp", "Frequency sweep", "0.1 to 5 Hz at 3 deg, where tracking falls off.", (1, 3, 5), False),
    ("speedramp", "Speed ramp", "Raise the speed until it stops tracking or reaches 360 deg/s.", (1.5, 4, 6), False),
    ("accel", "Acceleration ramp", "Faster and faster speed changes, peak current and speed error.", (1, 3, 5), False),
    ("heat", "Heat soak", "+/-60 deg sine at 0.25 Hz, temperature and current over time.", (3, 30, 60), False),
    ("rotation", "Continuous rotation", "90 deg/s one way, current drift and heat.", (2, 30, 60), False),
    ("reversals", "Reversal cycling", "+/-10 deg at about 1 Hz, thousands of direction changes.", (1.5, 10, 20), False),
    ("friction_after", "Friction again", "Same as the first friction test, to see any change.", (0.5, 3, 5), False),
    ("repeat_after", "Repeatability again", "Same as the first repeatability test, to see any change.", (0.5, 2, 3), False),
]


def catalogue() -> list[dict]:
    return [{"key": k, "name": n, "desc": d, "minutes": {"quick": q, "standard": s, "long": l}, "fixed": fixed}
            for k, n, d, (q, s, l), fixed in CATALOGUE]


# ----------------------------------------------------------------------------------------------------------------
# helpers
# ----------------------------------------------------------------------------------------------------------------
def _mean(xs):
    xs = [x for x in xs if x is not None and x == x]
    return sum(xs) / len(xs) if xs else None


def _std(xs):
    xs = [x for x in xs if x is not None and x == x]
    if len(xs) < 2:
        return 0.0
    m = sum(xs) / len(xs)
    return math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1))


def _r(x, n=3):
    return None if x is None else round(float(x), n)


# ----------------------------------------------------------------------------------------------------------------
# the context a test runs in
# ----------------------------------------------------------------------------------------------------------------
class Ctx:
    COLS = ("t_s", "cmd_deg", "pos_deg", "vel_deg_s", "cmd_vel_deg_s", "current_a", "temp_c")

    def __init__(self, runner: "Runner", key: str, budget_s: float):
        self.runner, self.motor, self.key = runner, runner.motor, key
        self.budget_s = budget_s
        self.t0 = time.perf_counter()
        self.paused_total = 0.0
        self.rec = {c: [] for c in self.COLS}
        self.rec_hz = 20.0
        self._last_rec = -1e9
        self._bad_since = {"stall": None, "current": None}
        self.csv_path = runner.run_dir / f"{runner.index + 1:02d}_{key}.csv"
        self._fh = open(self.csv_path, "w", newline="")
        self._csv = csv.writer(self._fh)
        self._csv.writerow(self.COLS)
        self._rows = 0
        self.motor.listeners.append(self._on_sample)

    # -- time and recording ----------------------------------------------------------------------------------
    def active_time(self) -> float:
        return time.perf_counter() - self.t0 - self.paused_total

    def _on_sample(self, s: dict) -> None:
        if self.runner.state != "running" or not s.get("ok"):
            return
        t = self.active_time()
        if t - self._last_rec < 1.0 / self.rec_hz:
            return
        self._last_rec = t
        row = (t, s["cmd"] / DEG, s["pos"] / DEG, s["vel"] / DEG, s["cmd_vel"] / DEG, s["cur"], s["temp"])
        for c, v in zip(self.COLS, row):
            self.rec[c].append(v)
        self._csv.writerow([_r(v, 4) if v is not None else "" for v in row])
        self._rows += 1
        if self._rows % 40 == 0:
            self._fh.flush()

    def mark(self) -> int:
        return len(self.rec["t_s"])

    def since(self, mark: int) -> dict:
        return {c: self.rec[c][mark:] for c in self.COLS}

    def close(self) -> None:
        try:
            self.motor.listeners.remove(self._on_sample)
        except ValueError:
            pass
        self._fh.close()

    # -- safety and pause gate -------------------------------------------------------------------------------
    def check_safety(self, stall: bool = False, current: bool = True) -> None:
        m, s = self.motor, self.motor.latest
        if m.fail_count > LIMITS["timeouts"]:
            raise Aborted("no reply from the motor (several reads in a row)")
        temp = s.get("temp")
        if temp is not None and temp > LIMITS["temp_c"]:
            raise Aborted(f"temperature {temp:.0f} C is over the {LIMITS['temp_c']:.0f} C limit")
        if self.active_time() > self.budget_s * 1.5 + 60:
            raise Aborted("test ran past its time cap")
        now = time.perf_counter()
        if stall and s.get("ok") and abs(s["cmd"] - s["pos"]) / DEG > LIMITS["stall_deg"]:
            self._bad_since["stall"] = self._bad_since["stall"] or now
            if now - self._bad_since["stall"] > LIMITS["stall_s"]:
                raise Aborted(f"stalled: {abs(s['cmd'] - s['pos']) / DEG:.0f} deg between command and shaft")
        else:
            self._bad_since["stall"] = None
        if current and s.get("ok") and abs(s["cur"]) > LIMITS["current_frac"] * self.runner.max_current:
            self._bad_since["current"] = self._bad_since["current"] or now
            if now - self._bad_since["current"] > LIMITS["current_s"]:
                raise Aborted(f"motor current {abs(s['cur']):.1f} A at the {self.runner.max_current:.1f} A limit")
        else:
            self._bad_since["current"] = None

    def _gate(self, on_pause, on_resume) -> bool:
        r = self.runner
        if r._end.is_set():
            raise Ended()
        if not r._paused.is_set():
            return False
        began = time.perf_counter()
        r.state = "paused"
        if on_pause:
            on_pause()
        while r._paused.is_set():
            if r._end.is_set():
                raise Ended()
            time.sleep(0.05)
            self.check_safety(False, current=False)
        r.state = "running"
        if on_resume:
            on_resume()
        self.paused_total += time.perf_counter() - began
        return True

    def loop(self, duration: float, tick: Callable[[float], Optional[bool]], hz: float = 50.0, on_pause=None,
             on_resume=None, stall: bool = False, current: bool = True) -> float:
        """Call tick(t) every 1/hz s for `duration` ACTIVE seconds (pauses do not count); tick returning True ends
        it early. Returns the active seconds spent."""
        dt, t, last = 1.0 / hz, 0.0, time.perf_counter()
        while t < duration:
            if self._gate(on_pause, on_resume):
                last = time.perf_counter()
            self.check_safety(stall, current)
            if tick(t):
                break
            time.sleep(dt)
            now = time.perf_counter()
            t, last = t + (now - last), now
        return t

    def sleep(self, seconds: float) -> None:
        self.loop(seconds, lambda t: False, hz=20, on_pause=self.motor.hold, on_resume=None)

    # -- motion primitives -----------------------------------------------------------------------------------
    def goto(self, deg: float, timeout: float = 40.0, tol_deg: float = 0.3) -> None:
        """Smooth S-curve move to an output angle (relative to the start), blocking."""
        m, goal = self.motor, deg * DEG
        m.set_goal(goal)

        def tick(t):
            s = m.latest
            return (abs(m.goal - m.sp) < 1e-4 and abs(m.v) < 0.01 and s.get("ok") and abs(s["pos"] - goal) < tol_deg * DEG)

        self.loop(timeout, tick, hz=50, on_pause=m.hold, on_resume=lambda: m.set_goal(goal), stall=False)

    def position_loop(self, fn: Callable[[float], float], duration: float, stall: bool = True) -> None:
        """Stream fn(t) [output rad] at 100 Hz straight to the drive (a true step, sine or chirp)."""
        m, st = self.motor, {"t": 0.0}
        self.goto(fn(0.0) / DEG)
        m.start_direct(fn)

        def tick(t):
            st["t"] = t

        def on_pause():
            m.stop_direct()

        def on_resume():
            m.stop_direct()
            self.goto(fn(st["t"]) / DEG)
            base = st["t"]
            m.start_direct(lambda tau: fn(base + tau))

        try:
            self.loop(duration, tick, hz=50, on_pause=on_pause, on_resume=on_resume, stall=stall)
        finally:
            m.stop_direct()

    @contextmanager
    def velocity_mode(self):
        m = self.motor
        m.enter_velocity()
        try:
            yield
        finally:
            m.set_velocity_out(0.0)
            time.sleep(0.4)
            m.enter_position()

    def velocity_loop(self, fn: Callable[[float], float], duration: float, stop_when=None, current: bool = True) -> float:
        """Command fn(t) [output rad/s] in velocity mode, with a soft ramp to zero at the end and on pause."""
        m, st = self.motor, {"t": 0.0}

        def ramp(a, b, seconds=0.7, steps=14):
            for i in range(1, steps + 1):
                g = a + (b - a) * i / steps
                m.set_velocity_out(g * fn(st["t"]))
                time.sleep(seconds / steps)

        def tick(t):
            st["t"] = t
            m.set_velocity_out(fn(t))
            return bool(stop_when and stop_when(t))

        spent = self.loop(duration, tick, hz=50, on_pause=lambda: ramp(1.0, 0.0), on_resume=lambda: ramp(0.0, 1.0),
                          stall=False, current=current)
        ramp(1.0, 0.0, 0.6)
        return spent

    def finish_rec(self) -> None:
        self._fh.flush()


# ----------------------------------------------------------------------------------------------------------------
# the tests. Each takes (ctx, budget_s) and returns a metrics dict.
# ----------------------------------------------------------------------------------------------------------------
def t_baseline(ctx: Ctx, budget: float) -> dict:
    act, m, res = ctx.motor.act, ctx.motor, {}
    fw = act.get_firmware_version()
    res["firmware"] = ".".join(str(x) for x in fw) if fw else "unknown"
    supported = False
    try:
        supported = bool(act.supports_thermal_guard())
    except Exception:  # noqa: BLE001
        pass
    res["thermal_guard"] = "yes" if supported else "no (firmware before 2.06)"
    if supported:
        try:
            act.thermal_guard = True
            act.thermal_guard_limit_c = LIMITS["guard_c"]
            res["thermal_guard_limit_c"] = LIMITS["guard_c"]
        except Exception as exc:  # noqa: BLE001
            res["thermal_guard_note"] = str(exc)
    mark = ctx.mark()
    ctx.sleep(3.0)
    temp = m.temperature()
    res["temperature_c"] = _r(temp, 1) if temp is not None else "unavailable (safety relies on current/time/stall rules)"
    res["idle_current_a"] = _r(_mean(ctx.since(mark)["current_a"]))
    res["current_limit_a"] = ctx.runner.max_current
    return res


def _friction(ctx: Ctx, budget: float) -> dict:
    speeds, res, rows = (5, 15, 45, 90, 180), {}, []
    segs = len(speeds) * 2
    dwell = max(3.0, (budget - segs * 3.0) / segs)
    with ctx.velocity_mode():
        for v in speeds:
            entry = {"speed_deg_s": v}
            for sign, label in ((1, "fwd"), (-1, "rev")):
                t_start_mark = ctx.mark()
                ctx.velocity_loop(lambda t, v=v, sign=sign: sign * v * DEG * min(1.0, t / 1.0), dwell + 1.0)
                d = ctx.since(t_start_mark)
                tt0 = d["t_s"][0] if d["t_s"] else 0.0
                cur = [c for tt, c in zip(d["t_s"], d["current_a"]) if tt - tt0 >= 1.0 + 0.3 * dwell and tt - tt0 <= 1.0 + dwell]
                entry[f"mean_abs_current_{label}_a"] = _r(_mean([abs(c) for c in cur]))
                sp = [abs(x) for tt, x in zip(d["t_s"], d["vel_deg_s"]) if tt - tt0 >= 1.0 + 0.3 * dwell and tt - tt0 <= 1.0 + dwell]
                entry[f"measured_speed_{label}_deg_s"] = _r(_mean(sp), 1)
            rows.append(entry)
    ctx.goto(0)
    res["table"] = rows
    res["dwell_s"] = _r(dwell, 1)
    return res


def t_friction(ctx, budget):
    return _friction(ctx, budget)


def t_friction_after(ctx, budget):
    return _friction(ctx, budget)


def _repeat(ctx: Ctx, budget: float) -> dict:
    cycles = max(1, min(20, int(budget / 8.0)))
    errs = []

    def home_error() -> float:
        ctx.sleep(0.4)
        mk = ctx.mark()
        ctx.sleep(0.3)
        return _mean(ctx.since(mk)["pos_deg"]) or 0.0

    ctx.goto(0)
    for _ in range(cycles):
        for far in (90, -90):
            ctx.goto(far)
            ctx.goto(0)
            errs.append(home_error())
    return {"cycles": cycles, "mean_error_deg": _r(_mean(errs), 4), "std_deg": _r(_std(errs), 4),
            "max_abs_error_deg": _r(max((abs(e) for e in errs), default=0.0), 4),
            "note": "measured at the motor-side encoder, gearbox backlash is not visible"}


def t_repeat(ctx, budget):
    return _repeat(ctx, budget)


def t_repeat_after(ctx, budget):
    return _repeat(ctx, budget)


def t_steps(ctx: Ctx, budget: float) -> dict:
    amps = (1, 5, 20, 90)
    reps = max(1, int(budget / 85.0))
    ctx.rec_hz = 40.0
    results: dict = {}
    try:
        for tuning in ("stock", "quiet", "firm"):
            ctx.motor.apply_tuning(tuning)
            ctx.goto(0)
            for amp in amps:
                bucket = results.setdefault(f"{tuning} {amp}deg", {"rise_s": [], "overshoot_pct": [], "settle_s": [], "steady_deg": []})
                for _ in range(reps):
                    ctx.goto(0)
                    ctx.sleep(0.3)
                    mk = ctx.mark()
                    window = 2.0 if amp <= 20 else 3.5
                    ctx.position_loop(lambda t, a=amp: (a * DEG if t >= 0.5 else 0.0), 0.5 + window, stall=False)
                    d = ctx.since(mk)
                    if len(d["t_s"]) < 8:
                        continue
                    t0 = d["t_s"][0]
                    rel_t = [x - t0 for x in d["t_s"]]
                    base = _mean([p for p, tt in zip(d["pos_deg"], rel_t) if tt < 0.4]) or 0.0
                    mt = step_metrics(rel_t, d["pos_deg"], base, float(amp), 0.5)
                    for k, name in (("rise", "rise_s"), ("overshoot", "overshoot_pct"), ("settle", "settle_s"), ("steady", "steady_deg")):
                        if mt.get(k) is not None:
                            bucket[name].append(mt[k])
                ctx.goto(0)
    finally:
        ctx.motor.apply_tuning("default")
    return {"reps": reps, "steps": {k: {n: _r(_mean(v), 4) for n, v in b.items()} for k, b in results.items()},
            "note": "the 90 deg step is limited by the drive's speed cap, so its rise time is slew-limited"}


def t_chirp(ctx: Ctx, budget: float) -> dict:
    T, A, f0, f1 = max(20.0, min(600.0, budget - 8.0)), 3.0 * DEG, 0.1, 5.0
    ratio = f1 / f0
    k = 2 * math.pi * f0 * T / math.log(ratio)

    def fn(t):
        return A * math.sin(k * (ratio ** (t / T) - 1.0))

    ctx.rec_hz = 40.0
    mk = ctx.mark()
    ctx.position_loop(fn, T)
    d = ctx.since(mk)
    t, cmd, pos = d["t_s"], d["cmd_deg"], d["pos_deg"]
    out, bw, n = [], None, 24
    if len(t) > 50:
        t0 = t[0]
        for i in range(n):
            lo, hi = T * i / n, T * (i + 1) / n
            idx = [j for j, tt in enumerate(t) if lo <= tt - t0 < hi]
            if len(idx) < 4:
                continue
            c = [cmd[j] for j in idx]
            p = [pos[j] for j in idx]
            ca, pa = (max(c) - min(c)) / 2, (max(p) - min(p)) / 2
            f_mid = f0 * ratio ** (((lo + hi) / 2) / T)
            if ca > 0.05:
                gain = pa / ca
                out.append({"f_hz": _r(f_mid, 3), "gain": _r(gain, 3)})
                if bw is None and gain < 0.707:
                    bw = f_mid
    return {"sweep_s": _r(T, 1), "amplitude_deg": 3.0, "minus3db_hz": _r(bw, 2) if bw else f"above {f1:g} Hz (not reached)",
            "gain_curve": out}


def t_speedramp(ctx: Ctx, budget: float) -> dict:
    top, floor = 360.0, 5.0
    T = max(20.0, budget - 6.0)
    state = {"reason": f"reached {top:g} deg/s without losing track", "at": top}
    low = {"since": None}
    sat = {"since": None}

    def fn(t):
        return (floor + (top - floor) * min(1.0, t / T)) * DEG

    def stop_when(t):
        s, cmd = ctx.motor.latest, fn(t) / DEG
        now = time.perf_counter()
        meas = abs(s["vel"]) / DEG
        if t > 3.0 and meas < 0.9 * cmd:
            low["since"] = low["since"] or now
            if now - low["since"] > 1.0:
                state.update(reason="stopped tracking the command", at=cmd)
                return True
        else:
            low["since"] = None
        if abs(s["cur"]) > LIMITS["current_frac"] * ctx.runner.max_current:
            sat["since"] = sat["since"] or now
            if now - sat["since"] > 1.0:
                state.update(reason="motor current reached the limit", at=cmd)
                return True
        else:
            sat["since"] = None
        return False

    ctx.rec_hz = 30.0
    ctx.motor.apply_tuning("stock")
    try:
        with ctx.velocity_mode():
            ctx.velocity_loop(fn, T, stop_when=stop_when, current=False)
    finally:
        ctx.motor.apply_tuning("default")
    ctx.goto(0)
    return {"max_speed_deg_s": _r(state["at"], 0), "ended_because": state["reason"]}


def t_accel(ctx: Ctx, budget: float) -> dict:
    accels, vtop = (90, 180, 360, 720, 1440, 2880), 90.0
    reps = max(1, int(budget / 60.0))
    ctx.rec_hz = 40.0
    table = []
    ctx.motor.apply_tuning("stock")
    try:
        with ctx.velocity_mode():
            for a in accels:
                ta = vtop / a
                T = 2 * ta + 0.6 + 0.4
                peak_i, peak_err = [], []
                for _ in range(reps):
                    for sign in (1, -1):
                        def fn(t, a=a, ta=ta, sign=sign):
                            if t < ta:
                                v = a * t
                            elif t < ta + 0.6:
                                v = vtop
                            elif t < 2 * ta + 0.6:
                                v = a * (2 * ta + 0.6 - t)
                            else:
                                v = 0.0
                            return sign * v * DEG

                        mk = ctx.mark()
                        t_begin = ctx.active_time()
                        ctx.velocity_loop(fn, T, current=False)
                        d = ctx.since(mk)
                        peak_i.append(max((abs(c) for c in d["current_a"]), default=0.0))
                        err = [abs(cv - v) for cv, v in zip(d["cmd_vel_deg_s"], d["vel_deg_s"])]
                        peak_err.append(max(err, default=0.0))
                table.append({"accel_deg_s2": a, "peak_current_a": _r(_mean(peak_i), 2), "peak_speed_error_deg_s": _r(_mean(peak_err), 1)})
    finally:
        ctx.motor.apply_tuning("default")
    ctx.goto(0)
    return {"table": table, "note": "speed error is measured against a differentiated position, so it includes noise"}


def _first_last(ctx: Ctx, d: dict, key: str, window_s: float = 60.0):
    t, x = d["t_s"], d[key]
    if not t:
        return None, None
    first = _mean([v for tt, v in zip(t, x) if tt - t[0] <= window_s])
    last = _mean([v for tt, v in zip(t, x) if t[-1] - tt <= window_s])
    return first, last


def t_heat(ctx: Ctx, budget: float) -> dict:
    ctx.rec_hz = 2.0
    mk = ctx.mark()
    ctx.position_loop(lambda t: 60.0 * DEG * math.sin(2 * math.pi * 0.25 * t), budget)
    d = ctx.since(mk)
    temps = [x for x in d["temp_c"] if x is not None]
    c_first, c_last = _first_last(ctx, d, "current_a")
    ctx.goto(0)
    return {"minutes_run": _r(budget / 60, 1), "start_temp_c": _r(temps[0], 1) if temps else "unavailable",
            "end_temp_c": _r(temps[-1], 1) if temps else "unavailable", "max_temp_c": _r(max(temps), 1) if temps else "unavailable",
            "mean_current_first_min_a": _r(c_first), "mean_current_last_min_a": _r(c_last)}


def t_rotation(ctx: Ctx, budget: float) -> dict:
    ctx.rec_hz = 2.0
    mk = ctx.mark()
    with ctx.velocity_mode():
        ctx.velocity_loop(lambda t: 90.0 * DEG * min(1.0, t / 2.0), budget)
    d = ctx.since(mk)
    temps = [x for x in d["temp_c"] if x is not None]
    c_first, c_last = _first_last(ctx, d, "current_a")
    ctx.goto(0)
    turns = (d["pos_deg"][-1] - d["pos_deg"][0]) / 360.0 if d["pos_deg"] else 0.0
    return {"output_turns": _r(turns, 1), "mean_abs_current_a": _r(_mean([abs(c) for c in d["current_a"]])),
            "current_first_min_a": _r(c_first), "current_last_min_a": _r(c_last),
            "start_temp_c": _r(temps[0], 1) if temps else "unavailable", "end_temp_c": _r(temps[-1], 1) if temps else "unavailable"}


def t_reversals(ctx: Ctx, budget: float) -> dict:
    f, A = 0.95, 10.0 * DEG
    ctx.rec_hz = 10.0
    mk = ctx.mark()
    ctx.position_loop(lambda t: A * math.sin(2 * math.pi * f * t), budget)
    d = ctx.since(mk)
    err = [abs(c - p) for c, p in zip(d["cmd_deg"], d["pos_deg"])]
    ctx.goto(0)
    return {"reversals": int(2 * f * budget), "mean_abs_current_a": _r(_mean([abs(c) for c in d["current_a"]])),
            "peak_tracking_error_deg": _r(max(err, default=0.0), 2)}


TESTS = {
    "baseline": t_baseline, "friction": t_friction, "repeat": t_repeat, "steps": t_steps, "chirp": t_chirp,
    "speedramp": t_speedramp, "accel": t_accel, "heat": t_heat, "rotation": t_rotation, "reversals": t_reversals,
    "friction_after": t_friction_after, "repeat_after": t_repeat_after,
}


# ----------------------------------------------------------------------------------------------------------------
# the runner
# ----------------------------------------------------------------------------------------------------------------
class Runner:
    def __init__(self, motor, log_root: Path, time_scale: float = 1.0, max_current: float = 8.0):
        self.motor = motor
        self.log_root = Path(log_root)
        self.time_scale = float(time_scale)
        self.max_current = float(max_current)
        self.state = "idle"        # idle running paused done ended aborted error
        self._paused, self._end = threading.Event(), threading.Event()
        self.reason = ""
        self.thread: Optional[threading.Thread] = None
        self.plan: list[dict] = []
        self.results: list[dict] = []
        self.index = 0
        self.ctx: Optional[Ctx] = None
        self.run_dir = self.log_root
        self.log: list[str] = []
        self.report_url = ""
        self._done_s = 0.0
        self.release_after = False
        self.on_say = None             # the app's recorder: every log line is also an event in the recording

    # -- control ---------------------------------------------------------------------------------------------
    def active(self) -> bool:
        return self.state in ("running", "paused")

    def say(self, text: str) -> None:
        self.log.append(f"{time.strftime('%H:%M:%S')}  {text}")
        self.log = self.log[-60:]
        if self.on_say:
            try:
                self.on_say(text)
            except Exception:  # noqa: BLE001
                pass

    def start(self, plan: list[dict]) -> None:
        if self.active():
            raise RuntimeError("a test run is already active")
        names = dict((k, n) for k, n, *_ in CATALOGUE)
        self.plan = [{"key": p["key"], "name": names[p["key"]], "minutes": max(0.1, float(p["minutes"]))}
                     for p in plan if p.get("key") in TESTS and p.get("on", True)]
        if not self.plan:
            raise ValueError("no tests selected")
        self.results, self.index, self.reason, self.report_url, self._done_s = [], 0, "", "", 0.0
        self.release_after = False
        self.log = []
        self._paused.clear()
        self._end.clear()
        stamp = time.strftime("%Y-%m-%d_%H-%M-%S")
        self.run_dir = self.log_root / stamp
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.motor.locked = True
        self.state = "running"
        self.thread = threading.Thread(target=self._main, daemon=True)
        self.thread.start()

    def pause(self) -> None:
        if self.state == "running":
            self._paused.set()
            self.say("pause requested")

    def resume(self) -> None:
        if self.state == "paused":
            self._paused.clear()
            self.say("resumed")

    def end(self, reason: str = "ended by the user") -> None:
        if self.active():
            self.reason = self.reason or reason
            self._end.set()
            self._paused.clear()

    def budget(self, p: dict) -> float:
        return max(1.0, p["minutes"] * 60.0 * self.time_scale)

    def status(self) -> dict:
        cur = self.plan[self.index] if self.plan and self.index < len(self.plan) else None
        total = sum(self.budget(p) for p in self.plan)
        elapsed_test = min(self.ctx.active_time(), self.budget(cur)) if (self.ctx and cur and self.active()) else 0.0
        return {"state": self.state, "reason": self.reason, "i": self.index + 1, "n": len(self.plan),
                "test": cur["name"] if cur else "", "test_elapsed_s": round(elapsed_test, 1),
                "test_budget_s": round(self.budget(cur), 1) if cur else 0,
                "total_elapsed_s": round(self._done_s + elapsed_test, 1), "total_budget_s": round(total, 1),
                "log": self.log[-6:], "results": [{k: v for k, v in r.items() if k != "metrics"} for r in self.results],
                "report_url": self.report_url}

    # -- the run ---------------------------------------------------------------------------------------------
    def _main(self) -> None:
        final = "done"
        try:
            (self.run_dir / "run.json").write_text(json.dumps(
                {"started": time.strftime("%Y-%m-%d %H:%M:%S"), "plan": self.plan, "time_scale": self.time_scale,
                 "current_limit_a": self.max_current, "ratio": self.motor.ratio, "limits": LIMITS}, indent=2))
            for i, p in enumerate(self.plan):
                self.index = i
                budget = self.budget(p)
                self.say(f"start {p['name']} ({p['minutes']:g} min)")
                ctx = Ctx(self, p["key"], budget)
                self.ctx = ctx
                entry = {"key": p["key"], "name": p["name"], "minutes": p["minutes"], "status": "done", "csv": ctx.csv_path.name}
                try:
                    entry["metrics"] = TESTS[p["key"]](ctx, budget)
                    self.say(f"finished {p['name']}")
                except Ended:
                    entry["status"] = "ended"
                    final = "ended"
                except Aborted as exc:
                    entry["status"], entry["reason"] = "aborted", str(exc)
                    self.reason, final = str(exc), "aborted"
                    self.say(f"STOPPED: {exc}")
                except Exception as exc:  # noqa: BLE001
                    entry["status"], entry["reason"] = "error", f"{type(exc).__name__}: {exc}"
                    self.reason, final = entry["reason"], "error"
                    self.say(f"ERROR in {p['name']}: {exc}")
                finally:
                    ctx.close()
                    self.results.append(entry)
                    self._done_s += budget
                    self.ctx = None
                if final != "done":
                    break
        finally:
            self._finish(final)

    def _finish(self, final: str) -> None:
        m = self.motor
        try:
            m.listeners.clear()
            if m.mode == "direct":
                m.stop_direct()
            if m.mode == "velocity":
                m.set_velocity_out(0.0)
                time.sleep(0.5)
                m.enter_position()
            m.apply_tuning("default")
            if self.release_after:
                m.release()
            elif final in ("done", "ended"):
                m.set_goal(0.0)
                t_end = time.perf_counter() + 30
                while time.perf_counter() < t_end and not (abs(m.goal - m.sp) < 1e-4 and abs(m.v) < 0.01):
                    time.sleep(0.1)
            else:
                m.hold()
        except Exception as exc:  # noqa: BLE001
            self.say(f"cleanup problem: {exc}")
        finally:
            m.locked = False
        try:
            write_report(self.run_dir, self.plan, self.results, final, self.reason)
            self.report_url = f"/logs/{self.run_dir.name}/report.html"
        except Exception as exc:  # noqa: BLE001
            self.say(f"report problem: {exc}")
        self.state = final
        self.say(f"run {final}")


# ----------------------------------------------------------------------------------------------------------------
# report: html + png plots
# ----------------------------------------------------------------------------------------------------------------
def _plot_csv(csv_path: Path, png: Path, title: str) -> bool:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = list(csv.DictReader(open(csv_path)))
    if len(rows) < 3:
        return False

    def col(name):
        return [float(r[name]) if r[name] != "" else float("nan") for r in rows]

    t = col("t_s")
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(8, 6.5))
    ax[0].plot(t, col("cmd_deg"), lw=0.8, label="command")
    ax[0].plot(t, col("pos_deg"), lw=0.8, label="shaft")
    ax[0].set_ylabel("angle (deg, output)")
    ax[0].legend(loc="upper right", fontsize=8)
    ax[1].plot(t, col("current_a"), lw=0.8, color="tab:red")
    ax[1].set_ylabel("motor current (A)")
    temp = col("temp_c")
    if any(x == x for x in temp):
        ax[2].plot(t, temp, lw=0.8, color="tab:orange")
        ax[2].set_ylabel("temperature (C)")
    else:
        ax[2].plot(t, col("vel_deg_s"), lw=0.8, color="tab:green")
        ax[2].set_ylabel("speed (deg/s)")
    ax[2].set_xlabel("active time (s)")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(png, dpi=90)
    plt.close(fig)
    return True


def _metrics_html(m) -> str:
    if isinstance(m, dict):
        items = []
        for k, v in m.items():
            if isinstance(v, (dict, list)):
                items.append(f"<tr><td>{html.escape(str(k))}</td><td><pre>{html.escape(json.dumps(v, indent=1))}</pre></td></tr>")
            else:
                items.append(f"<tr><td>{html.escape(str(k))}</td><td>{html.escape(str(v))}</td></tr>")
        return "<table>" + "".join(items) + "</table>"
    return html.escape(str(m))


def write_report(run_dir: Path, plan: list, results: list, final: str, reason: str) -> None:
    parts = []
    for r in results:
        csv_path = run_dir / r["csv"]
        img = ""
        png = csv_path.with_suffix(".png")
        try:
            if _plot_csv(csv_path, png, r["name"]):
                img = f'<img src="{png.name}" alt="{html.escape(r["name"])}">'
        except Exception as exc:  # noqa: BLE001
            img = f"<p>(plot failed: {html.escape(str(exc))})</p>"
        why = f"<p class=bad>{html.escape(r.get('reason', ''))}</p>" if r.get("reason") else ""
        parts.append(f"<section><h2>{html.escape(r['name'])} <small>{r['status']}, {r['minutes']:g} min</small></h2>{why}"
                     f"{_metrics_html(r.get('metrics', {}))}{img}<p><a href='{csv_path.name}'>{csv_path.name}</a></p></section>")
    doc = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Motor test report</title><style>
:root{{--bg:#fff;--fg:#111;--mute:#666;--line:#ddd}}@media(prefers-color-scheme:dark){{:root{{--bg:#111;--fg:#eee;--mute:#999;--line:#333}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.5 -apple-system,system-ui,sans-serif;max-width:860px;margin:32px auto;padding:0 16px}}
h1{{font-size:22px}}h2{{font-size:17px;margin-top:32px}}small{{color:var(--mute);font-weight:400}}
table{{border-collapse:collapse;margin:8px 0}}td{{border:1px solid var(--line);padding:3px 8px;vertical-align:top}}pre{{margin:0;font-size:12px;white-space:pre-wrap}}
img{{max-width:100%}}.bad{{color:#c00}}</style></head><body>
<h1>Motor test report</h1><p>Result: <b>{final}</b>{(' - ' + html.escape(reason)) if reason else ''}</p>
{''.join(parts)}</body></html>"""
    (run_dir / "report.html").write_text(doc)
    (run_dir / "results.json").write_text(json.dumps({"final": final, "reason": reason, "results": results}, indent=2, default=str))
