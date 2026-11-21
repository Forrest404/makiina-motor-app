"""Always-on recording for the motor app (imported by motor_slider.py).

Every run of the app writes one CSV file in <log dir>/recordings, named by its start time. It holds what the motor did
(position, setpoint, speed, current, temperature) and what happened (events: slider moves, zero set, repeat and test runs,
connection, thermal guard, problems). The file is flushed four times a second, so it is complete up to the moment something
goes wrong, also when the app itself crashes.

Rows are written 20 times a second while something is happening (the shaft or the setpoint moves, the current changes) and
once a second while it sits still, so a recording stays small: about 6 MB per hour of motion, 0.3 MB per hour at rest.
Nothing is ever deleted here.

Graphs: the same data is also saved as pictures next to the CSV. <name>.png is the whole recording (redrawn every 5 minutes,
when the motor disconnects and when the app stops); <name>_problem_HH-MM-SS.png is the minute before each problem and the
10 seconds after it. A recording that ended without its picture (a crash) gets one the next time the app starts.

Columns: time (local, ms), unix_s, pos_deg / cmd_deg (output shaft, relative to the zero), vel_deg_s, current_a, temp_c,
motor_rad (the motor shaft's own angle, which does not change when the zero is moved), event. A row is either a sample or
an event; an event that is a problem starts with "PROBLEM: ".
"""
from __future__ import annotations

import csv
import datetime
import math
import threading
import time
from pathlib import Path
from typing import Optional

COLS = ("time", "unix_s", "pos_deg", "cmd_deg", "vel_deg_s", "current_a", "temp_c", "motor_rad", "event")
PROBLEM = "PROBLEM: "
GUARD_NAMES = {0: "off", 1: "armed", 2: "ramping down", 3: "TRIPPED", 4: "recovering"}


def _stamp(t: float) -> str:
    return datetime.datetime.fromtimestamp(t).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


class Recorder:
    ACTIVE_S = 0.05          # between rows while something is happening
    IDLE_S = 1.0             # between rows while nothing changes
    LINGER_S = 2.0           # keep the fast rate this long after the last change

    def __init__(self, folder: Path, prefix: str = ""):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.path = self.folder / f"{prefix}{time.strftime('%Y-%m-%d_%H-%M-%S')}.csv"
        self._f = open(self.path, "w", newline="", buffering=1 << 16)
        self._w = csv.writer(self._f)
        self._w.writerow(COLS)
        self._lock = threading.Lock()
        self._motor = None
        self._max_current = None
        self._last_row = 0.0
        self._last_change = 0.0
        self._prev = None                   # (cmd, cur) of the last written row
        self._at_limit = False
        self._lost = False
        self._guard = None
        self._pending: dict = {}            # throttled events waiting: key -> (due time, text)
        self._last_throttled: dict = {}
        self._closed = False
        self._jobs: list = []               # graphs to draw: (due time, kind, problem time, text)
        self._last_problem_graph = 0.0
        self._last_overview = time.time()
        self._rows_since_overview = 0
        self._drawing = threading.Lock()
        self._thread = threading.Thread(target=self._tick, daemon=True)
        self._thread.start()

    # -- events ------------------------------------------------------------------------------------------------
    def event(self, text: str, problem: bool = False) -> None:
        now = time.time()
        with self._lock:
            if self._closed:
                return
            self._w.writerow((_stamp(now), f"{now:.3f}", "", "", "", "", "", "", (PROBLEM if problem else "") + str(text)))
            if problem:
                self._f.flush()
        if problem and now - self._last_problem_graph > self.PROBLEM_GAP_S:      # a picture of what led up to it, once it has played out
            self._last_problem_graph = now
            self._jobs.append((now + self.AFTER_S, "problem", now, str(text)))

    def event_throttled(self, key: str, text: str, gap: float = 1.0) -> None:
        """For things that arrive in bursts (a dragged slider): the first one at once, then the latest once the burst ends."""
        now = time.time()
        if now - self._last_throttled.get(key, 0.0) >= gap and key not in self._pending:
            self._last_throttled[key] = now
            self.event(text)
        else:
            self._pending[key] = (now + 0.3, text)

    # -- samples -----------------------------------------------------------------------------------------------
    def attach(self, motor, max_current: float) -> None:
        self._motor, self._max_current = motor, float(max_current)
        self._prev, self._at_limit, self._lost, self._guard = None, False, False, None
        motor.rec = self

    def detach(self) -> None:
        if self._motor is not None:
            self._motor.rec = None
            self._jobs.append((time.time(), "overview", None, ""))
        self._motor = None

    def sample(self, s: dict, motor_rad: float) -> None:
        """Called by the motor's poller for every good read (40 a second); decides whether this one becomes a row."""
        now = time.time()
        cmd, cur = s["cmd"], s["cur"]
        prev = self._prev
        if prev is None or abs(s["vel"]) > math.radians(0.5) or cmd != prev[0] or abs(cur - prev[1]) > 0.15:
            self._last_change = now
        gap = self.ACTIVE_S if now - self._last_change < self.LINGER_S else self.IDLE_S
        lim = self._max_current
        if lim:
            at_limit = abs(cur) > 0.95 * lim
            if at_limit != self._at_limit:
                self._at_limit = at_limit
                self.event(f"motor current reached the {lim:g} A limit" if at_limit else "motor current back under the limit", problem=at_limit)
        if now - self._last_row < gap - 0.005:
            return
        self._last_row, self._prev = now, (cmd, cur)
        self._rows_since_overview += 1
        temp = s.get("temp")
        with self._lock:
            if self._closed:
                return
            self._w.writerow((_stamp(now), f"{now:.3f}", f"{math.degrees(s['pos']):.3f}", f"{math.degrees(cmd):.3f}",
                              f"{math.degrees(s['vel']):.2f}", f"{cur:.3f}", "" if temp is None else f"{temp:.1f}",
                              f"{motor_rad:.4f}", ""))

    # -- housekeeping: link and thermal guard changes, late throttled events, flushing ---------------------------------
    def _tick(self) -> None:
        while not self._closed:
            time.sleep(0.25)
            now = time.time()
            for key, (due, text) in list(self._pending.items()):
                if now >= due:
                    del self._pending[key]
                    self._last_throttled[key] = now
                    self.event(text)
            m = self._motor
            if m is not None:
                try:
                    lost = (not m.latest["ok"]) and m.fail_count > 5
                    if lost != self._lost:
                        self._lost = lost
                        self.event("the motor stopped answering" if lost else "the motor is answering again", problem=lost)
                        if lost:
                            self._jobs.append((now, "overview", None, ""))
                    ts = m.act.thermal_status
                    if ts is not None and m.act.thermal_status_age_s < 5.0:
                        state = int(ts.state)
                        if self._guard is not None and state != self._guard:
                            self.event(f"thermal guard: {GUARD_NAMES.get(state, state)} (limit {float(ts.limit_c):.0f} C, "
                                       f"board {float(ts.temperature_c):.1f} C)", problem=state in (2, 3))
                        self._guard = state
                except Exception:  # noqa: BLE001 - recording must never disturb the motor
                    pass
            with self._lock:
                if not self._closed:
                    self._f.flush()
            if now - self._last_overview > self.OVERVIEW_S and self._rows_since_overview:
                self._jobs.append((now, "overview", None, ""))
            due = [j for j in self._jobs if j[0] <= now]
            if due and self._drawing.acquire(blocking=False):          # drawing takes a second or so: never in this loop
                self._jobs = [j for j in self._jobs if j[0] > now]
                threading.Thread(target=self._draw, args=(due,), daemon=True).start()

    PROBLEM_GAP_S = 30.0     # at most one problem picture per this many seconds
    BEFORE_S = 60.0          # a problem picture shows this long before the problem ...
    AFTER_S = 10.0           # ... and this long after it
    OVERVIEW_S = 300.0       # the whole-recording picture is redrawn this often while data comes in

    def graph_path(self, problem_t: Optional[float] = None) -> Path:
        if problem_t is None:
            return self.path.with_suffix(".png")
        return self.path.with_name(f"{self.path.stem}_problem_{time.strftime('%H-%M-%S', time.localtime(problem_t))}.png")

    def _draw(self, jobs: list, locked: bool = True) -> None:
        try:
            done_overview = False
            for _due, kind, t, text in jobs:
                try:
                    if kind == "problem":
                        save_graph(self.path, self.graph_path(t), t - self.BEFORE_S, t + self.AFTER_S, mark=t,
                                   title=f"Problem at {time.strftime('%H:%M:%S', time.localtime(t))}: {text}")
                    elif not done_overview:
                        done_overview = True
                        self._last_overview, self._rows_since_overview = time.time(), 0
                        save_graph(self.path, self.graph_path(), title=f"Recording {self.path.stem}")
                except Exception:  # noqa: BLE001 - a picture that fails must not stop the recording
                    pass
        finally:
            if locked:
                self._drawing.release()

    def close(self) -> None:
        self.event("app stopped")
        with self._lock:
            self._closed = True
            self._f.close()
        jobs, self._jobs = self._jobs, []
        with self._drawing:                                            # the last pictures, before the app goes
            self._draw(jobs + [(0.0, "overview", None, "")], locked=False)


# ---- reading a recording back (for the recordings page) -------------------------------------------------------------
def list_recordings(folder: Path) -> list[dict]:
    out = []
    for p in sorted(Path(folder).glob("*.csv"), reverse=True):
        st = p.stat()
        graphs = sorted(g.name for g in Path(folder).glob(p.stem + "*.png"))
        out.append({"name": p.name, "size": st.st_size, "modified": st.st_mtime, "graphs": graphs})
    return out


def _num(text: str) -> Optional[float]:
    try:
        return float(text) if text != "" else None
    except ValueError:
        return None


def read_recording(path: Path, t0: Optional[float] = None, t1: Optional[float] = None, points: int = 1500) -> dict:
    """Events (all of them) and samples between t0 and t1 [unix s], thinned to about `points` time buckets. In each bucket
    the rows with the lowest and highest position and current are kept, so a short spike is never thinned away."""
    events, rows = [], []
    first = last = None
    with open(path, newline="") as f:
        reader = csv.reader(f)
        next(reader, None)
        for r in reader:
            if len(r) < 9:
                continue                                  # a row cut short by a crash
            t = _num(r[1])
            if t is None:
                continue
            first = t if first is None else first
            last = t
            if r[8]:
                events.append([t, r[8][len(PROBLEM):] if r[8].startswith(PROBLEM) else r[8], r[8].startswith(PROBLEM)])
            elif (t0 is None or t >= t0) and (t1 is None or t <= t1):
                rows.append((t, _num(r[2]), _num(r[3]), _num(r[4]), _num(r[5]), _num(r[6])))
    if rows and len(rows) > 4 * points:
        lo, hi = rows[0][0], rows[-1][0]
        width = (hi - lo) / points or 1.0
        buckets: dict = {}
        for row in rows:
            buckets.setdefault(int((row[0] - lo) / width), []).append(row)
        thin = []
        for k in sorted(buckets):
            b = buckets[k]
            keep = {b[0], b[-1]}
            for i in (1, 4):
                vals = [x for x in b if x[i] is not None]
                if vals:
                    keep.add(min(vals, key=lambda x: x[i]))
                    keep.add(max(vals, key=lambda x: x[i]))
            thin.extend(sorted(keep))
        rows = thin
    return {"first": first, "last": last, "events": events, "rows": rows}


# ---- the same data as pictures --------------------------------------------------------------------------------------
def save_graph(csv_path: Path, png_path: Path, t0: Optional[float] = None, t1: Optional[float] = None,
               title: str = "", mark: Optional[float] = None) -> bool:
    """Position, current, speed and temperature against the clock, with the events drawn in. False if there is nothing to draw."""
    import matplotlib.dates as mdates
    from matplotlib.figure import Figure               # not pyplot: this runs in a thread of its own, next to the test reports

    data = read_recording(Path(csv_path), t0, t1, points=2500)
    rows = data["rows"]
    if not rows:
        return False
    lo = rows[0][0] if t0 is None else max(t0, rows[0][0] - 1.0)      # no empty stretch before the recording began
    hi = t1 if t1 is not None else rows[-1][0]
    clock = lambda t: datetime.datetime.fromtimestamp(t)   # noqa: E731
    x = [clock(r[0]) for r in rows]
    events = [e for e in data["events"] if lo <= e[0] <= hi]
    panels = [("position (deg)", [(2, "0.6", "setpoint"), (1, "tab:blue", "shaft")]), ("motor current (A)", [(4, "tab:red", None)]),
              ("speed (deg/s)", [(3, "tab:green", None)]), ("temperature (C)", [(5, "tab:orange", None)])]
    listed = events if mark is not None else ([e for e in events if e[2]] or events)   # a close-up lists everything that led up to it
    listed = listed[-18:]
    fig = Figure(figsize=(11, 8.6 + 0.17 * len(listed)))
    axes = fig.subplots(4, 1, sharex=True)
    for ax, (label, series) in zip(axes, panels):
        for i, colour, name in series:
            pts = [(xx, r[i]) for xx, r in zip(x, rows) if r[i] is not None]
            if pts:
                ax.plot([p[0] for p in pts], [p[1] for p in pts], lw=0.9, color=colour, label=name)
            elif len(series) == 1:
                ax.text(0.5, 0.5, "no data from the drive", transform=ax.transAxes, ha="center", va="center", color="0.5", fontsize=9)
                ax.set_yticks([])
        for t, _text, bad in events:
            if bad or mark is not None:                        # in a close-up every event is drawn, in the overview only problems
                ax.axvline(clock(t), color="tab:red" if bad else "0.5", lw=0.8, ls="--" if bad else ":", alpha=0.8)
        if mark is not None:
            ax.axvline(clock(mark), color="tab:red", lw=1.4)
        ax.set_ylabel(label)
        ax.grid(True, lw=0.3, alpha=0.6)
        if any(name for _i, _c, name in series):
            ax.legend(loc="upper left", fontsize=8, frameon=False, ncol=2)
    axes[0].set_xlim(clock(lo), clock(hi))
    axes[-1].xaxis.set_major_formatter(mdates.DateFormatter("%H:%M:%S"))
    axes[0].set_title(title or Path(csv_path).stem, fontsize=11, loc="left")
    lines = [f"{time.strftime('%H:%M:%S', time.localtime(t))}  {'PROBLEM  ' if bad else ''}{text}" for t, text, bad in listed]
    bottom = 0.05 + 0.021 * len(lines)
    fig.subplots_adjust(left=0.08, right=0.98, top=0.95, bottom=bottom + 0.03, hspace=0.12)
    if lines:
        fig.text(0.08, bottom - 0.012, "\n".join(lines), fontsize=8, va="top", family="monospace")
    fig.savefig(png_path, dpi=110)
    return True


def draw_missing(folder: Path, skip: Optional[Path] = None) -> None:
    """A recording that ended without its picture (the app crashed, or it predates the pictures) gets one now."""
    for p in sorted(Path(folder).glob("*.csv"), reverse=True)[:20]:
        if skip is not None and p == skip:
            continue
        png = p.with_suffix(".png")
        try:
            if not png.exists() or png.stat().st_mtime < p.stat().st_mtime:
                save_graph(p, png, title=f"Recording {p.stem}")
        except Exception:  # noqa: BLE001
            pass


def tail_history(folder: Path, seconds: float = 600.0, skip: Optional[Path] = None, step: float = 0.5) -> list:
    """The last `seconds` of the newest earlier recording, as dashboard rows [unix s, pos, setpoint, speed, current, temp]
    about `step` apart: what the dashboard shows after the app was restarted."""
    for p in sorted(Path(folder).glob("*.csv"), reverse=True)[:10]:
        if skip is not None and p == skip:
            continue
        rows, last = [], None
        with open(p, newline="") as f:
            reader = csv.reader(f)
            next(reader, None)
            for r in reader:
                if len(r) >= 9 and not r[8]:
                    t = _num(r[1])
                    if t is not None:
                        rows.append((t, r))
        if not rows:
            continue
        end, out = rows[-1][0], []
        for t, r in rows:
            if t >= end - seconds and (last is None or t - last >= step - 0.01):
                last = t
                out.append([round(t, 2), _num(r[2]), _num(r[3]), _num(r[4]), _num(r[5]), _num(r[6])])
        return out
    return []
