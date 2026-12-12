"""A slider for one Makiina motor.

    .venv/bin/python motor_slider.py                 # find the board by its discovery beacon
    .venv/bin/python motor_slider.py --board 0x586   # a known board id
    .venv/bin/python motor_slider.py --sim           # simulated motor, no hardware

Opens http://127.0.0.1:8730 (this computer only).

Safety, by design:
  * nothing moves when the page opens; the target starts at where the shaft is
  * --max-current 8 A by default: the limit the maker's own console allows for the M actuator. That is already too
    strong to stop by hand; pass --max-current 2 for a gentle run (5 is the maker's limit for the S actuator). The
    drive's setting accepts up to 12 A, which is above the maker's limit and heats fast.
    --max-speed-deg 90 deg/s (output shaft)
  * the slider reaches +/- --span-deg degrees (output shaft, after the 1:--ratio gearbox) around the start
  * Hold = stay where it is now; Release = free shaft (no torque)
  * closing the page holds the motor where it was last told to go
"""
from __future__ import annotations

import argparse
import asyncio
import collections
import json
import logging
import math
import sys
import threading
import time
from pathlib import Path

from aiohttp import WSMsgType, web

import makiina.actuator as ma
import motor_recorder
import motor_tests

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Motor slider</title>
<style>
  :root { --bg:#fff; --fg:#111; --mute:#666; --line:#ddd; --acc:#111; }
  @media (prefers-color-scheme: dark) { :root { --bg:#111; --fg:#eee; --mute:#999; --line:#333; --acc:#eee; } }
  body { background:var(--bg); color:var(--fg); font:16px/1.5 -apple-system,system-ui,sans-serif;
         max-width:560px; margin:48px auto; padding:0 16px; }
  h1 { font-size:20px; font-weight:600; margin:0 0 4px; }
  .sub { color:var(--mute); margin:0 0 32px; }
  input[type=range] { width:100%; margin:8px 0 4px; accent-color:var(--acc); }
  .row { display:flex; justify-content:space-between; color:var(--mute); font-size:14px; }
  .big { font-size:40px; font-variant-numeric:tabular-nums; margin:16px 0 0; }
  .grid { display:grid; grid-template-columns:1fr 1fr 1fr 1fr; gap:12px; margin:28px 0; }
  .grid div { border:1px solid var(--line); border-radius:6px; padding:8px 10px; }
  .grid b { display:block; font-size:12px; font-weight:400; color:var(--mute); }
  .grid span { font-variant-numeric:tabular-nums; }
  button { font:inherit; padding:8px 16px; border:1px solid var(--line); background:none; color:var(--fg);
           border-radius:6px; cursor:pointer; margin-right:8px; }
  button:hover { border-color:var(--fg); }
  #status { color:var(--mute); margin-top:24px; font-size:14px; }
  #status.bad { color:#c00; }
  .connbox { border:1px solid #c00; border-radius:6px; padding:10px 12px; margin:0 0 20px; display:flex; gap:12px; align-items:center; flex-wrap:wrap; }
  .connbox span { flex:1; min-width:200px; }
  .connbox[hidden] { display:none; }
  hr { border:0; border-top:1px solid var(--line); margin:40px 0 24px; }
  h2 { font-size:17px; font-weight:600; margin:0 0 8px; }
  select, input[type=number] { font:inherit; background:none; color:var(--fg); border:1px solid var(--line); border-radius:6px; padding:3px 6px; }
  input[type=number] { width:64px; }
  .rrow { align-items:center; margin:8px 0; color:var(--fg); }
  .rrow input { width:80px; }
  .rrow button { margin-right:0; }
  details { margin:8px 0 16px; color:var(--mute); }
  .trow { display:grid; grid-template-columns:1fr auto; gap:2px 12px; margin:10px 0; color:var(--fg); }
  .trow small { grid-column:1 / 3; color:var(--mute); }
  .go { font-size:18px; padding:12px 28px; border-color:var(--fg); }
  .bar { height:8px; background:var(--line); border-radius:4px; margin:6px 0; overflow:hidden; }
  .bar i { display:block; height:100%; width:0; background:var(--acc); }
  #tlog { color:var(--mute); font-size:12px; white-space:pre-wrap; margin:12px 0 0; }
  .bad { color:#c00; }
</style></head><body>
<h1>Motor slider</h1>
<div class="connbox" id="conn" hidden><span id="conntxt">The motor is not connected.</span><button id="connect">Connect motor</button></div>
<p class="sub" id="info">connecting…</p>
<p style="margin:-24px 0 24px;font-size:14px"><a href="/dashboard" target="_blank" style="color:var(--mute)">Open the dashboard</a> · <a href="/recordings" target="_blank" style="color:var(--mute)">Recordings</a></p>

<div class="big"><span id="deg">0.0</span>° <span style="font-size:16px;color:var(--mute)">output shaft</span></div>
<input id="s" type="range" min="-1" max="1" step="0.001" value="0" disabled>
<div class="row"><span id="lo"></span><span>0°</span><span id="hi"></span></div>

<div class="grid">
  <div><b>position (°)</b><span id="pos">–</span></div>
  <div><b>motor current (A)</b><span id="cur">–</span></div>
  <div><b>speed (°/s)</b><span id="vel">–</span></div>
  <div><b>temperature (°C)</b><span id="tmp">–</span></div>
</div>

<div class="row" style="margin:8px 0 16px"><span>Smoothness
  <select id="sm"><option value="1">snappy</option><option value="2" selected>smooth</option><option value="3">very smooth</option><option value="4">quietest (slow)</option></select></span></div>
<button id="hold">Hold here</button>
<button id="center">Back to 0°</button>
<button id="zero">Set position as 0°</button>
<button id="free">Release (free shaft)</button>
<div id="status"></div>

<hr>
<h2>Repeat between two positions</h2>
<div class="row rrow"><span>Position A <input id="ra" type="number" step="0.1"> °</span><button id="rseta">Set A here</button></div>
<div class="row rrow"><span>Position B <input id="rb" type="number" step="0.1"> °</span><button id="rsetb">Set B here</button></div>
<div class="row rrow"><span>Repeats <input id="rn" type="number" min="1" step="1" value="10"></span><span>one repeat is A to B and back</span></div>
<p><button id="rstart" class="go">Start</button><button id="rpause" hidden>Pause</button><button id="rstop" hidden>Stop</button></p>
<div id="rstat" class="sub" style="margin:0"></div>
<p id="rlink" hidden style="margin:4px 0 0;font-size:14px"><a href="/recordings#problem" target="_blank">See what led up to it</a></p>

<hr>
<h2>Stress tests</h2>
<div id="tcfg">
  <div class="row" style="margin:6px 0">
    <span>Length <select id="preset"><option value="quick">Quick (about 15 min)</option><option value="standard" selected>Standard (about 1.5 h)</option><option value="long">Long (about 3 h)</option></select></span>
    <span id="ttotal"></span></div>
  <details><summary>Customise tests and minutes</summary><div id="tlist"></div></details>
  <p><button id="tstart" class="go">Start tests</button></p>
  <p class="sub" style="margin:0">The motor spins by itself. Keep clear of the shaft and a hand near the power switch.</p>
</div>
<div id="trun" hidden>
  <div id="tname" style="font-weight:600"></div>
  <div class="bar"><i id="b1"></i></div>
  <div class="bar"><i id="b2"></i></div>
  <div class="row"><span id="tt"></span><span id="tr"></span></div>
  <p><button id="tpause">Pause</button><button id="tend">End</button></p>
  <div id="tlog"></div>
</div>
<div id="tdone" hidden></div>

<script>
const $ = id => document.getElementById(id);
let ws, span = 1, start = 0, lastSend = 0, defs = [], testsActive = false, repActive = false, repFilled = false, lastPos = null;
const fmt = s => { s = Math.max(0, Math.round(s)); const h = Math.floor(s/3600), m = Math.floor(s%3600/60), x = s%60; return (h ? h+'h ' : '') + (m||h ? m+'m ' : '') + x+'s'; };
function buildTests() {
  $('tlist').innerHTML = defs.map(d => `<div class="trow"><label><input type="checkbox" data-k="${d.key}" checked> ${d.name}</label>
    <span><input type="number" min="0.1" step="0.5" data-m="${d.key}" ${d.fixed ? 'disabled' : ''}> min</span><small>${d.desc}</small></div>`).join('');
  document.querySelectorAll('#tlist input').forEach(i => i.oninput = totalTests);
  applyPreset();
}
function applyPreset() { const p = $('preset').value; defs.forEach(d => { document.querySelector(`[data-m="${d.key}"]`).value = d.minutes[p]; }); totalTests(); }
function plan() { return defs.map(d => ({key: d.key, on: document.querySelector(`[data-k="${d.key}"]`).checked, minutes: parseFloat(document.querySelector(`[data-m="${d.key}"]`).value) || d.minutes.quick})); }
function totalTests() { const t = plan().filter(p => p.on).reduce((a, p) => a + p.minutes, 0); $('ttotal').textContent = `about ${fmt(t*60)}`; }
function renderTests(t) {
  const active = t.state === 'running' || t.state === 'paused';
  testsActive = active;
  $('trun').hidden = !active; $('tcfg').hidden = active;
  $('s').disabled = active || repActive; $('sm').disabled = active || repActive;
  if (active) {
    $('tname').textContent = `${t.i}/${t.n}  ${t.test}` + (t.state === 'paused' ? '  (paused)' : '');
    $('b1').style.width = (100 * t.test_elapsed_s / Math.max(1, t.test_budget_s)) + '%';
    $('b2').style.width = (100 * t.total_elapsed_s / Math.max(1, t.total_budget_s)) + '%';
    $('tt').textContent = `this test ${fmt(t.test_elapsed_s)} of ${fmt(t.test_budget_s)}`;
    $('tr').textContent = `${fmt(t.total_budget_s - t.total_elapsed_s)} left`;
    $('tpause').textContent = t.state === 'paused' ? 'Resume' : 'Pause';
    $('tlog').textContent = t.log.join('\\n');
    $('tdone').hidden = true;
  } else if (t.state !== 'idle') {
    const bad = t.state === 'aborted' || t.state === 'error';
    $('tdone').hidden = false;
    $('tdone').innerHTML = `<p class="${bad ? 'bad' : ''}">Run ${t.state}${t.reason ? ': ' + t.reason : ''}.` +
      (t.report_url ? ` <a href="${t.report_url}" target="_blank">Open the report</a>` : '') + '</p>' +
      t.results.map(r => `<div>${r.status === 'done' ? '✓' : '•'} ${r.name} <small>${r.status}${r.reason ? ': ' + r.reason : ''}</small></div>`).join('');
  }
}
function renderRepeat(r) {
  const active = r.state === 'running' || r.state === 'paused', ended = repActive && !active;
  repActive = active;
  const deg = v => (v*180/Math.PI).toFixed(1);
  if (!repFilled) { repFilled = true; if (r.a != null) { $('ra').value = deg(r.a); $('rb').value = deg(r.b); $('rn').value = r.count; } }
  $('rstart').hidden = active; $('rpause').hidden = !active; $('rstop').hidden = !active;
  $('rpause').textContent = r.state === 'paused' ? 'Resume' : 'Pause';
  ['ra', 'rb', 'rn', 'rseta', 'rsetb', 'center', 'zero'].forEach(id => $(id).disabled = active);
  $('s').disabled = active || testsActive; $('sm').disabled = active || testsActive;
  if (active || ended) { $('s').value = r.goal / span; $('deg').textContent = deg(r.goal); }
  const n = `${r.done} of ${r.count}`;
  $('rlink').hidden = r.state !== 'failed';
  $('rstat').className = r.state === 'failed' ? 'sub bad' : 'sub';
  $('rstat').textContent = r.state === 'running' ? `Repeat ${Math.min(r.done + 1, r.count)} of ${r.count}, going to ${r.leg}`
    : r.state === 'paused' ? `Paused at ${n} done, on the way to ${r.leg}`
    : r.state === 'done' ? `Done: ${r.count} repeats.`
    : r.state === 'stopped' ? `Stopped after ${n}.`
    : r.state === 'failed' ? `Ended after ${n}: ${r.reason}.` : '';
}
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => $('status').textContent = '';
  ws.onclose = () => { $('status').textContent = 'disconnected, motor holds its last target'; $('status').className = 'bad'; $('s').disabled = true; setTimeout(connect, 1500); };
  ws.onmessage = e => {
    const m = JSON.parse(e.data);
    if (m.hello) {
      span = m.span; start = m.start;
      $('info').textContent = `board 0x${m.board.toString(16)} · 1:${m.ratio} · max ${m.max_current} A · max ${m.max_speed}°/s`;
      $('lo').textContent = `-${(span*180/Math.PI).toFixed(0)}°`; $('hi').textContent = `+${(span*180/Math.PI).toFixed(0)}°`;
      $('s').disabled = testsActive || repActive; $('status').className = ''; if (m.smooth) $('sm').value = m.smooth;
      if (m.defs && !defs.length) { defs = m.defs; buildTests(); }
    }
    if (m.state) {
      lastPos = m.state.pos;
      $('pos').textContent = (m.state.pos*180/Math.PI).toFixed(1);
      $('cur').textContent = m.state.cur.toFixed(2);
      $('vel').textContent = (m.state.vel*180/Math.PI).toFixed(1);
      $('tmp').textContent = m.state.temp == null ? 'n/a' : m.state.temp.toFixed(1);
    }
    if (m.tests) renderTests(m.tests);
    if (m.repeat) renderRepeat(m.repeat);
    if (m.reload) { location.reload(); return; }
    if (m.link) {
      const L = m.link;
      $('conn').hidden = L.connected && !L.busy;
      $('conntxt').textContent = L.busy ? 'Connecting to the motor…' : (L.lost ? 'The motor stopped answering. ' : 'The motor is not connected. ') + (L.busy ? '' : L.status);
      $('connect').disabled = L.busy;
      $('connect').textContent = L.lost ? 'Reconnect motor' : 'Connect motor';
      if (!L.connected) { $('s').disabled = true; $('info').textContent = 'no motor'; }
    }
    if (m.target !== undefined) { $('s').value = m.target / span; $('deg').textContent = (m.target*180/Math.PI).toFixed(1); }
    if (m.msg !== undefined) { $('status').textContent = m.msg; $('status').className = m.bad ? 'bad' : ''; }
  };
}
$('s').oninput = () => {
  const rel = parseFloat($('s').value) * span;
  $('deg').textContent = (rel*180/Math.PI).toFixed(1);
  const now = performance.now();
  if (now - lastSend > 20 && ws.readyState === 1) { lastSend = now; ws.send(JSON.stringify({target: rel})); }
};
$('s').onchange = () => ws.readyState === 1 && ws.send(JSON.stringify({target: parseFloat($('s').value) * span}));
$('sm').onchange = () => ws.send(JSON.stringify({smooth: parseInt($('sm').value)}));
$('hold').onclick   = () => ws.send(JSON.stringify({hold: true}));
$('center').onclick = () => ws.send(JSON.stringify({target: 0}));
$('zero').onclick   = () => ws.send(JSON.stringify({zero: true}));
$('free').onclick   = () => ws.send(JSON.stringify({free: true}));
$('rseta').onclick = () => { if (lastPos != null) $('ra').value = (lastPos*180/Math.PI).toFixed(1); };
$('rsetb').onclick = () => { if (lastPos != null) $('rb').value = (lastPos*180/Math.PI).toFixed(1); };
$('rstart').onclick = () => ws.send(JSON.stringify({repeat_start: {a: parseFloat($('ra').value), b: parseFloat($('rb').value), count: parseInt($('rn').value)}}));
$('rpause').onclick = () => ws.send(JSON.stringify({[$('rpause').textContent === 'Resume' ? 'repeat_resume' : 'repeat_pause']: true}));
$('rstop').onclick = () => ws.send(JSON.stringify({repeat_stop: true}));
$('preset').onchange = applyPreset;
$('connect').onclick = () => { $('connect').disabled = true; $('conntxt').textContent = 'Connecting to the motor…'; ws.send(JSON.stringify({connect: true})); };
$('tstart').onclick = () => ws.send(JSON.stringify({tests_start: plan()}));
$('tpause').onclick = () => ws.send(JSON.stringify({[$('tpause').textContent === 'Resume' ? 'tests_resume' : 'tests_pause']: true}));
$('tend').onclick = () => ws.send(JSON.stringify({tests_end: true}));
connect();
</script></body></html>
"""


SMOOTHNESS = {   # level: (accel deg/s^2 at the output, jerk = accel * this per s, approach gain 1/s, velocity time constant s)
    1: (720.0, 20.0, 6.0, 0.05),   # snappy
    2: (270.0, 8.0, 4.0, 0.10),    # smooth
    3: (90.0, 4.0, 2.5, 0.20),     # very smooth
    4: (40.0, 3.0, 1.5, 0.30),     # quietest: also slower (see SPEED_CAP_DEG)
}
SPEED_CAP_DEG = {4: 45.0}          # level -> max output deg/s

#: Softer drive tuning for a quiet motor (written to the drive's RAM only; a power-cycle or --stock restores the
#: factory values). The stock board had: kp_angle 25, kp_velocity 0.3, ki_velocity 1.2, position_filter_amount 0.02,
#: output_ramp 1000, adaptive_vpid_p 0.075..0.3, adaptive_vpid_i 0.3..1.2.
QUIET_TUNING = {
    "kp_angle": 12.0,                 # softer position stiffness: less hunting and whine
    "kd_angle": 0.0,
    "kp_velocity": 0.15,
    "ki_velocity": 0.6,
    "position_filter_amount": 0.05,   # light low-pass on the targets
    "output_ramp": 400.0,             # softer output slew [rad/s per s at the motor shaft]
}

#: This board's factory values (read from it on 2026-11-20) and a stiffer "firm" set, for the step tests.
FACTORY_TUNING = {"kp_angle": 25.0, "kd_angle": 0.0, "kp_velocity": 0.3, "ki_velocity": 1.2,
                  "position_filter_amount": 0.02, "output_ramp": 1000.0}
FACTORY_ADAPTIVE = {"p_min": 0.075, "p_max": 0.3, "i_min": 0.3, "i_max": 1.2}
FIRM_TUNING = {"kp_angle": 35.0, "kd_angle": 0.0, "kp_velocity": 0.4, "ki_velocity": 1.6,
               "position_filter_amount": 0.02, "output_ramp": 1000.0}
FIRM_ADAPTIVE = {"p_min": 0.1, "p_max": 0.4, "i_min": 0.4, "i_max": 1.6}
QUIET_ADAPTIVE = {"p_min": 0.04, "p_max": 0.15, "i_min": 0.15, "i_max": 0.6}


class Motor:
    """The one actuator. The page sets a GOAL; a 100 Hz thread moves a setpoint toward it with a speed,
    acceleration and jerk limit (an S-curve), and streams that setpoint to the drive. All angles here are
    at the OUTPUT shaft, relative to where it started."""

    RATE_HZ = 100.0

    def __init__(self, act: ma.Actuator, span: float, max_current: float, max_speed: float, ratio: float,
                 smoothness: int = 2, quiet: bool = True, history=None, stats=None):
        """span [rad] and max_speed [rad/s] are at the OUTPUT shaft; ratio is the gearbox (36 = 36:1)."""
        self.act = act
        self.ratio = float(ratio)
        self.span = span
        self.vmax = float(max_speed)
        start = act.current_pos
        if start is None:
            raise RuntimeError("the motor did not answer (check power, CAN wiring and termination)")
        self.start = float(start)
        act.max_current = max_current       # the torque budget
        act.max_velocity = max_speed * self.ratio * 1.5   # drive cap (motor rad/s) above the trajectory, never in its way
        self._stock: dict = {}
        if quiet:
            try:
                self._stock = act.read_settings(list(QUIET_TUNING))
                for name, value in QUIET_TUNING.items():
                    setattr(act, name, value)
                # the adaptive velocity loop rescales its own gains: soften both ends together
                act.configure_adaptive_vpid(enabled=True, p_min=0.04, p_max=0.15, i_min=0.15, i_max=0.6,
                                            vel_min_rad_s=0.0, vel_max_rad_s=30.0)
            except Exception as exc:  # noqa: BLE001
                logging.getLogger("motor_slider").warning("could not apply the quiet tuning: %s", exc)
        self.vmax_user = self.vmax
        act.set_position_mode()
        act.target_pos = self.start         # hold where it is; nothing moves yet
        self.goal = 0.0                     # where the slider says
        self.sp = 0.0                       # the smoothed setpoint actually sent
        self.v = 0.0                        # its velocity, rad/s (output)
        self.a = 0.0                        # its acceleration, rad/s^2 (output)
        self.free = False
        self.mode = "trajectory"            # trajectory (the slider's S-curve) | direct (a test streams a function) | velocity
        self.direct_fn = None
        self.direct_t0 = 0.0
        self.cmd_vel = 0.0                  # commanded output speed in velocity mode, rad/s
        self.locked = False                 # True while a test run owns the motor
        self._rezeroed = False              # set by set_zero() for the poller
        self.rec = None                     # the app's Recorder, fed every good read
        self.listeners: list = []           # callables fed every polled sample
        self.fail_count = 0
        self.default_tuning = "quiet" if quiet else "stock"
        self.latest = {"ok": False, "t": 0.0, "pos": 0.0, "cmd": 0.0, "vel": 0.0, "cmd_vel": 0.0, "cur": 0.0, "temp": None}
        # dashboard: session stats and a 10 min history at 2 Hz
        self.max_current = float(max_current)
        self.tuning_name = self.default_tuning if (not quiet or self._stock) else "stock"
        self.t_start = time.time()
        self.t_ok0 = time.perf_counter()     # reference for "no good read yet"
        # peaks and the history belong to the app, not to this connection: they are handed in and survive a reconnect
        self.stats = stats if stats is not None else {"peak_cur": 0.0, "peak_temp": None, "peak_speed": 0.0, "travel": 0.0,
                                                      "reads_ok": 0, "reads_failed": 0}
        self.history = history if history is not None else collections.deque(maxlen=1200)
        self.poll_hz = 0.0
        self._settings_cache = (0.0, None)
        self.set_smoothness(smoothness)
        self._lock = threading.Lock()
        self._io = threading.Lock()          # one polled read on the bus at a time (replies would collide)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self._poller = threading.Thread(target=self._poll, daemon=True)
        self._poller.start()

    def read(self) -> tuple:
        """(position rad at the motor shaft, current A), one polled round trip each, never two at once."""
        with self._io:
            return self.act.current_pos, self.act.current_draw

    POLL_HZ = 40.0

    def temperature(self):
        """Drive temperature in C from its own thermal status frames (firmware 2.06+), None if not available."""
        try:
            st = self.act.thermal_status
            if st is not None and self.act.thermal_status_age_s < 3.0:
                t = float(st.temperature_c)
                return t if t == t else None
        except Exception:  # noqa: BLE001
            pass
        return None

    def _poll(self) -> None:
        """The one place the bus is polled: position every tick, current every fifth; feeds the page, the tests and logs."""
        period, n, last_pos, last_t, vel_s, cur = 1.0 / self.POLL_HZ, 0, None, None, 0.0, 0.0
        last_out, hist_t, rate_t, rate_n = None, 0.0, time.perf_counter(), 0
        while not self._stop.is_set():
            t0 = time.perf_counter()
            try:
                with self._io:
                    pos = self.act.current_pos
                    if n % 5 == 0:
                        c = self.act.current_draw
                        if c is not None:
                            cur = c
                if pos is None:
                    raise RuntimeError("timeout")
                now = time.perf_counter()
                if last_pos is not None and now > last_t:
                    vel_s += 0.35 * (((pos - last_pos) / (now - last_t) / self.ratio) - vel_s)
                last_pos, last_t = pos, now
                with self._lock:
                    pos_out = (pos - self.start) / self.ratio
                    cmd = self.sp if self.mode != "velocity" else pos_out
                    if self._rezeroed:                   # the zero moved: that jump is not travel
                        self._rezeroed, last_out = False, None
                self.latest = {"ok": True, "t": now, "pos": pos_out, "cmd": cmd, "vel": vel_s, "cmd_vel": self.cmd_vel,
                               "cur": cur, "temp": self.temperature()}
                self.fail_count = 0
                if self.rec is not None:
                    try:
                        self.rec.sample(self.latest, pos)
                    except Exception:  # noqa: BLE001 - recording must never disturb the motor
                        pass
                st, temp = self.stats, self.latest["temp"]
                st["reads_ok"] += 1
                st["peak_cur"] = max(st["peak_cur"], abs(cur))
                st["peak_speed"] = max(st["peak_speed"], abs(vel_s))
                if temp is not None:
                    st["peak_temp"] = temp if st["peak_temp"] is None else max(st["peak_temp"], temp)
                if last_out is not None:
                    st["travel"] += abs(pos_out - last_out)
                last_out = pos_out
                rate_n += 1
                if now - rate_t >= 1.0:
                    self.poll_hz, rate_t, rate_n = rate_n / (now - rate_t), now, 0
                if now - hist_t >= 0.5:
                    hist_t = now
                    self.history.append((round(time.time(), 2), round(math.degrees(pos_out), 3), round(math.degrees(cmd), 3),
                                         round(math.degrees(vel_s), 2), round(cur, 3), temp))
                for cb in list(self.listeners):
                    try:
                        cb(self.latest)
                    except Exception:  # noqa: BLE001
                        pass
            except Exception:  # noqa: BLE001
                self.fail_count += 1
                self.stats["reads_failed"] += 1
                self.latest = {**self.latest, "ok": False}
            n += 1
            time.sleep(max(0.0, period - (time.perf_counter() - t0)))

    GUARD_NAMES = {0: "off", 1: "armed", 2: "ramping down", 3: "TRIPPED", 4: "recovering"}

    def dash_snapshot(self) -> dict:
        """Everything the dashboard shows that is not in the 5 Hz state message."""
        guard = None
        try:
            ts = self.act.thermal_status
            if ts is not None and self.act.thermal_status_age_s < 5.0:
                guard = {"state": self.GUARD_NAMES.get(int(ts.state), str(ts.state)), "limit_c": round(float(ts.limit_c), 1)}
        except Exception:  # noqa: BLE001
            pass
        if self.free:
            mode = "free shaft"
        elif self.mode == "velocity":
            mode = "velocity control"
        elif self.mode == "direct" or abs(self.v) > 1e-3 or abs(self.goal - self.sp) > 1e-4:
            mode = "moving"
        else:
            mode = "holding"
        fw = self.act.firmware_version
        return {"mode": mode, "test_owned": self.locked, "goal_deg": math.degrees(self.goal), "sp_deg": math.degrees(self.sp),
                "guard": guard, "poll_hz": round(self.poll_hz, 1), "fail_streak": self.fail_count,
                "stats": {**self.stats, "peak_speed": math.degrees(self.stats["peak_speed"]), "travel_turns": self.stats["travel"] / (2 * math.pi)},
                "uptime_s": round(time.time() - self.t_start), "firmware": ".".join(str(x) for x in fw) if fw else None,
                "tuning": self.tuning_name, "smooth": self.level, "max_current": self.max_current,
                "speed_cap_deg": round(math.degrees(self.vmax))}

    DRIVE_SETTING_NAMES = ["max_current", "max_velocity", "kp_angle", "kd_angle", "kp_velocity", "ki_velocity",
                           "position_filter_amount", "output_ramp", "adaptive_vpid_p_min", "adaptive_vpid_p_max",
                           "adaptive_vpid_i_min", "adaptive_vpid_i_max", "thermal_guard", "thermal_guard_limit_c"]

    def drive_settings(self) -> dict:
        """Read-only snapshot of the drive's own settings (cached 20 s so the bus stays quiet)."""
        t, cached = self._settings_cache
        if cached is not None and time.time() - t < 20:
            return cached
        out = {}
        for name in self.DRIVE_SETTING_NAMES:
            try:
                with self._io:
                    out.update(self.act.read_settings([name]))
            except Exception:  # noqa: BLE001
                out[name] = None
        self._settings_cache = (time.time(), out)
        return out

    @property
    def rel_target(self) -> float:
        return self.goal

    def set_smoothness(self, level: int) -> None:
        deg_a, jerk_k, self.kpos, self.tau_v = SMOOTHNESS.get(int(level), SMOOTHNESS[2])
        self.amax = math.radians(deg_a)
        self.jmax = self.amax * jerk_k
        self.level = int(level) if int(level) in SMOOTHNESS else 2
        cap = SPEED_CAP_DEG.get(self.level)
        self.vmax = min(self.vmax_user, math.radians(cap)) if cap else self.vmax_user

    def _step(self, dt: float) -> None:
        err = self.goal - self.sp
        # wanted speed: linear near the goal (gentle approach), a braking curve further out, capped at vmax
        vd = math.copysign(min(self.vmax, self.kpos * abs(err), math.sqrt(self.amax * abs(err))), err)
        a_des = max(-self.amax, min(self.amax, (vd - self.v) / self.tau_v))
        self.a += max(-self.jmax * dt, min(self.jmax * dt, a_des - self.a))   # jerk limit
        self.v += self.a * dt
        self.sp += self.v * dt
        if abs(self.goal - self.sp) < math.radians(0.02) and abs(self.v) < math.radians(0.5):   # arrived
            self.sp, self.v, self.a = self.goal, 0.0, 0.0

    def _run(self) -> None:
        dt, last_sent, sent_at = 1.0 / self.RATE_HZ, None, 0.0
        nxt = time.perf_counter()
        while not self._stop.is_set():
            nxt += dt
            with self._lock:
                if not self.free and self.mode != "velocity":
                    if self.mode == "direct":
                        new = float(self.direct_fn(time.perf_counter() - self.direct_t0))
                        self.v, self.a, self.sp = (new - self.sp) / dt, 0.0, new
                    else:
                        self._step(dt)
                    target = self.start + self.sp * self.ratio
                    now = time.perf_counter()
                    if target != last_sent or now - sent_at > 0.5:
                        try:
                            self.act.target_pos = target
                            last_sent, sent_at = target, now
                        except Exception:  # noqa: BLE001 - keep the loop alive; the page shows a timeout
                            pass
            time.sleep(max(0.0, nxt - time.perf_counter()))

    def set_rel(self, rel: float) -> float:
        """The slider's move: clamped to the slider span, ignored while a test run owns the motor."""
        rel = max(-self.span, min(self.span, float(rel)))
        if self.locked:
            return self.goal
        self.set_goal(rel)
        return rel

    def set_goal(self, rel: float) -> None:
        """Set the S-curve goal [output rad] (no span clamp: the tests use it too)."""
        with self._lock:
            if self.free:                     # take hold again from where the shaft is now
                with self._io:
                    pos = self.act.current_pos
                self.sp = ((pos if pos is not None else self.start) - self.start) / self.ratio
                self.v = self.a = 0.0
                self.act.set_free_mode(False)
                self.free = False
            if self.mode == "direct":
                self.mode = "trajectory"
            self.goal = float(rel)

    def hold(self) -> float:
        """Stop with the acceleration limit, as soon as possible."""
        with self._lock:
            if self.free or self.mode == "velocity":
                return self.goal
            lim = 1e9 if self.locked else self.span
            self.mode = "trajectory"
            self.goal = max(-lim, min(lim, self.sp + self.v * abs(self.v) / (2.0 * self.amax)))
            return self.goal

    def set_zero(self) -> float:
        """Make where the shaft is now 0 degrees. Nothing moves: the drive keeps the target it already has, only the
        reference shifts. For this session only (the board's own stored zero is not touched). Returns the new goal."""
        with self._io:
            pos = self.act.current_pos
        with self._lock:
            if self.locked or self.mode == "velocity":
                return self.goal
            if pos is None:
                raise RuntimeError("the motor did not answer")
            shift = (pos - self.start) / self.ratio          # where the shaft is, in the old reference
            self.start = float(pos)
            if self.free:
                self.sp = self.goal = 0.0
            else:
                self.sp -= shift                              # same drive target as before: start + sp * ratio is unchanged
                self.goal -= shift
            self._rezeroed = True
            return self.goal

    def settle_here(self) -> float:
        """Hold where the shaft actually is (for when it could not reach its target: stop pushing at the current limit)."""
        with self._io:
            pos = self.act.current_pos
        with self._lock:
            if pos is not None and not self.free and self.mode == "trajectory":
                self.sp = self.goal = (pos - self.start) / self.ratio
                self.v = self.a = 0.0
            return self.goal

    # -- used by the tests ---------------------------------------------------------------------------------
    def start_direct(self, fn) -> None:
        """Stream fn(seconds since now) [output rad, relative to start] straight to the drive at 100 Hz."""
        with self._lock:
            self.direct_fn, self.direct_t0, self.mode = fn, time.perf_counter(), "direct"

    def stop_direct(self) -> None:
        if self.mode == "direct":
            self.hold()

    def enter_velocity(self) -> None:
        with self._lock:
            self.mode = "velocity"
            self.cmd_vel = 0.0
            self.act.target_velocity = 0.0
            self.act.set_velocity_mode()

    def set_velocity_out(self, v: float) -> None:
        """Output-shaft speed [rad/s] in velocity mode."""
        self.cmd_vel = float(v)
        self.act.target_velocity = float(v) * self.ratio

    def enter_position(self) -> None:
        """Back to holding position where the shaft is now; whole output turns are folded into the zero (no motion)."""
        with self._io:
            pos = self.act.current_pos
        with self._lock:
            if pos is None:
                pos = self.start + self.sp * self.ratio
            self.sp = (pos - self.start) / self.ratio
            self.goal, self.v, self.a, self.cmd_vel = self.sp, 0.0, 0.0, 0.0
            self.act.target_pos = pos
            self.act.set_position_mode()
            self.mode = "trajectory"
            k = round(self.sp / (2 * math.pi))
            if k:
                self.start += k * 2 * math.pi * self.ratio
                self.sp -= k * 2 * math.pi
                self.goal = self.sp

    def apply_tuning(self, name: str) -> None:
        """'stock' (factory), 'quiet', 'firm' or 'default' (what the slider normally runs). RAM only on the drive."""
        if name == "default":
            name = self.default_tuning
        self.tuning_name = name
        self._settings_cache = (0.0, None)
        tuning, adaptive = {"stock": (FACTORY_TUNING, FACTORY_ADAPTIVE), "quiet": (QUIET_TUNING, QUIET_ADAPTIVE),
                            "firm": (FIRM_TUNING, FIRM_ADAPTIVE)}[name]
        for key, value in tuning.items():
            setattr(self.act, key, value)
        self.act.configure_adaptive_vpid(enabled=True, vel_min_rad_s=0.0, vel_max_rad_s=30.0, **adaptive)

    def release(self) -> None:
        with self._lock:
            self.act.set_free_mode(True)
            self.free = True
            self.v = self.a = 0.0

    def close(self, restore: bool = True) -> None:
        self._stop.set()
        if restore and self._stock:
            try:
                for name, value in self._stock.items():
                    setattr(self.act, name, value)
                self.act.configure_adaptive_vpid(enabled=True, p_min=0.075, p_max=0.3, i_min=0.3, i_max=1.2,
                                                 vel_min_rad_s=0.0, vel_max_rad_s=30.0)
            except Exception:  # noqa: BLE001
                pass


async def handle_index(request: web.Request) -> web.Response:
    return web.Response(text=PAGE, content_type="text/html")


DASH_FILE = Path(__file__).with_name("dashboard.html")


async def handle_dashboard(request: web.Request) -> web.Response:
    return web.Response(text=DASH_FILE.read_text(), content_type="text/html")


REC_FILE = Path(__file__).with_name("recordings.html")


async def handle_recordings(request: web.Request) -> web.Response:
    return web.Response(text=REC_FILE.read_text(), content_type="text/html")


async def handle_rec_list(request: web.Request) -> web.Response:
    rec = request.app["rec"]
    return web.json_response({"current": rec.path.name, "files": motor_recorder.list_recordings(rec.folder)})


async def handle_rec_data(request: web.Request) -> web.Response:
    rec = request.app["rec"]
    path = (rec.folder / request.query.get("file", "")).resolve()
    if path.parent != rec.folder.resolve() or path.suffix != ".csv" or not path.is_file():
        raise web.HTTPNotFound()
    q = request.query
    t0 = float(q["t0"]) if "t0" in q else None
    t1 = float(q["t1"]) if "t1" in q else None
    data = await asyncio.get_running_loop().run_in_executor(None, motor_recorder.read_recording, path, t0, t1)
    return web.json_response(data)


async def handle_logs(request: web.Request) -> web.StreamResponse:
    root = request.app["log_root"].resolve()
    path = (root / request.match_info["tail"]).resolve()
    if root not in path.parents or not path.is_file():
        raise web.HTTPNotFound()
    return web.FileResponse(path)


class Repeater:
    """Back and forth between two positions, a set number of times, with the slider's own smooth motion.

    One repeat is A -> B -> A. The run first goes to A (not counted). Pause decelerates and holds, Resume carries on to
    where it was going, Stop ends the run and holds. If the shaft is still more than TOL_DEG short of a position
    STALL_S after the move ended, the run ends and the motor holds where the shaft is (stalled, or the load is too heavy)."""

    TOL_DEG = 3.0
    STALL_S = 4.0
    MAX_COUNT = 100000

    def __init__(self, motor: Motor, log=None):
        self.motor = motor
        self.log = log or (lambda text, problem=False: None)      # the recorder's event()
        self.state = "idle"                 # idle | running | paused | done | stopped | failed
        self.a = self.b = None              # output rad, relative to the zero
        self.count = self.done = 0
        self.leg = ""                       # the position it is going to: "A" or "B"
        self.reason = ""
        self._stop = threading.Event()
        self._pause = threading.Event()
        self._thread = None

    def active(self) -> bool:
        return self.state in ("running", "paused")

    def status(self) -> dict:
        return {"state": self.state, "a": self.a, "b": self.b, "count": self.count, "done": self.done, "leg": self.leg,
                "reason": self.reason, "goal": self.motor.goal}

    def start(self, plan: dict) -> None:
        if self.active():
            raise RuntimeError("a repeat run is already going")
        if self.motor.locked:
            raise RuntimeError("a test run is active")
        try:
            a, b, count = math.radians(float(plan["a"])), math.radians(float(plan["b"])), int(plan["count"])
        except (KeyError, TypeError, ValueError):
            raise RuntimeError("positions A and B and the number of repeats must be numbers") from None
        if not (math.isfinite(a) and math.isfinite(b)):
            raise RuntimeError("positions A and B must be numbers")
        span = self.motor.span
        if abs(a) > span + 1e-9 or abs(b) > span + 1e-9:
            raise RuntimeError(f"positions must be within +/-{math.degrees(span):.0f} degrees of 0")
        if abs(a - b) < math.radians(0.5):
            raise RuntimeError("A and B are the same position")
        if not 1 <= count <= self.MAX_COUNT:
            raise RuntimeError(f"the number of repeats must be 1 to {self.MAX_COUNT}")
        self.a, self.b, self.count, self.done, self.leg, self.reason = a, b, count, 0, "A", ""
        self._stop.clear()
        self._pause.clear()
        self.state = "running"
        self.log(f"repeat run started: A {math.degrees(a):.1f} deg, B {math.degrees(b):.1f} deg, {count} repeats")
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def pause(self) -> None:
        if self.state == "running":
            self._pause.set()

    def resume(self) -> None:
        if self.state == "paused":
            self._pause.clear()

    def stop(self, wait: bool = False) -> None:
        if self.active():
            self._stop.set()
            if wait and self._thread is not None:
                self._thread.join(timeout=2.0)

    class _End(Exception):
        pass

    def _goto(self, name: str, target: float) -> None:
        m = self.motor
        self.leg = name
        m.set_goal(target)
        arrived = None
        while True:
            if self._stop.is_set():
                raise self._End("stopped")
            if self._pause.is_set():
                self.state = "paused"
                self.log(f"repeat run paused on the way to {name}")
                m.hold()
                while self._pause.is_set() and not self._stop.is_set():
                    time.sleep(0.05)
                if self._stop.is_set():
                    raise self._End("stopped")
                self.state = "running"
                self.log("repeat run resumed")
                m.set_goal(target)
                arrived = None
            if m.fail_count > 20:
                raise self._End("failed: no reply from the motor")
            if m.locked or m.mode != "trajectory":
                raise self._End("failed: something else took over the motor")
            now = time.perf_counter()
            if m.sp == m.goal and m.v == 0.0:                    # the smooth move has ended; is the shaft really there?
                arrived = arrived or now
                short = abs(m.latest["pos"] - target)
                if m.latest["ok"] and short < math.radians(self.TOL_DEG):
                    return
                if now - arrived > self.STALL_S:
                    raise self._End(f"failed: the motor did not reach position {name} (short by {math.degrees(short):.1f} degrees): "
                                    "it stalled or the load is too heavy")
            time.sleep(0.02)

    def _run(self) -> None:
        try:
            self._goto("A", self.a)
            for i in range(self.count):
                self._goto("B", self.b)
                self._goto("A", self.a)
                self.done = i + 1
                self.log(f"repeat {self.done} of {self.count} done")
            self.state, self.reason = "done", ""
            self.log(f"repeat run done: {self.count} repeats")
        except self._End as end:
            state, _, reason = str(end).partition(": ")
            try:
                if state == "failed":
                    self.motor.settle_here()
                else:
                    self.motor.hold()
            except Exception:  # noqa: BLE001
                pass
            self.state, self.reason = state, reason
            if state == "failed":
                self.log(f"repeat run ended after {self.done} of {self.count}: {reason}", True)
            else:
                self.log(f"repeat run stopped after {self.done} of {self.count}")
        except Exception as exc:  # noqa: BLE001
            self.state, self.reason = "failed", str(exc)
            self.log(f"repeat run ended after {self.done} of {self.count}: {exc}", True)


class Link:
    """Owns the connection to the motor. The web server runs without it; the pages' Connect button calls connect()."""

    LOST_AFTER_S = 2.0       # seconds without a good read before the motor counts as lost

    def __init__(self, args):
        self.args = args
        self.motor = None
        self.act = None
        self.runner = None
        self.repeater = None
        self.rec = None                      # the app's Recorder (set in main)
        # what the dashboard shows, kept for the whole run of the app so nothing disappears when the motor disconnects
        self.history = collections.deque(maxlen=1200)       # 10 min at 2 Hz
        self.stats = None                                   # the session peaks (the first motor makes them)
        self.last: dict = {}                                # the last hello / state / dash / settings a page was sent
        self.sim = None
        self.busy = False
        self.status = "not connected yet"
        self.sockets: set = set()
        self.clients = 0
        self._lock = threading.Lock()

    def lost(self) -> bool:
        """No good read for LOST_AFTER_S seconds (a failed read itself waits for a timeout, so counting fails is slow)."""
        m = self.motor
        return m is not None and not m.latest["ok"] and time.perf_counter() - (m.latest["t"] or m.t_ok0) > self.LOST_AFTER_S

    def info(self) -> dict:
        return {"connected": self.motor is not None and not self.lost(), "lost": self.lost(), "busy": self.busy,
                "status": self.status, "board": self.args.board}

    def _start_sim(self):
        from makiina.arm.fake_drive import SimulatedAxis
        from makiina.actuator import protocol
        board = self.args.board or 0x586
        sim = SimulatedAxis("slider-sim", board, firmware_version=2.06)
        sim.start()

        def _sim_modes() -> None:                       # the simulator does not switch to velocity mode by itself
            while True:
                sim.velocity_mode = sim.params.get(protocol.CMD_SET_CONTROL_MODE) == protocol.CONTROL_MODE_VELOCITY
                time.sleep(0.01)

        threading.Thread(target=_sim_modes, daemon=True).start()
        time.sleep(0.3)
        return sim

    def connect(self) -> bool:
        """Open the adapter and the board, and set up the motor. Safe to call again after a failure or a lost link.
        Nothing moves: the motor is told to hold where it already is."""
        a = self.args
        if not self._lock.acquire(blocking=False):
            return False
        try:
            if self.runner is not None and self.runner.active():
                self.status = "a test run is active: end it before reconnecting"
                return False
            if self.repeater is not None and self.repeater.active():
                self.status = "a repeat run is active: stop it before reconnecting"
                return False
            self.busy = True
            self.status = "connecting…"
            self._drop()
            interface, channel, board = a.interface, a.channel, a.board
            if a.sim:
                if self.sim is None:
                    self.sim = self._start_sim()
                interface, channel, board = "virtual", "slider-sim", a.board or 0x586
            if board is None:
                self.status = "listening for the discovery button (15 s)…"
                found = ma.discover(interface=interface, channel=channel, bitrate=a.bitrate, timeout_s=15.0, max_count=1)
                if not found:
                    self.status = "no board heard: check the motor power and CAN wiring, or start with --board 0x…"
                    return False
                board = a.board = found[0]
            act = ma.Actuator(board, interface=interface, channel=channel, bitrate=a.bitrate)
            try:
                motor = Motor(act, math.radians(a.span_deg), a.max_current, math.radians(a.max_speed_deg), a.ratio,
                              a.smooth, quiet=not a.stock, history=self.history, stats=self.stats)
                self.stats = motor.stats
            except Exception:
                act.close()
                raise
            self.act, self.motor = act, motor
            self.runner = motor_tests.Runner(motor, Path(a.log_dir), a.time_scale, a.max_current)
            self.repeater = Repeater(motor, self.rec.event if self.rec else None)
            threading.Thread(target=motor.drive_settings, daemon=True).start()   # read once now: the dashboard keeps them if the motor goes
            self.status = f"connected to board 0x{board:x}"
            if self.rec:
                self.runner.on_say = lambda text: self.rec.event(f"tests: {text}", text.startswith(("STOPPED", "ERROR")))
                self.rec.attach(motor, a.max_current)
                self.rec.event(f"connected to board 0x{board:x}: current limit {a.max_current:g} A, speed limit {a.max_speed_deg:g} deg/s, "
                               f"1:{a.ratio:g}, this position is 0")
            return True
        except Exception as exc:  # noqa: BLE001
            text = str(exc)
            if "did not confirm" in text or "did not answer" in text or "timeout" in text.lower():
                text = "the motor did not answer: check its power supply and the CAN cable, then try again"
            elif "No 'candle'" in text or "Cannot open" in text:
                text = "the USB CAN adapter is not available: plug it in (or close the other program using it), then try again"
            self.status = text
            if self.rec:
                self.rec.event(f"could not connect: {text}")
            return False
        finally:
            self.busy = False
            self._lock.release()

    def _drop(self) -> None:
        """Forget a dead motor and release the adapter, without restoring tuning (the board is not answering)."""
        if self.rec:
            self.rec.detach()
        m = self.motor
        if m is not None:                    # keep what the dashboard last showed, also when no page was open
            try:
                s = m.latest
                if s.get("t"):
                    self.last["state"] = {"pos": s["pos"], "vel": s["vel"], "cur": s["cur"], "temp": s["temp"], "cmd": s["cmd"],
                                          "t": time.time() - (time.perf_counter() - s["t"])}
                self.last["hello"] = {"board": m.act.board_id, "ratio": m.ratio}
                if m._settings_cache[1]:
                    self.last["settings"] = m._settings_cache[1]
                self.last["dash"] = m.dash_snapshot()
                if self.runner is not None:
                    self.last["tests"] = self.runner.status()
            except Exception:  # noqa: BLE001
                pass
        if self.motor is not None:
            try:
                self.motor.close(restore=False)
            except Exception:  # noqa: BLE001
                pass
        if self.act is not None:
            try:
                self.act.close()
            except Exception:  # noqa: BLE001
                pass
        self.motor = self.act = self.runner = self.repeater = None

    def close(self) -> None:
        if self.motor is not None:
            self.motor.close()
        if self.act is not None:
            self.act.close()


async def broadcast(link: Link, message: dict) -> None:
    for sock in list(link.sockets):
        try:
            await sock.send_json(message)
        except Exception:  # noqa: BLE001
            link.sockets.discard(sock)


async def handle_ws(request: web.Request) -> web.WebSocketResponse:
    ws = web.WebSocketResponse()
    await ws.prepare(request)
    app = request.app
    link: Link = app["link"]
    loop = asyncio.get_running_loop()
    link.sockets.add(ws)

    async def do_connect() -> None:
        await broadcast(link, {"link": {**link.info(), "busy": True, "status": "connecting…"}})
        ok = await loop.run_in_executor(None, link.connect)
        await broadcast(link, {"reload": True} if ok else {"link": link.info()})

    test_limits = {"test_temp_c": motor_tests.LIMITS["temp_c"], "guard_c": motor_tests.LIMITS["guard_c"],
                   "stall_deg": motor_tests.LIMITS["stall_deg"]}
    if link.motor is None:
        # no motor (yet, or any more): the page shows the Connect button; a dashboard still gets everything it last showed
        try:
            if request.query.get("dash") == "1":
                await ws.send_json({"history": list(link.history), "limits": test_limits, "last": link.last})
            await ws.send_json({"link": link.info()})
            async for msg in ws:
                if msg.type == WSMsgType.TEXT and json.loads(msg.data).get("connect"):
                    if link.motor is not None:
                        await ws.send_json({"reload": True})
                    else:
                        await do_connect()
        finally:
            link.sockets.discard(ws)
        return ws

    motor: Motor = link.motor
    runner: motor_tests.Runner = link.runner
    repeater: Repeater = link.repeater
    rec = app["rec"]
    link.clients += 1
    link.last["hello"] = {"board": motor.act.board_id, "ratio": motor.ratio}
    await ws.send_json({"hello": True, "board": motor.act.board_id, "span": motor.span, "start": motor.start,
                        "max_current": app["max_current"], "max_speed": round(math.degrees(app["max_speed"])),
                        "ratio": motor.ratio, "smooth": motor.level, "target": motor.rel_target,
                        "defs": motor_tests.catalogue()})
    await ws.send_json({"link": link.info()})
    dash = request.query.get("dash") == "1"
    if dash:
        settings = await loop.run_in_executor(None, motor.drive_settings)
        link.last["settings"] = settings
        await ws.send_json({"history": list(motor.history), "settings": settings, "limits": test_limits})

    async def telemetry() -> None:
        tick, was_lost = 0, False
        while not ws.closed:
            tick += 1
            if link.motor is not motor:              # reconnected from another page: start over with the new motor
                await ws.send_json({"reload": True})
                return
            lost = link.lost()
            if lost != was_lost or tick % 10 == 0:
                await ws.send_json({"link": link.info()})
                was_lost = lost
            if dash and tick % 2 == 0:
                link.last["dash"] = motor.dash_snapshot()
                await ws.send_json({"dash": link.last["dash"]})
            if dash and tick % 150 == 0 and not lost:
                settings = await loop.run_in_executor(None, motor.drive_settings)
                link.last["settings"] = settings
                await ws.send_json({"settings": settings})
            s = motor.latest
            if s["ok"]:
                link.last["state"] = {"pos": s["pos"], "vel": s["vel"], "cur": s["cur"], "temp": s["temp"],
                                      "cmd": s["cmd"], "t": time.time()}
                await ws.send_json({"state": link.last["state"]})
            else:
                await ws.send_json({"msg": "no reply from the motor", "bad": True})
            await ws.send_json({"tests": runner.status()})
            await ws.send_json({"repeat": repeater.status()})
            await asyncio.sleep(0.2)

    task = asyncio.create_task(telemetry())
    try:
        async for msg in ws:
            if msg.type != WSMsgType.TEXT:
                continue
            data = json.loads(msg.data)
            if data.get("connect"):
                if link.lost() or link.motor is None:
                    await do_connect()
                else:
                    await ws.send_json({"msg": "the motor is already connected"})
            elif "tests_start" in data:
                try:
                    if repeater.active():
                        raise RuntimeError("a repeat run is active: stop it first")
                    runner.start(data["tests_start"])
                    rec.event("test run started: " + ", ".join(p["name"] for p in runner.plan))
                except Exception as exc:  # noqa: BLE001
                    await ws.send_json({"msg": f"could not start the tests: {exc}", "bad": True})
            elif data.get("tests_pause"):
                runner.pause()
            elif data.get("tests_resume"):
                runner.resume()
            elif data.get("tests_end"):
                rec.event("test run: End pressed")
                runner.end("ended by the user")
            elif runner.active() and not data.get("free"):
                await ws.send_json({"msg": "a test run is active: use Pause or End", "bad": True})
            elif "repeat_start" in data:
                try:
                    repeater.start(data["repeat_start"])
                    await ws.send_json({"msg": ""})
                except Exception as exc:  # noqa: BLE001
                    await ws.send_json({"msg": f"could not start: {exc}", "bad": True})
            elif data.get("repeat_pause"):
                repeater.pause()
            elif data.get("repeat_resume"):
                repeater.resume()
            elif data.get("repeat_stop"):
                repeater.stop()
            elif repeater.active() and not data.get("free"):
                if data.get("hold"):
                    repeater.pause()
                    await ws.send_json({"msg": "repeat run paused"})
                else:
                    await ws.send_json({"msg": "a repeat run is active: use Pause or Stop", "bad": True})
            elif "target" in data:
                rel = await loop.run_in_executor(None, motor.set_rel, data["target"])
                rec.event_throttled("target", f"slider to {math.degrees(rel):.1f} deg")
                await ws.send_json({"target": rel})
            elif "smooth" in data:
                motor.set_smoothness(data["smooth"])
                rec.event(f"smoothness {motor.level}")
                await ws.send_json({"msg": f"smoothness {motor.level}"})
            elif data.get("hold"):
                rel = await loop.run_in_executor(None, motor.hold)
                rec.event(f"Hold here pressed: holding at {math.degrees(rel):.1f} deg")
                await ws.send_json({"target": rel, "msg": "holding"})
            elif data.get("zero"):
                try:
                    was = motor.latest["pos"]
                    rel = await loop.run_in_executor(None, motor.set_zero)
                    rec.event(f"position set as 0 (it was {math.degrees(was):.1f} deg)")
                    await broadcast(link, {"target": rel})      # every open page: the slider follows the new zero
                    await ws.send_json({"msg": "this position is now 0°"})
                except Exception as exc:  # noqa: BLE001
                    await ws.send_json({"msg": f"could not set the position: {exc}", "bad": True})
            elif data.get("free"):
                rec.event("Release pressed: free shaft")
                if runner.active():
                    runner.release_after = True      # Release is also the emergency stop: end the run, then free the shaft
                    runner.end("released")
                    await ws.send_json({"msg": "ending the test run, the shaft will be freed"})
                else:
                    if repeater.active():             # Release also ends a repeat run, then frees the shaft
                        await loop.run_in_executor(None, repeater.stop, True)
                    await loop.run_in_executor(None, motor.release)
                    await ws.send_json({"msg": "released: the shaft is free (move the slider to take hold again)"})
    finally:
        task.cancel()
        link.sockets.discard(ws)
        link.clients -= 1
        if link.motor is motor:
            if runner.active():
                if link.clients <= 0:
                    runner.pause()                       # supervised tests only: nobody is watching, so pause and hold
                    runner.say("page closed: paused")
            elif repeater.active():
                if link.clients <= 0:
                    rec.event("all pages closed during a repeat run: pausing")
                    repeater.pause()                     # nobody is watching: pause and hold
            elif not motor.free and not link.lost():
                try:
                    await loop.run_in_executor(None, motor.hold)   # page closed: hold where it is
                except Exception:  # noqa: BLE001
                    pass
    return ws


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", type=lambda s: int(s, 0), help="board CAN id, e.g. 0x586 (omit to discover)")
    ap.add_argument("--interface", default="candle")
    ap.add_argument("--channel", default=None)
    ap.add_argument("--bitrate", type=int, choices=(1_000_000, 500_000), default=1_000_000,
                    help="CAN bit rate, bit/s (default 1000000: the Makiina boards' rate)")
    ap.add_argument("--ratio", type=float, default=38.0, help="gearbox ratio, 38 = 38:1 (default 38: the kit's medium actuator; older mediums are 39)")
    ap.add_argument("--span-deg", type=float, default=360.0,
                    help="slider reach each side of the start, degrees at the OUTPUT shaft (default 360 = one turn)")
    ap.add_argument("--max-current", type=float, default=8.0,
                    help="A (default 8: the maker's limit for the M actuator; 5 for the S actuator; 2 is weak enough to stop "
                         "by hand; the drive's setting goes up to 12)")
    ap.add_argument("--max-speed-deg", type=float, default=90.0, help="deg/s at the OUTPUT shaft (default 90)")
    ap.add_argument("--smooth", type=int, choices=(1, 2, 3, 4), default=3,
                    help="1 snappy, 2 smooth, 3 very smooth (default), 4 quietest and slow")
    ap.add_argument("--stock", action="store_true", help="leave the drive tuning as it is (no quiet profile)")
    ap.add_argument("--port", type=int, default=8730)
    ap.add_argument("--time-scale", type=float, default=1.0, help="multiply every test's length (0.02 for quick simulator runs)")
    ap.add_argument("--log-dir", default=str(Path(__file__).resolve().parent / "test-logs"),
                    help="where recordings and test runs are written (default: test-logs next to this file)")
    ap.add_argument("--sim", action="store_true", help="a simulated motor on a virtual bus")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")

    link = Link(args)
    rec = motor_recorder.Recorder(Path(args.log_dir) / "recordings", "sim-" if args.sim else "")
    link.rec = rec
    rec.event("app started" + (" (simulated motor)" if args.sim else ""))

    def earlier_data() -> None:          # what the last run recorded: its end on the dashboard, and its picture if it has none
        try:
            old = motor_recorder.tail_history(rec.folder, 600.0, skip=rec.path)
            room = link.history.maxlen - len(link.history)       # never push out what this run has already measured
            if room > 0:
                link.history.extendleft(reversed(old[-room:]))
        except Exception:  # noqa: BLE001
            pass
        motor_recorder.draw_missing(rec.folder, skip=rec.path)

    threading.Thread(target=earlier_data, daemon=True).start()
    print(f"Recording to {rec.path}")
    print("Connecting to the motor…")
    if not link.connect():
        print(f"Not connected: {link.status}. The page will offer a Connect button.")

    app = web.Application()
    app["link"], app["max_current"], app["max_speed"] = link, args.max_current, math.radians(args.max_speed_deg)
    app["rec"] = rec
    app["log_root"] = Path(args.log_dir)
    Path(args.log_dir).mkdir(parents=True, exist_ok=True)
    app.router.add_get("/logs/{tail:.*}", handle_logs)
    app.router.add_get("/", handle_index)
    app.router.add_get("/dashboard", handle_dashboard)
    app.router.add_get("/ws", handle_ws)
    app.router.add_get("/recordings", handle_recordings)
    app.router.add_get("/rec/list", handle_rec_list)
    app.router.add_get("/rec/data", handle_rec_data)

    async def close_pages(_app: web.Application) -> None:       # or Ctrl+C waits minutes for the open pages to go away
        for sock in list(link.sockets):
            try:
                await sock.close(code=1001, message=b"the motor app is stopping")
            except Exception:  # noqa: BLE001
                pass

    app.on_shutdown.append(close_pages)
    print(f"Slider on http://127.0.0.1:{args.port}  (Ctrl+C to quit; the motor keeps holding its last target)")
    try:
        web.run_app(app, host="127.0.0.1", port=args.port, print=None)
    finally:
        link.close()
        rec.close()


if __name__ == "__main__":
    main()
