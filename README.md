# Makiina motor app

A small web app for bench-testing one MAKIINA actuator over a USB CAN adapter: move it with a slider, cycle it between
two positions, run stress tests, watch a live dashboard, and look back through recordings of everything it did.

It runs on your own computer and talks to the motor through the MAKIINA kit's Python package. Nothing is sent anywhere.

![Controls page](docs/controls.png)

## What you need

- A MAKIINA actuator and its 24 V supply.
- A candleLight (gs_usb) USB CAN adapter, for example a CANable 2.0.
- The MAKIINA kit, from https://cloud.makiina.com/downloads. This app is not part of the kit and does not include it.

## Set up

1. Unpack the kit and run its setup once (`./setup.sh` on Linux, `setup.bat` on Windows). That creates `.venv` inside the kit folder.
2. Get this app:

   ```sh
   git clone https://github.com/Forrest404/makiina-motor-app.git
   cd makiina-motor-app
   cp local.env.example local.env
   ```

3. Edit `local.env`: set `MAKIINA_KIT` to your kit folder, and `MAKIINA_BOARD` to your board's CAN id if you know it.
4. Start it and open http://127.0.0.1:8730:

   ```sh
   ./start.sh
   ```

No hardware yet? `./start.sh --sim` runs the whole app on a simulated motor.

**macOS.** There is no macOS kit. On our Mac the Linux kit works with a hand-made environment in the kit folder: Python 3.13,
`python3 -m venv .venv`, then `.venv/bin/pip install -e ".[actuator,webui]" matplotlib`. These steps have not been re-run from scratch.

**Windows.** `start.sh` is a shell script. From this folder, run the kit's Python directly (not tested by us):
`<kit>\.venv\Scripts\python motor_slider.py --interface candle --board 0x...`

**Finding the board id.** Without `MAKIINA_BOARD` the app listens for 15 seconds for a board announcing itself. If it finds
none, look the id up on the Discover page of the kit's own console (`./actuator_console.sh`, with this app stopped) and put
it in `local.env`.

## The pages

| Page | What it is for |
|---|---|
| `/` | Controls: slider (output shaft degrees), Hold, Back to 0°, Set position as 0°, Release, repeat between two positions, stress tests |
| `/dashboard` | Live readings and charts, session peaks, the drive's settings. View only. Keeps its data when the motor disconnects |
| `/recordings` | Everything a run recorded: charts and events. Click an event to see what led up to it |

**Repeat between two positions.** Move the arm and press *Set A here*, move again and press *Set B here*, enter a number of
repeats, press *Start*. One repeat is A to B and back. *Pause* holds and resumes; *Stop* ends the run. If the shaft is still
more than 3° short of a position 4 seconds after a move ended, the run ends and the motor holds where the shaft is.

**Recordings.** Every run of the app writes one CSV to `test-logs/recordings` (position, setpoint, speed, current,
temperature, and events), saved four times a second so it is complete up to the moment something fails. Graphs are saved
next to it: one for the whole recording, and one per problem showing the minute before it. Nothing is deleted automatically.

![Dashboard](docs/dashboard.png)

## Safety

- The motor moves by itself during repeat runs and stress tests. Keep clear of the output and keep the supply's switch in reach.
- **Current limit: 8 A by default**, the limit MAKIINA's own console allows for the M actuator. That is already too strong
  to stop by hand. Use `--max-current 2` for a gentle first run and `--max-current 5` for the S actuator. The drive accepts
  up to 12 A, which is above the maker's limit and heats the motor fast.
- Speed limit: 90°/s at the output by default (`--max-speed-deg`).
- The drive's own thermal guard (85 °C) stays on. If it trips, the drive ramps its current to zero and the arm drops its load.
  Stress tests stop themselves at 80 °C.
- Nothing moves when the app starts or connects: the motor is told to hold where it already is.
- Only one program can use the CAN adapter at a time. Stop the app with Ctrl+C so the adapter is released.

## Settings

Settings for one computer go in `local.env` (see `local.env.example`); flags after `./start.sh` win over it.

| Flag | Default | Meaning |
|---|---|---|
| `--board 0x...` | discover | the board's CAN id |
| `--bitrate` | 1000000 | CAN bit rate: 1000000 or 500000, the same as the board's |
| `--max-current` | 8 | current limit, A |
| `--max-speed-deg` | 90 | speed limit at the output, °/s |
| `--ratio` | 38 | gearbox ratio: 38 for the M actuator, 39 for the S actuator and older M actuators |
| `--span-deg` | 360 | how far the slider reaches each side of 0° |
| `--smooth` | 3 | 1 snappy to 4 quietest |
| `--stock` | off | leave the drive's tuning alone (no quiet profile) |
| `--log-dir` | `test-logs` | where recordings and test reports go |
| `--port` | 8730 | the web page's port |
| `--sim` | off | simulated motor, no hardware |

## Files

`motor_slider.py` (server, motor control, controls page), `motor_tests.py` (stress tests), `motor_recorder.py` (recording and
graphs), `dashboard.html`, `recordings.html`, `start.sh`, `actuator_console.sh` (starts the kit's own console).

Works with MAKIINA hardware; not made or endorsed by MAKIINA.
