# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

Desktop simulator (Python + Pygame) of a 2-sensor line-following robot with two rear drive motors and a front caster. A PID controller follows an open sample track while the UI shows speed, acceleration, wheel speeds, motor torques, sensor LEDs and live strip charts. See `README.md` for user-facing detail.

## Commands

```bash
pip install -r requirements.txt   # only dependency: pygame-ce (imported as pygame)
python main.py                    # launch the Pygame window (requires display)
python main.py --selftest         # headless checks, no pygame needed
python tests/test_sim.py          # same checks via test script, no pytest required
```

Both check commands exit 0 on pass, 1 on fail. There is no linter or formatter configured. `app.py` imports `pygame` at module top level — never import it from the headless modules (`physics`, `track`, `controller`, `simulation`, `selftest`) and keep checks runnable without pygame.

## Architecture

Pure-Python simulation core under `linefollower/`, with `app.py` as a read-only renderer over `Simulation`:

- `config.py` — all tuning constants as frozen dataclasses (`RobotConfig`, `TrackConfig`; `ControllerConfig` is mutable because live UI sliders write to it). SI units throughout. `STEP_DT = 1/240`. World axes are **screen-like: x right, y down; positive theta = clockwise on screen = positive yaw rate.**
- `track.py` — turtle-style path builder, uniform 4 mm resampling, nearest-point distance queries with 2 mm release hysteresis, finish-line plane crossing with gate width.
- `physics.py` — `Robot` state and differential-drive dynamics: body-frame velocity `(u, v)`, yaw rate `omega`, wheel rotational inertia, DC-motor torque curves (stall torque / free speed), slip-based tyre forces capped by friction, caster and yaw damping. Semi-implicit Euler. Acceleration is filtered world-velocity change. No drawing code here.
- `controller.py` — `LineController`: decodes the two digital sensors into error `0 / -1 / +1` (**+1 = line on the robot's right**, so left wheel speeds up, right slows). Outer PID produces `steer`; wheel targets are `base ± steer`; inner PI per wheel converts linear speed targets (m/s) to throttle in `[-1, 1]`. Searching holds the last steering direction for `lost_timeout` (0.55 s), then latches `line_lost`.
- `simulation.py` — `Simulation` state machine: `READY → RUNNING → FINISHED | LINE LOST`. After finishing/losing it keeps stepping with zero targets so the robot brakes to a stop. Owns `elapsed`, `distance`, `peak_speed`, `peak_accel`, and `history` (60 Hz samples for the charts). Finish is detected by the midpoint of the sensor bar crossing the finish gate.
- `selftest.py` — headless invariant checks (sensor pattern sign convention, hysteresis, finish gate, a full default run must finish in < 15 s without losing the line, speed must ramp from zero, must stop after finishing). If you change physics, track or default gains, run `--selftest`; if intended behaviour changes, update the assertions there.
- `app.py` — `App`: Pygame window (1280×800), world-to-screen transform, track ribbon rendering, robot drawn on a local surface then rotated, HUD badges, telemetry cards, strip charts, sliders bound to `sim.controller_cfg` fields by attribute name, fixed-timestep accumulator with `STEP_DT` capped at 40 steps/frame. `App.draw(surface)` accepts an optional surface for offscreen rendering.

## Conventions

- Sensor threshold geometry: sensor is on the line when its centre is within `line_width/2 + sensor_radius` (26 mm default) of the centreline; release uses +`hysteresis` (28 mm).
- Sign conventions matter across modules: error/steer signs invert in `track.py`/`controller.py` sensor tests; `_body_to_world` uses body x = forward, body y = right. Preserve these when editing.
- `main.py` handles the missing-pygame error itself; keep the `--selftest` path free of pygame imports.
- Physics/controller runs at 240 Hz; rendering at 60 Hz. The sim step must stay decoupled from the frame rate.
