# 2-Sensor Line Follower · Robot Simulator

A desktop simulator (Python + Pygame) of a two-sensor line-following robot with
two drive motors at the rear. The robot follows a sample open track with a PID
controller, while you watch its speed, acceleration, wheel speeds, motor
torques and sensor LEDs in real time.

It also has a paint-style **Path Painter** where you draw any tape path on a
sheet with a 10 cm grid and the robot follows your drawing.

## Run

```bash
pip install -r requirements.txt
python main.py            # sample track simulator
python main.py --draw     # paint-style path editor
```

Requires Python 3.10+. The dependency is `pygame-ce` (imported as `pygame`).

Headless checks (no window needed):

```bash
python main.py --selftest
# or
python tests/test_sim.py
```

## Controls

| Action | How |
|---|---|
| Start / restart a run | **START RUN / RESTART / RUN AGAIN** button, or `R` |
| Pause / resume | **PAUSE / RESUME** button, or `Space` |
| Tune the controller live | Drag the `Kp`, `Ki`, `Kd` and **Base speed** sliders while it runs |
| Switch to the path painter | `D` (from the sample simulator), or launch with `--draw` |
| Switch back to the sample track | `T` (from the path painter) |
| Quit | `Esc` or close the window |

### Path Painter controls

| Action | How |
|---|---|
| Draw freehand | **PEN** tool, drag on the sheet |
| Draw a straight line | **LINE** tool, drag from start to end |
| Erase part of the path | **ERASER** tool, drag over the tape (keeps the longest remaining piece) |
| Undo / clear | **UNDO** button or `Ctrl+Z`; **CLEAR** button |
| Run the robot on your path | **START RUN / RESTART / RUN AGAIN** button, or `R` |
| Abort a run and edit | **EDIT** button |

## Path Painter

- The canvas is a **1.6 m × 1.4 m sheet with a 10 cm grid** (16 × 14 cells,
  labelled in cm; every 50 cm line is darker).
- Draw a path with **PEN**, **LINE** or **ERASER**. The drawn tape is the
  robot's line; the green dot marks the start, the amber dot the end, and once
  the path is valid a START bar and checkered FINISH appear.
- On release, the stroke is resampled, smoothed (3 cm Gaussian, endpoints
  fixed, so the finish stays where you drew it) and used as the robot's track.
  Smoothing rounds sharp corners to something the robot can follow; very tight
  turns (radius below about 15 cm) may need a lower **Base speed**.
- The path must be at least 25 cm long. Closed loops work too: the robot starts
  and finishes at the same point.
- **RUN** launches the same physics, PID controller and telemetry as the sample
  track. While a run is active the sheet is locked; press **EDIT** (or draw a
  new stroke after the run ends) to change the path. The robot's start heading
  is aimed at the line 11 cm ahead so both sensors begin on the tape.

## What is on screen

**Track view (left)**

- Open sample path: start straight, wide right-hand curve, tight left-hand
  curve, an S-bend and a finish straight with a checkered finish line.
- Robot built in top view: two drive wheels at the rear, a front caster, a
  forward arrow and two front sensors. Each sensor has an LED that is dark when
  off the line and bright green with a glow when it detects the line. Faint
  circles show each sensor's detection footprint.
- HUD badges: state (READY / RUNNING / FINISHED / LINE LOST), run timer, and a
  result card at the finish (run time, average speed, peak speed, peak
  acceleration).

**Telemetry panel (right)**

- **Speed** (m/s and km/h) and **acceleration** (m/s², plus peak).
- Left/right wheel speeds and motor torques.
- Mirror of the two sensor LEDs plus the decoded pattern (BOTH / LEFT / RIGHT
  ON LINE, SEARCHING, NO LINE).
- Two scrolling strip charts for the last 8 seconds: speed and acceleration.
- Live PID and base-speed sliders. Values apply immediately and persist across
  restarts until you drag them again.

## How it works

- **Physics** (`linefollower/physics.py`): differential drive with body-frame
  velocity, yaw rate, wheel rotational inertia, DC-motor torque curves
  (stall torque / no-load speed), slip-based tyre forces capped by friction,
  lateral tyre and caster forces, rolling resistance, drag and yaw damping.
  Fixed 240 Hz step. Speed comes from the body velocity; acceleration is the
  low-pass-filtered rate of change of world velocity (what an accelerometer
  would measure), so speed ramps up from zero instead of jumping.
- **Sensors** (`linefollower/track.py`): each sensor is on the line when its
  centre is within `line_width/2 + sensor_radius` of the centreline, with 2 mm
  release hysteresis so the LEDs do not flicker at the edge.
- **Controller** (`linefollower/controller.py`):
  - Two digital sensors give only four patterns: both, left only, right only,
    neither. Error is `0`, `-1`, `+1`; when neither sees the line the last
    steering direction is held for up to 0.55 s to try to reacquire it.
  - Outer loop: PID on the error produces a steering contribution. Wheel speed
    targets are `base + steer` (left) and `base - steer` (right). The error and
    its derivative are filtered because the raw signal is discrete.
  - Inner loop: a PI speed controller per wheel converts speed targets into
    motor throttle commands.
  - If no sensor sees the line for longer than 0.55 s the state becomes
    **LINE LOST**, throttle is cut and the robot brakes to a stop.

## Tuning experiments

- Raise **Base speed** toward 0.65–0.75 m/s: the robot overshoots the wide
  curve and reports LINE LOST within about 1.2 s.
- Raise **Kp** to 0.30: steering becomes aggressive and the robot weaves off
  the line.
- Lower **Base speed** to 0.25–0.30 m/s: calmer, slower, more stable.
- The defaults (`Kp 0.12`, `Ki 0.05`, `Kd 0.010`, `Base speed 0.36 m/s`) finish
  the sample track in about 4.8 s.

All robot, track and controller defaults live in `linefollower/config.py`.

## ESP32 firmware

`firmware/` contains a PlatformIO / Arduino-ESP32 port for real hardware:

- two analog IR sensors read with the ESP32 ADC (ADC1, GPIO34/35 by default),
- guided IR calibration (background, then each sensor over the line) with
  median/MAD statistics, automatic polarity, contrast/noise validation,
  adaptive hysteresis and flash persistence,
- the simulator's PID, search and LINE LOST logic (outer PID + wheel PI with
  optional encoders, or open-loop PWM throttle without encoders),
- TB6612FNG motor control, serial console + CSV telemetry, BOOT button and LED.

See `firmware/README.md` for wiring, calibration steps, commands and tuning.
The firmware logic has host-side tests; it has not been run on a physical robot
in this repository.

## Project layout

```
main.py                    entry point (--draw / --selftest supported)
requirements.txt           pygame-ce
linefollower/
  config.py                robot, track and controller constants
  track.py                 sample path, distance queries, finish gate
  physics.py               robot state and differential-drive dynamics
  controller.py            sensor decoding, PID, wheel-speed loops
  simulation.py            state machine (READY/RUNNING/FINISHED/LINE LOST)
  paint.py                 headless drawn-path helpers (smoothing, eraser, track builder)
  selftest.py              headless checks
  app.py                   Pygame rendering, widgets, charts, main loop
  paint_app.py             Path Painter UI (10 cm sheet, pen/line/eraser)
firmware/                  ESP32 PlatformIO firmware (see firmware/README.md)
tests/test_sim.py          runs the headless checks
```
