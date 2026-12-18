# ESP32 Firmware · 2-Sensor Line Follower

PlatformIO / Arduino-ESP32 firmware that runs the line follower on real
hardware. It keeps the simulator's controller structure, replaces the simulated
sensors with **two analog IR sensors read through the ESP32 ADC**, and adds a
**guided calibration algorithm** whose result is stored in flash.

- 2 analog IR sensors on ADC1, per-sensor normalised readings and hysteresis
- Guided calibration: background capture + one line capture per sensor
- Robust statistics (median/MAD), automatic polarity, contrast/noise validation
- Calibration saved in NVS with a magic number, version and checksum
- Outer PID + search/LINE LOST logic ported from `linefollower/controller.py`
- TB6612FNG motor driver (20 kHz PWM), optional quadrature encoders
- Serial console, CSV telemetry stream, BOOT button and status LED

## Hardware assumed

| Part | Default |
|---|---|
| Board | Classic ESP32 DevKit (ESP32-WROOM-32) |
| IR sensors | 2 reflective IR sensors with an **analog output** (e.g. TCRT5000 module `AO` pin) |
| Motor driver | TB6612FNG dual H-bridge |
| Motors | 2 DC gear motors, left + right |
| Encoders | Optional quadrature encoders (disabled by default) |
| Power | Separate motor battery for the driver `VM`; common ground with the ESP32 |

> The IR sensor **must** have an analog output. Digital-only modules (single
> `DO`/`OUT` pin) cannot be used with this calibration. Sensor output must stay
> between **0 V and 3.3 V**; powering a module from 5 V is only safe if its
> analog output is known to stay below 3.3 V. When in doubt, power it from 3.3 V.

### Default wiring

Edit `include/config.h` if your wiring differs.

| Signal | ESP32 GPIO | Connects to |
|---|---|---|
| IR1 (logical left) analog out | 34 | IR sensor 1 `AO` |
| IR2 (logical right) analog out | 35 | IR sensor 2 `AO` |
| Left motor PWM | 25 | TB6612 `PWMA` |
| Left motor direction | 26, 27 | TB6612 `AIN1`, `AIN2` |
| Right motor PWM | 13 | TB6612 `PWMB` |
| Right motor direction | 14, 23 | TB6612 `BIN1`, `BIN2` |
| Driver enable | 22 | TB6612 `STBY` |
| Left encoder (optional) | 18, 19 | Encoder A/B outputs |
| Right encoder (optional) | 32, 33 | Encoder A/B outputs |
| Button | 0 | Onboard `BOOT` button (active low, internal pull-up) |
| Status LED | 2 | Onboard LED (active high on most DevKits) |
| Sensor / driver logic power | 3V3, GND | IR sensors `VCC`/`GND`, TB6612 `VCC`/`GND` |
| Motor power | battery + / − | TB6612 `VM` / `GND` (share GND with ESP32) |

- GPIO34/35 are ADC1 input-only pins, ideal for analog sensors. ADC2 pins are
  avoided because they do not work while Wi-Fi is active.
- Do **not** power motors from the ESP32 3.3 V regulator. Connect the motor
  battery ground and ESP32 ground together.
- If a wheel spins the wrong way, set `MOTOR_LEFT_INVERT` / `MOTOR_RIGHT_INVERT`
  to `1` (or swap the two motor wires).

## Build and flash

PlatformIO is the intended toolchain (VS Code PlatformIO extension or
PlatformIO Core CLI). From this `firmware/` directory:

```bash
pio run -t upload                 # build and flash
pio device monitor -b 115200      # serial console
```

The project uses `platform = espressif32`, `board = esp32dev`,
`framework = arduino`. The PWM code handles both Arduino-ESP32 2.x (LEDC
channels) and 3.x (pin-based `ledcAttach`), so either core version compiles.
If your board is not an ESP32 DevKit, change `board` in `platformio.ini` and
verify the pin numbers in `include/config.h`.

> **Status:** the pure logic is covered by host tests, and `main.cpp` was
> syntax-checked against stub Arduino APIs, but this firmware has **not been
> run on a physical ESP32/robot in this repository**. Expect to tune motor
> gains on your real chassis (see "Tuning" below).

## First run: calibrate the IR sensors

Calibration stores, for each sensor, the ADC value on the floor/background and
on the tape/line. The firmware lights the onboard LED and also prints every
step on serial at 115200 baud.

1. Open the serial monitor. With no stored calibration the banner says
   `Calibration: none in flash`.
2. Send `cal` (or press the BOOT button while idle).
3. **Step 1/3 — BACKGROUND:** place **both** sensors over the floor, away from
   the line, hold the robot still, then send `ok` (or press BOOT).
4. **Step 2/3 — LINE, IR1:** place **only IR1** (GPIO34 by default) on the tape;
   the other sensor's position does not matter. Hold still, send `ok`.
5. **Step 3/3 — LINE, IR2:** place **only IR2** (GPIO35 by default) on the tape.
   Hold still, send `ok`.
6. The firmware validates both sensors and prints the calibration. On success
   it is written to NVS flash and reused automatically after reset.
7. Send `run` (or press BOOT) to start. `stop` or BOOT brakes and stops.

Tip: `stream on` before calibrating prints live raw ADC values and levels so
you can see each sensor's readings while positioning it.

If calibration fails, the previous calibration is **not** overwritten. Typical
causes: sensor too high above the surface, low tape/floor contrast, a sensor
without an analog output, a sensor wired to the wrong pin, or the robot moved
during capture. After a failure send `ok` to resample IR2, `cal` to restart
from the background step, or `cancel`.

### Calibration algorithm

Implemented in `include/ir_calibration.h` / `src/ir_calibration.cpp` (portable
C++, no Arduino dependency):

- **Capture:** 64 ADC samples per sensor spaced 0.5 ms apart, after a 40 ms
  settle delay.
- **Robust reference:** the reference value is the **median** of the capture;
  the noise estimate is `sigma = 1.4826 * MAD` (median absolute deviation), so
  a single spike or glitch does not move the calibration.
- **Polarity-free:** the two reference points define
  `level = (raw - background) / (line - background)`. `level = 0` on the
  background and `1` on the line whether the sensor's ADC output rises or
  falls on the tape.
- **Validation per sensor:**
  - minimum contrast: `|line - background| >= 200` ADC counts (12-bit scale),
  - signal-to-noise: contrast must be at least `8 x` the combined noise
    `sqrt(sigma_bg² + sigma_line²)`.
- **Adaptive hysteresis:** switching is a Schmitt trigger around `level = 0.5`.
  Turn on when `level >= 0.5 + h`, turn off when `level < 0.5 - h`, where
  `h = clamp(3 x noise / contrast, 0.06, 0.20)`. Quiet sensors get a narrow
  dead band; noisier sensors get a wider one, so edges do not chatter.
- **Rejection:** both sensors must pass. On failure no partially valid
  calibration is returned and the stored one stays in use.
- **Persistence:** stored in NVS (`Preferences`) as a packed record with magic,
  version, both sensors' values and a checksum. A corrupt or out-of-range
  record is ignored and the firmware asks for calibration again.

## Serial commands

| Command | Action |
|---|---|
| `run` / `start` | Start line following (needs valid calibration) |
| `stop` | Brake and stop |
| `cal` / `calibrate` | Start guided calibration |
| `ok` / `sample` | Confirm the current calibration placement |
| `cancel` | Abort calibration |
| `status` | Show mode, calibration values and drive configuration |
| `stream on` / `stream off` / `stream` | Toggle CSV telemetry (10 Hz) |
| `help` | Command list |

Commands are case-insensitive and end with Enter/newline.

### BOOT button and LED

- **BOOT button:** while calibrating, acts as `ok`; while running, brakes and
  stops; while idle with valid calibration, starts; while idle without
  calibration, starts calibration; when `LINE LOST` is latched, clears it to
  idle (press again to run).
- **LED patterns:** short heartbeat once per second = idle & calibrated;
  solid = running; fast 5 Hz blink = LINE LOST; ~2.5 Hz blink = calibration
  background step; ~1.25 Hz blink = calibration line steps; off = idle without
  calibration.

### Telemetry stream

`stream on` prints a CSV header and then a line every ~100 ms:

```
ms,state,rawL,rawR,lvlL,lvlR,onL,onR,error,steer,tgtL,tgtR,outL,outR,wL_rad_s,wR_rad_s,searching
```

`state` is `IDLE`, `RUN`, `LOST`, `CAL_BG`, `CAL_L1` or `CAL_L2`. `rawL/rawR`
are the raw ADC values of GPIO34/35, `lvlL/lvlR` the normalised levels,
`onL/onR` the sensor decisions after applying hysteresis (logical sides after
`IR_SWAP_SIDES`), `outL/outR` motor throttles in `[-1, 1]`, and `wL/wR` wheel
speeds in rad/s (0 when encoders are disabled). `steer` and `tgtL/tgtR` are
m/s in encoder mode and throttle units in open-loop mode.

## How the controller maps to the simulator

`LineController` is a direct port of `linefollower/controller.py`:

- error: both sensors on line = `0`, left only = `-1`, right only = `+1`,
  neither = last search direction (`+1` means line is to the robot's right, so
  the left wheel speeds up and the right slows down);
- error and derivative low-pass filters (`error_filter_tau`, `deriv_filter_tau`);
- integrator anti-windup: integrates only while a sensor sees the line;
- searching: when neither sensor sees the line, holds the last direction, scales
  the base speed by `lost_speed_factor`, and latches **LINE LOST** after
  `lost_timeout` (0.55 s), cutting throttle and braking;
- control step at 240 Hz (`CONTROL_RATE_HZ`), with the real elapsed `dt`
  clamped to 0.5–50 ms.

Two drive modes are compiled in via `USE_ENCODERS` in `include/config.h`:

### Open-loop mode (default, `USE_ENCODERS 0`)

No encoders required. The outer PID output is PWM throttle directly, using the
`*_THROTTLE` gains in `config.h`. A `MOTOR_DEADZONE` compensation lifts small
throttles above the motor's stall region; zero throttle actively short-brakes
that wheel so the robot can pivot.

### Encoder mode (`USE_ENCODERS 1`)

Runs the simulator's full cascade with the same units and default numbers:
outer PID on error in m/s produces left/right wheel speed targets (`base ±
steer`), then one inner PI per wheel converts `target / wheel_radius` into
throttle using measured wheel angular speed (rad/s).

Required setup before enabling:

- wire both encoders to the configured pins;
- set `ENCODER_COUNTS_PER_WHEEL_REV` to the **x4 counts per output-shaft
  revolution**. For example, a 1:48 gearmotor with an 11 PPR magnetic encoder
  on the motor shaft gives `11 * 4 * 48 = 2112`;
- check `ENCODER_LEFT_SIGN` / `ENCODER_RIGHT_SIGN` by pushing each wheel forward
  while watching `wL_rad_s` / `wR_rad_s` in the stream (both should be positive
  for forward motion).

The simulator gains are a reasonable starting point for a similar 0.6 kg robot
with 32 mm wheels, but real motors, batteries and floors differ; retune on the
track.

## Tuning the real robot

All tuning is in `include/config.h`. Start with encoders off (open loop):

1. **Direction check:** lift the robot, send `run`, and confirm both wheels
   drive forward. If one is reversed, change its `MOTOR_*_INVERT` flag. If the
   robot steers away from the line, check that the IR sensor on the side of the
   line is the one wired to the correct pin (`IR_SWAP_SIDES` fixes swapped
   sensors without recalibrating).
2. **Deadzone:** start with `BASE_THROTTLE` moderate and adjust
   `MOTOR_DEADZONE` so the wheels just start moving reliably from standstill.
   Set it to 0 to disable compensation.
3. **BASE_THROTTLE:** slowest stable speed is best for first tests. If the robot
   overshoots curves, lower it.
4. **KP_THROTTLE / STEER_LIMIT_THROTTLE:** increase until it tracks curves
   crisply without weaving; reduce if it oscillates.
5. **KD_THROTTLE:** adds damping when it weaves; keep small because sensor
   error is discrete.
6. **KI_THROTTLE:** small trim; usually 0 or low is enough on a balanced robot.
7. Only if needed, adjust `LOST_TIMEOUT_S`, `LOST_SPEED_FACTOR`,
   `ERROR_FILTER_TAU`, `DERIV_FILTER_TAU`, or the calibration thresholds
   (`IR_MIN_CONTRAST_COUNTS`, `IR_NOISE_SIGMA_MARGIN`, hysteresis limits).

Motors and the ESP32 should share ground; brownouts/reboots when motors start
usually mean the motor battery or regulator cannot supply the stall current.

## Recalibrating

Recalibrate after changing sensors, sensor height/mounting, tape, or lighting.
`cal` always overwrites the stored calibration only after a new one passes
validation. To force a fresh start, just run `cal`; there is no separate erase
command.

## Host tests

The calibration and controller logic is pure C++ and testable without an
ESP32. From `firmware/`:

```bash
g++ -std=c++11 -Wall -Wextra -Iinclude host_test/test_logic.cpp src/ir_calibration.cpp src/line_controller.cpp -o host_test/test_logic
./host_test/test_logic
```

Covered: robust median/MAD statistics, rising and falling sensor polarity,
Schmitt-trigger thresholds, contrast/noise rejection, hysteresis scaling and
clamping, calibration sanity checks, error/steering sign conventions, search
memory, LINE LOST latching, output limits, and encoder-mode inner PI behavior.

## Files

```
firmware/
  platformio.ini              PlatformIO project (esp32dev, Arduino framework)
  include/config.h            pins, calibration limits, motor/encoder settings
  include/ir_calibration.h    calibration data model + API (portable)
  include/line_controller.h   controller API (portable)
  src/ir_calibration.cpp      robust stats, calibration build/validation
  src/line_controller.cpp     PID, search memory, wheel PI
  src/main.cpp                ESP32 hardware layer, CLI, telemetry, NVS, loop
  host_test/test_logic.cpp    host-run unit checks
```
