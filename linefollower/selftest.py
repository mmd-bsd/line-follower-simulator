"""Headless checks for the simulation core (no window, no pygame needed)."""
from __future__ import annotations

import math

from .config import STEP_DT
from .simulation import FINISHED, RUNNING, Simulation


class CheckFailed(AssertionError):
    pass


def _check(condition: bool, message: str) -> None:
    if not condition:
        raise CheckFailed(message)


def _check_sensor_geometry() -> None:
    sim = Simulation()
    t, robot, ctrl = sim.track, sim.robot, sim.controller
    x0, y0, th0 = t.start_x, t.start_y, t.heading0

    def pattern(dy: float, dx: float = 0.0) -> tuple[bool, bool]:
        robot.reset(x0 + dx, y0 + dy, th0)
        ctrl.reset()
        ctrl.read_sensors(t, robot)
        return ctrl.sensor_left, ctrl.sensor_right

    _check(pattern(0.0) == (True, True), "centred robot should light both sensors")
    _check(pattern(0.012) == (True, False),
           "robot on the left of the line should light only the left sensor")
    _check(pattern(-0.012) == (False, True),
           "robot on the right of the line should light only the right sensor")
    _check(pattern(0.055) == (False, False),
           "robot far to the left should light neither sensor")
    _check(pattern(-0.055) == (False, False),
           "robot far to the right should light neither sensor")

    # Hysteresis band: 27 mm from the centreline sits between the on (26 mm)
    # and off (28 mm) thresholds.
    probe_y = y0 + t.off_threshold - 0.001
    _check(not t.is_on_line(x0 + 0.10, probe_y, was_on=False),
           "sensor should stay dark just outside the turn-on threshold")
    _check(t.is_on_line(x0 + 0.10, probe_y, was_on=True),
           "lit sensor should hold until the release threshold")
    _check(t.on_threshold < t.off_threshold, "release threshold must exceed turn-on")


def _check_finish_gate() -> None:
    sim = Simulation()
    f = sim.track.finish
    tx, ty = f.tangent_x, f.tangent_y
    nx, ny = -ty, tx
    bx, by = f.x - tx * 0.01 + nx * 0.01, f.y - ty * 0.01 + ny * 0.01
    ax, ay = f.x + tx * 0.01 + nx * 0.01, f.y + ty * 0.01 + ny * 0.01
    _check(f.crossed(bx, by, ax, ay), "forward crossing inside the gate should finish")
    _check(not f.crossed(ax, ay, bx, by), "crossing backwards must not finish")
    ox, oy = nx * (f.half_width + 0.05), ny * (f.half_width + 0.05)
    _check(not f.crossed(bx + ox, by + oy, ax + ox, ay + oy),
           "crossing far outside the gate must not finish")


def _check_full_run() -> dict:
    sim = Simulation()
    track, robot, ctrl = sim.track, sim.robot, sim.controller
    sim.start()
    _check(robot.speed == 0.0, "robot must start at rest")
    _check(ctrl.sensor_left and ctrl.sensor_right, "robot must start centred on the line")

    early_speed = None
    max_lost_while_running = 0.0
    steps = 0
    limit = int(20.0 / STEP_DT)
    while steps < limit and sim.state == RUNNING:
        sim.step(STEP_DT)
        steps += 1
        if steps == 5:
            early_speed = robot.speed
        if sim.state == RUNNING:
            max_lost_while_running = max(max_lost_while_running, ctrl.lost_time)
        _check(math.isfinite(robot.speed) and math.isfinite(robot.accel),
               "speed and acceleration must stay finite")

    _check(sim.state == FINISHED,
           f"default robot should finish the sample track, ended in {sim.state} "
           f"at t={sim.elapsed:.2f}s")
    _check(sim.elapsed < 15.0, f"default run took too long: {sim.elapsed:.2f}s")
    _check(max_lost_while_running < ctrl.cfg.lost_timeout,
           "robot should never lose the line during the default run")
    _check(early_speed is not None and 0.01 < early_speed < 0.10,
           "speed must ramp up from zero, not jump (motor/wheel inertia)")
    _check(sim.peak_accel > 0.5, "acceleration should be clearly visible at launch")
    _check(sim.peak_accel < 4.0, "acceleration exceeds what the motors can produce")
    _check(sim.peak_speed > 0.2, "peak speed is unrealistically low")
    _check(sim.distance > track.total_length - 0.25,
           "distance travelled should roughly match the track length")

    finishers = (sim.elapsed, sim.average_speed, sim.peak_speed, sim.peak_accel)
    # Let it brake to a stop after the finish.
    for _ in range(int(4.0 / STEP_DT)):
        sim.step(STEP_DT)
    _check(robot.speed < 0.02, f"robot should stop after finishing, speed={robot.speed:.3f}")
    return {
        "time": finishers[0],
        "avg": finishers[1],
        "peak_speed": finishers[2],
        "peak_accel": finishers[3],
    }


def run_selftest() -> bool:
    try:
        _check_sensor_geometry()
        print("PASS  sensor geometry and LED hysteresis")
        _check_finish_gate()
        print("PASS  finish line gate")
        r = _check_full_run()
        print("PASS  full run with default PID gains")
        print(f"      time {r['time']:.2f} s | avg {r['avg']:.2f} m/s | "
              f"peak speed {r['peak_speed']:.2f} m/s | peak accel {r['peak_accel']:.2f} m/s^2")
        return True
    except CheckFailed as exc:
        print(f"FAIL  {exc}")
        return False
