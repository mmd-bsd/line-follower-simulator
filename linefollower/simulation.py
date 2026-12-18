"""State machine tying track, sensors, controller and physics together."""
from __future__ import annotations

from .config import ControllerConfig, RobotConfig, TrackConfig
from .controller import LineController
from .physics import Robot
from .track import Track, build_sample_track

READY = "READY"
RUNNING = "RUNNING"
FINISHED = "FINISHED"
LINE_LOST = "LINE LOST"


class Simulation:
    """Headless simulation core; the Pygame app only reads its state."""

    def __init__(self, robot_cfg: RobotConfig | None = None,
                 track_cfg: TrackConfig | None = None,
                 controller_cfg: ControllerConfig | None = None) -> None:
        self.robot_cfg = robot_cfg or RobotConfig()
        self.track_cfg = track_cfg or TrackConfig()
        self.controller_cfg = controller_cfg or ControllerConfig()
        self.track = build_sample_track(self.track_cfg)
        self.robot = Robot(self.robot_cfg)
        self.controller = LineController(self.controller_cfg)
        self.reset()

    # --------------------------------------------------------------- lifecycle
    def reset(self) -> None:
        t = self.track
        self.robot.reset(t.start_x, t.start_y, t.heading0)
        self.controller.reset()
        self.controller.read_sensors(t, self.robot)

        self.state = READY
        self.elapsed = 0.0               # run timer, frozen at finish / loss
        self.distance = 0.0
        self.peak_speed = 0.0
        self.peak_accel = 0.0
        self._sample_timer = 0.0
        self.history: list[tuple[float, float, float]] = []   # (t, speed, accel)
        self.finish_lateral = 0.0

    def start(self) -> None:
        """Reset and begin a run."""
        self.reset()
        self.state = RUNNING

    def set_track(self, track: Track) -> None:
        """Swap in a new track (e.g. a user-drawn path) and reset to READY."""
        self.track = track
        self.reset()

    def _sensor_bar_center(self) -> tuple[float, float]:
        left, right = self.robot.sensor_positions()
        return (left[0] + right[0]) * 0.5, (left[1] + right[1]) * 0.5

    # -------------------------------------------------------------------- step
    def step(self, dt: float) -> None:
        if self.state == READY:
            return

        if self.state == RUNNING:
            before_x, before_y = self._sensor_bar_center()
            throttle_l, throttle_r = self.controller.compute(self.track, self.robot, dt)
            self.robot.step(dt, throttle_l, throttle_r)
            self.elapsed += dt
            self.distance += self.robot.u * dt

            self.peak_speed = max(self.peak_speed, self.robot.speed)
            self.peak_accel = max(self.peak_accel, self.robot.accel)

            after_x, after_y = self._sensor_bar_center()
            if self.track.finish.crossed(before_x, before_y, after_x, after_y):
                self.state = FINISHED
                self.finish_lateral = self.track.finish.lateral(after_x, after_y)
            elif self.controller.line_lost:
                self.state = LINE_LOST

            self._record_history(dt)
            return

        # FINISHED or LINE LOST: brake to a stop, keep showing the robot and
        # keep the sensor LEDs honest as it rolls over the last few centimetres.
        self.controller.read_sensors(self.track, self.robot)
        throttle_l, throttle_r = self.controller.stop_throttles(self.robot, dt)
        self.robot.step(dt, throttle_l, throttle_r)

    def _record_history(self, dt: float) -> None:
        self._sample_timer += dt
        if self._sample_timer < 1.0 / 60.0:
            return
        self._sample_timer = 0.0
        self.history.append((self.elapsed, self.robot.speed, self.robot.accel))
        cutoff = self.elapsed - 9.0
        while self.history and self.history[0][0] < cutoff:
            self.history.pop(0)

    # ------------------------------------------------------------- convenience
    @property
    def average_speed(self) -> float:
        return self.distance / self.elapsed if self.elapsed > 1e-9 else 0.0

    @property
    def settled(self) -> bool:
        """True once a finished / lost robot has essentially stopped moving."""
        return abs(self.robot.u) < 0.01 and abs(self.robot.omega) < 0.05
