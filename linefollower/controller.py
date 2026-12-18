"""Two-sensor line-following controller: sensor decoding, PID and wheel loops."""
from __future__ import annotations

from .config import ControllerConfig
from .physics import Robot
from .track import Track


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class LineController:
    """Turns the two digital sensor readings into left/right motor throttles.

    Outer loop: a PID on the sensor error produces a steering contribution
    (a wheel-speed difference). A base-speed command supplies the forward
    speed. Inner loop: one PI speed controller per wheel turns those linear
    speed targets into motor throttle commands.

    Error sign: +1 means the line is to the robot's right, so the controller
    speeds up the left wheel and slows the right wheel.
    """

    def __init__(self, cfg: ControllerConfig | None = None) -> None:
        self.cfg = cfg or ControllerConfig()
        self.reset()

    def reset(self) -> None:
        self.sensor_left = False
        self.sensor_right = False
        self.error = 0.0
        self._search_error = 0.0
        self._error_filtered = 0.0
        self._prev_error_filtered = 0.0
        self._deriv_filtered = 0.0
        self.integral = 0.0
        self.steer = 0.0

        self.target_left = 0.0           # linear wheel speed targets, m/s
        self.target_right = 0.0

        self._int_left = 0.0             # wheel PI integrators, rad/s * s
        self._int_right = 0.0

        self.lost_time = 0.0             # how long no sensor has seen the line
        self.line_lost = False           # latched after lost_timeout
        self.searching = False

    # ---------------------------------------------------------------- sensors
    def read_sensors(self, track: Track, robot: Robot) -> None:
        left_pos, right_pos = robot.sensor_positions()
        self.sensor_left = track.is_on_line(*left_pos, was_on=self.sensor_left)
        self.sensor_right = track.is_on_line(*right_pos, was_on=self.sensor_right)

    # -------------------------------------------------------------- main step
    def compute(self, track: Track, robot: Robot, dt: float) -> tuple[float, float]:
        """Read the sensors, update the controller and return motor throttles."""
        cfg = self.cfg
        self.read_sensors(track, robot)

        both = self.sensor_left and self.sensor_right
        any_sensor = self.sensor_left or self.sensor_right

        if both:
            self.error = 0.0
        elif self.sensor_right:
            self.error = 1.0
            self._search_error = 1.0
        elif self.sensor_left:
            self.error = -1.0
            self._search_error = -1.0
        else:
            # No sensor sees the line: keep turning the way we last saw it.
            self.error = self._search_error

        if any_sensor:
            self.lost_time = 0.0
            self.searching = False
        else:
            self.searching = True
            self.lost_time += dt
            if self.lost_time > cfg.lost_timeout:
                self.line_lost = True

        # Smooth the discrete error so the derivative term is usable, then
        # take its derivative and low-pass filter that as well.
        a_e = dt / (cfg.error_filter_tau + dt)
        self._error_filtered += (self.error - self._error_filtered) * a_e
        d_raw = (self._error_filtered - self._prev_error_filtered) / dt
        self._prev_error_filtered = self._error_filtered
        a_d = dt / (cfg.deriv_filter_tau + dt)
        self._deriv_filtered += (d_raw - self._deriv_filtered) * a_d

        # Integrate only while the line is actually visible (anti-windup).
        if any_sensor and not self.line_lost:
            self.integral = _clamp(self.integral + self.error * dt, cfg.integral_limit)

        if self.line_lost:
            self.steer = 0.0
            self.target_left = 0.0
            self.target_right = 0.0
        else:
            steer = (
                cfg.kp * self.error
                + cfg.ki * self.integral
                + cfg.kd * self._deriv_filtered
            )
            self.steer = _clamp(steer, cfg.steer_limit)

            base = cfg.base_speed
            if self.searching:
                base *= cfg.lost_speed_factor

            self.target_left = max(
                -cfg.wheel_reverse_limit,
                _clamp(base + self.steer, cfg.wheel_target_limit),
            )
            self.target_right = max(
                -cfg.wheel_reverse_limit,
                _clamp(base - self.steer, cfg.wheel_target_limit),
            )

        return self._drive_wheels(robot, dt)

    def stop_throttles(self, robot: Robot, dt: float) -> tuple[float, float]:
        """Target zero speed on both wheels (used after the finish line)."""
        self.target_left = 0.0
        self.target_right = 0.0
        self.steer = 0.0
        return self._drive_wheels(robot, dt)

    # ------------------------------------------------------- wheel speed loop
    def _wheel_pi(self, target_linear: float, wheel_speed: float,
                  integral: float, dt: float, radius: float) -> tuple[float, float]:
        cfg = self.cfg
        error = target_linear / radius - wheel_speed

        if target_linear == 0.0 and abs(wheel_speed) < 0.5:
            return 0.0, 0.0

        integral = _clamp(integral + error * dt, cfg.wheel_integral_limit)
        throttle = _clamp(cfg.wheel_kp * error + cfg.wheel_ki * integral, 1.0)
        return throttle, integral

    def _drive_wheels(self, robot: Robot, dt: float) -> tuple[float, float]:
        radius = robot.cfg.wheel_radius
        tl, self._int_left = self._wheel_pi(
            self.target_left, robot.wheel_left, self._int_left, dt, radius)
        tr, self._int_right = self._wheel_pi(
            self.target_right, robot.wheel_right, self._int_right, dt, radius)
        return tl, tr
