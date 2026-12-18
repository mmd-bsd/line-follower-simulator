"""Differential-drive robot dynamics (no drawing code in this module)."""
from __future__ import annotations

import math

from .config import RobotConfig


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class Robot:
    """Two rear drive wheels + front caster, with motor and tyre dynamics.

    Pose (x, y, theta) is the rear-axle midpoint; theta is the heading in the
    world's screen-like axes. Body velocity is (u forward, v to the right) and
    omega is the yaw rate, positive turning clockwise on screen.

    Wheel and chassis dynamics are stepped together. The tyre model couples
    each wheel's rim speed to the ground speed through a slip force that
    saturates at the friction limit, so wheel inertia, torque limits and
    traction-limited acceleration all show up in the motion.
    """

    def __init__(self, cfg: RobotConfig | None = None) -> None:
        self.cfg = cfg or RobotConfig()
        self.reset(0.0, 0.0, 0.0)

    # ------------------------------------------------------------------ state
    def reset(self, x: float, y: float, theta: float) -> None:
        self.x = x
        self.y = y
        self.theta = theta
        self.u = 0.0                     # forward body velocity, m/s
        self.v = 0.0                     # rightward body velocity, m/s
        self.omega = 0.0                 # yaw rate, rad/s
        self.wheel_left = 0.0            # rad/s, positive = driving forward
        self.wheel_right = 0.0
        self.wheel_angle_left = 0.0      # rad, accumulated rotation for drawing
        self.wheel_angle_right = 0.0

        # Last applied values, for telemetry and drawing.
        self.throttle_left = 0.0
        self.throttle_right = 0.0
        self.torque_left = 0.0
        self.torque_right = 0.0
        self.force_left = 0.0
        self.force_right = 0.0

        # Filtered accelerometer-style signal in world axes.
        self.accel_x = 0.0
        self.accel_y = 0.0
        self._prev_vx = 0.0
        self._prev_vy = 0.0
        self.accel_tau = 0.035

    @property
    def speed(self) -> float:
        """Linear speed of the robot, m/s."""
        return math.hypot(self.u, self.v)

    @property
    def accel(self) -> float:
        """Smoothed acceleration magnitude, m/s^2."""
        return math.hypot(self.accel_x, self.accel_y)

    @property
    def accel_forward(self) -> float:
        """Smoothed acceleration along the robot's heading, m/s^2."""
        return self.accel_x * math.cos(self.theta) + self.accel_y * math.sin(self.theta)

    @property
    def yaw_rate(self) -> float:
        return self.omega

    def _body_to_world(self, bx: float, by: float) -> tuple[float, float]:
        c = math.cos(self.theta)
        s = math.sin(self.theta)
        # Body axes: x forward = (c, s), y right = (-s, c).
        return self.x + bx * c - by * s, self.y + bx * s + by * c

    def sensor_positions(self) -> tuple[tuple[float, float], tuple[float, float]]:
        """World positions of the left and right front sensors."""
        cfg = self.cfg
        left = self._body_to_world(cfg.sensor_long, -cfg.sensor_half_span)
        right = self._body_to_world(cfg.sensor_long, cfg.sensor_half_span)
        return left, right

    # ------------------------------------------------------------------- step
    def step(self, dt: float, throttle_left: float, throttle_right: float) -> None:
        """Advance the robot by dt with motor throttle commands in [-1, 1]."""
        cfg = self.cfg
        r = cfg.wheel_radius
        b = cfg.half_track
        m = cfg.mass
        inertia = cfg.yaw_inertia
        g = cfg.gravity

        t_l = _clamp(throttle_left, 1.0)
        t_r = _clamp(throttle_right, 1.0)
        self.throttle_left = t_l
        self.throttle_right = t_r

        # Motor torque: linear fall-off with wheel speed (back-EMF), saturated.
        tau_l = cfg.motor_stall_torque * (t_l - self.wheel_left / cfg.motor_free_speed)
        tau_r = cfg.motor_stall_torque * (t_r - self.wheel_right / cfg.motor_free_speed)
        tau_l = _clamp(tau_l, cfg.motor_stall_torque)
        tau_r = _clamp(tau_r, cfg.motor_stall_torque)
        self.torque_left, self.torque_right = tau_l, tau_r

        # Ground speed under each wheel, including the yaw contribution.
        ground_l = self.u + b * self.omega
        ground_r = self.u - b * self.omega

        # Longitudinal tyre forces from rim-vs-ground slip, friction-limited.
        n_rear_each = 0.5 * cfg.rear_load_fraction * m * g
        capacity = cfg.tyre_mu * n_rear_each
        force_l = _clamp(cfg.slip_gain * (r * self.wheel_left - ground_l), capacity)
        force_r = _clamp(cfg.slip_gain * (r * self.wheel_right - ground_r), capacity)
        self.force_left, self.force_right = force_l, force_r

        # Wheel rotational dynamics.
        alpha_wl = (tau_l - force_l * r) / cfg.wheel_inertia
        alpha_wr = (tau_r - force_r * r) / cfg.wheel_inertia
        self.wheel_left += alpha_wl * dt
        self.wheel_right += alpha_wr * dt
        self.wheel_angle_left = (self.wheel_angle_left + self.wheel_left * dt) % (2.0 * math.pi)
        self.wheel_angle_right = (self.wheel_angle_right + self.wheel_right * dt) % (2.0 * math.pi)

        # Chassis longitudinal forces: traction + rolling resistance + drag.
        rolling = _clamp(-cfg.rolling_gain * self.u, cfg.rolling_force)
        drag = -cfg.drag_quad * self.u * abs(self.u)
        force_forward = force_l + force_r + rolling + drag

        # Chassis lateral forces: rear tyres resist sideways slip; the caster
        # at the nose resists its own lateral velocity and damps yaw.
        rear_lat = -_clamp(cfg.rear_lat_gain * self.v, cfg.tyre_mu * n_rear_each * 2.0)
        caster_v = self.v + cfg.caster_long * self.omega
        caster_capacity = cfg.caster_mu * cfg.caster_load_fraction * m * g
        caster_lat = -_clamp(cfg.caster_lat_gain * caster_v, caster_capacity)

        u_dot = force_forward / m + self.omega * self.v
        v_dot = (rear_lat + caster_lat) / m - self.omega * self.u
        omega_dot = (
            b * (force_l - force_r)
            + cfg.caster_long * caster_lat
            - cfg.yaw_damping * self.omega
        ) / inertia

        # Semi-implicit Euler for velocities, then pose.
        self.u += u_dot * dt
        self.v += v_dot * dt
        self.omega += omega_dot * dt
        self.theta += self.omega * dt
        c = math.cos(self.theta)
        s = math.sin(self.theta)
        self.x += (self.u * c - self.v * s) * dt
        self.y += (self.u * s + self.v * c) * dt

        # Filtered acceleration from the change in world velocity.
        vx = self.u * c - self.v * s
        vy = self.u * s + self.v * c
        ax_raw = (vx - self._prev_vx) / dt
        ay_raw = (vy - self._prev_vy) / dt
        self._prev_vx, self._prev_vy = vx, vy
        k = dt / (self.accel_tau + dt)
        self.accel_x += (ax_raw - self.accel_x) * k
        self.accel_y += (ay_raw - self.accel_y) * k
