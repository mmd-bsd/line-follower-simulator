"""Tuning constants for the line-follower simulator.

All physical quantities are SI units: metres, kilograms, seconds, radians.
The world uses screen-like axes (x right, y down); positive angles turn the
robot clockwise on screen, which is also the positive yaw-rate direction.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class RobotConfig:
    # --- chassis -----------------------------------------------------------
    mass: float = 0.60                 # kg
    yaw_inertia: float = 0.0024        # kg m^2
    gravity: float = 9.81              # m/s^2
    rear_load_fraction: float = 0.85   # share of weight on the two drive wheels

    # --- drive wheels (rear) ----------------------------------------------
    wheel_radius: float = 0.032        # m
    half_track: float = 0.045          # m, wheel centre to wheel centre is 90 mm
    wheel_inertia: float = 6.0e-5      # kg m^2, wheel + reflected rotor inertia
    motor_stall_torque: float = 0.022  # Nm per wheel at zero speed, full throttle
    motor_free_speed: float = 65.0     # rad/s, no-load speed (~2.08 m/s)

    # --- tyres -------------------------------------------------------------
    slip_gain: float = 10.0            # N per (m/s) of rim-vs-ground slip
    tyre_mu: float = 0.70              # longitudinal / lateral grip coefficient
    rear_lat_gain: float = 55.0        # N per (m/s) of sideways rear velocity
    rolling_gain: float = 12.0         # N per (m/s), low-speed rolling resistance
    rolling_force: float = 0.10        # N, cap on rolling resistance
    drag_quad: float = 0.010           # N per (m/s)^2, aero drag

    # --- front caster ------------------------------------------------------
    caster_long: float = 0.11          # m ahead of the rear axle
    caster_load_fraction: float = 0.15
    caster_lat_gain: float = 1.2       # N per (m/s); a swivelling caster barely resists
    caster_mu: float = 0.15
    yaw_damping: float = 0.0020        # Nm per (rad/s)

    # --- sensors (front) ---------------------------------------------------
    sensor_long: float = 0.11          # m ahead of the rear axle
    sensor_half_span: float = 0.020    # m, each sensor is +/-20 mm from centre


@dataclass(frozen=True)
class TrackConfig:
    line_width: float = 0.036          # m
    sensor_radius: float = 0.008       # m, detection footprint radius
    hysteresis: float = 0.002          # m, extra distance before a lit sensor turns off
    sample_step: float = 0.004         # m, centreline resampling step


@dataclass
class ControllerConfig:
    """Gains exposed as live sliders in the UI."""
    base_speed: float = 0.36           # m/s, straight-line target wheel speed
    kp: float = 0.12                   # m/s of wheel-speed correction per error unit
    ki: float = 0.05                   # m/s per (error unit * second)
    kd: float = 0.010                  # m/s per (error unit / second)

    # Internal, not exposed in the UI.
    steer_limit: float = 0.38          # m/s, clamp on PID steering contribution
    integral_limit: float = 1.2        # clamp on |integral of error|
    error_filter_tau: float = 0.040    # s, smoothing of the discrete sensor error
    deriv_filter_tau: float = 0.025    # s, smoothing of the error derivative
    lost_timeout: float = 0.55         # s without any sensor before LINE LOST
    lost_speed_factor: float = 0.75    # throttle scale while searching for the line
    wheel_kp: float = 0.20             # throttle per (rad/s) of wheel-speed error
    wheel_ki: float = 1.50             # throttle per (rad/s * s)
    wheel_integral_limit: float = 3.0  # rad/s * s
    wheel_target_limit: float = 1.00   # m/s, limit for each wheel speed target
    wheel_reverse_limit: float = 0.30  # m/s, how fast a wheel may be driven backwards


STEP_DT = 1.0 / 240.0                  # physics / control step
