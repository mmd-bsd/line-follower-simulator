#pragma once

// Portable (no Arduino dependency) two-sensor line-following controller.
// This is a direct port of linefollower/controller.py for encoder-equipped
// robots (DriveMode::WheelSpeed), plus an open-loop mode for the common case
// where the two drive motors have no encoders (DriveMode::OpenLoop).
//
// Conventions copied from the simulator:
//   * error = 0 when both sensors are on the line, -1 when only the LEFT
//     sensor sees it, +1 when only the RIGHT sensor sees it.
//   * +1 means the line is to the robot's right: the left wheel speeds up and
//     the right wheel slows down.
//   * with no sensor on the line the last search direction is held; after
//     lost_timeout the controller latches line_lost and commands zero output.

#include <cstdint>

enum class DriveMode : uint8_t {
  OpenLoop = 0,    // PID output is PWM throttle directly
  WheelSpeed = 1   // PID output is wheel speed (m/s), inner PI per wheel
};

struct DriveConfig {
  DriveMode mode;

  // Outer PID gains and base command. Units:
  //   OpenLoop:   throttle (unitless, full scale 1.0)
  //   WheelSpeed: wheel linear speed (m/s)
  float base;
  float kp;
  float ki;
  float kd;
  float steer_limit;    // clamp on |steer|, same units as base
  float integral_limit; // clamp on |integral of error|, error*s

  float error_filter_tau;  // s
  float deriv_filter_tau;  // s
  float lost_timeout;      // s
  float lost_speed_factor; // base scale while searching

  float output_limit;      // clamp on motor throttle, normally 1.0

  // Wheel-speed mode only.
  float wheel_radius;          // m
  float wheel_target_limit;    // m/s (OpenLoop: upper clamp on throttle target)
  float wheel_reverse_limit;   // m/s (OpenLoop: lower clamp on throttle target)
  float wheel_kp;              // throttle per (rad/s)
  float wheel_ki;              // throttle per (rad/s * s)
  float wheel_integral_limit;  // rad/s * s

  DriveConfig();
};

struct DriveOutput {
  float throttle_left;   // -output_limit..output_limit
  float throttle_right;

  float steer;           // same units as base
  float target_left;     // wheel speed target (m/s) or throttle target (OpenLoop)
  float target_right;
};

class LineController {
 public:
  explicit LineController(const DriveConfig& cfg = DriveConfig());

  void reset();

  // sensor_left / sensor_right are the debounced digital sensor states
  // (true = sensor sees the line). dt is seconds since the last update.
  // wheel_speed_* are wheel angular speeds in rad/s (WheelSpeed mode only).
  DriveOutput update(bool sensor_left, bool sensor_right, float dt,
                     float wheel_speed_left = 0.0f,
                     float wheel_speed_right = 0.0f);

  bool line_lost() const { return line_lost_; }
  bool searching() const { return searching_; }
  bool sensor_left() const { return sensor_left_; }
  bool sensor_right() const { return sensor_right_; }
  float error() const { return error_; }
  float steer() const { return steer_; }
  float lost_time() const { return lost_time_; }
  float error_filtered() const { return error_filtered_; }
  const DriveConfig& config() const { return cfg_; }

 private:
  float wheel_pi(float target_linear, float wheel_speed, float& integral,
                 float dt) const;

  DriveConfig cfg_;

  bool sensor_left_;
  bool sensor_right_;
  float error_;
  float search_error_;
  float error_filtered_;
  float prev_error_filtered_;
  float deriv_filtered_;
  float integral_;
  float steer_;
  float lost_time_;
  bool line_lost_;
  bool searching_;

  float target_left_;
  float target_right_;
  float int_left_;
  float int_right_;
};
