#include "line_controller.h"

#include <cmath>

namespace {

float clampf(float value, float lo, float hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}

}  // namespace

DriveConfig::DriveConfig()
    : mode(DriveMode::OpenLoop),
      base(0.5f),
      kp(0.18f),
      ki(0.06f),
      kd(0.014f),
      steer_limit(0.55f),
      integral_limit(1.2f),
      error_filter_tau(0.040f),
      deriv_filter_tau(0.025f),
      lost_timeout(0.55f),
      lost_speed_factor(0.75f),
      output_limit(1.0f),
      wheel_radius(0.032f),
      wheel_target_limit(1.0f),
      wheel_reverse_limit(0.25f),
      wheel_kp(0.20f),
      wheel_ki(1.50f),
      wheel_integral_limit(3.0f) {}

LineController::LineController(const DriveConfig& cfg) : cfg_(cfg) {
  reset();
}

void LineController::reset() {
  sensor_left_ = false;
  sensor_right_ = false;
  error_ = 0.0f;
  search_error_ = 0.0f;
  error_filtered_ = 0.0f;
  prev_error_filtered_ = 0.0f;
  deriv_filtered_ = 0.0f;
  integral_ = 0.0f;
  steer_ = 0.0f;
  lost_time_ = 0.0f;
  line_lost_ = false;
  searching_ = false;
  target_left_ = 0.0f;
  target_right_ = 0.0f;
  int_left_ = 0.0f;
  int_right_ = 0.0f;
}

DriveOutput LineController::update(bool sensor_left, bool sensor_right,
                                   float dt,
                                   float wheel_speed_left,
                                   float wheel_speed_right) {
  sensor_left_ = sensor_left;
  sensor_right_ = sensor_right;

  const bool both = sensor_left_ && sensor_right_;
  const bool any_sensor = sensor_left_ || sensor_right_;

  if (both) {
    error_ = 0.0f;
  } else if (sensor_right_) {
    error_ = 1.0f;
    search_error_ = 1.0f;
  } else if (sensor_left_) {
    error_ = -1.0f;
    search_error_ = -1.0f;
  } else {
    // No sensor sees the line: keep turning the way we last saw it.
    error_ = search_error_;
  }

  if (any_sensor) {
    lost_time_ = 0.0f;
    searching_ = false;
  } else {
    searching_ = true;
    lost_time_ += dt;
    if (lost_time_ > cfg_.lost_timeout) {
      line_lost_ = true;
    }
  }

  // Smooth the discrete error so the derivative term is usable, then take
  // its derivative and low-pass filter that as well.
  float dt_safe = dt;
  if (dt_safe < 1e-5f) dt_safe = 1e-5f;
  const float a_e = dt_safe / (cfg_.error_filter_tau + dt_safe);
  error_filtered_ += (error_ - error_filtered_) * a_e;
  const float d_raw = (error_filtered_ - prev_error_filtered_) / dt_safe;
  prev_error_filtered_ = error_filtered_;
  const float a_d = dt_safe / (cfg_.deriv_filter_tau + dt_safe);
  deriv_filtered_ += (d_raw - deriv_filtered_) * a_d;

  // Integrate only while the line is actually visible (anti-windup).
  if (any_sensor && !line_lost_) {
    integral_ = clampf(integral_ + error_ * dt_safe, -cfg_.integral_limit,
                       cfg_.integral_limit);
  }

  DriveOutput out;
  if (line_lost_) {
    steer_ = 0.0f;
    target_left_ = 0.0f;
    target_right_ = 0.0f;
    out.throttle_left = 0.0f;
    out.throttle_right = 0.0f;
    out.steer = 0.0f;
    out.target_left = 0.0f;
    out.target_right = 0.0f;
    return out;
  }

  const float steer = cfg_.kp * error_ + cfg_.ki * integral_ +
                      cfg_.kd * deriv_filtered_;
  steer_ = clampf(steer, -cfg_.steer_limit, cfg_.steer_limit);

  float base = cfg_.base;
  if (searching_) base *= cfg_.lost_speed_factor;

  target_left_ = base + steer_;
  target_right_ = base - steer_;

  if (cfg_.mode == DriveMode::OpenLoop) {
    // Targets are already motor throttles in this mode.
    target_left_ = clampf(target_left_, -cfg_.wheel_reverse_limit,
                          cfg_.wheel_target_limit);
    target_right_ = clampf(target_right_, -cfg_.wheel_reverse_limit,
                           cfg_.wheel_target_limit);
    out.throttle_left = clampf(target_left_, -cfg_.output_limit, cfg_.output_limit);
    out.throttle_right =
        clampf(target_right_, -cfg_.output_limit, cfg_.output_limit);
  } else {
    // Targets are wheel linear speeds (m/s); the inner PI turns them into
    // throttles using the measured wheel speeds (rad/s).
    target_left_ = clampf(target_left_, -cfg_.wheel_reverse_limit,
                          cfg_.wheel_target_limit);
    target_right_ = clampf(target_right_, -cfg_.wheel_reverse_limit,
                           cfg_.wheel_target_limit);
    out.throttle_left =
        wheel_pi(target_left_, wheel_speed_left, int_left_, dt_safe);
    out.throttle_right =
        wheel_pi(target_right_, wheel_speed_right, int_right_, dt_safe);
  }

  out.steer = steer_;
  out.target_left = target_left_;
  out.target_right = target_right_;
  return out;
}

float LineController::wheel_pi(float target_linear, float wheel_speed,
                               float& integral, float dt) const {
  const float error = target_linear / cfg_.wheel_radius - wheel_speed;

  if (target_linear == 0.0f && std::fabs(wheel_speed) < 0.5f) {
    integral = 0.0f;
    return 0.0f;
  }

  integral = clampf(integral + error * dt, -cfg_.wheel_integral_limit,
                    cfg_.wheel_integral_limit);
  return clampf(cfg_.wheel_kp * error + cfg_.wheel_ki * integral,
                -cfg_.output_limit, cfg_.output_limit);
}
