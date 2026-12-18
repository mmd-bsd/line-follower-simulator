// Host-side tests for the portable ESP32 firmware logic (no Arduino needed).
// Build & run from firmware/ (one line, see firmware/README.md):
//   g++ -std=c++11 -Wall -Wextra -Iinclude host_test/test_logic.cpp src/ir_calibration.cpp src/line_controller.cpp -o host_test/test_logic
//   ./host_test/test_logic

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "ir_calibration.h"
#include "line_controller.h"

namespace {

int g_failures = 0;
int g_checks = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    ++g_checks;                                                            \
    if (!(cond)) {                                                         \
      ++g_failures;                                                        \
      std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
    }                                                                      \
  } while (0)

#define CHECK_NEAR(actual, expected, tol)                                  \
  do {                                                                     \
    ++g_checks;                                                            \
    const double _a = (actual);                                            \
    const double _e = (expected);                                          \
    if (std::fabs(_a - _e) > (tol)) {                                      \
      ++g_failures;                                                        \
      std::printf("  FAIL %s:%d: %s = %.6f, expected %.6f +/- %.6f\n",     \
                  __FILE__, __LINE__, #actual, _a, _e, (double)(tol));     \
    }                                                                      \
  } while (0)

const float kDt = 1.0f / 240.0f;

void fill_capture(uint16_t* out, size_t n, int base, int pattern) {
  for (size_t i = 0; i < n; ++i) {
    out[i] = static_cast<uint16_t>(base + pattern * static_cast<int>(i % 3) - pattern);
  }
}

void test_robust_stats() {
  std::printf("robust_stats\n");
  uint16_t samples[IR_CAL_MAX_SAMPLES];
  for (int i = 0; i < 63; ++i) {
    samples[i] = static_cast<uint16_t>(1000 + (i % 5) - 2);  // 998..1002
  }
  samples[63] = 4000;  // single spike outlier
  const SampleStats s = robust_stats(samples, 64);
  CHECK(s.count == 64);
  CHECK_NEAR(s.median, 1000.0, 1.0);
  CHECK(s.sigma >= 0.0f && s.sigma < 20.0f);
  CHECK_NEAR(s.min_value, 998.0, 0.001);
  CHECK_NEAR(s.max_value, 4000.0, 0.001);

  const SampleStats empty = robust_stats(nullptr, 0);
  CHECK(empty.count == 0);
  CHECK(empty.median == 0.0f);

  // Even count: median is the average of the two middle values.
  const uint16_t two[2] = {100, 200};
  CHECK_NEAR(robust_stats(two, 2).median, 150.0, 0.001);
}

CalibrationParams test_params() {
  return CalibrationParams::defaults();
}

void test_calibration_rising_polarity() {
  std::printf("calibration: rising polarity (line ADC > background ADC)\n");
  uint16_t bg_raw[64], line_raw[64];
  fill_capture(bg_raw, 64, 1000, 3);    // 997..1003
  fill_capture(line_raw, 64, 3000, 3);  // 2997..3003
  const SampleStats bg[2] = {robust_stats(bg_raw, 64), robust_stats(bg_raw, 64)};
  const SampleStats ln[2] = {robust_stats(line_raw, 64), robust_stats(line_raw, 64)};

  const CalibrationResult r = build_calibration(bg, ln, test_params());
  CHECK(r.ok);
  CHECK(r.error[0] == CalError::None && r.error[1] == CalError::None);
  CHECK(r.sensor[0].valid && r.sensor[1].valid);
  CHECK_NEAR(r.contrast[0], 2000.0, 1.0);
  CHECK_NEAR(r.sensor[0].background, 1000.0, 1.0);
  CHECK_NEAR(r.sensor[0].line, 3000.0, 1.0);
  CHECK(r.sensor[0].hysteresis >= 0.06f - 1e-6f);
  CHECK(r.sensor[0].hysteresis <= 0.20f + 1e-6f);

  const SensorCalibration& c = r.sensor[0];
  const float h = c.hysteresis;
  // Normalised level is 0 on background and 1 on line.
  CHECK_NEAR(c.level(1000.0f), 0.0, 1e-4);
  CHECK_NEAR(c.level(1500.0f), 0.25, 1e-4);
  CHECK_NEAR(c.level(3000.0f), 1.0, 1e-4);
  CHECK_NEAR(c.level(3400.0f), 1.2, 1e-4);

  const float raw_on = c.background + (0.5f + h) * 2000.0f;
  const float raw_off = c.background + (0.5f - h) * 2000.0f;
  CHECK_NEAR(c.on_threshold_raw(), raw_on, 1e-2);
  CHECK_NEAR(c.off_threshold_raw(), raw_off, 1e-2);

  // Schmitt trigger: just below the "on" level stays off...
  CHECK(!c.is_on(raw_on - 1.0f, false));
  CHECK(c.is_on(raw_on + 1.0f, false));
  // ...and once on, it stays on through the dead band until below "off".
  CHECK(c.is_on(raw_off + 1.0f, true));
  CHECK(!c.is_on(raw_off - 1.0f, true));
  CHECK(!c.is_on(1500.0f, true));   // level 0.25: release
  CHECK(c.is_on(2900.0f, false));   // level 0.95: acquire
}

void test_calibration_falling_polarity() {
  std::printf("calibration: falling polarity (line ADC < background ADC)\n");
  uint16_t bg_raw[64], line_raw[64];
  fill_capture(bg_raw, 64, 3000, 2);
  fill_capture(line_raw, 64, 1000, 2);
  const SampleStats bg[2] = {robust_stats(bg_raw, 64), robust_stats(bg_raw, 64)};
  const SampleStats ln[2] = {robust_stats(line_raw, 64), robust_stats(line_raw, 64)};

  const CalibrationResult r = build_calibration(bg, ln, test_params());
  CHECK(r.ok);
  const SensorCalibration& c = r.sensor[0];
  CHECK(r.contrast[0] < -1900.0f);
  CHECK_NEAR(c.level(3000.0f), 0.0, 1e-4);
  CHECK_NEAR(c.level(2000.0f), 0.5, 1e-4);
  CHECK_NEAR(c.level(1000.0f), 1.0, 1e-4);

  // On the line (raw 1000) must read on; background (raw 3000) must read off,
  // despite the reversed raw direction.
  CHECK(c.is_on(1000.0f, false));
  CHECK(!c.is_on(3000.0f, false));
  CHECK(!c.is_on(3000.0f, true));
  const float raw_on = c.background + (0.5f + c.hysteresis) * (-2000.0f);
  CHECK(raw_on < 2000.0f);  // switching threshold sits on the line side of mid
  CHECK(c.is_on(raw_on - 1.0f, false));
  CHECK(!c.is_on(raw_on + 1.0f, false));
}

void test_calibration_rejections() {
  std::printf("calibration: validation and rejection\n");
  SampleStats bg[2], ln[2];
  bg[0].median = 1000.0f; bg[0].sigma = 3.0f; bg[0].count = 64;
  bg[1] = bg[0];
  ln[0].median = 3000.0f; ln[0].sigma = 3.0f; ln[0].count = 64;
  ln[1] = ln[0];

  // Low contrast on sensor 2 -> whole calibration fails, sensors invalid.
  ln[1].median = 1100.0f;
  CalibrationResult r = build_calibration(bg, ln, test_params());
  CHECK(!r.ok);
  CHECK(r.error[0] == CalError::None);
  CHECK(r.error[1] == CalError::LowContrast);
  CHECK(!r.sensor[0].valid && !r.sensor[1].valid);
  CHECK_NEAR(r.contrast[1], 100.0, 1e-3);

  // Noisy capture: contrast 1000, combined sigma = sqrt(90^2 + 90^2) ~= 127,
  // 1000 < 8 * 127 -> TooNoisy.
  bg[0].median = 1000.0f; bg[0].sigma = 90.0f;
  ln[0].median = 2000.0f; ln[0].sigma = 90.0f;
  bg[1].median = 1000.0f; bg[1].sigma = 5.0f;
  ln[1].median = 3000.0f; ln[1].sigma = 5.0f;
  r = build_calibration(bg, ln, test_params());
  CHECK(!r.ok);
  CHECK(r.error[0] == CalError::TooNoisy);
  CHECK(r.error[1] == CalError::None);
  CHECK(!r.sensor[0].valid && !r.sensor[1].valid);

  // Empty capture.
  bg[0].count = 0;
  r = build_calibration(bg, ln, test_params());
  CHECK(!r.ok);
  CHECK(r.error[0] == CalError::BadSamples);

  // Hysteresis grows with noise but is clamped.
  bg[0].count = 64; bg[0].sigma = 20.0f; bg[0].median = 1000.0f;
  ln[0].count = 64; ln[0].sigma = 20.0f; ln[0].median = 2000.0f;
  r = build_calibration(bg, ln, test_params());
  CHECK(r.ok);
  // normalized noise = sqrt(20^2+20^2)/1000 = 0.02828; * 3 = 0.08485
  CHECK_NEAR(r.sensor[0].hysteresis, 3.0 * std::sqrt(800.0) / 1000.0, 1e-4);

  bg[0].sigma = 50.0f; ln[0].sigma = 50.0f;  // combined 70.7 -> *3 = 0.212 -> clamp 0.2
  r = build_calibration(bg, ln, test_params());
  CHECK(r.ok);
  CHECK_NEAR(r.sensor[0].hysteresis, 0.20, 1e-5);

  // Quiet sensors use the minimum hysteresis.
  bg[0].sigma = 1.0f; ln[0].sigma = 1.0f;
  r = build_calibration(bg, ln, test_params());
  CHECK(r.ok);
  CHECK_NEAR(r.sensor[0].hysteresis, 0.06, 1e-5);

  // Sanity checks for flash-loaded calibrations.
  SensorCalibration sane;
  sane.background = 1000.0f; sane.line = 3000.0f; sane.hysteresis = 0.1f;
  sane.valid = true;
  CHECK(sensor_calibration_is_sane(sane));
  CHECK(!sensor_calibration_is_sane(SensorCalibration()));
  sane.line = 1000.0f;
  CHECK(!sensor_calibration_is_sane(sane));
  sane.line = 3000.0f; sane.hysteresis = 0.5f;
  CHECK(!sensor_calibration_is_sane(sane));
  sane.hysteresis = 0.1f; sane.background = -1.0f;
  CHECK(!sensor_calibration_is_sane(sane));
}

DriveConfig open_loop_cfg() {
  DriveConfig c;
  c.mode = DriveMode::OpenLoop;
  c.base = 0.50f;
  c.kp = 0.18f;
  c.ki = 0.06f;
  c.kd = 0.014f;
  c.steer_limit = 0.55f;
  c.integral_limit = 1.2f;
  c.error_filter_tau = 0.040f;
  c.deriv_filter_tau = 0.025f;
  c.lost_timeout = 0.55f;
  c.lost_speed_factor = 0.75f;
  c.output_limit = 1.0f;
  c.wheel_target_limit = 1.0f;
  c.wheel_reverse_limit = 0.25f;
  return c;
}

DriveConfig wheel_cfg() {
  DriveConfig c;
  c.mode = DriveMode::WheelSpeed;
  c.base = 0.36f;
  c.kp = 0.12f;
  c.ki = 0.05f;
  c.kd = 0.010f;
  c.steer_limit = 0.38f;
  c.integral_limit = 1.2f;
  c.error_filter_tau = 0.040f;
  c.deriv_filter_tau = 0.025f;
  c.lost_timeout = 0.55f;
  c.lost_speed_factor = 0.75f;
  c.output_limit = 1.0f;
  c.wheel_radius = 0.032f;
  c.wheel_target_limit = 1.00f;
  c.wheel_reverse_limit = 0.30f;
  c.wheel_kp = 0.20f;
  c.wheel_ki = 1.50f;
  c.wheel_integral_limit = 3.0f;
  return c;
}

void test_controller_open_loop_signs() {
  std::printf("controller: open-loop decoding and steering signs\n");

  // Both sensors on the line: straight at base throttle, no steering.
  {
    LineController c(open_loop_cfg());
    DriveOutput out;
    for (int i = 0; i < 20; ++i) out = c.update(true, true, kDt);
    CHECK(c.error() == 0.0f);
    CHECK(!c.searching());
    CHECK(!c.line_lost());
    CHECK_NEAR(out.steer, 0.0, 1e-5);
    CHECK_NEAR(out.target_left, 0.50, 1e-4);
    CHECK_NEAR(out.target_right, 0.50, 1e-4);
    CHECK_NEAR(out.throttle_left, 0.50, 1e-4);
    CHECK_NEAR(out.throttle_right, 0.50, 1e-4);
  }

  // Right sensor only: error +1, line is to the right -> speed up left wheel
  // and slow down the right wheel.
  {
    LineController c(open_loop_cfg());
    DriveOutput out;
    for (int i = 0; i < 10; ++i) out = c.update(false, true, kDt);
    CHECK(c.error() == 1.0f);
    CHECK(out.steer > 0.0f);
    CHECK(out.target_left > out.target_right);
    CHECK(out.throttle_left > out.throttle_right);
    CHECK_NEAR(out.target_left, 0.50 + out.steer, 1e-5);
    CHECK_NEAR(out.target_right, 0.50 - out.steer, 1e-5);
  }

  // Left sensor only: error -1, line is to the left -> slow left, speed right.
  {
    LineController c(open_loop_cfg());
    DriveOutput out;
    for (int i = 0; i < 10; ++i) out = c.update(true, false, kDt);
    CHECK(c.error() == -1.0f);
    CHECK(out.steer < 0.0f);
    CHECK(out.target_left < out.target_right);
    CHECK(out.throttle_left < out.throttle_right);
  }

  // Losing the line holds the last search direction and slows the base.
  {
    LineController c(open_loop_cfg());
    DriveOutput out;
    for (int i = 0; i < 30; ++i) out = c.update(false, true, kDt);  // last seen right
    CHECK(out.steer > 0.0f);
    const float steer_seen = out.steer;
    out = c.update(false, false, kDt);
    CHECK(c.error() == 1.0f);  // memory of the last direction
    CHECK(c.searching());
    CHECK(out.steer > 0.0f);
    // Base is scaled by lost_speed_factor: left+right == 2*base*factor (before limits).
    CHECK_NEAR(out.target_left + out.target_right, 2.0f * 0.50f * 0.75f, 1e-4);
    CHECK(steer_seen > 0.0f);
  }
}

void test_controller_lost_latch() {
  std::printf("controller: search timeout and LINE LOST latch\n");
  LineController c(open_loop_cfg());
  int steps = 0;
  DriveOutput out;
  float time = 0.0f;
  while (!c.line_lost() && steps < 1000) {
    out = c.update(false, false, kDt);
    time += kDt;
    ++steps;
  }
  // Line is latched lost only after lost_timeout (0.55 s) with no sensor.
  CHECK(c.line_lost());
  CHECK(c.lost_time() > 0.55f);
  CHECK(c.lost_time() <= 0.55f + 2.0f * kDt);
  CHECK_NEAR(out.throttle_left, 0.0, 1e-6);
  CHECK_NEAR(out.throttle_right, 0.0, 1e-6);
  CHECK_NEAR(out.target_left, 0.0, 1e-6);
  CHECK_NEAR(out.target_right, 0.0, 1e-6);
  CHECK_NEAR(out.steer, 0.0, 1e-6);

  // Once lost, it stays latched even if a sensor sees the line again.
  out = c.update(true, true, kDt);
  CHECK(c.line_lost());
  CHECK_NEAR(out.throttle_left, 0.0, 1e-6);
  CHECK_NEAR(out.throttle_right, 0.0, 1e-6);

  // reset() clears the latch.
  c.reset();
  CHECK(!c.line_lost());
  CHECK(c.lost_time() == 0.0f);
  out = c.update(true, true, kDt);
  CHECK(out.throttle_left > 0.0f && out.throttle_right > 0.0f);
}

void test_controller_search_recovery() {
  std::printf("controller: search timer resets when the line is reacquired\n");
  LineController c(open_loop_cfg());
  for (int i = 0; i < 60; ++i) c.update(false, false, kDt);  // 0.25 s lost
  CHECK(c.searching());
  CHECK(!c.line_lost());
  CHECK(c.lost_time() > 0.24f);

  DriveOutput out = c.update(true, true, kDt);
  CHECK(!c.searching());
  CHECK(c.lost_time() == 0.0f);
  CHECK(!c.line_lost());
  CHECK(out.throttle_left > 0.0f);
}

void test_controller_limits() {
  std::printf("controller: output and target limits (open loop)\n");
  DriveConfig cfg = open_loop_cfg();
  cfg.base = 0.90f;
  cfg.kp = 5.0f;
  cfg.steer_limit = 5.0f;
  cfg.integral_limit = 100.0f;
  cfg.wheel_target_limit = 1.0f;
  cfg.wheel_reverse_limit = 0.25f;
  LineController c(cfg);
  DriveOutput out;
  for (int i = 0; i < 200; ++i) out = c.update(false, true, kDt);
  CHECK(out.steer <= cfg.steer_limit + 1e-5f);
  CHECK(out.throttle_left <= 1.0f + 1e-6f);
  CHECK(out.throttle_left >= -0.25f - 1e-6f);
  CHECK(out.throttle_right >= -0.25f - 1e-6f);
  CHECK_NEAR(out.throttle_right, -0.25, 1e-5);  // limited by reverse limit

  for (int i = 0; i < 200; ++i) out = c.update(true, false, kDt);
  CHECK(out.throttle_left >= -0.25f - 1e-6f);
  CHECK(out.throttle_right <= 1.0f + 1e-6f);
  CHECK_NEAR(out.throttle_left, -0.25, 1e-5);
}

void test_controller_wheel_speed_mode() {
  std::printf("controller: wheel-speed mode (encoders) inner PI\n");
  const float radius = 0.032f;

  // Straight at target speed with matching wheel speeds: no correction.
  {
    LineController c(wheel_cfg());
    const float target_omega = 0.36f / radius;
    const DriveOutput out =
        c.update(true, true, kDt, target_omega, target_omega);
    CHECK_NEAR(out.target_left, 0.36, 1e-5);
    CHECK_NEAR(out.target_right, 0.36, 1e-5);
    CHECK_NEAR(out.throttle_left, 0.0, 1e-5);
    CHECK_NEAR(out.throttle_right, 0.0, 1e-5);
  }

  // Wheels stationary: PI output saturates toward full throttle.
  {
    LineController c(wheel_cfg());
    DriveOutput out;
    for (int i = 0; i < 5; ++i) out = c.update(true, true, kDt, 0.0f, 0.0f);
    CHECK(out.throttle_left > 0.9f);
    CHECK(out.throttle_right > 0.9f);
    CHECK(out.throttle_left <= 1.0f && out.throttle_right <= 1.0f);
  }

  // Right sensor only: left wheel target is higher than right wheel target.
  {
    LineController c(wheel_cfg());
    DriveOutput out;
    for (int i = 0; i < 10; ++i) out = c.update(false, true, kDt, 0.0f, 0.0f);
    CHECK(out.target_left > out.target_right);
    CHECK_NEAR(out.target_left, 0.36 + out.steer, 1e-5);
    CHECK_NEAR(out.target_right, 0.36 - out.steer, 1e-5);
    CHECK(out.throttle_left >= out.throttle_right);
    CHECK(out.throttle_left <= 1.0f && out.throttle_right >= -1.0f);
  }

  // Target zero with a spinning wheel commands negative (braking) throttle.
  {
    DriveConfig cfg = wheel_cfg();
    cfg.base = 0.0f;
    cfg.kp = 0.0f;
    cfg.ki = 0.0f;
    cfg.kd = 0.0f;
    LineController c(cfg);
    DriveOutput out = c.update(true, true, kDt, 10.0f, 10.0f);
    CHECK(out.target_left == 0.0f && out.target_right == 0.0f);
    CHECK(out.throttle_left < 0.0f && out.throttle_right < 0.0f);
    // Zero target and nearly stopped wheels: zero throttle (matches simulator).
    out = c.update(true, true, kDt, 0.0f, 0.0f);
    CHECK_NEAR(out.throttle_left, 0.0, 1e-6);
    CHECK_NEAR(out.throttle_right, 0.0, 1e-6);
  }
}

}  // namespace

int main() {
  test_robust_stats();
  test_calibration_rising_polarity();
  test_calibration_falling_polarity();
  test_calibration_rejections();
  test_controller_open_loop_signs();
  test_controller_lost_latch();
  test_controller_search_recovery();
  test_controller_limits();
  test_controller_wheel_speed_mode();

  std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
