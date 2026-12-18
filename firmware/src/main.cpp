// ESP32 firmware for the 2-sensor line follower.
//   * two analog IR sensors sampled with the ESP32 ADC
//   * guided IR calibration (background, then each sensor over the line)
//     saved in NVS flash
//   * line-following controller ported from linefollower/controller.py
//   * TB6612FNG motor driver, optional quadrature encoders
//   * serial command console + CSV telemetry stream + BOOT button control
//
// Build/flash with PlatformIO (see firmware/platformio.ini and README.md).

#include <Arduino.h>
#include <Preferences.h>

#include <ctype.h>
#include <cmath>
#include <cstring>

#include "config.h"
#include "ir_calibration.h"
#include "line_controller.h"

#if (IR_CAL_SAMPLES < 4) || (IR_CAL_SAMPLES > IR_CAL_MAX_SAMPLES)
#error "IR_CAL_SAMPLES must be between 4 and IR_CAL_MAX_SAMPLES (64)"
#endif
#if (IR_OVERSAMPLE < 1)
#error "IR_OVERSAMPLE must be at least 1"
#endif

// ---------------------------------------------------------------------------
//  Globals and small helpers
// ---------------------------------------------------------------------------

namespace {

const uint32_t kPwmMaxDuty = (1UL << MOTOR_PWM_BITS) - 1UL;
const uint32_t kControlPeriodUs = 1000000UL / CONTROL_RATE_HZ;

enum class Mode : uint8_t {
  Idle = 0,
  Running,
  Lost,
  CalBackground,
  CalLine1,
  CalLine2
};

const char* mode_name(Mode mode) {
  switch (mode) {
    case Mode::Idle: return "IDLE";
    case Mode::Running: return "RUN";
    case Mode::Lost: return "LOST";
    case Mode::CalBackground: return "CAL_BG";
    case Mode::CalLine1: return "CAL_L1";
    case Mode::CalLine2: return "CAL_L2";
  }
  return "?";
}

bool is_calibrating(Mode mode) {
  return mode == Mode::CalBackground || mode == Mode::CalLine1 ||
         mode == Mode::CalLine2;
}

float clampf_local(float value, float lo, float hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}

DriveConfig build_drive_config() {
  DriveConfig c;
  c.integral_limit = INTEGRAL_LIMIT;
  c.error_filter_tau = ERROR_FILTER_TAU;
  c.deriv_filter_tau = DERIV_FILTER_TAU;
  c.lost_timeout = LOST_TIMEOUT_S;
  c.lost_speed_factor = LOST_SPEED_FACTOR;
  c.output_limit = OUTPUT_LIMIT;
#if USE_ENCODERS
  c.mode = DriveMode::WheelSpeed;
  c.base = BASE_SPEED_MPS;
  c.kp = KP_MPS;
  c.ki = KI_MPS;
  c.kd = KD_MPS;
  c.steer_limit = STEER_LIMIT_MPS;
  c.wheel_radius = WHEEL_RADIUS_M;
  c.wheel_target_limit = WHEEL_TARGET_LIMIT_MPS;
  c.wheel_reverse_limit = WHEEL_REVERSE_LIMIT_MPS;
  c.wheel_kp = WHEEL_KP;
  c.wheel_ki = WHEEL_KI;
  c.wheel_integral_limit = WHEEL_INTEGRAL_LIMIT;
#else
  c.mode = DriveMode::OpenLoop;
  c.base = BASE_THROTTLE;
  c.kp = KP_THROTTLE;
  c.ki = KI_THROTTLE;
  c.kd = KD_THROTTLE;
  c.steer_limit = STEER_LIMIT_THROTTLE;
  c.wheel_target_limit = OUTPUT_LIMIT;        // upper clamp on a throttle target
  c.wheel_reverse_limit = REVERSE_LIMIT_THROTTLE;  // lower clamp on a throttle target
#endif
  return c;
}

DriveConfig g_drive = build_drive_config();
LineController g_controller(g_drive);
Preferences g_prefs;

SensorCalibration g_cal[2];      // indexed by physical ADC channel: 0 = PIN_IR_LEFT, 1 = PIN_IR_RIGHT
SampleStats g_cal_bg[2];         // background capture kept while calibrating
SampleStats g_cal_line[2];       // line capture per physical sensor (may be at different times)

Mode g_mode = Mode::Idle;

uint16_t g_raw[2] = {0, 0};
float g_level[2] = {0.0f, 0.0f};
bool g_channel_on[2] = {false, false};
DriveOutput g_out = DriveOutput();

uint32_t g_last_control_us = 0;
uint32_t g_last_stream_ms = 0;
bool g_stream_on = false;

CalibrationParams calibration_params() {
  CalibrationParams p;
  p.min_contrast_counts = IR_MIN_CONTRAST_COUNTS;
  p.noise_sigma_margin = IR_NOISE_SIGMA_MARGIN;
  p.hyst_sigma_factor = IR_HYST_SIGMA_FACTOR;
  p.min_hyst_norm = IR_MIN_HYST_NORM;
  p.max_hyst_norm = IR_MAX_HYST_NORM;
  return p;
}

bool calibrated() {
  return g_cal[0].valid && g_cal[1].valid;
}

// ---------------------------------------------------------------------------
//  Motor driver (TB6612FNG style: PWM + 2 direction pins per channel + STBY)
// ---------------------------------------------------------------------------

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
void pwm_init(uint8_t pin, uint8_t /*channel*/, uint32_t freq, uint8_t bits) {
  ledcAttach(pin, freq, bits);
}
void pwm_write(uint8_t pin, uint8_t /*channel*/, uint32_t duty) {
  ledcWrite(pin, duty);
}
#else
void pwm_init(uint8_t pin, uint8_t channel, uint32_t freq, uint8_t bits) {
  ledcSetup(channel, freq, bits);
  ledcAttachPin(pin, channel);
}
void pwm_write(uint8_t /*pin*/, uint8_t channel, uint32_t duty) {
  ledcWrite(channel, duty);
}
#endif

class MotorDriver {
 public:
  void begin() {
    pinMode(PIN_MOTOR_AIN1, OUTPUT);
    pinMode(PIN_MOTOR_AIN2, OUTPUT);
    pinMode(PIN_MOTOR_BIN1, OUTPUT);
    pinMode(PIN_MOTOR_BIN2, OUTPUT);
    pinMode(PIN_MOTOR_STBY, OUTPUT);
    digitalWrite(PIN_MOTOR_STBY, LOW);
    digitalWrite(PIN_MOTOR_AIN1, LOW);
    digitalWrite(PIN_MOTOR_AIN2, LOW);
    digitalWrite(PIN_MOTOR_BIN1, LOW);
    digitalWrite(PIN_MOTOR_BIN2, LOW);
    pwm_init(PIN_MOTOR_PWMA, MOTOR_PWM_CHANNEL_A, MOTOR_PWM_FREQ_HZ,
             MOTOR_PWM_BITS);
    pwm_init(PIN_MOTOR_PWMB, MOTOR_PWM_CHANNEL_B, MOTOR_PWM_FREQ_HZ,
             MOTOR_PWM_BITS);
    coast();
  }

  // throttle in [-1, 1]; 0 on one side actively brakes that wheel, which lets
  // the robot pivot around it like the simulated wheel-speed loop does.
  void set(float left, float right) {
    digitalWrite(PIN_MOTOR_STBY, HIGH);
    drive_channel(left, PIN_MOTOR_PWMA, PIN_MOTOR_AIN1, PIN_MOTOR_AIN2,
                  MOTOR_LEFT_INVERT, MOTOR_PWM_CHANNEL_A);
    drive_channel(right, PIN_MOTOR_PWMB, PIN_MOTOR_BIN1, PIN_MOTOR_BIN2,
                  MOTOR_RIGHT_INVERT, MOTOR_PWM_CHANNEL_B);
  }

  // Short-brake both wheels (IN1 = IN2 = HIGH) and keep the driver enabled.
  void brake() {
    digitalWrite(PIN_MOTOR_STBY, HIGH);
    digitalWrite(PIN_MOTOR_AIN1, HIGH);
    digitalWrite(PIN_MOTOR_AIN2, HIGH);
    digitalWrite(PIN_MOTOR_BIN1, HIGH);
    digitalWrite(PIN_MOTOR_BIN2, HIGH);
    pwm_write(PIN_MOTOR_PWMA, MOTOR_PWM_CHANNEL_A, kPwmMaxDuty);
    pwm_write(PIN_MOTOR_PWMB, MOTOR_PWM_CHANNEL_B, kPwmMaxDuty);
  }

  // High-impedance stop + driver disabled.
  void coast() {
    digitalWrite(PIN_MOTOR_AIN1, LOW);
    digitalWrite(PIN_MOTOR_AIN2, LOW);
    digitalWrite(PIN_MOTOR_BIN1, LOW);
    digitalWrite(PIN_MOTOR_BIN2, LOW);
    pwm_write(PIN_MOTOR_PWMA, MOTOR_PWM_CHANNEL_A, 0);
    pwm_write(PIN_MOTOR_PWMB, MOTOR_PWM_CHANNEL_B, 0);
    digitalWrite(PIN_MOTOR_STBY, LOW);
  }

 private:
  void drive_channel(float throttle, uint8_t pwm_pin, uint8_t in1, uint8_t in2,
                     int invert, uint8_t channel) {
    const float t = clampf_local(throttle, -1.0f, 1.0f);
    const float mag = std::fabs(t);

    if (mag < 1e-3f) {
      // Active short brake holds the wheel instead of letting it coast.
      digitalWrite(in1, HIGH);
      digitalWrite(in2, HIGH);
      pwm_write(pwm_pin, channel, kPwmMaxDuty);
      return;
    }

    const bool forward = (t > 0.0f) ^ (invert != 0);
    digitalWrite(in1, forward ? HIGH : LOW);
    digitalWrite(in2, forward ? LOW : HIGH);

    // Map usable throttle (0..1) onto PWM above the motor's stall region.
    float pwm_mag = mag;
    if (MOTOR_DEADZONE > 0.0f) {
      pwm_mag = MOTOR_DEADZONE + mag * (1.0f - MOTOR_DEADZONE);
    }
    pwm_mag = clampf_local(pwm_mag, 0.0f, 1.0f);
    const uint32_t duty = static_cast<uint32_t>(pwm_mag * kPwmMaxDuty + 0.5f);
    pwm_write(pwm_pin, channel, duty);
  }
};

MotorDriver g_motors;

// ---------------------------------------------------------------------------
//  Optional wheel encoders
// ---------------------------------------------------------------------------

#if USE_ENCODERS
volatile int32_t g_enc_left_count = 0;
volatile int32_t g_enc_right_count = 0;
int32_t g_enc_prev_left = 0;
int32_t g_enc_prev_right = 0;
float g_wheel_speed_left = 0.0f;   // rad/s, filtered
float g_wheel_speed_right = 0.0f;

// Quadrature x4 decoding: after any edge, A == B means one direction and
// A != B the other (sign is corrected by ENCODER_*_SIGN below).
void IRAM_ATTR isr_encoder_left() {
  const int a = digitalRead(PIN_ENC_LEFT_A);
  const int b = digitalRead(PIN_ENC_LEFT_B);
  g_enc_left_count += (a == b) ? 1 : -1;
}

void IRAM_ATTR isr_encoder_right() {
  const int a = digitalRead(PIN_ENC_RIGHT_A);
  const int b = digitalRead(PIN_ENC_RIGHT_B);
  g_enc_right_count += (a == b) ? 1 : -1;
}

void encoders_begin() {
  pinMode(PIN_ENC_LEFT_A, INPUT_PULLUP);
  pinMode(PIN_ENC_LEFT_B, INPUT_PULLUP);
  pinMode(PIN_ENC_RIGHT_A, INPUT_PULLUP);
  pinMode(PIN_ENC_RIGHT_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT_A), isr_encoder_left, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT_B), isr_encoder_left, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT_A), isr_encoder_right, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT_B), isr_encoder_right, CHANGE);
}

void encoders_reset() {
  noInterrupts();
  g_enc_prev_left = g_enc_left_count;
  g_enc_prev_right = g_enc_right_count;
  interrupts();
  g_wheel_speed_left = 0.0f;
  g_wheel_speed_right = 0.0f;
}

void encoders_update(float dt) {
  if (dt < 1e-5f) return;
  int32_t count_left, count_right;
  noInterrupts();
  count_left = g_enc_left_count;
  count_right = g_enc_right_count;
  interrupts();

  const int32_t delta_left = count_left - g_enc_prev_left;
  const int32_t delta_right = count_right - g_enc_prev_right;
  g_enc_prev_left = count_left;
  g_enc_prev_right = count_right;

  const float kTwoPi = 6.28318530718f;
  const float raw_left =
      (static_cast<float>(delta_left) * ENCODER_LEFT_SIGN /
       ENCODER_COUNTS_PER_WHEEL_REV) * kTwoPi / dt;
  const float raw_right =
      (static_cast<float>(delta_right) * ENCODER_RIGHT_SIGN /
       ENCODER_COUNTS_PER_WHEEL_REV) * kTwoPi / dt;

  const float a = clampf_local(ENCODER_SPEED_FILTER, 0.01f, 1.0f);
  g_wheel_speed_left += (raw_left - g_wheel_speed_left) * a;
  g_wheel_speed_right += (raw_right - g_wheel_speed_right) * a;
}
#endif  // USE_ENCODERS

// ---------------------------------------------------------------------------
//  Calibration persistence (NVS flash)
// ---------------------------------------------------------------------------

const uint32_t kCalMagic = 0x4C464341UL;  // "LFCA"
const uint16_t kCalVersion = 1;

struct __attribute__((packed)) StoredCalibration {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;
  float background[2];
  float line[2];
  float hysteresis[2];
  uint32_t checksum;
};

uint32_t fnv1a(const uint8_t* data, size_t len) {
  uint32_t hash = 2166136261UL;
  for (size_t i = 0; i < len; ++i) {
    hash ^= data[i];
    hash *= 16777619UL;
  }
  return hash;
}

bool save_calibration() {
  StoredCalibration rec;
  std::memset(&rec, 0, sizeof(rec));
  rec.magic = kCalMagic;
  rec.version = kCalVersion;
  for (int i = 0; i < 2; ++i) {
    rec.background[i] = g_cal[i].background;
    rec.line[i] = g_cal[i].line;
    rec.hysteresis[i] = g_cal[i].hysteresis;
  }
  rec.checksum = fnv1a(reinterpret_cast<const uint8_t*>(&rec),
                       sizeof(rec) - sizeof(rec.checksum));

  if (!g_prefs.begin("linefollower", false)) return false;
  const size_t written = g_prefs.putBytes("cal", &rec, sizeof(rec));
  g_prefs.end();
  return written == sizeof(rec);
}

bool load_calibration() {
  g_cal[0] = SensorCalibration();
  g_cal[1] = SensorCalibration();
  if (!g_prefs.begin("linefollower", true)) return false;

  StoredCalibration rec;
  const size_t stored_len = g_prefs.getBytesLength("cal");
  bool ok = stored_len == sizeof(rec);
  size_t got = 0;
  if (ok) {
    got = g_prefs.getBytes("cal", &rec, sizeof(rec));
    ok = got == sizeof(rec);
  }
  g_prefs.end();
  if (!ok) return false;

  if (rec.magic != kCalMagic || rec.version != kCalVersion) return false;
  const uint32_t expected = fnv1a(reinterpret_cast<const uint8_t*>(&rec),
                                  sizeof(rec) - sizeof(rec.checksum));
  if (rec.checksum != expected) return false;

  SensorCalibration loaded[2];
  for (int i = 0; i < 2; ++i) {
    loaded[i].background = rec.background[i];
    loaded[i].line = rec.line[i];
    loaded[i].hysteresis = rec.hysteresis[i];
    loaded[i].valid = true;
    if (!sensor_calibration_is_sane(loaded[i])) return false;
  }
  g_cal[0] = loaded[0];
  g_cal[1] = loaded[1];
  return true;
}

void print_calibration_summary() {
  const uint8_t pins[2] = {PIN_IR_LEFT, PIN_IR_RIGHT};
  for (int i = 0; i < 2; ++i) {
    if (!g_cal[i].valid) {
      Serial.printf("  IR%d (GPIO%u): not calibrated\n", i + 1, pins[i]);
      continue;
    }
    Serial.printf(
        "  IR%d (GPIO%u): bg=%.1f line=%.1f contrast=%+.1f hysteresis=+-%.3f "
        "(on>=%.3f/off<%.3f)\n",
        i + 1, pins[i], g_cal[i].background, g_cal[i].line,
        g_cal[i].line - g_cal[i].background, g_cal[i].hysteresis,
        0.5f + g_cal[i].hysteresis, 0.5f - g_cal[i].hysteresis);
  }
}

// ---------------------------------------------------------------------------
//  IR sensor sampling
// ---------------------------------------------------------------------------

uint16_t read_adc_average(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < IR_OVERSAMPLE; ++i) {
    sum += static_cast<uint16_t>(analogRead(pin));
  }
  return static_cast<uint16_t>(sum / IR_OVERSAMPLE);
}

void refresh_sensors_for_display() {
  g_raw[0] = read_adc_average(PIN_IR_LEFT);
  g_raw[1] = read_adc_average(PIN_IR_RIGHT);
  g_level[0] = g_cal[0].level(g_raw[0]);
  g_level[1] = g_cal[1].level(g_raw[1]);
  g_channel_on[0] = g_cal[0].is_on(g_raw[0], g_channel_on[0]);
  g_channel_on[1] = g_cal[1].is_on(g_raw[1], g_channel_on[1]);
}

// ---------------------------------------------------------------------------
//  Run state / control step
// ---------------------------------------------------------------------------

void stop_run(Mode next_mode, const char* reason) {
  g_motors.brake();
  g_out = DriveOutput();
  g_mode = next_mode;
  Serial.printf("[%s] %s\n", mode_name(next_mode), reason);
}

void start_run() {
  if (!calibrated()) {
    Serial.println(
        "Not calibrated yet. Send 'cal' (or press the BOOT button while idle) "
        "and follow the prompts.");
    return;
  }
  if (is_calibrating(g_mode)) {
    Serial.println("Calibration is in progress. Send 'ok' or 'cancel' first.");
    return;
  }
  g_controller.reset();
  g_channel_on[0] = false;
  g_channel_on[1] = false;
  g_out = DriveOutput();
  g_motors.brake();
  g_mode = Mode::Running;
  g_last_control_us = micros();
#if USE_ENCODERS
  encoders_reset();
#endif
  Serial.println("[RUN] Started. Send 'stop' or press BOOT to stop.");
}

void control_step(float dt) {
  g_raw[0] = read_adc_average(PIN_IR_LEFT);
  g_raw[1] = read_adc_average(PIN_IR_RIGHT);
  g_level[0] = g_cal[0].level(g_raw[0]);
  g_level[1] = g_cal[1].level(g_raw[1]);

  // Schmitt-trigger decisions, one state bit per physical sensor.
  g_channel_on[0] = g_cal[0].is_on(g_raw[0], g_channel_on[0]);
  g_channel_on[1] = g_cal[1].is_on(g_raw[1], g_channel_on[1]);

#if IR_SWAP_SIDES
  const bool left_on = g_channel_on[1];
  const bool right_on = g_channel_on[0];
#else
  const bool left_on = g_channel_on[0];
  const bool right_on = g_channel_on[1];
#endif

#if USE_ENCODERS
  encoders_update(dt);
  g_out = g_controller.update(left_on, right_on, dt, g_wheel_speed_left,
                              g_wheel_speed_right);
#else
  g_out = g_controller.update(left_on, right_on, dt, 0.0f, 0.0f);
#endif

  g_motors.set(g_out.throttle_left, g_out.throttle_right);

  if (g_controller.line_lost()) {
    stop_run(Mode::Lost,
             "LINE LOST - neither sensor saw the line before the timeout. "
             "Send 'run' or press BOOT to clear, then run again.");
  }
}

void run_control_step_if_due() {
  const uint32_t now = micros();
  const uint32_t elapsed = now - g_last_control_us;
  if (elapsed < kControlPeriodUs) return;
  g_last_control_us = now;
  float dt = static_cast<float>(elapsed) * 1e-6f;
  // A long stall (e.g. serial blocking) must not produce a huge dt spike.
  dt = clampf_local(dt, 0.0005f, 0.05f);
  control_step(dt);
}

// ---------------------------------------------------------------------------
//  Calibration state machine
// ---------------------------------------------------------------------------

void print_sample_stats(int sensor_index, uint8_t pin, const char* label,
                        const SampleStats& s) {
  Serial.printf("  IR%d (GPIO%u) %s: median=%.1f sigma=%.1f range=[%.0f..%.0f]\n",
                sensor_index + 1, pin, label, s.median, s.sigma, s.min_value,
                s.max_value);
}

void begin_calibration() {
  if (g_mode == Mode::Running) {
    // Calibration always starts from a stopped robot.
    g_motors.brake();
    g_out = DriveOutput();
  }
  g_mode = Mode::CalBackground;
  g_channel_on[0] = false;
  g_channel_on[1] = false;
  Serial.println();
  Serial.println("=== IR calibration: step 1/3 (BACKGROUND) ===");
  Serial.println(
      "Place BOTH sensors over the BACKGROUND (floor, away from the line), "
      "keep the robot still, then press BOOT or send 'ok'.");
  Serial.println("Send 'cancel' to abort. Previous calibration is kept until a new one succeeds.");
}

void capture_calibration_point() {
  // Let the robot/lighting settle, then capture both sensors together.
  delay(IR_CAL_SETTLE_MS);
  uint16_t samples[2][IR_CAL_SAMPLES];
  for (int i = 0; i < IR_CAL_SAMPLES; ++i) {
    samples[0][i] = static_cast<uint16_t>(analogRead(PIN_IR_LEFT));
    samples[1][i] = static_cast<uint16_t>(analogRead(PIN_IR_RIGHT));
    delayMicroseconds(IR_CAL_SAMPLE_SPACING_US);
  }
  SampleStats stats[2];
  stats[0] = robust_stats(samples[0], IR_CAL_SAMPLES);
  stats[1] = robust_stats(samples[1], IR_CAL_SAMPLES);

  if (g_mode == Mode::CalBackground) {
    g_cal_bg[0] = stats[0];
    g_cal_bg[1] = stats[1];
    g_mode = Mode::CalLine1;
    Serial.println("Background captured.");
    print_sample_stats(0, PIN_IR_LEFT, "background", stats[0]);
    print_sample_stats(1, PIN_IR_RIGHT, "background", stats[1]);
    Serial.println("=== IR calibration: step 2/3 (LINE, sensor IR1) ===");
    Serial.printf(
        "Place ONLY IR1 (GPIO%d) on the LINE (tape). The position of IR2 does "
        "not matter. Keep the robot still, then press BOOT or send 'ok'.\n",
        PIN_IR_LEFT);
    return;
  }

  if (g_mode == Mode::CalLine1) {
    // Each sensor is captured over the line separately, so this works even
    // when the sensors are spaced wider than the tape.
    g_cal_line[0] = stats[0];
    g_mode = Mode::CalLine2;
    Serial.println("IR1 line captured.");
    print_sample_stats(0, PIN_IR_LEFT, "line", g_cal_line[0]);
    Serial.println("=== IR calibration: step 3/3 (LINE, sensor IR2) ===");
    Serial.printf(
        "Place ONLY IR2 (GPIO%d) on the LINE (tape). The position of IR1 does "
        "not matter. Keep the robot still, then press BOOT or send 'ok'.\n",
        PIN_IR_RIGHT);
    return;
  }

  if (g_mode != Mode::CalLine2) return;

  g_cal_line[1] = stats[1];
  Serial.println("IR2 line captured.");
  print_sample_stats(1, PIN_IR_RIGHT, "line", g_cal_line[1]);

  const CalibrationResult result =
      build_calibration(g_cal_bg, g_cal_line, calibration_params());

  if (!result.ok) {
    Serial.println("Calibration FAILED - previous calibration was not changed.");
    bool any_error = false;
    for (int i = 0; i < 2; ++i) {
      if (result.error[i] == CalError::None) continue;
      any_error = true;
      Serial.printf("  IR%d: %s (contrast=%+.1f counts, noise sigma=%.1f, "
                    "requirements: >= %.0f counts and >= %.1f x noise)\n",
                    i + 1, cal_error_text(result.error[i]), result.contrast[i],
                    result.noise_sigma[i], IR_MIN_CONTRAST_COUNTS,
                    IR_NOISE_SIGMA_MARGIN);
    }
    if (!any_error) Serial.println("  Capture was invalid.");
    Serial.println(
        "Check sensor height (~5-15 mm above the surface), the tape/floor "
        "contrast, that each sensor has an ANALOG output pin, and that the "
        "robot was held still.");
    Serial.println(
        "Send 'ok' to resample IR2 on the LINE, 'cal' to restart from "
        "BACKGROUND, or 'cancel'.");
    return;
  }

  g_cal[0] = result.sensor[0];
  g_cal[1] = result.sensor[1];
  const bool saved = save_calibration();
  g_mode = Mode::Idle;

  Serial.println("Calibration OK.");
  for (int i = 0; i < 2; ++i) {
    Serial.printf(
        "  IR%d: background=%.1f line=%.1f contrast=%+.1f sigma=%.1f "
        "hysteresis=+-%.3f -> switch ON at level >= %.2f (raw %.1f), "
        "OFF at level < %.2f (raw %.1f)\n",
        i + 1, g_cal[i].background, g_cal[i].line, result.contrast[i],
        result.noise_sigma[i], g_cal[i].hysteresis,
        0.5f + g_cal[i].hysteresis, g_cal[i].on_threshold_raw(),
        0.5f - g_cal[i].hysteresis, g_cal[i].off_threshold_raw());
  }
  if (saved) {
    Serial.println("Saved to flash (NVS). It will be reused after reset.");
  } else {
    Serial.println(
        "WARNING: calibration is active now but could NOT be saved to flash.");
  }
  Serial.println("Press BOOT or send 'run' to start following the line.");
}

void cancel_calibration() {
  if (!is_calibrating(g_mode)) {
    Serial.println("Not calibrating.");
    return;
  }
  g_mode = Mode::Idle;
  Serial.println("Calibration cancelled. Previous calibration (if any) is unchanged.");
}

// ---------------------------------------------------------------------------
//  Serial console + telemetry stream
// ---------------------------------------------------------------------------

void print_help() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  run | start      Start line following (needs a valid calibration)");
  Serial.println("  stop             Brake and stop the motors");
  Serial.println("  cal              Start guided IR calibration (background + line)");
  Serial.println("  ok               Confirm the current calibration placement");
  Serial.println("  cancel           Abort calibration");
  Serial.println("  status           Show mode, calibration and drive configuration");
  Serial.println("  stream on|off    Toggle CSV telemetry (also: stream = toggle)");
  Serial.println("  help             Show this list");
  Serial.println("BOOT button: calibrate (when uncalibrated) / confirm calibration /");
  Serial.println("             start / stop. LED: heartbeat=idle, solid=run,");
  Serial.println("             fast blink=LOST, faster=cal background, slower=cal line.");
  Serial.println();
}

void print_status() {
  Serial.println();
  Serial.printf("Mode: %s\n", mode_name(g_mode));
#if USE_ENCODERS
  Serial.println("Drive: encoder closed-loop (outer PID m/s + inner wheel PI)");
#else
  Serial.println("Drive: open-loop (PID output is PWM throttle)");
#endif
  Serial.printf("IR pins: GPIO%d (IR1) and GPIO%d (IR2), sides swapped: %s\n",
                PIN_IR_LEFT, PIN_IR_RIGHT, IR_SWAP_SIDES ? "yes" : "no");
  Serial.printf("Calibration: %s\n", calibrated() ? "valid" : "missing");
  print_calibration_summary();
  Serial.printf("Stream: %s\n", g_stream_on ? "on" : "off");
  Serial.println();
}

void print_stream_header() {
  Serial.println(
      "ms,state,rawL,rawR,lvlL,lvlR,onL,onR,error,steer,tgtL,tgtR,outL,outR,"
      "wL_rad_s,wR_rad_s,searching");
}

void print_stream_line() {
  // OnL/OnR are the logical left/right sensors after IR_SWAP_SIDES.
#if IR_SWAP_SIDES
  const int on_left = g_channel_on[1] ? 1 : 0;
  const int on_right = g_channel_on[0] ? 1 : 0;
#else
  const int on_left = g_channel_on[0] ? 1 : 0;
  const int on_right = g_channel_on[1] ? 1 : 0;
#endif
#if USE_ENCODERS
  const float wl = g_wheel_speed_left;
  const float wr = g_wheel_speed_right;
#else
  const float wl = 0.0f;
  const float wr = 0.0f;
#endif
  Serial.printf(
      "%lu,%s,%u,%u,%.3f,%.3f,%d,%d,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%d\n",
      static_cast<unsigned long>(millis()), mode_name(g_mode), g_raw[0],
      g_raw[1], g_level[0], g_level[1], on_left, on_right,
      g_controller.error(), g_out.steer, g_out.target_left,
      g_out.target_right, g_out.throttle_left, g_out.throttle_right, wl, wr,
      g_controller.searching() ? 1 : 0);
}

void handle_stream_command(const char* arg) {
  if (std::strcmp(arg, "on") == 0) {
    g_stream_on = true;
  } else if (std::strcmp(arg, "off") == 0) {
    g_stream_on = false;
  } else {
    g_stream_on = !g_stream_on;
  }
  if (g_stream_on) {
    print_stream_header();
    g_last_stream_ms = millis();
    Serial.println("# streaming every 100 ms-ish; 'stream off' to stop");
  } else {
    Serial.println("Stream off.");
  }
}

void process_command(char* line) {
  char* cmd = line;
  while (*cmd == ' ') ++cmd;
  if (*cmd == '\0') return;

  char* arg = cmd;
  while (*arg != '\0' && *arg != ' ') ++arg;
  if (*arg == ' ') {
    *arg = '\0';
    ++arg;
    while (*arg == ' ') ++arg;
  }

  if (std::strcmp(cmd, "run") == 0 || std::strcmp(cmd, "start") == 0) {
    start_run();
  } else if (std::strcmp(cmd, "stop") == 0) {
    if (g_mode == Mode::Running || g_mode == Mode::Lost) {
      stop_run(Mode::Idle, "Stopped by serial command.");
    } else {
      Serial.println("Not running.");
    }
  } else if (std::strcmp(cmd, "cal") == 0 ||
             std::strcmp(cmd, "calibrate") == 0) {
    begin_calibration();
  } else if (std::strcmp(cmd, "ok") == 0 ||
             std::strcmp(cmd, "sample") == 0) {
    if (is_calibrating(g_mode)) {
      capture_calibration_point();
    } else {
      Serial.println("Nothing to confirm. Send 'cal' to start calibration.");
    }
  } else if (std::strcmp(cmd, "cancel") == 0) {
    cancel_calibration();
  } else if (std::strcmp(cmd, "status") == 0) {
    print_status();
  } else if (std::strcmp(cmd, "stream") == 0 ||
             std::strcmp(cmd, "monitor") == 0) {
    handle_stream_command(arg);
  } else if (std::strcmp(cmd, "help") == 0 || std::strcmp(cmd, "?") == 0) {
    print_help();
  } else {
    Serial.printf("Unknown command '%s'. Send 'help' for the list.\n", cmd);
  }
}

char g_cmd_buf[64];
size_t g_cmd_len = 0;

void handle_serial_input() {
  while (Serial.available() > 0) {
    const int raw = Serial.read();
    if (raw < 0) break;
    const char c = static_cast<char>(raw);
    if (c == '\r' || c == '\n') {
      if (g_cmd_len > 0) {
        g_cmd_buf[g_cmd_len] = '\0';
        g_cmd_len = 0;
        process_command(g_cmd_buf);
      }
    } else if (g_cmd_len < sizeof(g_cmd_buf) - 1) {
      g_cmd_buf[g_cmd_len++] = static_cast<char>(tolower(static_cast<unsigned char>(c)));
    }
  }
}

// ---------------------------------------------------------------------------
//  BOOT button + status LED
// ---------------------------------------------------------------------------

void on_button_press() {
  switch (g_mode) {
    case Mode::CalBackground:
    case Mode::CalLine1:
    case Mode::CalLine2:
      capture_calibration_point();
      break;
    case Mode::Running:
      stop_run(Mode::Idle, "Stopped by button.");
      break;
    case Mode::Lost:
      g_mode = Mode::Idle;
      Serial.println("[IDLE] LINE LOST cleared. Press BOOT again to run.");
      break;
    case Mode::Idle:
      if (calibrated()) {
        start_run();
      } else {
        begin_calibration();
      }
      break;
  }
}

void handle_button() {
  static bool last_reading = false;
  static bool stable_pressed = false;
  static uint32_t last_change_ms = 0;

  const bool reading = (digitalRead(PIN_BUTTON) == LOW);  // active-low button
  const uint32_t now = millis();
  if (reading != last_reading) {
    last_reading = reading;
    last_change_ms = now;
  }
  if ((now - last_change_ms) < BUTTON_DEBOUNCE_MS) return;

  if (reading && !stable_pressed) {
    stable_pressed = true;
    on_button_press();
  } else if (!reading) {
    stable_pressed = false;
  }
}

void update_status_led() {
  const uint32_t now = millis();
  bool on = false;
  switch (g_mode) {
    case Mode::Idle:
      // Short heartbeat once per second when a valid calibration is ready.
      on = calibrated() && ((now % 1000UL) < 100UL);
      break;
    case Mode::Running:
      on = true;
      break;
    case Mode::Lost:
      on = (now % 100UL) < 50UL;          // ~5 Hz
      break;
    case Mode::CalBackground:
      on = (now % 200UL) < 100UL;         // ~2.5 Hz
      break;
    case Mode::CalLine1:
    case Mode::CalLine2:
      on = (now % 400UL) < 200UL;         // ~1.25 Hz
      break;
  }
  digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
}

void print_banner(bool calibration_loaded) {
  Serial.println();
  Serial.println(F("=== ESP32 2-Sensor Line Follower ==="));
#if USE_ENCODERS
  Serial.println(F("Drive: encoder closed-loop (outer PID m/s + inner wheel PI)"));
#else
  Serial.println(F("Drive: open-loop (PID output is PWM throttle)"));
#endif
  Serial.printf("IR sensors: GPIO%d = IR1, GPIO%d = IR2 (ADC1, %d-bit)\n",
                PIN_IR_LEFT, PIN_IR_RIGHT, IR_ADC_RESOLUTION);
  Serial.printf("Calibration: %s\n",
                calibration_loaded ? "loaded from flash" : "none in flash");
  print_calibration_summary();
  if (!calibration_loaded) {
    Serial.println(
        "No valid calibration. Send 'cal' or press the BOOT button to "
        "calibrate on the track.");
  }
  Serial.println(F("Type 'help' for commands. BOOT button starts/stops when calibrated."));
  Serial.println();
}

}  // namespace

// ---------------------------------------------------------------------------
//  Arduino entry points
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(150);

  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  // ADC setup: 12-bit, 11 dB attenuation (~0..3.1 V on classic ESP32).
  analogReadResolution(IR_ADC_RESOLUTION);
  analogSetPinAttenuation(PIN_IR_LEFT, ADC_11db);
  analogSetPinAttenuation(PIN_IR_RIGHT, ADC_11db);
  // Discard the first readings after configuring the ADC.
  (void)analogRead(PIN_IR_LEFT);
  (void)analogRead(PIN_IR_RIGHT);

  g_motors.begin();
#if USE_ENCODERS
  encoders_begin();
  encoders_reset();
#endif

  const bool loaded = load_calibration();
  g_mode = Mode::Idle;
  g_last_stream_ms = millis();
  print_banner(loaded);
}

void loop() {
  handle_serial_input();
  handle_button();

  if (g_mode == Mode::Running) {
    run_control_step_if_due();
  }

  update_status_led();

  if (g_stream_on) {
    const uint32_t now = millis();
    if ((now - g_last_stream_ms) >= STREAM_PERIOD_MS) {
      g_last_stream_ms = now;
      if (g_mode != Mode::Running) {
        refresh_sensors_for_display();
      }
      print_stream_line();
    }
  }
}
