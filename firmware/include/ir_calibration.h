#pragma once

// Portable (no Arduino dependency) IR sensor calibration logic.
//
// Calibration model
// -----------------
// Each analog IR sensor gets two reference points measured on the real track:
//   background: sensor over the floor (no line)
//   line:       sensor over the tape
// Polarity is detected automatically, so sensors whose ADC value rises on the
// line and sensors whose ADC value falls on the line are both supported.
//
// A raw reading is converted into a normalised "line-ness" level:
//   level = (raw - background) / (line - background)
//   level 0 = background, level 1 = line.
// Switching uses Schmitt-trigger hysteresis around level 0.5:
//   off -> on  when level >= 0.5 + hysteresis
//   on  -> off when level <  0.5 - hysteresis
// so noise near the threshold cannot make the sensor chatter.

#include <cstddef>
#include <cstdint>

// Macro (not a const) so it can also be used in #if checks in main.cpp.
#define IR_CAL_MAX_SAMPLES 64

struct SampleStats {
  float median;
  float sigma;    // robust noise estimate: 1.4826 * MAD
  float min_value;
  float max_value;
  uint16_t count;
};

// Robust median and MAD-based sigma of ADC samples. Uses at most the first
// IR_CAL_MAX_SAMPLES values. Outliers (spikes) do not move the median much.
SampleStats robust_stats(const uint16_t* samples, size_t count);

struct SensorCalibration {
  float background;   // median ADC value on the background
  float line;         // median ADC value on the line
  float hysteresis;   // half-band in normalised units (0..0.5)
  bool valid;

  SensorCalibration()
      : background(0.0f), line(0.0f), hysteresis(0.0f), valid(false) {}

  // Normalised line-ness: 0 on the background, 1 on the line.
  // Unclamped so telemetry shows how far past either reference the sensor is.
  float level(float raw) const;

  // Schmitt-trigger sensor decision. Pass the previous state as was_on.
  // Invalid calibration always reports "off".
  bool is_on(float raw, bool was_on) const;

  // Raw ADC values at which the sensor switches (useful for display/tuning).
  float on_threshold_raw() const;
  float off_threshold_raw() const;
};

struct CalibrationParams {
  float min_contrast_counts;   // minimum |line - background| in ADC counts
  float noise_sigma_margin;    // required contrast >= margin * combined noise sigma
  float hyst_sigma_factor;     // hysteresis half-band = factor * (noise / contrast)
  float min_hyst_norm;         // clamp for hysteresis half-band
  float max_hyst_norm;

  static CalibrationParams defaults();
};

enum class CalError : uint8_t {
  None = 0,
  LowContrast,  // background and line look too similar
  TooNoisy,     // noise is too large compared with the contrast
  BadSamples    // empty capture
};

struct CalibrationResult {
  bool ok;
  SensorCalibration sensor[2];
  CalError error[2];
  float contrast[2];      // line.median - background.median (signed, ADC counts)
  float noise_sigma[2];   // combined robust sigma of both captures (ADC counts)
  float noise_norm[2];    // combined sigma / |contrast|

  CalibrationResult();
};

// Build a calibration for two sensors from background and line captures.
// Sensors are independent: one bad sensor makes the whole result fail, but
// diagnostics are filled for both. On failure the returned SensorCalibration
// objects are invalid, so callers can keep their previous calibration.
CalibrationResult build_calibration(
    const SampleStats background[2],
    const SampleStats line[2],
    const CalibrationParams& params);

// Sanity check for calibrations loaded from flash.
bool sensor_calibration_is_sane(const SensorCalibration& cal);

const char* cal_error_text(CalError error);
