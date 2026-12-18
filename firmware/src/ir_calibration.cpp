#include "ir_calibration.h"

#include <cmath>

namespace {

float clampf(float value, float lo, float hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}

// Median of an unsorted float array; the array is copied so the caller's data
// is untouched. Insertion sort is plenty fast for 64 elements on ESP32.
float median_of(const float* values, size_t count) {
  if (count == 0) return 0.0f;
  float buf[IR_CAL_MAX_SAMPLES];
  if (count > IR_CAL_MAX_SAMPLES) count = IR_CAL_MAX_SAMPLES;
  for (size_t i = 0; i < count; ++i) buf[i] = values[i];
  for (size_t i = 1; i < count; ++i) {
    float key = buf[i];
    size_t j = i;
    while (j > 0 && buf[j - 1] > key) {
      buf[j] = buf[j - 1];
      --j;
    }
    buf[j] = key;
  }
  if (count % 2 == 1) return buf[count / 2];
  return 0.5f * (buf[count / 2 - 1] + buf[count / 2]);
}

}  // namespace

SampleStats robust_stats(const uint16_t* samples, size_t count) {
  SampleStats stats;
  stats.median = 0.0f;
  stats.sigma = 0.0f;
  stats.min_value = 0.0f;
  stats.max_value = 0.0f;
  stats.count = 0;
  if (samples == nullptr || count == 0) return stats;

  if (count > IR_CAL_MAX_SAMPLES) count = IR_CAL_MAX_SAMPLES;
  float buf[IR_CAL_MAX_SAMPLES];
  float min_v = static_cast<float>(samples[0]);
  float max_v = min_v;
  for (size_t i = 0; i < count; ++i) {
    buf[i] = static_cast<float>(samples[i]);
    if (buf[i] < min_v) min_v = buf[i];
    if (buf[i] > max_v) max_v = buf[i];
  }

  const float med = median_of(buf, count);
  float deviations[IR_CAL_MAX_SAMPLES];
  for (size_t i = 0; i < count; ++i) {
    deviations[i] = std::fabs(buf[i] - med);
  }
  const float mad = median_of(deviations, count);

  stats.median = med;
  stats.sigma = 1.4826f * mad;
  stats.min_value = min_v;
  stats.max_value = max_v;
  stats.count = static_cast<uint16_t>(count);
  return stats;
}

float SensorCalibration::level(float raw) const {
  if (!valid) return 0.0f;
  const float span = line - background;
  if (std::fabs(span) < 1e-6f) return 0.0f;
  return (raw - background) / span;
}

bool SensorCalibration::is_on(float raw, bool was_on) const {
  if (!valid) return false;
  const float lv = level(raw);
  if (was_on) return lv > (0.5f - hysteresis);
  return lv >= (0.5f + hysteresis);
}

float SensorCalibration::on_threshold_raw() const {
  return background + (0.5f + hysteresis) * (line - background);
}

float SensorCalibration::off_threshold_raw() const {
  return background + (0.5f - hysteresis) * (line - background);
}

CalibrationParams CalibrationParams::defaults() {
  CalibrationParams p;
  p.min_contrast_counts = 200.0f;
  p.noise_sigma_margin = 8.0f;
  p.hyst_sigma_factor = 3.0f;
  p.min_hyst_norm = 0.06f;
  p.max_hyst_norm = 0.20f;
  return p;
}

CalibrationResult::CalibrationResult() : ok(false) {
  for (int i = 0; i < 2; ++i) {
    error[i] = CalError::BadSamples;
    contrast[i] = 0.0f;
    noise_sigma[i] = 0.0f;
    noise_norm[i] = 0.0f;
  }
}

CalibrationResult build_calibration(
    const SampleStats background[2],
    const SampleStats line[2],
    const CalibrationParams& params) {
  CalibrationResult result;
  bool all_ok = true;

  for (int i = 0; i < 2; ++i) {
    const SampleStats& bg = background[i];
    const SampleStats& ln = line[i];
    if (bg.count == 0 || ln.count == 0) {
      result.error[i] = CalError::BadSamples;
      all_ok = false;
      continue;
    }

    const float contrast = ln.median - bg.median;
    const float abs_contrast = std::fabs(contrast);
    // Background and line are independent captures, so their noise adds in
    // quadrature: sigma_diff = sqrt(sigma_bg^2 + sigma_line^2).
    const float combined_sigma =
        std::sqrt(bg.sigma * bg.sigma + ln.sigma * ln.sigma);

    result.contrast[i] = contrast;
    result.noise_sigma[i] = combined_sigma;
    result.noise_norm[i] = abs_contrast > 1e-6f ? combined_sigma / abs_contrast : 0.0f;

    if (abs_contrast < params.min_contrast_counts || abs_contrast < 1e-6f) {
      result.error[i] = CalError::LowContrast;
      all_ok = false;
      continue;
    }
    if (abs_contrast < params.noise_sigma_margin * combined_sigma) {
      result.error[i] = CalError::TooNoisy;
      all_ok = false;
      continue;
    }

    // Hysteresis scales with noise: a noisier sensor needs a wider dead band
    // around the switching threshold. It is clamped so the thresholds stay
    // well inside the background..line range.
    const float hyst = clampf(params.hyst_sigma_factor * result.noise_norm[i],
                              params.min_hyst_norm, params.max_hyst_norm);

    SensorCalibration& cal = result.sensor[i];
    cal.background = bg.median;
    cal.line = ln.median;
    cal.hysteresis = hyst;
    cal.valid = true;
    result.error[i] = CalError::None;
  }

  result.ok = all_ok && result.sensor[0].valid && result.sensor[1].valid;
  if (!result.ok) {
    // Never hand back a partially valid calibration: the caller should keep
    // whatever was stored before.
    for (int i = 0; i < 2; ++i) {
      result.sensor[i] = SensorCalibration();
    }
  }
  return result;
}

bool sensor_calibration_is_sane(const SensorCalibration& cal) {
  if (!cal.valid) return false;
  if (!std::isfinite(cal.background) || !std::isfinite(cal.line) ||
      !std::isfinite(cal.hysteresis)) {
    return false;
  }
  if (cal.background < 0.0f || cal.background > 4095.0f || cal.line < 0.0f ||
      cal.line > 4095.0f) {
    return false;
  }
  if (std::fabs(cal.line - cal.background) < 1.0f) return false;
  if (cal.hysteresis < 0.0f || cal.hysteresis >= 0.4f) return false;
  return true;
}

const char* cal_error_text(CalError error) {
  switch (error) {
    case CalError::None:
      return "ok";
    case CalError::LowContrast:
      return "contrast between background and line is too small";
    case CalError::TooNoisy:
      return "readings are too noisy compared with the contrast";
    case CalError::BadSamples:
    default:
      return "no samples captured";
  }
}
