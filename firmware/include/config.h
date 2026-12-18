#pragma once

// ============================================================================
//  ESP32 line-follower hardware and tuning configuration
//  Target board: classic ESP32 DevKit (ESP32-WROOM-32, Arduino framework).
//  Edit the values below to match your wiring. All pins can be changed.
// ============================================================================

// ---------------------------------------------------------------- IR sensors
// Analog-output reflective IR sensors (e.g. TCRT5000 module "AO" pin).
// Use ADC1 pins only (GPIO32-39); ADC2 does not work while Wi-Fi is active.
// GPIO34/35 are input-only and have no internal pull-ups, which is fine here.
// IMPORTANT: sensor output must stay between 0 V and 3.3 V.
#define PIN_IR_LEFT 34
#define PIN_IR_RIGHT 35
#define IR_ADC_RESOLUTION 12
#define IR_ADC_MAX 4095
#define IR_OVERSAMPLE 4              // ADC reads averaged per control step

// Set to 1 if the logical left/right sensors are wired the other way round.
// (Calibration stays attached to the physical pin, only steering is swapped.)
#define IR_SWAP_SIDES 0

// ------------------------------------------------------------ IR calibration
#define IR_CAL_SAMPLES 64            // samples per sensor, per calibration point (max 64)
#define IR_CAL_SETTLE_MS 40          // wait before sampling after the user confirms
#define IR_CAL_SAMPLE_SPACING_US 500 // 64 samples x 0.5 ms = 32 ms capture
#define IR_MIN_CONTRAST_COUNTS 200.0f // minimum |line - background| in ADC counts
#define IR_NOISE_SIGMA_MARGIN 8.0f   // required contrast >= margin * combined noise sigma
#define IR_HYST_SIGMA_FACTOR 3.0f    // hysteresis half-band = factor * normalised noise
#define IR_MIN_HYST_NORM 0.06f       // minimum hysteresis half-band (0.06 -> 0.44..0.56)
#define IR_MAX_HYST_NORM 0.20f       // maximum hysteresis half-band

// -------------------------------------------------------------- motor driver
// Default wiring: TB6612FNG dual H-bridge.
//   Motor A = left wheel, Motor B = right wheel.
#define PIN_MOTOR_PWMA 25
#define PIN_MOTOR_AIN1 26
#define PIN_MOTOR_AIN2 27
#define PIN_MOTOR_PWMB 13
#define PIN_MOTOR_BIN1 14
#define PIN_MOTOR_BIN2 23
#define PIN_MOTOR_STBY 22

#define MOTOR_PWM_FREQ_HZ 20000      // 20 kHz is above hearing and fine for TB6612
#define MOTOR_PWM_BITS 10            // duty 0..1023
#define MOTOR_PWM_CHANNEL_A 0        // only used by Arduino-ESP32 2.x (LEDC channels)
#define MOTOR_PWM_CHANNEL_B 1
#define MOTOR_DEADZONE 0.08f         // throttle compensation below which motors stall; 0 disables
#define MOTOR_LEFT_INVERT 0          // set to 1 if a wheel spins backwards
#define MOTOR_RIGHT_INVERT 0

// ------------------------------------------------------ encoders (optional)
// Set USE_ENCODERS to 1 only if both wheels really have quadrature encoders.
// With encoders the firmware runs the simulator's full cascade:
// outer PID (m/s) -> wheel speed targets -> inner PI per wheel (rad/s).
// Without encoders the outer PID drives PWM throttle directly (open loop).
#define USE_ENCODERS 0

#define PIN_ENC_LEFT_A 18
#define PIN_ENC_LEFT_B 19
#define PIN_ENC_RIGHT_A 32
#define PIN_ENC_RIGHT_B 33
#define ENCODER_COUNTS_PER_WHEEL_REV 2112.0f // x4 counts per output-shaft revolution
                                            // (e.g. 11 PPR motor x 4 x 48:1 gearbox)
#define ENCODER_LEFT_SIGN 1          // flip to -1 if the count direction is reversed
#define ENCODER_RIGHT_SIGN 1
#define ENCODER_SPEED_FILTER 0.5f    // 0..1 EMA per control step (1 = no filtering)

// ------------------------------------------------------- button / LED / loop
#define PIN_BUTTON 0                 // onboard BOOT button on most DevKits (active low)
#define PIN_STATUS_LED 2             // onboard LED on most DevKits (active high)
#define CONTROL_RATE_HZ 240          // same as STEP_DT = 1/240 in the simulator
#define SERIAL_BAUD 115200
#define STREAM_PERIOD_MS 100         // telemetry stream period when enabled
#define BUTTON_DEBOUNCE_MS 30

// -------------------------------------------------------- controller tuning
// Shared outer-loop settings (identical meaning to the simulator).
#define INTEGRAL_LIMIT 1.2f
#define ERROR_FILTER_TAU 0.040f
#define DERIV_FILTER_TAU 0.025f
#define LOST_TIMEOUT_S 0.55f
#define LOST_SPEED_FACTOR 0.75f
#define OUTPUT_LIMIT 1.0f

// Shared PID terms are below in both unit systems.
#if USE_ENCODERS
// --- Encoder mode: same units as linefollower/config.py ---
#define WHEEL_RADIUS_M 0.032f
#define BASE_SPEED_MPS 0.36f         // m/s, straight-line wheel speed target
#define KP_MPS 0.12f                 // m/s per error unit
#define KI_MPS 0.05f                 // m/s per (error unit * s)
#define KD_MPS 0.010f                // m/s per (error unit / s)
#define STEER_LIMIT_MPS 0.38f
#define WHEEL_TARGET_LIMIT_MPS 1.00f
#define WHEEL_REVERSE_LIMIT_MPS 0.30f
#define WHEEL_KP 0.20f               // throttle per (rad/s)
#define WHEEL_KI 1.50f               // throttle per (rad/s * s)
#define WHEEL_INTEGRAL_LIMIT 3.0f    // rad/s * s
#else
// --- Open-loop mode: all values are PWM throttle units (0..1) ---
// These are starting points only; real motors/floor/weight differ from the
// simulator. Tune BASE first, then KP, then KD, then KI (see firmware/README.md).
#define BASE_THROTTLE 0.50f
#define KP_THROTTLE 0.18f
#define KI_THROTTLE 0.06f
#define KD_THROTTLE 0.014f
#define STEER_LIMIT_THROTTLE 0.55f
#define REVERSE_LIMIT_THROTTLE 0.25f
#endif
