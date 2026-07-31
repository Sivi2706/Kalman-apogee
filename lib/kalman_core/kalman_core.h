// ============================================================================
//  kalman_core.h
//  Hardware-independent core of the Kalman apogee detector.
//
//  Extracted verbatim from src/main.cpp so the exact same filter logic can be
//  run on the ESP32 (via main.cpp) and on a host PC (via tools/kf_sim.cpp).
//  No Arduino/hardware types are used here.
// ============================================================================
#pragma once

#include <cstdint>

// ── Flight phases (mirrors src/main.cpp) ─────────────────────────────────────
enum FlightPhase { PHASE_PAD = 0, PHASE_BOOST, PHASE_COAST, PHASE_DESCENT };

namespace kalman_core {

// ── Kalman filter parameters (mirrors src/main.cpp) ─────────────────────────
// HAND_TEST_MODE swaps in deliberately low thresholds so a quick hand motion
// can exercise the full PAD→BOOST→COAST→APOGEE sequence on the bench.
// Selected from platformio.ini: [env:handtest] build_flags = -DHAND_TEST_MODE
#ifdef HAND_TEST_MODE
static const float BOOST_THRESH   = 2.5f;    // m/s² net upward accel to enter BOOST
static const float COAST_THRESH   = 0.5f;    // m/s² net accel below this exits BOOST
static const float DESCENT_THRESH = -0.10f;  // m/s; sensitive descent threshold
static const int   APOGEE_CONFIRM = 5;       // 0.05 s at 100 Hz
static const float MIN_APOGEE_ALT_M   = 0.03f;  // 3 cm; allows bench/hand testing
static const float MIN_APOGEE_TIME_S  = 0.15f;
#else
static const float BOOST_THRESH   = 15.0f;
static const float COAST_THRESH   = 3.0f;
static const float DESCENT_THRESH = -2.0f;
static const int   APOGEE_CONFIRM = 10;      // 0.10 s at 100 Hz
static const float MIN_APOGEE_ALT_M   = 20.0f;
static const float MIN_APOGEE_TIME_S  = 1.0f;
#endif
static const float G               = 9.80665f;
static const float BARO_SIGMA_M    = 2.0f;
static const float ACCEL_SIGMA     = 0.5f;
static const float Q_H_SIGMA       = 0.3f;
static const float Q_V_SIGMA       = 1.5f;
static const float Q_A_PAD         = 0.5f;
static const float Q_A_BOOST       = 8.0f;
static const float Q_A_COAST       = 1.5f;
static const float Q_A_DESCENT     = 1.0f;
static const float ADAPT_K_BOOST   = 0.08f;
static const float ADAPT_K_DEF     = 0.03f;
static const float INNOV_GATE      = 4.0f;
static const float MACH_DESENSE    = 0.8f;
static const float V_DESENSE_MS    = 272.0f;
static const float BARO_MAX_ALT    = 30000.0f;
static const float ZUPT_NET        = 1.0f;
static const float ZUPT_ALT        = 1.5f;
static const float P_H_FLOOR       = 0.01f;
static const float P_V_FLOOR       = 0.01f;
static const float P_A_FLOOR       = 0.05f;
static const int   BARO_SMOOTH_W   = 3;
static const float PRE_LAUNCH_S    = 1.0f;    // calibration window

// ── Rocket axial accelerometer selection (mirrors src/main.cpp) ──────────────
// AXIAL_AXIS: 0=X, 1=Y, 2=Z; AXIAL_SIGN: +1.0f or -1.0f.
#ifndef AXIAL_AXIS
#define AXIAL_AXIS 0
#endif
#ifndef AXIAL_SIGN
#define AXIAL_SIGN -1.0f
#endif

// ── Core filter state (global, same approach as firmware) ───────────────────
extern float xA_h, xA_v;                 // Filter A: height [m], velocity [m/s]
extern float PA_hh, PA_hv, PA_vv;        // Filter A covariance
extern float xB_a;                       // Filter B: acceleration estimate [m/s^2]
extern float PB;                         // Filter B covariance
extern float ground_pressure_pa;         // calibrated at-rest pressure
extern float accel_bias_axial;           // calibrated axial accel bias
extern FlightPhase phase;
extern int  neg_vel_count;
extern bool apogee_detected;
extern float apogee_h_m;
extern uint32_t apogee_t_ms;

// ── Sensor sample fed in by the firmware or the simulator ────────────────────
struct SensorSample {
    float pres_pa;   // barometer pressure [Pa]
    float temp_c;    // barometer temperature [°C]
    float ax, ay, az;   // accelerometer [m/s^2]
    float gx, gy, gz;   // gyroscope [deg/s]
};

// ── Per-step result returned to the caller for logging / events ──────────────
struct StepResult {
    float baro_alt_m;      // smoothed barometric altitude after this step
    float axial_accel_ms2; // axial accel (axis/sign applied, before bias)
    float net_accel_ms2;   // axial_debiased - G
    float approx_mach;     // |kf_v| / 340.3
    bool  baro_ok;         // whether the baro update ran this step
    bool  phase_changed;   // phase machine transitioned this step
    FlightPhase prev_phase;// phase before the machine ran
    bool  apogee_new;      // apogee locked this step (phase forced to DESCENT)
};

// ── Core API ────────────────────────────────────────────────────────────────
const char* phase_name(FlightPhase p);

float pressure_to_alt(float pressure_pa);          // ISA model, vs ground_pressure_pa
float baro_smooth_push(float new_val);             // causal BARO_SMOOTH_W moving average
float compute_axial(const SensorSample &s);        // AXIAL_SIGN * imu.<AXIAL_AXIS>
float compute_net_accel(float axial_accel);        // axial - bias - G

void calibrate(float mean_pres_pa, float mean_axial); // sets ground pressure + bias

void filterB_update(float net_accel, float Q_a);      // Filter B: scalar accel estimate
void filterA_predict(float dt);                        // Filter A: height/velocity predict
void filterA_zupt();                                   // zero-velocity update (on pad)
void filterA_baro_update(float baro_alt, float R_baro);// Filter A: baro correction

// Full single-step update replicating src/main.cpp loop() order.
StepResult step(const SensorSample &s, float dt, uint32_t t_ms);

}  // namespace kalman_core
