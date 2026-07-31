// ============================================================================
//  kalman_core.cpp
//  Implementation of the hardware-independent Kalman core.
//  Logic is copied verbatim from src/main.cpp (dual-filter apogee detector).
// ============================================================================
#include "kalman_core.h"

#include <math.h>

namespace kalman_core {

// ── Filter state ─────────────────────────────────────────────────────────────
float xA_h = 0.0f, xA_v = 0.0f;
float PA_hh = 5.0f, PA_hv = 0.0f, PA_vv = 0.5f;
float xB_a = 0.0f;
float PB    = 1.0f;
float ground_pressure_pa = 101325.0f;
float accel_bias_axial   = 0.0f;
FlightPhase phase = PHASE_PAD;
int  neg_vel_count = 0;
bool apogee_detected = false;
float apogee_h_m = 0.0f;
uint32_t apogee_t_ms = 0;

// Baro smoothing ring buffer (private to this module)
static float baro_buf[BARO_SMOOTH_W] = {0};
static int   baro_buf_idx = 0;

const char* phase_name(FlightPhase p) {
    switch (p) {
        case PHASE_PAD:     return "PAD";
        case PHASE_BOOST:   return "BOOST";
        case PHASE_COAST:   return "COAST";
        case PHASE_DESCENT: return "DESCENT";
        default:            return "UNKNOWN";
    }
}

// ── Pressure → altitude (ISA model) ─────────────────────────────────────────
float pressure_to_alt(float pressure_pa) {
    return 44330.0f * (1.0f - powf(pressure_pa / ground_pressure_pa, 0.1903f));
}

// ── Baro smoothing (causal ring buffer) ──────────────────────────────────────
float baro_smooth_push(float new_val) {
    baro_buf[baro_buf_idx] = new_val;
    baro_buf_idx = (baro_buf_idx + 1) % BARO_SMOOTH_W;
    float sum = 0;
    for (int i = 0; i < BARO_SMOOTH_W; i++) sum += baro_buf[i];
    return sum / BARO_SMOOTH_W;
}

// ── Axial acceleration helper ────────────────────────────────────────────────
float compute_axial(const SensorSample &s) {
#if AXIAL_AXIS == 0
    return ((float)AXIAL_SIGN) * s.ax;
#elif AXIAL_AXIS == 1
    return ((float)AXIAL_SIGN) * s.ay;
#elif AXIAL_AXIS == 2
    return ((float)AXIAL_SIGN) * s.az;
#else
    #error "AXIAL_AXIS must be 0 for X, 1 for Y, or 2 for Z"
#endif
}

float compute_net_accel(float axial_accel) {
    return axial_accel - accel_bias_axial - G;   // signed vertical net acceleration
}

// ── Calibration (mirrors setup() tail of src/main.cpp) ───────────────────────
void calibrate(float mean_pres_pa, float mean_axial) {
    ground_pressure_pa = mean_pres_pa;
    accel_bias_axial   = mean_axial - G;   // axial should read +G at rest
    for (int i = 0; i < BARO_SMOOTH_W; i++) baro_buf[i] = 0.0f;
    baro_buf_idx = 0;
}

// ── Kalman update: Filter B (acceleration, scalar) ───────────────────────────
void filterB_update(float net_accel, float Q_a) {
    // Predict (random walk)
    PB += Q_a * Q_a;
    if (PB < P_A_FLOOR) PB = P_A_FLOOR;

    // Update
    float R_a = ACCEL_SIGMA * ACCEL_SIGMA;
    float K   = PB / (PB + R_a);
    xB_a      = xB_a + K * (net_accel - xB_a);
    // Joseph form (scalar): P = (1-K)^2*P + K^2*R
    PB        = (1.0f - K) * (1.0f - K) * PB + K * K * R_a;
}

// ── Kalman update: Filter A (height/velocity, 2-state) ───────────────────────
void filterA_predict(float dt) {
    float dt2 = dt * dt;
    float a   = xB_a;  // use latest acceleration estimate from Filter B

    // Predict state: x_new = F*x + B*a
    float h_new = xA_h + xA_v * dt + 0.5f * a * dt2;
    float v_new = xA_v + a * dt;
    xA_h = h_new;
    xA_v = v_new;

    // Predict covariance: P_new = F*P*F' + Q
    // F = [[1,dt],[0,1]]
    float Q_h2 = Q_H_SIGMA * Q_H_SIGMA * dt2;
    float Q_v2 = Q_V_SIGMA * Q_V_SIGMA * dt2;

    float new_hh = PA_hh + 2.0f * dt * PA_hv + dt2 * PA_vv + Q_h2;
    float new_hv = PA_hv + dt * PA_vv;
    float new_vv = PA_vv + Q_v2;

    PA_hh = fmaxf(new_hh, P_H_FLOOR);
    PA_hv = new_hv;
    PA_vv = fmaxf(new_vv, P_V_FLOOR);
}

void filterA_zupt() {
    // Zero velocity update: H = [0,1], measurement = 0
    float R_z = 0.05f;
    float S_z = PA_vv + R_z;
    float K_h = PA_hv / S_z;
    float K_v = PA_vv / S_z;
    float innov = 0.0f - xA_v;

    xA_h += K_h * innov;
    xA_v += K_v * innov;

    // Joseph form: H = [0,1]
    // (I - K*H) = [[1, -K_h],[0, 1-K_v]]
    float IKH_hh = 1.0f,   IKH_hv = -K_h;
    float IKH_vh = 0.0f,   IKH_vv = 1.0f - K_v;

    float tmp_hh = IKH_hh * PA_hh + IKH_hv * PA_hv;
    float tmp_hv = IKH_hh * PA_hv + IKH_hv * PA_vv;
    float tmp_vh = IKH_vh * PA_hh + IKH_vv * PA_hv;  // = 0 + (1-Kv)*P_hv
    float tmp_vv = IKH_vh * PA_hv + IKH_vv * PA_vv;

    PA_hh = tmp_hh * IKH_hh + tmp_hv * IKH_hv + K_h * K_h * R_z;
    PA_hv = tmp_hh * IKH_vh + tmp_hv * IKH_vv + K_h * K_v * R_z;
    PA_vv = tmp_vh * IKH_vh + tmp_vv * IKH_vv + K_v * K_v * R_z;

    PA_hh = fmaxf(PA_hh, P_H_FLOOR);
    PA_vv = fmaxf(PA_vv, P_V_FLOOR);
}

void filterA_baro_update(float baro_alt, float R_baro) {
    // H = [1, 0]: observe height only
    float S     = PA_hh + R_baro;
    float K_h   = PA_hh / S;
    float K_v   = PA_hv / S;
    float innov = baro_alt - xA_h;

    // Innovation gate
    float gate_limit = INNOV_GATE * sqrtf(S);
    if (xA_h > 1.0f && fabsf(innov) > gate_limit) return;  // reject

    xA_h += K_h * innov;
    xA_v += K_v * innov;

    // Joseph form: H = [1,0]
    // (I - K*H) = [[1-K_h, 0],[-K_v, 1]]
    float IKH_hh = 1.0f - K_h, IKH_hv = 0.0f;
    float IKH_vh = -K_v,       IKH_vv = 1.0f;

    float tmp_hh = IKH_hh * PA_hh;
    float tmp_hv = IKH_hh * PA_hv;
    float tmp_vh = IKH_vh * PA_hh + PA_hv;   // IKH_vh*P_hh + IKH_vv*P_hv
    float tmp_vv = IKH_vh * PA_hv + PA_vv;

    PA_hh = tmp_hh * IKH_hh + K_h * K_h * R_baro;
    PA_hv = tmp_hh * IKH_vh + K_h * K_v * R_baro;
    PA_vv = tmp_vh * IKH_vh + tmp_vv + K_v * K_v * R_baro;

    PA_hh = fmaxf(PA_hh, P_H_FLOOR);
    PA_vv = fmaxf(PA_vv, P_V_FLOOR);
}

// ── Full single-step update ──────────────────────────────────────────────────
// Replicates the sensor processing + filter + phase machine + apogee logic
// of src/main.cpp loop(), in the same order. Serial/SD/EEPROM side-effects
// are left to the caller via the returned flags.
StepResult step(const SensorSample &s, float dt, uint32_t t_ms) {
    StepResult r;
    r.prev_phase = phase;
    r.apogee_new = false;

    // ── Baro: raw → ISA altitude → causal moving average ───────────────────
    float baro_raw = pressure_to_alt(s.pres_pa);
    float baro_alt = baro_smooth_push(baro_raw);
    r.baro_alt_m = baro_alt;

    // ── IMU: axial accel → debiased net accel ──────────────────────────────
    float axial_accel = compute_axial(s);
    float net_accel   = compute_net_accel(axial_accel);
    r.axial_accel_ms2 = axial_accel;
    r.net_accel_ms2   = net_accel;

    // ── Approximate Mach (ISA at sea level, ignore altitude correction) ─────
    float approx_mach = fabsf(xA_v) / 340.3f;
    r.approx_mach = approx_mach;

    // ── Phase state machine ─────────────────────────────────────────────────
    switch (phase) {
        case PHASE_PAD:
            if (net_accel > BOOST_THRESH)   phase = PHASE_BOOST;
            break;
        case PHASE_BOOST:
            if (net_accel < COAST_THRESH)   phase = PHASE_COAST;
            break;
        case PHASE_COAST:
            if (xA_v < DESCENT_THRESH)      phase = PHASE_DESCENT;
            break;
        case PHASE_DESCENT:
            break;
    }
    r.phase_changed = (phase != r.prev_phase);

    // ── Q_A selection ────────────────────────────────────────────────────────
    float Q_a;
    switch (phase) {
        case PHASE_PAD:      Q_a = Q_A_PAD;     break;
        case PHASE_BOOST:    Q_a = Q_A_BOOST;   break;
        case PHASE_COAST:    Q_a = Q_A_COAST;   break;
        case PHASE_DESCENT:  Q_a = Q_A_DESCENT; break;
        default:             Q_a = Q_A_COAST;
    }

    // ── Filter B: Acceleration ───────────────────────────────────────────────
    filterB_update(net_accel, Q_a);

    // ── Filter A: Predict ────────────────────────────────────────────────────
    filterA_predict(dt);

    // ── ZUPT: on pad only ────────────────────────────────────────────────────
    if (phase == PHASE_PAD &&
        fabsf(net_accel) < ZUPT_NET &&
        xA_h < ZUPT_ALT) {
        filterA_zupt();
    }

    // ── Baro update (conditional) ────────────────────────────────────────────
    bool baro_ok = (approx_mach < MACH_DESENSE) &&
                   (fabsf(xA_v) < V_DESENSE_MS) &&
                   (xA_h < BARO_MAX_ALT);
    r.baro_ok = baro_ok;

    if (baro_ok) {
        float adapt_k  = (phase == PHASE_BOOST) ? ADAPT_K_BOOST : ADAPT_K_DEF;
        float R_baro   = BARO_SIGMA_M * BARO_SIGMA_M *
                         (1.0f + adapt_k * fabsf(net_accel));
        filterA_baro_update(baro_alt, R_baro);
    }

    // ── Apogee detection (confirmed zero-crossing) ───────────────────────────
    // Only allowed after launch, in COAST, above a minimum altitude, after a
    // minimum time. Prevents false apogee during hand tests or pad noise.
    bool apogee_allowed = (phase == PHASE_COAST) &&
                          (xA_h > MIN_APOGEE_ALT_M) &&
                          (t_ms > (uint32_t)(MIN_APOGEE_TIME_S * 1000.0f));

    if (!apogee_detected && apogee_allowed) {
        if (xA_v < 0.0f) {
            neg_vel_count++;
            if (neg_vel_count >= APOGEE_CONFIRM) {
                apogee_detected = true;
                apogee_h_m      = xA_h;
                apogee_t_ms     = t_ms;
                phase           = PHASE_DESCENT;
                r.apogee_new    = true;
            }
        } else {
            neg_vel_count = 0;
        }
    } else if (!apogee_allowed) {
        neg_vel_count = 0;
    }

    return r;
}

}  // namespace kalman_core
