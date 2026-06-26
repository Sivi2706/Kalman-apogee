// ============================================================================
//  kalman_apogee.cpp
//  Apogee detection using decoupled dual Kalman filter
//  Hardware: ESP32 + BMI160 (I2C) + BMP280 (I2C) + MicroSD (SPI)
//
//  Wiring:
//    BMI160  SDA→GPIO21  SCL→GPIO22  VCC→3.3V
//    BMP280  SDA→GPIO21  SCL→GPIO22  VCC→5V
//    SD      CLK→GPIO18  MISO→GPIO19  MOSI→GPIO23  CS→GPIO13
//
//  SD output (new file each power-on):
//    /flight_NNNN.csv
//    Columns: time_ms, baro_alt_m, baro_pres_pa, baro_temp_c,
//             imu_ax, imu_ay, imu_az (m/s^2), imu_gx, imu_gy, imu_gz (deg/s),
//             kf_h_m, kf_v_ms, kf_a_ms2, phase,
//             apogee_detected, apogee_h_m, apogee_t_ms
//
//  Dual-filter Kalman architecture (matches MATLAB v6):
//    Filter A: [h, v]  updated by BMP280 baro
//    Filter B: [a]     updated by BMI160 axial accel
//    Link:     a_est drives height/velocity prediction
//
//  Dependencies (install via Arduino Library Manager):
//    - Bolder Flight Systems BMI160  (or "DFRobot BMI160")
//    - Adafruit BMP280
//    - SD (built-in ESP32 Arduino core)
//    - Wire (built-in)
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <SD.h>
#include <SPI.h>
#include <Adafruit_BMP280.h>

// ── BMI160 via I2C (DFRobot / Bolder Flight library) ────────────────────────
// Using direct I2C register access for portability
// BMI160 default I2C address: 0x68 (SDO low) or 0x69 (SDO high)
#define BMI160_ADDR         0x68
#define BMI160_CMD          0x7E
#define BMI160_ACC_CONF     0x40
#define BMI160_ACC_RANGE    0x41
#define BMI160_GYR_CONF     0x42
#define BMI160_GYR_RANGE    0x43
#define BMI160_DATA_START   0x0C   // gyro XL, XH, YL, YH, ZL, ZH, acc XL...

// ── Pin assignments ───────────────────────────────────────────────────────────
#define SD_CS_PIN           13
#define I2C_SDA             21
#define I2C_SCL             22

// ── Kalman filter parameters (mirrors MATLAB v6) ─────────────────────────────
static const float G              = 9.80665f;
static const float BARO_SIGMA_M   = 2.0f;
static const float ACCEL_SIGMA    = 0.5f;
static const float Q_H_SIGMA      = 0.3f;
static const float Q_V_SIGMA      = 1.5f;
static const float Q_A_PAD        = 0.5f;
static const float Q_A_BOOST      = 8.0f;
static const float Q_A_COAST      = 1.5f;
static const float Q_A_DESCENT    = 1.0f;
static const float ADAPT_K_BOOST  = 0.08f;
static const float ADAPT_K_DEF    = 0.03f;
static const float INNOV_GATE     = 4.0f;
static const float MACH_DESENSE   = 0.8f;
static const float V_DESENSE_MS   = 272.0f;
static const float BARO_MAX_ALT   = 30000.0f;
static const float BOOST_THRESH   = 15.0f;
static const float COAST_THRESH   = 3.0f;
static const float DESCENT_THRESH = -2.0f;
static const float ZUPT_NET       = 1.0f;
static const float ZUPT_ALT       = 1.5f;
static const float P_H_FLOOR      = 0.01f;
static const float P_V_FLOOR      = 0.01f;
static const float P_A_FLOOR      = 0.05f;
static const int   APOGEE_CONFIRM = 3;
static const int   BARO_SMOOTH_W  = 3;
static const float PRE_LAUNCH_S   = 1.0f;  // bias estimation window

// ── Flight phases ─────────────────────────────────────────────────────────────
enum FlightPhase { PHASE_PAD = 0, PHASE_BOOST, PHASE_COAST, PHASE_DESCENT };

// ── Sensor objects ────────────────────────────────────────────────────────────
Adafruit_BMP280 bmp;

// ── Global state ──────────────────────────────────────────────────────────────
// Filter A: [h, v]
float xA_h = 0.0f, xA_v = 0.0f;
float PA_hh = 5.0f, PA_hv = 0.0f, PA_vv = 0.5f;

// Filter B: [a] (scalar)
float xB_a = 0.0f;
float PB    = 1.0f;

// Calibration
float ground_pressure_pa = 101325.0f;
float accel_bias_z       = 0.0f;
float ground_alt_m       = 0.0f;

// Phase tracking
FlightPhase phase      = PHASE_PAD;
int  neg_vel_count     = 0;
bool apogee_detected   = false;
float apogee_h_m       = 0.0f;
unsigned long apogee_t_ms = 0;

// Baro smoothing ring buffer
float baro_buf[BARO_SMOOTH_W] = {0};
int   baro_buf_idx = 0;

// Bias estimation
float accel_sum   = 0.0f;
int   accel_count = 0;
bool  bias_ready  = false;

// SD file
File  logFile;
char  filename[32];

// Timing
unsigned long last_us     = 0;
unsigned long boot_ms     = 0;

// ── BMI160 I2C helpers ────────────────────────────────────────────────────────
void bmi160_write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(BMI160_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

uint8_t bmi160_read_byte(uint8_t reg) {
    Wire.beginTransmission(BMI160_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)BMI160_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0;
}

void bmi160_read_bytes(uint8_t reg, uint8_t *buf, uint8_t len) {
    Wire.beginTransmission(BMI160_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)BMI160_ADDR, len);
    for (uint8_t i = 0; i < len && Wire.available(); i++) {
        buf[i] = Wire.read();
    }
}

bool bmi160_init() {
    // Soft reset
    bmi160_write(BMI160_CMD, 0xB6);
    delay(100);

    // Power up accelerometer (normal mode)
    bmi160_write(BMI160_CMD, 0x11);
    delay(50);

    // Power up gyroscope (normal mode)
    bmi160_write(BMI160_CMD, 0x15);
    delay(100);

    // Accel: ODR=100Hz, BW=normal, range=±16g (0x2C)
    bmi160_write(BMI160_ACC_CONF,  0x28);  // ODR=100Hz, normal avg
    bmi160_write(BMI160_ACC_RANGE, 0x0C);  // ±16g

    // Gyro: ODR=100Hz, range=±2000 deg/s
    bmi160_write(BMI160_GYR_CONF,  0x28);  // ODR=100Hz
    bmi160_write(BMI160_GYR_RANGE, 0x00);  // ±2000 deg/s

    // Verify chip ID (should be 0xD1)
    uint8_t id = bmi160_read_byte(0x00);
    return (id == 0xD1);
}

struct BMI160Data {
    float ax, ay, az;   // m/s^2
    float gx, gy, gz;   // deg/s
};

BMI160Data bmi160_read() {
    uint8_t raw[12];
    // Register 0x0C: GYR_X_L, GYR_X_H, Y, Z, then ACC_X_L, ACC_X_H, Y, Z
    bmi160_read_bytes(0x0C, raw, 12);

    // Gyroscope: ±2000 dps, 16-bit, LSB = 16.4 LSB/(deg/s)
    int16_t gx_raw = (int16_t)((raw[1]  << 8) | raw[0]);
    int16_t gy_raw = (int16_t)((raw[3]  << 8) | raw[2]);
    int16_t gz_raw = (int16_t)((raw[5]  << 8) | raw[4]);

    // Accelerometer: ±16g, 16-bit, LSB = 2048 LSB/g
    int16_t ax_raw = (int16_t)((raw[7]  << 8) | raw[6]);
    int16_t ay_raw = (int16_t)((raw[9]  << 8) | raw[8]);
    int16_t az_raw = (int16_t)((raw[11] << 8) | raw[10]);

    static const float ACC_SCALE = (16.0f * G) / 32768.0f;  // ±16g range
    static const float GYR_SCALE = 2000.0f / 32768.0f;       // ±2000 dps

    BMI160Data d;
    d.ax = ax_raw * ACC_SCALE;
    d.ay = ay_raw * ACC_SCALE;
    d.az = az_raw * ACC_SCALE;
    d.gx = gx_raw * GYR_SCALE;
    d.gy = gy_raw * GYR_SCALE;
    d.gz = gz_raw * GYR_SCALE;
    return d;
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

// ── SD: find next available filename ─────────────────────────────────────────
void find_next_filename() {
    for (int n = 1; n <= 9999; n++) {
        snprintf(filename, sizeof(filename), "/flight_%04d.csv", n);
        if (!SD.exists(filename)) break;
    }
}

// ── Write CSV header ──────────────────────────────────────────────────────────
void write_csv_header() {
    logFile.println(
        "time_ms,"
        "baro_alt_m,baro_pres_pa,baro_temp_c,"
        "imu_ax_ms2,imu_ay_ms2,imu_az_ms2,"
        "imu_gx_dps,imu_gy_dps,imu_gz_dps,"
        "kf_h_m,kf_v_ms,kf_a_ms2,"
        "phase,"
        "apogee_detected,apogee_h_m,apogee_t_ms"
    );
    logFile.flush();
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
    // F*P*F' = [[P_hh + 2*dt*P_hv + dt^2*P_vv,  P_hv + dt*P_vv],
    //           [P_hv + dt*P_vv,                 P_vv           ]]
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

// ── setup() ──────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== Kalman Apogee Detector v6 ===");

    // I2C
    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(400000);

    // BMI160
    Serial.print("BMI160 init... ");
    if (!bmi160_init()) {
        Serial.println("FAILED! Check wiring.");
        while (1) delay(1000);
    }
    Serial.println("OK");

    // BMP280
    Serial.print("BMP280 init... ");
    if (!bmp.begin(0x76)) {          // try 0x76 first, then 0x77
        if (!bmp.begin(0x77)) {
            Serial.println("FAILED! Check wiring.");
            while (1) delay(1000);
        }
    }
    bmp.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X4,   // temp oversampling
        Adafruit_BMP280::SAMPLING_X16,  // pressure oversampling (high accuracy)
        Adafruit_BMP280::FILTER_X4,     // IIR filter
        Adafruit_BMP280::STANDBY_MS_1   // 1ms standby (fast ODR)
    );
    Serial.println("OK");

    // SD card
    Serial.print("SD card init... ");
    SPI.begin(18, 19, 23, SD_CS_PIN);
    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("FAILED! Check wiring/card.");
        while (1) delay(1000);
    }
    Serial.println("OK");

    // Find unique filename
    find_next_filename();
    logFile = SD.open(filename, FILE_WRITE);
    if (!logFile) {
        Serial.printf("Cannot open %s\n", filename);
        while (1) delay(1000);
    }
    write_csv_header();
    Serial.printf("Logging to: %s\n", filename);

    // Calibration: sample ground pressure and accel bias for PRE_LAUNCH_S
    Serial.print("Calibrating... ");
    float pres_sum = 0;
    int   pres_cnt = 0;
    unsigned long cal_end = millis() + (unsigned long)(PRE_LAUNCH_S * 1000);

    // Pre-fill baro buffer
    float first_p = bmp.readPressure();
    for (int i = 0; i < BARO_SMOOTH_W; i++) baro_buf[i] = 44330.0f; // placeholder

    while (millis() < cal_end) {
        float p = bmp.readPressure();
        pres_sum += p;
        pres_cnt++;

        BMI160Data imu = bmi160_read();
        accel_sum += imu.az;   // axial = Z axis (rocket points up)
        accel_count++;

        delay(10);
    }

    ground_pressure_pa = pres_sum / pres_cnt;
    ground_alt_m       = 0.0f;  // reference is ground

    float mean_az  = accel_sum / accel_count;
    accel_bias_z   = mean_az - G;   // should read +G at rest pointing up
    bias_ready     = true;

    // Init baro smoothing buffer with ground altitude
    for (int i = 0; i < BARO_SMOOTH_W; i++) baro_buf[i] = 0.0f;
    baro_buf_idx = 0;

    Serial.printf("Done. Ground P=%.1f Pa, Accel bias=%.4f m/s^2\n",
                  ground_pressure_pa, accel_bias_z);
    Serial.println("Waiting for launch...");

    boot_ms  = millis();
    last_us  = micros();
}

// ── loop() ───────────────────────────────────────────────────────────────────
void loop() {
    unsigned long now_us  = micros();
    float dt              = (now_us - last_us) * 1e-6f;
    last_us               = now_us;
    if (dt <= 0 || dt > 0.5f) dt = 0.01f;  // guard

    unsigned long t_ms = millis() - boot_ms;

    // ── Read BMP280 ─────────────────────────────────────────────────────────
    float pres_pa  = bmp.readPressure();
    float temp_c   = bmp.readTemperature();
    float baro_raw = pressure_to_alt(pres_pa);
    float baro_alt = baro_smooth_push(baro_raw);   // causal 3-sample average

    // ── Read BMI160 ─────────────────────────────────────────────────────────
    BMI160Data imu = bmi160_read();
    float az_debiased = imu.az - accel_bias_z;
    float net_accel   = az_debiased - G;           // signed vertical net accel

    // ── Approximate Mach (ISA at sea level, ignore altitude correction) ──────
    float approx_mach = fabsf(xA_v) / 340.3f;

    // ── Phase state machine ──────────────────────────────────────────────────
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

    if (baro_ok) {
        float adapt_k  = (phase == PHASE_BOOST) ? ADAPT_K_BOOST : ADAPT_K_DEF;
        float R_baro   = BARO_SIGMA_M * BARO_SIGMA_M *
                         (1.0f + adapt_k * fabsf(net_accel));
        filterA_baro_update(baro_alt, R_baro);
    }

    // ── Apogee detection (confirmed zero-crossing) ───────────────────────────
    if (!apogee_detected) {
        if (xA_v < 0.0f) {
            neg_vel_count++;
            if (neg_vel_count >= APOGEE_CONFIRM) {
                apogee_detected = true;
                apogee_h_m      = xA_h;
                apogee_t_ms     = t_ms;
                Serial.printf("\n*** APOGEE DETECTED: %.2f m at %.3f s ***\n",
                              apogee_h_m, apogee_t_ms / 1000.0f);
            }
        } else {
            neg_vel_count = 0;
        }
    }

    // ── SD logging ───────────────────────────────────────────────────────────
    // Format: time_ms, baro_alt, pres, temp, ax, ay, az, gx, gy, gz,
    //         kf_h, kf_v, kf_a, phase, apogee_det, apogee_h, apogee_t
    char line[256];
    snprintf(line, sizeof(line),
        "%lu,"           // time_ms
        "%.3f,%.2f,%.2f,"   // baro_alt_m, pres_pa, temp_c
        "%.4f,%.4f,%.4f,"   // imu ax ay az (m/s^2)
        "%.3f,%.3f,%.3f,"   // imu gx gy gz (dps)
        "%.3f,%.3f,%.3f,"   // kf h v a
        "%d,"               // phase
        "%d,%.3f,%lu",      // apogee_detected, apogee_h_m, apogee_t_ms
        t_ms,
        baro_alt, pres_pa, temp_c,
        imu.ax, imu.ay, imu.az,
        imu.gx, imu.gy, imu.gz,
        xA_h, xA_v, xB_a,
        (int)phase,
        (int)apogee_detected, apogee_h_m, apogee_t_ms
    );
    logFile.println(line);

    // Flush every 50 samples (~0.5 s at 100 Hz) to limit SD write latency
    static int flush_count = 0;
    if (++flush_count >= 50) {
        logFile.flush();
        flush_count = 0;
    }

    // ── Serial debug (every 10 samples) ──────────────────────────────────────
    static int dbg = 0;
    if (++dbg >= 10) {
        dbg = 0;
        const char* phase_str[] = {"PAD","BOOST","COAST","DESCENT"};
        Serial.printf("t=%5.1fs  h=%6.1fm  v=%6.1fm/s  a=%6.1fm/s^2  "
                      "baro=%6.1fm  ph=%s%s\n",
                      t_ms / 1000.0f, xA_h, xA_v, xB_a,
                      baro_alt, phase_str[phase],
                      apogee_detected ? "  [APOGEE]" : "");
    }

    // ── Loop timing: target 100 Hz ────────────────────────────────────────────
    // BMP280 at 25Hz internally; filter runs at IMU rate (100Hz)
    static unsigned long next_loop_us = 0;
    if (next_loop_us == 0) next_loop_us = micros();
    next_loop_us += 10000;  // 10 ms = 100 Hz
    long wait_us = (long)(next_loop_us - micros());
    if (wait_us > 0) delayMicroseconds((uint32_t)wait_us);
}