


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
//    - No BMI160 library needed; BMI160 is read using direct I2C register access
//    - Adafruit BMP280
//    - SD (built-in ESP32 Arduino core)
//    - Wire (built-in)
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <SD.h>
#include <SPI.h>
#include <Adafruit_BMP280.h>
#include <EEPROM.h>

// Hardware-independent flight logic (dual Kalman filter + phase machine +
// apogee detection). Extracted so the exact same code runs on a host PC
// simulator (tools/kf_sim.cpp) as runs on this firmware.
#include "kalman_core.h"
using namespace kalman_core;

// ── BMI160 via I2C direct register access ───────────────────────────────────
// Default I2C address:
//   SDO/SDIO to GND   => 0x68
//   SDO/SDIO to VDDIO => 0x69
// This can also be overridden from PlatformIO using:
//   build_flags = -D BMI160_I2C_ADDR=0x69
#ifndef BMI160_I2C_ADDR
#define BMI160_I2C_ADDR 0x68
#endif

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

// ── Serial monitor settings ───────────────────────────────────────────────────
// Open Arduino IDE Serial Monitor / PlatformIO monitor at this baud rate.
#define SERIAL_BAUD         115200
static const unsigned long SERIAL_TELEM_MS = 250;   // live telemetry interval
static const unsigned long SERIAL_SD_MS    = 1000;  // SD status interval
static const unsigned long SERIAL_CAL_MS   = 250;   // calibration progress interval

// ── EEPROM flight-state event log ───────────────────────────────────────────
// ESP32 EEPROM is flash-backed. To reduce flash wear, records are written only
// for significant events (boot/ready, phase changes and apogee), not every loop.
static const size_t   EEPROM_BYTES        = 4096;
static const uint32_t EEPROM_LOG_MAGIC    = 0x46535445UL; // ASCII "FSTE"
static const uint16_t EEPROM_LOG_VERSION  = 1;
static const uint16_t EEPROM_MAX_RECORDS  = 50;

#pragma pack(push, 1)
struct EepromLogHeader {
    uint32_t magic;
    uint16_t version;
    uint16_t record_size;
    uint16_t max_records;
    uint16_t write_index;
    uint16_t count;
    uint16_t reserved;
};

struct EepromFlightRecord {
    uint32_t time_ms;
    float    altitude_m;
    uint8_t  flight_state;
    char     action[24];
    char     flight_file[32];
    uint8_t  checksum;
};
#pragma pack(pop)

static_assert(sizeof(EepromLogHeader) +
              EEPROM_MAX_RECORDS * sizeof(EepromFlightRecord) <= EEPROM_BYTES,
              "EEPROM log exceeds configured EEPROM size");

EepromLogHeader eeprom_header;
bool eeprom_ready = false;


// ── Rocket axial accelerometer selection ─────────────────────────────────────
// The hand-test CSV showed gravity mainly on imu_ax ≈ -9.26 m/s², so the
// default axial direction is -X. This means the rocket's upward/longitudinal
// direction is interpreted as -imu.ax.
//
// Change these from PlatformIO if your board is mounted differently:
//   build_flags =
//       -D AXIAL_AXIS=2       ; 0=X, 1=Y, 2=Z
//       -D AXIAL_SIGN=1.0f    ; +1.0 or -1.0
//
#ifndef AXIAL_AXIS
#define AXIAL_AXIS 0          // 0=X, 1=Y, 2=Z
#endif

#ifndef AXIAL_SIGN
#define AXIAL_SIGN -1.0f      // hand-test default: use -imu.ax
#endif



// ── Kalman filter parameters ────────────────────────────────────────────────
// All constants, flight-phase enum and phase_name() now live in lib/kalman_core
// (see kalman_core.h). Values are identical to those documented in the README.

// The SD filename is defined in the global-state section below.
extern char filename[32];

// ── EEPROM flight-state log helpers ────────────────────────────────────────
size_t eeprom_record_address(uint16_t index) {
    return sizeof(EepromLogHeader) + (size_t)index * sizeof(EepromFlightRecord);
}

uint8_t eeprom_record_checksum(const EepromFlightRecord &record) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&record);
    uint8_t checksum = 0xA5;
    for (size_t i = 0; i < sizeof(EepromFlightRecord) - 1; i++) {
        checksum ^= bytes[i];
        checksum = (uint8_t)((checksum << 1) | (checksum >> 7));
    }
    return checksum;
}

bool eeprom_header_valid(const EepromLogHeader &header) {
    return header.magic == EEPROM_LOG_MAGIC &&
           header.version == EEPROM_LOG_VERSION &&
           header.record_size == sizeof(EepromFlightRecord) &&
           header.max_records == EEPROM_MAX_RECORDS &&
           header.write_index < EEPROM_MAX_RECORDS &&
           header.count <= EEPROM_MAX_RECORDS;
}

void eeprom_write_header() {
    EEPROM.put(0, eeprom_header);
}

void eeprom_reset_log() {
    memset(&eeprom_header, 0, sizeof(eeprom_header));
    eeprom_header.magic       = EEPROM_LOG_MAGIC;
    eeprom_header.version     = EEPROM_LOG_VERSION;
    eeprom_header.record_size = sizeof(EepromFlightRecord);
    eeprom_header.max_records = EEPROM_MAX_RECORDS;
    eeprom_header.write_index = 0;
    eeprom_header.count       = 0;
    eeprom_write_header();
    EEPROM.commit();
}

void eeprom_print_history() {
    Serial.println();
    Serial.println("================ EEPROM FLIGHT EVENT HISTORY ================");

    if (eeprom_header.count == 0) {
        Serial.println("[EEPROM] No stored flight-state events.");
        Serial.println("==============================================================");
        Serial.println();
        return;
    }

    uint16_t first = (eeprom_header.count == EEPROM_MAX_RECORDS)
                         ? eeprom_header.write_index
                         : 0;

    for (uint16_t i = 0; i < eeprom_header.count; i++) {
        uint16_t index = (first + i) % EEPROM_MAX_RECORDS;
        EepromFlightRecord record;
        EEPROM.get(eeprom_record_address(index), record);

        if (record.checksum != eeprom_record_checksum(record)) {
            Serial.printf("[EEPROM] Record %u is invalid (checksum mismatch).\n", i + 1);
            continue;
        }

        const char *state_text = (record.flight_state <= (uint8_t)PHASE_DESCENT)
                                     ? phase_name((FlightPhase)record.flight_state)
                                     : "UNKNOWN";

        Serial.printf(
            "[EEPROM] #%02u | file=%s | time=%lu ms (%.3f s) | altitude=%.2f m | state=%s | action=%s\n",
            i + 1,
            record.flight_file[0] ? record.flight_file : "UNKNOWN",
            (unsigned long)record.time_ms,
            record.time_ms / 1000.0f,
            record.altitude_m,
            state_text,
            record.action[0] ? record.action : "UNSPECIFIED"
        );
    }

    Serial.println("==============================================================");
    Serial.println();
}

void eeprom_init_and_print_history() {
    Serial.printf("[EEPROM] Initialising %u-byte flash-backed EEPROM... ",
                  (unsigned int)EEPROM_BYTES);

    if (!EEPROM.begin(EEPROM_BYTES)) {
        Serial.println("FAILED");
        eeprom_ready = false;
        return;
    }

    EEPROM.get(0, eeprom_header);
    if (!eeprom_header_valid(eeprom_header)) {
        Serial.println("no valid log found; creating a new log.");
        eeprom_reset_log();
    } else {
        Serial.printf("OK (%u stored event%s).\n",
                      eeprom_header.count,
                      eeprom_header.count == 1 ? "" : "s");
    }

    eeprom_ready = true;
}

void eeprom_store_flight_event(unsigned long time_ms, float altitude_m,
                               FlightPhase state, const char *action) {
    if (!eeprom_ready) {
        Serial.println("[EEPROM] Event not saved because EEPROM is unavailable.");
        return;
    }

    EepromFlightRecord record;
    memset(&record, 0, sizeof(record));
    record.time_ms      = time_ms;
    record.altitude_m   = altitude_m;
    record.flight_state = (uint8_t)state;
    snprintf(record.action, sizeof(record.action), "%s", action ? action : "STATE EVENT");
    snprintf(record.flight_file, sizeof(record.flight_file), "%s",
             filename[0] ? filename : "NO_FILE");
    record.checksum = eeprom_record_checksum(record);

    uint16_t slot = eeprom_header.write_index;
    EEPROM.put(eeprom_record_address(slot), record);

    eeprom_header.write_index = (slot + 1) % EEPROM_MAX_RECORDS;
    if (eeprom_header.count < EEPROM_MAX_RECORDS) {
        eeprom_header.count++;
    }
    eeprom_write_header();

    if (EEPROM.commit()) {
        Serial.printf(
            "[EEPROM] SAVED | file=%s | time=%lu ms | altitude=%.2f m | state=%s | action=%s\n",
            record.flight_file, time_ms, altitude_m, phase_name(state), record.action
        );
    } else {
        Serial.println("[EEPROM] ERROR: commit failed; event may not be persistent.");
    }
}

// ── Sensor objects ────────────────────────────────────────────────────────────
Adafruit_BMP280 bmp;

// Filter/phase/apogee state now lives in lib/kalman_core (kalman_core.cpp).

// Bias estimation (used only during the setup calibration window)
float accel_sum   = 0.0f;
int   accel_count = 0;

// SD file
File  logFile;
char  filename[32];

// Timing
unsigned long last_us     = 0;
unsigned long boot_ms     = 0;

// Serial/SD activity tracking
unsigned long last_serial_telem_ms = 0;
unsigned long last_serial_sd_ms    = 0;
unsigned long samples_logged       = 0;
bool sd_write_ok                  = true;

// ── BMI160 I2C helpers ────────────────────────────────────────────────────────
// The active address starts from BMI160_I2C_ADDR but can fall back to the other
// legal BMI160 address during boot. This preserves your previous config style
// while making the firmware more tolerant of SDO/SDIO wiring changes.
uint8_t bmi160_addr = BMI160_I2C_ADDR;

bool i2c_device_present(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

void i2c_scan_debug() {
    Serial.print("[BOOT] I2C scan found:");
    bool found = false;
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf(" 0x%02X", addr);
            found = true;
        }
    }
    if (!found) Serial.print(" no devices");
    Serial.println();
}

void bmi160_write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(bmi160_addr);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

uint8_t bmi160_read_byte(uint8_t reg) {
    Wire.beginTransmission(bmi160_addr);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)bmi160_addr, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0;
}

void bmi160_read_bytes(uint8_t reg, uint8_t *buf, uint8_t len) {
    Wire.beginTransmission(bmi160_addr);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)bmi160_addr, len);
    for (uint8_t i = 0; i < len && Wire.available(); i++) {
        buf[i] = Wire.read();
    }
}

bool bmi160_try_init_at(uint8_t addr) {
    bmi160_addr = addr;

    Serial.printf("[BOOT]   Trying BMI160 address 0x%02X... ", addr);

    if (!i2c_device_present(addr)) {
        Serial.println("no ACK");
        return false;
    }

    uint8_t id_before = bmi160_read_byte(0x00);
    Serial.printf("ACK, chip ID before reset=0x%02X... ", id_before);

    if (id_before != 0xD1) {
        Serial.println("not BMI160");
        return false;
    }

    // Soft reset
    bmi160_write(BMI160_CMD, 0xB6);
    delay(100);

    // Power up accelerometer (normal mode)
    bmi160_write(BMI160_CMD, 0x11);
    delay(50);

    // Power up gyroscope (normal mode)
    bmi160_write(BMI160_CMD, 0x15);
    delay(100);

    // Accel: ODR=100Hz, range=±16g
    bmi160_write(BMI160_ACC_CONF,  0x28);
    bmi160_write(BMI160_ACC_RANGE, 0x0C);

    // Gyro: ODR=100Hz, range=±2000 deg/s
    bmi160_write(BMI160_GYR_CONF,  0x28);
    bmi160_write(BMI160_GYR_RANGE, 0x00);

    uint8_t id_after = bmi160_read_byte(0x00);
    if (id_after == 0xD1) {
        Serial.printf("OK, chip ID after init=0x%02X\n", id_after);
        return true;
    }

    Serial.printf("failed after init, chip ID=0x%02X\n", id_after);
    return false;
}

bool bmi160_init() {
    Serial.printf("[BOOT] BMI160_I2C_ADDR default = 0x%02X\n", BMI160_I2C_ADDR);

    const uint8_t candidates[] = {
        (uint8_t)BMI160_I2C_ADDR,
        (uint8_t)0x68,
        (uint8_t)0x69
    };

    for (size_t i = 0; i < sizeof(candidates); i++) {
        bool already_tried = false;
        for (size_t j = 0; j < i; j++) {
            if (candidates[j] == candidates[i]) {
                already_tried = true;
                break;
            }
        }
        if (already_tried) continue;

        if (bmi160_try_init_at(candidates[i])) {
            return true;
        }
    }

    return false;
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

// ── Axial acceleration helper ────────────────────────────────────────────────
float get_axial_accel(const BMI160Data &imu) {
#if AXIAL_AXIS == 0
    return ((float)AXIAL_SIGN) * imu.ax;
#elif AXIAL_AXIS == 1
    return ((float)AXIAL_SIGN) * imu.ay;
#elif AXIAL_AXIS == 2
    return ((float)AXIAL_SIGN) * imu.az;
#else
    #error "AXIAL_AXIS must be 0 for X, 1 for Y, or 2 for Z"
#endif
}

char axial_axis_letter() {
#if AXIAL_AXIS == 0
    return 'X';
#elif AXIAL_AXIS == 1
    return 'Y';
#elif AXIAL_AXIS == 2
    return 'Z';
#else
    return '?';
#endif
}

const char* axial_axis_sign() {
    return (((float)AXIAL_SIGN) >= 0.0f) ? "+" : "-";
}

// ── Serial monitor helpers ───────────────────────────────────────────────────
void serial_banner() {
    Serial.println();
    Serial.println("============================================================");
    Serial.println("  Kalman Apogee Detector v6 - ESP32 Serial Monitor");
    Serial.println("============================================================");
    Serial.printf("Baud: %lu | Loop target: 100 Hz | Telemetry: every %.2f s\n",
                  (unsigned long)SERIAL_BAUD, SERIAL_TELEM_MS / 1000.0f);
    Serial.println("CSV is still written to SD. Serial is only for live status.");
    Serial.printf("Axial accelerometer = %s%c axis | net_accel = axial - bias - g\n",
                  axial_axis_sign(), axial_axis_letter());
    Serial.println();
}

void serial_phase_change(FlightPhase old_phase, FlightPhase new_phase,
                         unsigned long t_ms, float h, float v, float a) {
    Serial.printf("\n>>> PHASE CHANGE: %s -> %s at %.3f s | h=%.2f m, v=%.2f m/s, a=%.2f m/s^2\n",
                  phase_name(old_phase), phase_name(new_phase),
                  t_ms / 1000.0f, h, v, a);
}

void serial_activity(unsigned long t_ms, float baro_alt, float pres_pa, float temp_c,
                     const BMI160Data &imu, float axial_accel, float net_accel,
                     float approx_mach, bool baro_ok) {
    Serial.printf("t=%7.3fs | %-7s | h=%8.2f m | v=%8.2f m/s | aKF=%7.2f | axial=%7.2f | net=%7.2f | baro=%8.2f m | P=%9.2f Pa | T=%5.1f C | Mach~%.2f | SD=%lu | %s%s\n",
                  t_ms / 1000.0f,
                  phase_name(phase),
                  xA_h, xA_v, xB_a, axial_accel, net_accel,
                  baro_alt, pres_pa, temp_c, approx_mach,
                  samples_logged,
                  baro_ok ? "BARO_OK" : "BARO_SKIPPED",
                  apogee_detected ? " | APOGEE_LOCKED" : "");
}

void serial_sd_status(unsigned long t_ms) {
    Serial.printf("[SD] %.3f s | file=%s | rows=%lu | last_write=%s\n",
                  t_ms / 1000.0f, filename, samples_logged,
                  sd_write_ok ? "OK" : "FAILED");
}

// ── Pressure→altitude, baro smoothing and all Kalman update functions ───────
// now live in lib/kalman_core (kalman_core.cpp). The firmware calls them via
// kalman_core::step() inside loop().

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
        "axial_accel_ms2,net_accel_ms2,"
        "kf_h_m,kf_v_ms,kf_a_ms2,"
        "phase,"
        "apogee_detected,apogee_h_m,apogee_t_ms"
    );
    logFile.flush();
}

// ── Kalman update functions ───────────────────────────────────────────────────
// filterB_update, filterA_predict, filterA_zupt and filterA_baro_update are
// now implemented in lib/kalman_core (kalman_core.cpp) and driven through
// kalman_core::step() inside loop().

// ── setup() ──────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(500);
    serial_banner();

    // Display events retained from earlier flight tests before sensor startup.
    eeprom_init_and_print_history();

    Serial.println("[BOOT] Initialising I2C bus...");

    // I2C
    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(400000);
    Serial.printf("[BOOT] I2C ready: SDA=GPIO%d, SCL=GPIO%d, clock=400 kHz\n", I2C_SDA, I2C_SCL);
    i2c_scan_debug();

    // BMI160
    Serial.println("[BOOT] BMI160 init...");
    if (!bmi160_init()) {
        Serial.println("[BOOT] BMI160 FAILED! Check SDA/SCL, 3.3V power, GND, and SDO/SDIO address strap.");
        while (1) delay(1000);
    }
    Serial.printf("[BOOT] BMI160 OK (chip ID 0x%02X, active address 0x%02X)\n", bmi160_read_byte(0x00), bmi160_addr);

    // BMP280
    Serial.print("[BOOT] BMP280 init... ");
    uint8_t bmp_addr = 0x76;
    if (!bmp.begin(0x76)) {          // try 0x76 first, then 0x77
        bmp_addr = 0x77;
        if (!bmp.begin(0x77)) {
            Serial.println("FAILED! Check wiring / SDO address.");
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
    Serial.printf("OK (address 0x%02X)\n", bmp_addr);

    // SD card
    Serial.print("[BOOT] SD card init... ");
    SPI.begin(18, 19, 23, SD_CS_PIN);
    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("FAILED! Check wiring/card.");
        while (1) delay(1000);
    }
    Serial.printf("OK (CS=GPIO%d, CLK=18, MISO=19, MOSI=23)\n", SD_CS_PIN);

    // Find unique filename
    find_next_filename();
    logFile = SD.open(filename, FILE_WRITE);
    if (!logFile) {
        Serial.printf("Cannot open %s\n", filename);
        while (1) delay(1000);
    }
    write_csv_header();
    Serial.printf("[SD] Logging to: %s\n", filename);

    // Store the new test file association and initial PAD state.
    eeprom_store_flight_event(0, 0.0f, PHASE_PAD, "INITIALISED / PAD");

    // Display the complete retained history, including this boot and filename.
    eeprom_print_history();

    // Calibration: sample ground pressure and accel bias for PRE_LAUNCH_S
    Serial.printf("[CAL] Calibrating for %.1f s. Keep rocket still and vertical...\n", PRE_LAUNCH_S);
    float pres_sum = 0;
    int   pres_cnt = 0;
    unsigned long cal_start = millis();
    unsigned long cal_end = cal_start + (unsigned long)(PRE_LAUNCH_S * 1000);
    unsigned long last_cal_print = 0;

    while (millis() < cal_end) {
        float p = bmp.readPressure();
        pres_sum += p;
        pres_cnt++;

        BMI160Data imu = bmi160_read();
        float axial_accel = get_axial_accel(imu);
        accel_sum += axial_accel;
        accel_count++;

        unsigned long now_ms = millis();
        if (now_ms - last_cal_print >= SERIAL_CAL_MS) {
            last_cal_print = now_ms;
            float elapsed_s = (now_ms - cal_start) / 1000.0f;
            Serial.printf("[CAL] %.2f / %.2f s | samples: pressure=%d, accel=%d\n",
                          elapsed_s, PRE_LAUNCH_S, pres_cnt, accel_count);
        }

        delay(10);
    }

    // Hand the averaged pad readings to the Kalman core, which derives
    // ground pressure and the axial accel bias and resets the baro buffer.
    calibrate(pres_sum / pres_cnt, accel_sum / accel_count);

    Serial.printf("[CAL] Done. Ground P=%.1f Pa | axial=%s%c | mean_axial=%.4f m/s^2 | accel_bias=%.4f m/s^2 | samples: pressure=%d, accel=%d\n",
                  ground_pressure_pa, axial_axis_sign(), axial_axis_letter(),
                  accel_sum / accel_count, accel_bias_axial, pres_cnt, accel_count);
    Serial.printf("[READY] Waiting for launch. BOOST threshold = %.1f m/s^2 net axial accel.\n", BOOST_THRESH);
    Serial.printf("[READY] Apogee gated: phase=COAST, altitude>%.1f m, confirm=%d samples.\n",
                  MIN_APOGEE_ALT_M, APOGEE_CONFIRM);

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

    // ── Read BMI160 ─────────────────────────────────────────────────────────
    BMI160Data imu = bmi160_read();

    // ── Run the Kalman core (single step) ────────────────────────────────────
    // Replaces the inline baro-smooth / phase-machine / filter / apogee logic
    // below. Logic is identical (see lib/kalman_core/kalman_core.cpp).
    kalman_core::SensorSample sample;
    sample.pres_pa = pres_pa;
    sample.temp_c  = temp_c;
    sample.ax = imu.ax; sample.ay = imu.ay; sample.az = imu.az;
    sample.gx = imu.gx; sample.gy = imu.gy; sample.gz = imu.gz;

    // The original inline code ran the filters AFTER the phase-change serial/
    // EEPROM logging, so those events carry the pre-filter state. Capture it.
    float h_before = xA_h, v_before = xA_v;

    StepResult res = kalman_core::step(sample, dt, (uint32_t)t_ms);

    float baro_alt     = res.baro_alt_m;
    float axial_accel  = res.axial_accel_ms2;
    float net_accel    = res.net_accel_ms2;
    float approx_mach  = res.approx_mach;
    bool  baro_ok      = res.baro_ok;

    // ── Phase-change event handling ──────────────────────────────────────────
    if (res.phase_changed) {
        FlightPhase prev_phase = res.prev_phase;
        serial_phase_change(prev_phase, phase, t_ms, h_before, v_before, net_accel);

        char action[24];
        snprintf(action, sizeof(action), "%s -> %s",
                 phase_name(prev_phase), phase_name(phase));
        eeprom_store_flight_event(t_ms, h_before, phase, action);
    }

    // ── Apogee event handling ────────────────────────────────────────────────
    if (res.apogee_new) {
        Serial.printf("\n*** APOGEE DETECTED: %.2f m at %.3f s | phase=%s | confirm=%d samples | rows=%lu ***\n",
                      apogee_h_m, apogee_t_ms / 1000.0f, phase_name(phase),
                      APOGEE_CONFIRM, samples_logged);
        eeprom_store_flight_event(apogee_t_ms, apogee_h_m,
                                  PHASE_DESCENT,
                                  "APOGEE -> DESCENT");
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
        "%.4f,%.4f,"        // axial_accel, net_accel
        "%.3f,%.3f,%.3f,"   // kf h v a
        "%d,"               // phase
        "%d,%.3f,%lu",      // apogee_detected, apogee_h_m, apogee_t_ms
        t_ms,
        baro_alt, pres_pa, temp_c,
        imu.ax, imu.ay, imu.az,
        imu.gx, imu.gy, imu.gz,
        axial_accel, net_accel,
        xA_h, xA_v, xB_a,
        (int)phase,
        (int)apogee_detected, apogee_h_m, apogee_t_ms
    );
    size_t bytes_written = logFile.println(line);
    sd_write_ok = (bytes_written > 0);
    samples_logged++;
    if (!sd_write_ok) {
        Serial.printf("[SD ERROR] Write failed at t=%.3f s | file=%s\n", t_ms / 1000.0f, filename);
    }

    // Flush every 50 samples (~0.5 s at 100 Hz) to limit SD write latency
    static int flush_count = 0;
    if (++flush_count >= 50) {
        logFile.flush();
        flush_count = 0;
    }

    // ── Serial monitor live activity ─────────────────────────────────────────
    if (t_ms - last_serial_telem_ms >= SERIAL_TELEM_MS) {
        last_serial_telem_ms = t_ms;
        serial_activity(t_ms, baro_alt, pres_pa, temp_c, imu,
                        axial_accel, net_accel, approx_mach, baro_ok);
    }

    if (t_ms - last_serial_sd_ms >= SERIAL_SD_MS) {
        last_serial_sd_ms = t_ms;
        serial_sd_status(t_ms);
    }

    // ── Loop timing: target 100 Hz ────────────────────────────────────────────
    // BMP280 at 25Hz internally; filter runs at IMU rate (100Hz)
    static unsigned long next_loop_us = 0;
    if (next_loop_us == 0) next_loop_us = micros();
    next_loop_us += 10000;  // 10 ms = 100 Hz
    long wait_us = (long)(next_loop_us - micros());
    if (wait_us > 0) delayMicroseconds((uint32_t)wait_us);
}