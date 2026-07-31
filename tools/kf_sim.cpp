// kf_sim.cpp
// Native C++ harness that replays a flight-data CSV through the hardware-
// independent Kalman core (lib/kalman_core) one timestamp at a time.
//
// Usage: ./kf_sim <input.csv> <output.csv> [--verbose]

#include "kalman_core.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

// ── Tiny CSV helpers ─────────────────────────────────────────────────────────
// Split one CSV line into fields, honoring simple double-quoted fields and
// stripping CR at line ends. (No embedded-newline support needed here.)
std::vector<std::string> split_csv(const std::string &line) {
    std::vector<std::string> out;
    std::string cur;
    bool in_q = false;
    for (size_t i = 0; i < line.size(); i++) {
        char c = line[i];
        if (c == '\r') continue;           // handle \r line endings
        if (c == '"') { in_q = !in_q; continue; }
        if (c == ',' && !in_q) {
            out.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    out.push_back(cur);
    return out;
}

// Convert a string to float; fallback on failure.
float parse_float(const std::string &s, float fallback) {
    if (s.empty()) return fallback;
    char *end = nullptr;
    double v = strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0') return fallback;
    return (float)v;
}

long long parse_ll(const std::string &s, long long fallback) {
    if (s.empty()) return fallback;
    char *end = nullptr;
    long long v = strtoll(s.c_str(), &end, 10);
    if (end == s.c_str() || *end != '\0') return fallback;
    return v;
}

// One parsed input row (indexed by column name).
struct Row {
    double  time_ms;
    float   pres_pa;
    float   temp_c;
    float   ax, ay, az;
    float   gx, gy, gz;
    float   src_h, src_v, src_a;
    int     src_phase;
    int     src_apogee_det;
    float   src_apogee_h;
    long long src_apogee_t;
};

// Columns we care about, looked up by name in the header.
const char *kCols[] = {
    "time_ms", "baro_pres_pa", "baro_temp_c",
    "imu_ax_ms2", "imu_ay_ms2", "imu_az_ms2",
    "imu_gx_dps", "imu_gy_dps", "imu_gz_dps",
    "kf_h_m", "kf_v_ms", "kf_a_ms2", "phase",
    "apogee_detected", "apogee_h_m", "apogee_t_ms",
};

}  // namespace

int main(int argc, char **argv) {
    if (argc < 3 || argc > 4) {
        fprintf(stderr, "Usage: %s <input.csv> <output.csv> [--verbose]\n", argv[0]);
        return 2;
    }
    const char *in_path  = argv[1];
    const char *out_path = argv[2];
    bool verbose = (argc == 4 && strcmp(argv[3], "--verbose") == 0);

    // ── Read input file ──────────────────────────────────────────────────────
    FILE *fin = fopen(in_path, "rb");
    if (!fin) {
        fprintf(stderr, "error: cannot open input '%s'\n", in_path);
        return 1;
    }
    std::vector<std::string> lines;
    {
        char buf[4096];
        std::string cur;
        while (fgets(buf, sizeof(buf), fin)) {
            cur += buf;
            if (strchr(buf, '\n')) {
                while (!cur.empty() && (cur.back() == '\n' || cur.back() == '\r'))
                    cur.pop_back();
                lines.push_back(cur);
                cur.clear();
            }
        }
        if (!cur.empty()) lines.push_back(cur);
    }
    fclose(fin);

    if (lines.size() < 2) {
        fprintf(stderr, "error: '%s' has no data rows\n", in_path);
        return 1;
    }

    // ── Map header columns by name ──────────────────────────────────────────
    std::vector<std::string> header = split_csv(lines[0]);
    int idx[16];
    for (int i = 0; i < 16; i++) idx[i] = -1;
    for (size_t i = 0; i < header.size(); i++) {
        for (int c = 0; c < 16; c++) {
            if (header[i] == kCols[c]) { idx[c] = (int)i; break; }
        }
    }

    auto col = [&](const std::vector<std::string> &f, int c, float fallback) {
        int j = idx[c];
        return (j >= 0 && (size_t)j < f.size()) ? parse_float(f[j], fallback) : fallback;
    };

    // ── Parse all rows ──────────────────────────────────────────────────────
    std::vector<Row> rows;
    rows.reserve(lines.size() - 1);
    for (size_t L = 1; L < lines.size(); L++) {
        if (lines[L].empty()) continue;   // skip empty lines
        std::vector<std::string> f = split_csv(lines[L]);
        if (f.size() == 1 && f[0].empty()) continue;  // all-empty row
        Row r;
        r.time_ms  = col(f, 0, 0.0f);
        r.pres_pa  = col(f, 1, 101325.0f);
        r.temp_c   = col(f, 2, 0.0f);
        r.ax       = col(f, 3, 0.0f);
        r.ay       = col(f, 4, 0.0f);
        r.az       = col(f, 5, 0.0f);
        r.gx       = col(f, 6, 0.0f);
        r.gy       = col(f, 7, 0.0f);
        r.gz       = col(f, 8, 0.0f);
        r.src_h    = col(f, 9, 0.0f);
        r.src_v    = col(f, 10, 0.0f);
        r.src_a    = col(f, 11, 0.0f);
        auto intCol = [&](int c, long long fb) {
            int j = idx[c];
            return (j >= 0 && (size_t)j < f.size()) ? parse_ll(f[j], fb) : fb;
        };
        r.src_phase = (int)intCol(12, 0);
        r.src_apogee_det = (int)intCol(13, 0);
        r.src_apogee_h = col(f, 14, 0.0f);
        r.src_apogee_t = intCol(15, 0);
        rows.push_back(r);
    }

    if (rows.empty()) {
        fprintf(stderr, "error: '%s' has no parseable data rows\n", in_path);
        return 1;
    }

    // ── Calibration (mirrors firmware setup) ─────────────────────────────────
    // The firmware samples at-rest pad readings for PRE_LAUNCH_S (1 s ≈ 100
    // samples). Replicate by averaging the leading PAD rows (src_phase == 0),
    // capped at 100 samples. This keeps boost samples out of the bias, which
    // would otherwise skew net_accel for the entire flight.
    int ncal = 0;
    for (size_t i = 0; i < rows.size() && ncal < 100; i++) {
        if (rows[i].src_phase == 0) ncal++;
        else break;
    }
    if (ncal < 10) {
        // No meaningful pad section (data starts mid-flight): fall back to the
        // first 100 rows so calibration is still well-defined.
        ncal = (int)rows.size();
        if (ncal > 100) ncal = 100;
    }
    double sum_pres = 0.0, sum_axial = 0.0;
    for (int i = 0; i < ncal; i++) {
        kalman_core::SensorSample s;
        s.pres_pa = rows[i].pres_pa;
        s.temp_c  = rows[i].temp_c;
        s.ax = rows[i].ax; s.ay = rows[i].ay; s.az = rows[i].az;
        s.gx = rows[i].gx; s.gy = rows[i].gy; s.gz = rows[i].gz;
        sum_pres  += rows[i].pres_pa;
        sum_axial += kalman_core::compute_axial(s);
    }
    float mean_pres  = (float)(sum_pres  / ncal);
    float mean_axial = (float)(sum_axial / ncal);
    kalman_core::calibrate(mean_pres, mean_axial);

    // ── Run simulation, writing output ───────────────────────────────────────
    FILE *fout = fopen(out_path, "wb");
    if (!fout) {
        fprintf(stderr, "error: cannot open output '%s'\n", out_path);
        return 1;
    }
    fprintf(fout,
        "time_ms,sim_baro_alt_m,sim_axial_accel_ms2,sim_net_accel_ms2,"
        "sim_kf_h_m,sim_kf_v_ms,sim_kf_a_ms2,sim_phase,sim_apogee_detected,"
        "sim_apogee_h_m,sim_apogee_t_ms,src_kf_h_m,src_kf_v_ms,src_kf_a_ms2,"
        "src_phase,src_apogee_detected,src_apogee_h_m,src_apogee_t_ms,event\n");

    int   src_apogee_first_idx = -1;
    double max_diff = -1.0;
    double max_diff_t = 0.0;

    for (size_t i = 0; i < rows.size(); i++) {
        const Row &r = rows[i];

        float dt;
        if (i == 0) {
            dt = 0.01f;
        } else {
            dt = (float)((r.time_ms - rows[i - 1].time_ms) / 1000.0);
        }
        if (dt <= 0.0f || dt > 0.5f) dt = 0.01f;

        kalman_core::SensorSample s;
        s.pres_pa = r.pres_pa;
        s.temp_c  = r.temp_c;
        s.ax = r.ax; s.ay = r.ay; s.az = r.az;
        s.gx = r.gx; s.gy = r.gy; s.gz = r.gz;

        kalman_core::StepResult res = kalman_core::step(s, dt, (uint32_t)r.time_ms);

        if (r.src_apogee_det != 0 && src_apogee_first_idx < 0)
            src_apogee_first_idx = (int)i;

        double t = r.time_ms / 1000.0;
        if (res.apogee_new) {
            printf("*** APOGEE DETECTED: h=%.2f m at t=%.2f s | confirm=%d samples ***\n",
                   kalman_core::apogee_h_m, t, kalman_core::APOGEE_CONFIRM);
        }
        if (res.phase_changed) {
            printf(">>> PHASE CHANGE: %s -> %s at t=%.2f | h=%.2f v=%.2f a=%.2f\n",
                   kalman_core::phase_name(res.prev_phase),
                   kalman_core::phase_name(kalman_core::phase),
                   t, kalman_core::xA_h, kalman_core::xA_v, kalman_core::xB_a);
        }

        if (verbose) {
            printf("t=%.2f | %-7s | h=%.2f | v=%.2f | aKF=%.2f | baro=%.2f | "
                   "net=%.2f | %s | %s\n",
                   t,
                   kalman_core::phase_name(kalman_core::phase),
                   kalman_core::xA_h, kalman_core::xA_v, kalman_core::xB_a,
                   res.baro_alt_m, res.net_accel_ms2,
                   res.baro_ok ? "BARO_OK" : "BARO_SKIPPED",
                   kalman_core::apogee_detected ? "APOGEE_LOCKED" : "APOGEE_NONE");
        }

        // Max |sim_kf_h - src_kf_h|
        double diff = fabs((double)kalman_core::xA_h - (double)r.src_h);
        if (diff > max_diff) {
            max_diff = diff;
            max_diff_t = r.time_ms;
        }

        // event column
        std::string event;
        if (res.apogee_new) {
            event = "APOGEE_DETECTED";
        } else if (res.phase_changed) {
            event = std::string(kalman_core::phase_name(res.prev_phase)) + "->" +
                    kalman_core::phase_name(kalman_core::phase);
        }

        fprintf(fout,
            "%.1f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%.4f,%d,"
            "%.4f,%.4f,%.4f,%d,%d,%.4f,%d,%s\n",
            r.time_ms,
            res.baro_alt_m, res.axial_accel_ms2, res.net_accel_ms2,
            kalman_core::xA_h, kalman_core::xA_v, kalman_core::xB_a,
            (int)kalman_core::phase,
            kalman_core::apogee_detected ? 1 : 0,
            kalman_core::apogee_h_m,
            (int)kalman_core::apogee_t_ms,
            r.src_h, r.src_v, r.src_a,
            r.src_phase, r.src_apogee_det, r.src_apogee_h,
            (int)r.src_apogee_t,
            event.c_str());
    }
    fclose(fout);

    // ── Summary ──────────────────────────────────────────────────────────────
    printf("=== SUMMARY ===\n");
    printf("input: %s (%zu rows)\n", in_path, rows.size());
    printf("calibration: %d samples | mean_pres=%.2f Pa | accel_bias=%.4f m/s^2\n",
           ncal, mean_pres, kalman_core::accel_bias_axial);
    printf("final phase: %s\n", kalman_core::phase_name(kalman_core::phase));
    printf("sim apogee: detected=%d h=%.2f m t=%u ms\n",
           kalman_core::apogee_detected ? 1 : 0,
           kalman_core::apogee_h_m, kalman_core::apogee_t_ms);
    if (src_apogee_first_idx >= 0) {
        const Row &sr = rows[src_apogee_first_idx];
        printf("src apogee: detected=%d h=%.2f m t=%lld ms\n",
               sr.src_apogee_det, sr.src_apogee_h, sr.src_apogee_t);
    } else {
        printf("src apogee: (none)\n");
    }
    printf("max |sim_kf_h - src_kf_h| = %.4f m at t=%.1f ms\n", max_diff, max_diff_t);
    printf("output: %s\n", out_path);

    return 0;
}
