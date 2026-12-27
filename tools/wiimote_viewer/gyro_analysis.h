#ifndef WIIMOTE_VIEWER_GYRO_ANALYSIS_H
#define WIIMOTE_VIEWER_GYRO_ANALYSIS_H

#include "../../wiimote_gyro.h"
#include <algorithm>
#include <array>
#include <cmath>

// Diagnostic estimates relative to Main's current projection, not factory
// calibration. Translation and imperfect camera optics remain confounders.
struct GyroAnalysis {
    static constexpr double units = 8192.0 * 9.0 / 440.0;
    static constexpr double radians = 0.017453292519943295;
    using Pair = std::array<std::array<double, 2>, 2>;
    struct Fit {
        double xx = 0, xy = 0, yy = 0;
        unsigned positive = 0, negative = 0;
        double gain() const { return xx > 0 ? xy / xx : 0; }
        double correlation() const { return xx > 0 && yy > 0 ? xy / sqrt(xx * yy) : 0; }
        bool consistent() const {
            return positive >= 6 && negative >= 6 && positive + negative >= 24 &&
                fabs(correlation()) >= 0.95 && fabs(gain()) >= 0.1 && fabs(gain()) <= 10;
        }
    };
    wiimote_gyro_state calibration;
    wiimote_gyro_state overlay;
    Fit fit[3]; // evdev RX=yaw, RY=roll, RZ=pitch, as interpreted by Main.
    int raw[3] = {};
    double rate[3] = {}, previous_rate[3] = {}, integral[3] = {};
    Pair anchor = {}, latest_pair = {};
    Pair overlay_pair = {};
    uint64_t last_sample = 0, window_start = 0;
    bool fresh = false, have_pair = false;
    bool overlay_valid = false, overlay_ir_visible = false;
    std::array<double, 2> ir_delta = {};
    bool have_ir_delta = false;
    bool window_acceleration_ok = true;
    unsigned accepted = 0, rejected = 0;
    const char *status = "Keep still on a table to learn gyro zero";
    GyroAnalysis() { calibration.reset(); overlay.reset(); }
    void reset() { *this = GyroAnalysis(); }
    void break_window() { window_start = 0; window_acceleration_ok = true; for (double &v : integral) v = 0; }

    // Same focal length, axis mapping, signs and inverse camera rotation as
    // Main. Inputs are bias-corrected, nominal gyro angles in RX/RY/RZ order.
    static bool project(const Pair &pair, const double angles[3], Pair &out) {
        double w[3] = {angles[2], -angles[0], angles[1]};
        double angle = sqrt(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]);
        if (angle < 1e-12) { out = pair; return true; }
        for (double &v : w) v /= angle;
        double c = cos(angle), s = sin(angle);
        for (int i = 0; i < 2; ++i) {
            double v[3] = {pair[i][0] - 512, pair[i][1] - 384, 1280};
            double cross[3] = {w[1]*v[2]-w[2]*v[1], w[2]*v[0]-w[0]*v[2], w[0]*v[1]-w[1]*v[0]};
            double dot = w[0]*v[0] + w[1]*v[1] + w[2]*v[2], result[3];
            for (int a = 0; a < 3; ++a) result[a] = v[a]*c - cross[a]*s + w[a]*dot*(1-c);
            if (result[2] < 320) return false;
            out[i] = {{512 + 1280 * result[0] / result[2], 384 + 1280 * result[1] / result[2]}};
            if (!std::isfinite(out[i][0]) || !std::isfinite(out[i][1])) return false;
        }
        return true;
    }
    bool reject(const char *reason) { status = reason; ++rejected; return false; }
    bool observe(const Pair &start, const Pair &end, const double angles[3]) {
        unsigned axis = 0;
        for (unsigned a = 1; a < 3; ++a) if (fabs(angles[a]) > fabs(angles[axis])) axis = a;
        double other = 0;
        for (unsigned a = 0; a < 3; ++a) if (a != axis) other += fabs(angles[a]);
        if (fabs(angles[axis]) < 0.15 * radians) { status = "Rotate gently, one axis at a time"; return false; }
        if (fabs(angles[axis]) > 12 * radians || fabs(angles[axis]) < 4 * other)
            return reject("Rejected: fast or mixed-axis motion");
        auto separation = [](const Pair &p) { return hypot(p[1][0]-p[0][0], p[1][1]-p[0][1]); };
        double length = separation(start);
        if (length < 20 || fabs(separation(end) - length) > 0.03 * length)
            return reject("Rejected: bar distance changed");
        for (int i = 0; i < 2; ++i) {
            if (end[i][0] < 12 || end[i][0] > 1011 || end[i][1] < 12 || end[i][1] > 755 ||
                hypot(end[i][0]-start[i][0], end[i][1]-start[i][1]) > 100)
                return reject("Rejected: edge, jump or excessive motion");
        }
        double isolated[3] = {}; isolated[axis] = angles[axis];
        Pair predicted;
        if (!project(start, isolated, predicted)) return reject("Rejected: invalid projection");
        double xx = 0, xy = 0, yy = 0;
        for (int i = 0; i < 2; ++i) for (int a = 0; a < 2; ++a) {
            double x = predicted[i][a] - start[i][a], y = end[i][a] - start[i][a];
            xx += x*x; xy += x*y; yy += y*y;
        }
        if (xx < 4 || yy < 4) return reject("Rejected: insufficient IR movement");
        double gain = xy / xx;
        if (fabs(gain) < 0.1 || fabs(gain) > 10 || xy*xy < 0.85 * xx*yy)
            return reject("Rejected: IR and gyro disagree spatially");
        fit[axis].xx += xx; fit[axis].xy += xy; fit[axis].yy += yy;
        if (angles[axis] > 0) ++fit[axis].positive; else ++fit[axis].negative;
        ++accepted;
        status = "Collect both directions; rotate without sliding";
        return true;
    }
    void sample(const int values[3], const int *acceleration, const int (*points)[2], uint64_t now) {
        for (int a = 0; a < 3; ++a) if (values[a] < -400000 || values[a] > 400000) {
            fresh = overlay_valid = false; break_window(); status = "Invalid gyro sample"; return;
        }
        bool gap = last_sample && (now <= last_sample || now - last_sample > 50000);
        if (points) {
            calibration.anchor(points, now);
            for (int i = 0; i < 2; ++i) for (int a = 0; a < 2; ++a) latest_pair[i][a] = points[i][a];
            have_pair = true;
        } else { calibration.lost(); have_ir_delta = false; }
        calibration.sample(values, now, acceleration);
        for (int a = 0; a < 3; ++a) {
            raw[a] = values[a];
            rate[a] = calibration.ready ? (values[a] - calibration.bias[a]) / units : 0;
        }
        fresh = true;
        // Compare positions at the SAME time, instead of extrapolating the
        // current IR pair into the future. Periodic visible-IR anchors bound
        // drift, while a full second exposes direction/gain disagreement.
        if (!calibration.ready || gap) overlay_valid = false;
        if (calibration.ready && points && (!overlay_valid || !overlay_ir_visible ||
            now - overlay.last_ir >= 1000000)) {
            overlay.reset();
            overlay.ready = true;
            overlay.anchor(points, now);
            overlay.lost(); // No independent bias adaptation in this comparison.
            overlay_pair = latest_pair;
            overlay_valid = true;
        }
        if (calibration.ready && overlay_valid) {
            for (int a = 0; a < 3; ++a) overlay.bias[a] = calibration.bias[a];
            overlay.sample(values, now);
            int predicted[2][2];
            if (overlay.predict(now, 1000, predicted))
                for (int i = 0; i < 2; ++i) for (int a = 0; a < 2; ++a) overlay_pair[i][a] = predicted[i][a];
            if (now - overlay.last_ir > 1000000) overlay_valid = false;
        }
        overlay_ir_visible = points != nullptr;
        if (!calibration.ready || !points || gap) {
            break_window();
            status = !calibration.ready ? "Keep still on a table to learn gyro zero" :
                (!points ? "IR lost: rates visible, analysis paused" : "Sample gap: analysis restarted");
        } else {
            if (window_start) {
                double dt = (now - last_sample) / 1000000.0;
                for (int a = 0; a < 3; ++a) integral[a] += (rate[a] + previous_rate[a]) * 0.5 * dt * radians;
                if (acceleration) {
                    double g2 = 0;
                    for (int a = 0; a < 3; ++a) g2 += double(acceleration[a]) * acceleration[a];
                    if (g2 < 85*85 || g2 > 115*115) window_acceleration_ok = false;
                }
            }
            if (window_start && now - window_start >= 100000) {
                for (int a = 0; a < 2; ++a) ir_delta[a] = ((latest_pair[0][a] + latest_pair[1][a]) -
                    (anchor[0][a] + anchor[1][a])) * 0.5;
                have_ir_delta = true;
                if (window_acceleration_ok) observe(anchor, latest_pair, integral);
                else reject("Rejected: strong acceleration");
                break_window();
            }
            if (!window_start) { window_start = now; anchor = latest_pair; }
        }
        for (int a = 0; a < 3; ++a) previous_rate[a] = rate[a];
        last_sample = now;
    }
};
#endif
