#pragma once
#include <math.h>
#include <stdint.h>
#include "EnergyTable.h"

// Passive estimates in a calibrated frame. +X is initial forward, +Y right,
// +Z up. An observed release is not proof of takeoff or actual displacement.
namespace Onboard {

struct Prediction {
    bool valid, frozen;
    uint32_t id, ms;
    double az, el, mm, j, kinetic, v, x0, y0, x, y, h, t, range, radius, bearing;
    bool bearingValid;
    double path[33][3];
};

// Exact knots and piecewise linear interpolation, without extrapolation.
inline bool energyAt(double mm, double &joules) {
    const auto *p = CurveData::points;
    unsigned lo = 0, hi = CurveData::count - 1;
    if (!(mm >= p[0].mm && mm <= p[hi].mm)) return false;
    while (lo < hi) {
        const unsigned mid = (lo + hi) / 2;
        if (p[mid].mm < mm) lo = mid + 1;
        else hi = mid;
    }
    if (p[lo].mm == mm) joules = p[lo].joules;
    else {
        const auto &a = p[lo - 1], &b = p[lo];
        const double f = (mm - a.mm) / (b.mm - a.mm);
        joules = a.joules + f * (b.joules - a.joules);
    }
    return true;
}

// Keep one instance in static storage. Single writer, fixed memory, no device I/O.
struct LocalFlight {
    static constexpr unsigned capacity = 4;
    static constexpr double massG = 243.2, efficiency = 0.631;
    static constexpr double mmPerCount = 3.14159265358979323846 * 5.0 / 11836.92;
    static constexpr uint32_t maxPoseAgeMs = 125;

    Prediction current{};
    bool mmValid = false, jValid = false;
    double mm = 0, j = 0;
    const char *status = "Waiting for telemetry.";

    void resetOrigin() {
        // Do not replay the last observation when the operator recalibrates.
        originX = originY = mm = j = 0;
        count = next = 0;
        lost = poseReady = mmValid = jValid = false;
        clearCurrent();
        status = "Waiting for calibration.";
    }

    unsigned historySize() const { return count; }
    const Prediction *previous(unsigned index) const {
        return index < count ? &history[(next + capacity - 1 - index) % capacity] : nullptr;
    }
    const Prediction *latest() const { return previous(0); }

    // Pass false for poseValid on every stale, missing or disturbed IMU sample.
    // The sample and event stamps share the same wrapping millisecond clock.
    void sample(uint32_t ms, bool countsValid, int64_t counts, bool seen,
                bool poseValid, double az, double el) {
        observe(countsValid, counts);
        if (lost) return;
        poseReady = false;
        if (current.valid && current.frozen && !seen) return;
        if (!mmValid) return waiting("No load reference.");
        if (!jValid) return waiting("Outside energy table.");
        if (!poseValid || !(az >= -180 && az <= 180 && el > 0 && el < 85))
            return waiting("Waiting for a calibrated heading and elevation.");
        poseReady = true;
        poseMs = ms;
        poseAz = az;
        poseEl = el;
        if (!seen) return waiting("Ready for a new load.");
        if (!(j > 0)) return waiting("No stored energy.");
        if (current.valid && !current.frozen && current.mm == mm &&
                current.az == az && current.el == el) {
            current.ms = ms;
            return;
        }
        if (!solve(lastId, ms, false)) return waiting("No valid prediction.");
        status = "Live preview";
    }

    // Call once on each new observation, before processing post-event IMU data.
    void event(uint32_t id, uint32_t ms, bool countsValid, int64_t counts) {
        if (id == lastId) return;
        const uint32_t expected = lastId == UINT32_MAX ? 1u : lastId + 1u;
        const bool skipped = !id || (lastId && id != expected);
        lastId = id;
        if (lost) return;
        if (skipped) return invalidate("Missed a jump. Recalibrate.");
        if (!poseReady || uint32_t(ms - poseMs) > maxPoseAgeMs)
            return invalidate("No fresh pre-release pose. Recalibrate.");
        poseReady = false;
        observe(countsValid, counts);
        if (!jValid || !(j > 0) || !solve(id, ms, true))
            return invalidate("Invalid release data. Recalibrate.");
        history[next] = current;
        next = (next + 1) % capacity;
        if (count < capacity) ++count;
        originX = current.x;
        originY = current.y;
        status = "Frozen at release";
    }

private:
    Prediction history[capacity]{};
    unsigned count = 0, next = 0;
    uint32_t lastId = 0, poseMs = 0;
    double originX = 0, originY = 0, poseAz = 0, poseEl = 0;
    bool poseReady = false, lost = false;

    void clearCurrent() {
        // Invalid fields have no meaning. Avoid clearing the 33-point array on
        // every IMU tick while waiting for a first observation.
        current.valid = current.frozen = current.bearingValid = false;
    }
    void waiting(const char *why) {
        clearCurrent();
        status = why;
    }
    void invalidate(const char *why) {
        lost = true;
        poseReady = false;
        // Keep the last valid observations available for read-only inspection.
        // Only a new calibration discards the old frame and its history.
        originX = originY = 0;
        waiting(why);
    }
    void observe(bool valid, int64_t counts) {
        if (!valid || counts < -int64_t(UINT32_MAX) || counts > int64_t(UINT32_MAX)) {
            mmValid = jValid = false;
            mm = j = 0;
            return;
        }
        const double distance = fabs(double(counts)) * mmPerCount;
        if (mmValid && mm == distance) return;
        mmValid = true;
        mm = distance;
        j = 0;
        jValid = energyAt(mm, j);
    }
    bool solve(uint32_t id, uint32_t ms, bool freeze) {
        // Equal takeoff and landing heights, no aerodynamic drag.
        constexpr double rad = 3.14159265358979323846 / 180.0;
        constexpr double gravity = 9.80665;
        Prediction &p = current;
        p.valid = false;
        p.id = id;
        p.ms = ms;
        p.frozen = freeze;
        p.az = poseAz;
        p.el = poseEl;
        p.mm = mm;
        p.j = j;
        p.kinetic = efficiency * j;
        p.v = sqrt(2 * p.kinetic / (massG / 1000));
        const double vertical = p.v * sin(p.el * rad);
        p.t = 2 * vertical / gravity;
        p.h = vertical * vertical / (2 * gravity);
        const double distance = p.v * cos(p.el * rad) * p.t;
        if (!(distance > 0)) return false;
        p.x0 = originX;
        p.y0 = originY;
        p.x = p.x0 + distance * cos(p.az * rad);
        p.y = p.y0 + distance * sin(p.az * rad);
        if (!isfinite(p.x) || !isfinite(p.y)) return false;
        const double dx = p.x - p.x0, dy = p.y - p.y0;
        p.range = hypot(dx, dy);
        p.radius = hypot(p.x, p.y);
        p.bearingValid = p.radius > 1e-6;
        p.bearing = p.bearingValid ? atan2(p.y, p.x) / rad : 0;
        for (unsigned i = 0; i <= 32; ++i) {
            const double f = i / 32.0;
            p.path[i][0] = p.x0 + f * dx;
            p.path[i][1] = p.y0 + f * dy;
            p.path[i][2] = 4 * p.h * f * (1 - f);
        }
        p.valid = true;
        return true;
    }
};
}  // namespace Onboard
