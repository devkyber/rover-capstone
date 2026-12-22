// Host only. c++ -std=c++17 -Wall -Wextra -Werror test_flight.cpp -o test_flight
#include "LocalFlight.h"
#include <cassert>
#include <cstdio>
#include <cstring>
using Onboard::LocalFlight;
using Onboard::energyAt;

static void near(double actual, double expected) {
    assert(fabs(actual - expected) < 1e-11);
}

static void curve() {
    double j = 0;
    for (const auto &k : Onboard::CurveData::points) {
        assert(energyAt(k.mm, j) && j == k.joules);
    }
    assert(energyAt(120, j));
    near(j, 2.9095718286834855);
    assert(energyAt(350, j));
    near(j, 11.226410867773279);
    assert(energyAt(370.4610566037736, j));
    near(j, 11.945956721311475);
    assert(energyAt((1.0 + 1.3550440251572327) / 2, j));
    near(j, (.0007990296657244595 + .0012185655737704916) / 2);
    assert(!energyAt(-.001, j) && !energyAt(370.462, j) && !energyAt(NAN, j));
}

static void parity() {
    // Python reference: describe(predict(EnergyCurve(), 263747, 243.2, .631, 32, 45)).
    LocalFlight f;
    assert(!f.latest() && !f.current.valid && !f.mmValid && !f.jValid);
    f.sample(10, true, 263747, true, true, 32, 45);
    const auto &p = f.current;
    assert(p.valid && !p.frozen && p.ms == 10 && p.bearingValid);
    near(p.mm, 350.00052277380735);
    near(p.j, 11.226434728120408);
    near(p.kinetic, 7.083880313443977);
    near(p.v, 7.63253527230156);
    near(p.x, 5.037759699929847);
    near(p.y, 3.147941638770092);
    near(p.range, 5.9404174394851905);
    near(p.radius, p.range);
    near(p.bearing, 32);
    near(p.h, 1.4851043598712976);
    near(p.t, 1.1006852388307822);
    near(p.path[7][0], 1.1020099343596539);
    near(p.path[7][1], .6886122334809576);
    near(p.path[7][2], 1.01520805850577);
    near(p.path[16][2], p.h);
    near(p.path[32][0], p.x);
    near(p.path[32][1], p.y);
    near(p.path[32][2], 0);
    f.sample(100, true, 90000, true, true, 30, 50);
    f.event(1, 125, true, -91000);
    assert(p.valid && p.frozen && p.id == 1 && p.ms == 125);
    assert(f.latest() && f.historySize() == 1);
    near(p.az, 30);
    near(p.el, 50);
    near(p.mm, 120.7598477799424);
    near(p.kinetic, 1.84960079323157);
    near(p.range, 1.527478870701846);
    near(p.x, 1.3228355057717647);
    near(p.y, .7637394353509229);
    f.event(1, 127, false, 0);
    f.sample(250, true, 0, false, false, NAN, NAN);
    assert(p.frozen && p.valid && f.historySize() == 1 && f.mm == 0 && f.j == 0);
    near(p.mm, 120.7598477799424);
    f.sample(275, true, 90427, true, true, -90, 35);
    assert(p.valid && !p.frozen && f.latest()->id == 1);
    near(f.mm, 119.99945884831705);
    near(p.x0, f.latest()->x);
    near(p.y0, f.latest()->y);
    near(p.y - p.y0, -1.4467307314013962);
    f.event(2, 280, true, 90427);
    assert(p.frozen && p.valid && f.latest()->id == 2 && f.previous(1)->id == 1);
    f.resetOrigin();
    f.event(2, 280, true, 90427);
    f.sample(300, true, 90427, true, true, 80, 50);
    assert(!f.latest() && p.valid && !p.frozen && p.x0 == 0 && p.y0 == 0);
}

static void ringAndWrap() {
    LocalFlight f;
    f.sample(UINT32_MAX - 70, true, 90427, true, true, 0, 45);
    f.event(UINT32_MAX, 54, true, 90427);
    assert(f.latest() && f.latest()->valid);
    f.sample(60, true, 90427, true, true, 180, 45);
    f.event(1, 61, true, 90427);
    assert(f.current.valid && !f.current.bearingValid && f.current.radius < 1e-6);
    for (uint32_t i = 2; i <= 12; ++i) {
        f.sample(i * 100, true, 90427, true, true, 90, 45);
        f.event(i, i * 100 + 5, true, 90427);
        assert(f.latest() && f.latest()->id == i);
    }
    assert(f.historySize() == LocalFlight::capacity && !f.previous(LocalFlight::capacity));
    for (unsigned i = 0; i < f.historySize(); ++i) assert(f.previous(i)->id == 12 - i);
    near(f.latest()->y, 11 * f.latest()->range);
    f.sample(1300, true, 90427, true, true, 90, 45);
    f.event(14, 1301, true, 90427);
    assert(!f.current.valid && f.latest() && f.latest()->id == 12 && strstr(f.status, "Recalibrate"));
    assert(f.historySize() == LocalFlight::capacity);
}

static void failures() {
    for (int i = 0; i < 10; ++i) {
        LocalFlight f;
        f.sample(100, true, 100000, true, true, 0, 45);
        f.event(1, 110, true, 100000);
        f.sample(200, i != 0, 100000, true, true, i == 1 ? NAN : 20, i == 2 ? 85 : 40);
        if (i == 3) f.sample(215, true, 100000, true, false, 0, 45);
        uint32_t stamp = i == 4 ? 326 : i == 5 ? 199 : 220;
        f.event(2, stamp, i != 6, i == 7 ? 300000 : i == 8 ? 0 : i == 9 ? INT64_MIN : 100000);
        assert(!f.current.valid && f.latest() && f.latest()->id == 1);
        f.sample(400, true, 100000, true, true, 10, 40);
        assert(!f.current.valid && strstr(f.status, "Recalibrate"));
        f.resetOrigin();
        assert(!f.latest() && f.historySize() == 0);
        f.sample(500, true, 100000, true, true, 10, 40);
        assert(f.current.valid && !f.current.frozen && f.current.x0 == 0);
    }
    LocalFlight f;
    f.sample(100, true, 300000, true, true, 0, 45);
    assert(!f.current.valid && f.mmValid && !f.jValid);
    f.sample(200, true, 1, true, true, 0, 45);
    assert(!f.current.valid && f.mmValid && f.jValid && f.j == 0);
    f.sample(250, true, INT64_MAX, true, true, 0, 45);
    assert(!f.current.valid && !f.mmValid && !f.jValid);
    f.sample(300, true, 90000, true, true, 0, 0);
    assert(!f.current.valid);
    f.sample(350, true, 90000, true, true, 181, 45);
    assert(!f.current.valid);
}

int main() {
    curve();
    parity();
    ringAndWrap();
    failures();
    printf("PASS 731 knots, Python parity, multi-hop frame, freeze, invalid samples, history, wrap. LocalFlight=%zu bytes\n",
           sizeof(LocalFlight));
}
