// the plan's validation tests ("Validation tests"), run headless with --test. Each prints what it
// measured next to what the real car does (published road tests) or what the plan expects, and says
// where it lands. A test can also write its run as CSV telemetry (--csv dir).
#pragma once
#include "cars.hpp"
#include "telemetry.hpp"
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>

namespace cs {

struct testContext {
    std::string car = "lfa";
    engineKind engine = engineKind::automatic;
    std::string csvDir;          // empty: no telemetry
    double dt = 0.001;
    bool quiet = false;
};

struct testReport {
    int pass = 0, warn = 0, fail = 0;
    // within [lo, hi]: ok; within the wider [lo2, hi2]: close; else off
    void line(const char *what, double v, const char *unit, double lo, double hi, const char *ref, double slack = 0.10) {
        double span = std::max(std::fabs(hi - lo), 0.05 * std::max(std::fabs(lo), std::fabs(hi)));
        const char *tag;
        if (v >= lo && v <= hi) { tag = "ok"; pass++; }
        else if (v >= lo - slack / 0.10 * 0.5 * span && v <= hi + slack / 0.10 * 0.5 * span) { tag = "close"; warn++; }
        else { tag = "OFF"; fail++; }
        std::printf("  %-40s %9.2f %-6s  ref %-34s [%s]\n", what, v, unit, ref, tag);
    }
    void info(const char *what, double v, const char *unit, const char *note = "") {
        std::printf("  %-40s %9.2f %-6s  %s\n", what, v, unit, note);
    }
};

// ------------------------------------------------------------------------------------------------
// drivers

// throttle and brake to hold a speed
struct speedController {
    double kp = 0.6, ki = 0.25, integ = 0.0;
    void control(controls &c, double vNow, double vWant, double dt) {
        double e = vWant - vNow;
        integ = clampd(integ + e * ki * dt, -0.3, 0.8);
        double u = kp * e + integ;
        c.throttle = clampd(u, 0.0, 1.0);
        c.brake = clampd(-u * 0.5, 0.0, 1.0);
    }
};

// follows a circle of radius R (counter-clockwise, centre on the car's left at the start) by pure
// pursuit, with a little integral action on the radius error so it holds the line when the car slips
struct circleDriver {
    double R;
    vec3 centre;
    double integ = 0.0;
    circleDriver(const vehicle &car, double radius) : R(radius) {
        mat3 Rm = car.q.matrix();
        centre = car.pos + Rm.col(1) * radius;
        centre.z = 0.0;
    }
    double radiusNow(const vehicle &car) const { return std::hypot(car.pos.x - centre.x, car.pos.y - centre.y); }
    // steering-wheel angle
    double steer(const vehicle &car, double dt) {
        vec3 d{car.pos.x - centre.x, car.pos.y - centre.y, 0.0};
        double th = std::atan2(d.y, d.x);
        double v = std::max(car.speed(), 3.0);
        double Ld = std::max(6.0, 0.5 * v);
        double tt = th + Ld / R;
        vec3 target{centre.x + R * std::cos(tt), centre.y + R * std::sin(tt), 0.0};
        mat3 Rt = car.q.matrix().transposed();
        vec3 tb = Rt * (target - car.pos);
        double alpha = std::atan2(tb.y, tb.x);
        double err = radiusNow(car) - R;                  // outside: positive, steer more
        integ = clampd(integ + err * 0.002 * dt * 60.0, -0.05, 0.05);
        double road = std::atan(2.0 * car.P.wheelbase * std::sin(alpha) / Ld) + integ;
        return road * car.P.steering.ratio;
    }
};

struct testRunner {
    testContext ctx;
    testReport rep;
    std::unique_ptr<vehicle> fresh() {
        auto v = makeCar(ctx.car, ctx.engine);
        v->dt = ctx.dt;
        return v;
    }
    std::unique_ptr<telemetry> csv(const std::string &name) {
        if (ctx.csvDir.empty()) return nullptr;
        return std::make_unique<telemetry>(ctx.csvDir + "/" + name + ".csv");
    }
    // let the car settle on its springs (and the engine idle) for a while
    void settle(vehicle &car, double seconds, controls c = {}) {
        int n = static_cast<int>(seconds / car.dt);
        for (int i = 0; i < n; i++) car.step(c);
    }

    // ------------------------------------------------------------------------------------------
    void staticLoads() {
        std::printf("\n[static] at rest on flat ground\n");
        auto car = fresh();
        settle(*car, 2.0);
        double fz = 0, ff = 0;
        for (int i = 0; i < 4; i++) fz += car->c[i].Fz;
        ff = car->c[FL].Fz + car->c[FR].Fz;
        rep.line("front share of the weight", 100.0 * ff / fz, "%", 47.5, 50.5, "Lexus 48:52 dry, Edmunds 50.1 with fuel");
        rep.line("total tyre load / weight", fz / (car->P.mass * G), "", 0.999, 1.001, "1 (static balance)");
        double r, p, y;
        car->attitude(r, p, y);
        rep.line("pitch at rest", p / DEG, "deg", -0.05, 0.05, "0 (design ride height)");
        rep.line("suspension travel from design, front", car->c[FL].s * 1000, "mm", -1, 1, "0");
        rep.info("CG height", car->P.cgHeight, "m", "estimate");
    }

    void slope() {
        std::printf("\n[slope] parked on a 20%% grade, brake pedal at 40%%, 60 s\n");
        auto car = fresh();
        car->env = environment::slope(0.20);
        controls c;
        c.brake = 0.4;
        settle(*car, 3.0, c);
        vec3 p0 = car->pos;
        settle(*car, 60.0, c);
        double creep = len(car->pos - p0);
        rep.line("creep in 60 s", creep * 1000, "mm", 0, 1, "plan: < 1 mm");
    }

    // coast in neutral (clutch pressed) from v0 down to v1, fitting F = A + C v^2 to the deceleration
    // times the car's effective mass (with the wheels' rotating inertia)
    void coastFit(double v0, double v1, const char *name, double &A, double &C, bool &wing) {
        auto car = fresh();
        car->setSpeed(v0);
        controls c;
        c.automatic = false;
        c.clutchPedal = true;
        auto log = csv(name);
        double mEff = car->P.mass;
        for (int i = 0; i < 4; i++) mEff += car->axle(i).wheelInertia / sq(car->c[i].Re);
        settle(*car, 0.5, c);
        wing = car->wingUp;
        std::vector<std::pair<double, double>> s;
        double vPrev = car->vLong();
        int k = 0;
        while (car->vLong() > v1 && car->time < 300) {
            car->step(c);
            if (log) log->row(*car, c);
            if (++k % 200 == 0) {
                double v = car->vLong();
                s.push_back({0.5 * (v + vPrev), (vPrev - v) / (200 * car->dt) * mEff});
                vPrev = v;
            }
        }
        double n = s.size(), sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (auto &p : s) { double x = p.first * p.first; sx += x; sy += p.second; sxx += x * x; sxy += x * p.second; }
        C = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        A = (sy - C * sx) / n;
    }

    void coastdown() {
        std::printf("\n[coastdown] in neutral: 140 -> 45 km/h (wing up), 78 -> 20 km/h (wing down)\n");
        double A1, C1, A2, C2;
        bool w1, w2;
        coastFit(140 * KMH, 45 * KMH, "coastdown_wing_up", A1, C1, w1);
        coastFit(78 * KMH, 20 * KMH, "coastdown_wing_down", A2, C2, w2);
        auto car = fresh();
        double cDown = 0.5 * car->P.aero.rho * car->P.aero.CdA;
        double cWing = 0.5 * car->P.aero.rho * (car->P.aero.CdA + car->P.aero.wingCdA);
        rep.line("aero drag C v^2, wing down (Cd A from fit)", C2 / (0.5 * car->P.aero.rho), "m2", 0.95 * 0.59, 1.08 * 0.59, "Cd 0.31 x 1.9 m2 = 0.59");
        rep.line("aero drag C v^2, wing up (Cd A from fit)", C1 / (0.5 * car->P.aero.rho), "m2", 0.95 * cWing / (0.5 * car->P.aero.rho),
                 1.08 * cWing / (0.5 * car->P.aero.rho), "0.59 + wing (estimate)");
        rep.line("rolling resistance A, wing down", A2, "N", 120, 260, "crr ~0.010-0.012 of the weight");
        (void)cDown; (void)w1; (void)w2; (void)A1;
    }

    // full throttle from rest; lc: launch control (brake and throttle together, then let go)
    struct accelResult { double t60 = -1, t100 = -1, t160 = -1, t200 = -1, tq = -1, vq = 0, tkm = -1, vmax = 0; };
    accelResult accelRun(bool lc, const char *name, double seconds = 40.0) {
        auto car = fresh();
        controls c;
        settle(*car, 0.5, c);
        if (lc) {
            c.brake = 1.0;
            c.throttle = 1.0;
            settle(*car, 2.0, c);
        }
        c.brake = 0.0;
        c.throttle = 1.0;
        auto log = csv(name);
        accelResult r;
        double t0 = car->time, x0 = car->pos.x;
        // a magazine's 1 ft rollout: the clock starts once the car has moved 0.3 m
        double tRoll = -1;
        while (car->time - t0 < seconds) {
            car->step(c);
            if (log) log->row(*car, c);
            double v = car->vLong(), t = car->time - t0, x = car->pos.x - x0;
            if (tRoll < 0 && x > 0.3048) tRoll = t;
            if (r.t60 < 0 && v > 60 * 0.44704) r.t60 = t - tRoll;
            if (r.t100 < 0 && v > 100 * KMH) r.t100 = t;
            if (r.t160 < 0 && v > 160 * KMH) r.t160 = t;
            if (r.t200 < 0 && v > 200 * KMH) r.t200 = t;
            if (r.tq < 0 && x > 402.336) { r.tq = t; r.vq = v; }
            if (r.tkm < 0 && x > 1000.0) r.tkm = t;
            r.vmax = std::max(r.vmax, v);
        }
        return r;
    }

    void acceleration() {
        std::printf("\n[acceleration] full throttle from rest, automatic, traction control on\n");
        accelResult a = accelRun(true, "accel_launch");
        rep.line("0-100 km/h, launch control", a.t100, "s", 3.7, 4.1, "Lexus 3.7; Edmunds 0-60 mph 3.9 without rollout");
        rep.line("0-60 mph (1 ft rollout), launch control", a.t60, "s", 3.6, 3.8, "Edmunds 3.6, C&D 3.6, MT 3.8");
        rep.line("quarter mile", a.tq, "s", 11.6, 11.8, "Edmunds 11.63, C&D 11.7, MT 11.8");
        rep.line("quarter mile trap speed", a.vq / 0.44704, "mph", 123, 125.5, "Edmunds 123.2, MT 124, C&D 125");
        rep.info("0-160 km/h", a.t160, "s");
        rep.line("0-200 km/h", a.t200, "s", 10.0, 11.5, "tests ~11 (engine_simulator carSpec 9.5-12.5)");
        rep.info("standing kilometre", a.tkm, "s");
        accelResult b = accelRun(false, "accel_no_launch", 8.0);
        rep.line("0-100 km/h, no launch control", b.t100, "s", 3.8, 4.4, "a few tenths behind the launch-control run");
    }

    void topSpeed() {
        std::printf("\n[top speed] full throttle from 200 km/h in the automatic, 60 s\n");
        auto car = fresh();
        car->setSpeed(200 * KMH);
        controls c;
        c.throttle = 1.0;
        auto log = csv("topspeed");
        double vmax = 0, rpmAt = 0;
        int gAt = 0;
        for (int i = 0; i < static_cast<int>(60.0 / car->dt); i++) {
            car->step(c);
            if (log && i % 10 == 0) log->row(*car, c);
            if (car->vLong() > vmax) { vmax = car->vLong(); rpmAt = car->pt->rpm(); gAt = car->pt->gear(); }
        }
        rep.line("top speed", vmax / KMH, "km/h", 320, 330, "Lexus 325");
        char note[64];
        std::snprintf(note, sizeof note, "in gear %d (Lexus: 6th, limiter 9000 rpm)", gAt);
        rep.info("rpm at top speed", rpmAt, "rpm", note);
    }

    struct brakeResult { double d100 = 0, d60 = 0, peakG = 0, meanG = 0; bool locked = false; };
    brakeResult brakeRun(double vStart, bool abs, const char *name, double pedal = 1.0) {
        auto car = fresh();
        car->setSpeed(vStart);
        controls c;
        settle(*car, 0.3, c);    // let the tyres and suspension settle at speed
        car->setSpeed(vStart);
        c.brake = pedal;
        c.abs = abs;
        auto log = csv(name);
        brakeResult r;
        vec3 p0 = car->pos;
        double t0 = car->time;
        while (car->vLong() > 0.05 && car->time - t0 < 20) {
            car->step(c);
            if (log) log->row(*car, c);
            r.peakG = std::max(r.peakG, -car->accelBody().x / G);
            for (int i = 0; i < 4; i++) r.locked |= car->c[i].locked && car->vLong() > 5;
        }
        r.d100 = len(car->pos - p0);
        r.meanG = sq(vStart) / (2 * r.d100) / G;
        return r;
    }

    void braking() {
        std::printf("\n[braking] full pedal in a straight line\n");
        brakeResult a = brakeRun(100 * KMH, true, "brake_100_abs");
        rep.line("100-0 km/h, ABS", a.d100, "m", 32.3, 34.0, "AutoZeitung 32.3-33.5");
        rep.info("  mean deceleration", a.meanG, "g");
        brakeResult m = brakeRun(60 * 0.44704, true, "brake_60mph_abs");
        rep.line("60-0 mph, ABS", m.d100 / 0.3048, "ft", 94, 106, "MT 94, Edmunds 106");
        brakeResult s = brakeRun(70 * 0.44704, true, "brake_70mph_abs");
        rep.line("70-0 mph, ABS", s.d100 / 0.3048, "ft", 128, 165, "C&D 164; MT/Edmunds 60-0 scale to 128-144");
        brakeResult b = brakeRun(100 * KMH, false, "brake_100_locked");
        rep.line("100-0 km/h, ABS off (wheels lock)", b.d100, "m", 1.10 * a.d100, 1.30 * a.d100, "plan: 10-30% longer than with ABS");
        rep.info("  wheels locked", b.locked ? 1 : 0, "", "1: yes");
    }

    void skidpad() {
        std::printf("\n[skidpad] 300 ft (91.4 m) circle, speed raised 0.1 m/s each second\n");
        auto car = fresh();
        car->setSpeed(8.0);
        circleDriver drv(*car, 45.72);
        speedController sc;
        controls c;
        auto log = csv("skidpad");
        double vWant = 8.0;
        // steady points: (ay, road steer - L/R, roll, beta)
        std::vector<std::array<double, 4>> pts;
        double best = 0.0, win = 0.0, winN = 0;
        double ayF = 0.0;
        int lost = 0;
        for (int i = 0; car->time < 220.0; i++) {
            c.steer = drv.steer(*car, car->dt);
            sc.control(c, car->vLong(), vWant, car->dt);
            car->step(c);
            if (log && i % 10 == 0) log->row(*car, c);
            vWant += 0.1 * car->dt;
            double ay = car->accelBody().y;
            ayF += (ay - ayF) * car->dt / 0.5;
            double err = drv.radiusNow(*car) - drv.R;
            if (i % 250 == 0 && car->time > 5.0) {
                if (std::fabs(err) < 0.5) {
                    double roll, pitch, yaw;
                    car->attitude(roll, pitch, yaw);
                    double beta = std::atan2(car->vLat(), car->vLong());
                    double ayc = sq(car->speed()) / drv.radiusNow(*car);
                    pts.push_back({ayc / G, car->roadAngle - car->P.wheelbase / drv.radiusNow(*car), roll, beta});
                    win += ayc / G;
                    winN++;
                    if (winN >= 4) { best = std::max(best, win / winN); win = 0; winN = 0; }
                    lost = 0;
                } else if (++lost > 8) break;   // 2 s off the line: it has run out of grip
            }
        }
        rep.line("steady-state lateral acceleration", best, "g", 0.98, 1.05, "C&D 0.98, Edmunds 1.02, MT 1.05");
        // understeer gradient and roll gradient by least squares over 0.15-0.6 g
        double sx = 0, sy = 0, sxx = 0, sxy = 0, sr = 0, sxr = 0, n = 0;
        for (auto &p : pts)
            if (p[0] > 0.15 && p[0] < 0.6) {
                sx += p[0]; sy += p[1]; sxx += p[0] * p[0]; sxy += p[0] * p[1]; sr += p[2]; sxr += p[0] * p[2]; n++;
            }
        double K = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        double roll = (n * sxr - sx * sr) / (n * sxx - sx * sx);
        rep.line("understeer gradient (road wheel)", K / DEG, "deg/g", 0.5, 2.5, "plan: mild understeer, sports car 0.5-2");
        rep.line("roll gradient", std::fabs(roll) / DEG, "deg/g", 0.6, 1.4, "low mid-engine car, estimated 0.6-1.4");
        rep.info("points on the line", n, "");
    }

    // steering-wheel angle that gives ~ay g at speed v (found by a short steady run)
    double steerFor(double v, double ayWant) {
        auto car0 = fresh();
        double L = car0->P.wheelbase, ratio = car0->P.steering.ratio;
        double sw = (L * ayWant * G / sq(v) + 1.0 * DEG * ayWant) * ratio;
        for (int it = 0; it < 4; it++) {
            auto car = fresh();
            car->setSpeed(v);
            speedController sc;
            controls c;
            c.steer = sw;
            double ayAvg = 0;
            int n = 0;
            while (car->time < 4.0) {
                sc.control(c, car->vLong(), v, car->dt);
                car->step(c);
                if (car->time > 3.0) { ayAvg += car->accelBody().y; n++; }
            }
            ayAvg /= n * G;
            sw *= ayWant / std::max(0.05, ayAvg);
        }
        return sw;
    }

    struct stepResult { double tYaw90 = -1, tAy90 = -1, overshoot = 0, yawSS = 0, aySS = 0; };
    stepResult stepRun(double v, double sw, const char *name) {
        auto car = fresh();
        car->setSpeed(v);
        speedController sc;
        controls c;
        auto log = csv(name);
        // 2 s straight to settle, holding speed; then throttle frozen and a 0.1 s ramp to sw
        while (car->time < 2.0) { sc.control(c, car->vLong(), v, car->dt); car->step(c); }
        double t0 = car->time;
        std::vector<std::array<double, 3>> trace;
        while (car->time - t0 < 4.0) {
            double t = car->time - t0;
            c.steer = sw * clampd(t / 0.1, 0.0, 1.0);
            car->step(c);
            if (log) log->row(*car, c);
            trace.push_back({car->time - t0, car->yawRate(), car->accelBody().y});
        }
        stepResult r;
        int n = 0;
        for (auto &p : trace) if (p[0] > 3.0) { r.yawSS += p[1]; r.aySS += p[2]; n++; }
        r.yawSS /= n; r.aySS /= n;
        double peak = 0;
        for (auto &p : trace) {
            // times from 50% of the steering input (0.05 s)
            if (r.tYaw90 < 0 && std::fabs(p[1]) > 0.9 * std::fabs(r.yawSS)) r.tYaw90 = p[0] - 0.05;
            if (r.tAy90 < 0 && std::fabs(p[2]) > 0.9 * std::fabs(r.aySS)) r.tAy90 = p[0] - 0.05;
            peak = std::max(peak, std::fabs(p[1]));
        }
        r.overshoot = peak / std::fabs(r.yawSS) - 1.0;
        return r;
    }

    void stepSteer() {
        std::printf("\n[step steer] 80 km/h, steering stepped in 0.1 s to a 0.4 g turn\n");
        double v = 80 * KMH;
        double sw = steerFor(v, 0.4);
        stepResult l = stepRun(v, sw, "stepsteer_left");
        rep.info("steering wheel angle for 0.4 g", sw / DEG, "deg");
        rep.line("yaw rate response time (90%)", l.tYaw90, "s", 0.15, 0.25, "plan: sports car 0.15-0.25");
        rep.line("lateral acceleration response time (90%)", l.tAy90, "s", 0.20, 0.40, "plan: a little after the yaw rate");
        rep.line("yaw rate overshoot", 100 * l.overshoot, "%", 0, 15, "plan: small, well damped");
        stepResult r = stepRun(v, -sw, "stepsteer_right");
        rep.line("left/right symmetry of the yaw rate", 100 * std::fabs(l.yawSS + r.yawSS) / std::fabs(l.yawSS), "%", 0, 1.0,
                 "plan: equal and opposite");
    }

    void ride() {
        std::printf("\n[ride] body pushed down 50 mm at rest and let go\n");
        auto car = fresh();
        settle(*car, 2.0);
        double z0 = car->pos.z;
        car->pos.z -= 0.050;
        std::vector<double> zs;
        auto log = csv("ride");
        controls c;
        for (int i = 0; i < 3000; i++) { car->step(c); zs.push_back(car->pos.z - z0); if (log) log->row(*car, c); }
        // first two upward zero crossings give the period
        std::vector<double> ups;
        for (std::size_t i = 1; i < zs.size(); i++)
            if (zs[i - 1] < 0 && zs[i] >= 0) ups.push_back(i * car->dt);
        double f = 0;
        // damped: use the first half-period (down to up crossing) when only one exists
        std::vector<double> downs;
        for (std::size_t i = 1; i < zs.size(); i++)
            if (zs[i - 1] > 0 && zs[i] <= 0) downs.push_back(i * car->dt);
        if (!ups.empty() && !downs.empty()) f = 0.5 / std::fabs(downs[0] - ups[0]);
        double kF = car->kSpring[FL], kT = car->P.front.tire.kz, kR = car->kSpring[RL], kTR = car->P.rear.tire.kz;
        double kRideF = kF * kT / (kF + kT), kRideR = kR * kTR / (kR + kTR);
        double fEst = std::sqrt((2 * kRideF + 2 * kRideR) / car->ms) / (2 * PI);
        rep.line("heave frequency (damped)", f, "Hz", 0.85 * fEst, 1.10 * fEst, "springs in series with the tyres");
        double minZ = *std::min_element(zs.begin(), zs.end()), maxZ = *std::max_element(zs.begin(), zs.end());
        rep.line("overshoot above rest", 1000 * maxZ, "mm", 0, 15, "plan: well damped (~0.3-0.6 of critical)");
        (void)minZ;
        rep.info("design ride frequency, front", car->P.front.rideFreq, "Hz", "estimate (springs alone)");
        rep.info("design ride frequency, rear", car->P.rear.rideFreq, "Hz", "estimate (springs alone)");
    }

    void engineBraking() {
        std::printf("\n[engine braking] 2nd gear at 5000 rpm, throttle closed, clutch engaged (manual)\n");
        auto car = fresh();
        controls c;
        c.automatic = false;            // manual: the box holds 2nd; clutch pedal up
        car->step(c);
        double ratio2 = car->pt->totalRatio(2);
        double v = 5000 * RPM / ratio2 * car->c[RL].Re;
        car->setSpeed(v);
        car->pt->forceGear(2);
        settle(*car, 0.3, c);
        double v0 = car->vLong();
        double t0 = car->time;
        settle(*car, 0.5, c);
        double decel = (v0 - car->vLong()) / (car->time - t0) / G;
        rep.line("deceleration", decel, "g", 0.12, 0.30, "plan: measure; a 4.8 l V10 in 2nd ~0.15-0.25 g");
        rep.info("speed at the start", v0 / KMH, "km/h");
    }

    void numerics() {
        std::printf("\n[numerics]\n");
        // determinism: the same run twice gives the same state, bit for bit
        auto runA = [&] {
            auto car = fresh();
            controls c;
            c.throttle = 1.0;
            for (int i = 0; i < 4000; i++) { c.steer = i > 2000 ? 30 * DEG : 0.0; car->step(c); }
            return std::array<double, 4>{car->pos.x, car->pos.y, car->vel.x, car->w.z};
        };
        auto A = runA(), B = runA();
        rep.line("determinism (bit-identical repeat)", std::memcmp(&A, &B, sizeof A) == 0 ? 1 : 0, "", 1, 1, "plan: identical");
        // convergence: a firm stop below the grip limit at 1 ms and 0.5 ms chassis steps. The ABS run is
        // shown too, but its controller's on/off cycle shifts with the step, so it is only information
        double dt0 = ctx.dt;
        brakeResult b1 = brakeRun(100 * KMH, false, "conv_1ms", 0.45);
        brakeResult a1 = brakeRun(100 * KMH, true, "conv_abs_1ms");
        ctx.dt = dt0 * 0.5;
        brakeResult b2 = brakeRun(100 * KMH, false, "conv_05ms", 0.45);
        brakeResult a2 = brakeRun(100 * KMH, true, "conv_abs_05ms");
        ctx.dt = dt0;
        rep.line("braking distance change, dt halved", 100 * std::fabs(b1.d100 - b2.d100) / b1.d100, "%", 0, 1.0, "plan: < 1% (firm stop, no ABS)");
        rep.info("same with ABS at full pedal", 100 * std::fabs(a1.d100 - a2.d100) / a1.d100, "%");
        // low speed: creeping to a stop and staying there, no jitter
        auto car = fresh();
        car->setSpeed(2.0);
        controls c;
        c.brake = 0.3;
        settle(*car, 3.0, c);
        double v1 = car->speed();
        settle(*car, 2.0, c);
        rep.line("speed 3-5 s after braking from 2 m/s", std::max(v1, car->speed()) * 1000, "mm/s", 0, 5, "plan: stops, no creep");
    }

    int run(const std::string &which) {
        std::map<std::string, std::function<void()>> all = {
            {"static", [&] { staticLoads(); }}, {"slope", [&] { slope(); }},
            {"coastdown", [&] { coastdown(); }}, {"accel", [&] { acceleration(); }},
            {"topspeed", [&] { topSpeed(); }}, {"braking", [&] { braking(); }},
            {"skidpad", [&] { skidpad(); }}, {"stepsteer", [&] { stepSteer(); }},
            {"ride", [&] { ride(); }}, {"enginebraking", [&] { engineBraking(); }},
            {"numerics", [&] { numerics(); }},
        };
        const char *order[] = {"static", "ride", "coastdown", "accel", "topspeed", "braking", "skidpad",
                               "stepsteer", "enginebraking", "slope", "numerics"};
        auto car = fresh();
        std::printf("%s, %s, chassis step %.2f ms, powertrain substep %.0f us\n", car->P.name.c_str(), car->pt->name().c_str(),
                    ctx.dt * 1000, car->pt->substepDt() * 1e6);
        if (which == "all") {
            for (const char *t : order) all[t]();
        } else {
            auto it = all.find(which);
            if (it == all.end()) {
                std::fprintf(stderr, "no test '%s'; tests:", which.c_str());
                for (const char *t : order) std::fprintf(stderr, " %s", t);
                std::fprintf(stderr, " all\n");
                return 2;
            }
            it->second();
        }
        std::printf("\n%d ok, %d close, %d off\n", rep.pass, rep.warn, rep.fail);
        return rep.fail > 0 ? 1 : 0;
    }
};

}  // namespace cs
