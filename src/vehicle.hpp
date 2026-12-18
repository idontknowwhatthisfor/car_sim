// the vehicle: a 6-DOF sprung body on four suspension corners, four wheels with spin, tyres with
// deflection states, brakes with a friction clamp, ABS and traction control, a differential with
// compliant halfshafts, aero, and a powertrain behind the seam in src/powertrain.hpp.
//
// One call to step() is one chassis step (1 ms by default). Inside it the wheels, tyre deflections
// and driveline run at the powertrain's rate (40 kHz for engine_simulator's engine) with the body's
// velocity held, and their averaged forces then move the body. Plan: "One physics step".
#pragma once
#include "powertrain.hpp"
#include "terrain.hpp"
#include "vehicle_params.hpp"
#include <array>
#include <memory>

namespace cs {

enum corner { FL = 0, FR = 1, RL = 2, RR = 3 };

struct controls {
    double steer = 0.0;        // steering wheel angle, rad, positive = left
    double throttle = 0.0;     // 0..1
    double brake = 0.0;        // 0..1 pedal (line pressure share)
    double handbrake = 0.0;    // 0..1
    bool clutchPedal = false;  // manual
    int shift = 0;             // +1 / -1 on the step a shift is asked for
    bool automatic = true, sport = false;
    bool abs = true, tc = true;
};

// the road: flat (unless the vehicle is given a terrain), with gravity possibly tilted (a slope) and a
// friction multiplier
struct environment {
    vec3 gravity{0, 0, -G};
    double mu = 1.0;
    static environment slope(double grade) {   // grade: rise / run along +x, uphill ahead
        environment e;
        double th = std::atan(grade);
        e.gravity = {-G * std::sin(th), 0.0, -G * std::cos(th)};
        return e;
    }
};

struct cornerState {
    // suspension
    double s = 0.0, sd = 0.0;          // travel (compression +), m and m/s
    // wheel
    double omega = 0.0;                // rad/s, positive rolling forward
    bool locked = false;               // brake clamp holds it this substep
    tireState tire;
    double steer = 0.0;                // road-wheel angle, rad (left +)
    // per chassis step contact data
    double Fz = 0.0, Re = 0.33, Vx = 0.0, Vy = 0.0, gamma = 0.0, deflection = 0.0;
    double surfaceDrag = 0.0;          // rolling resistance the surface adds, share of the load
    const char *surface = "asphalt";
    int hint = -1;                     // the terrain's memo of where this wheel is
    vec3 heading, lateral, normal{0, 0, 1}, contact;   // world
    tireCurves curves;
    // forces this step (averaged over the substeps), contact frame
    double Fx = 0.0, Fy = 0.0, Mz = 0.0;
    double driveTorque = 0.0;          // halfshaft torque into the wheel
    double brakeCap = 0.0;             // N m available this step
    double absPressure = 1.0;          // share of the pedal pressure ABS lets through
    double absCmd = 1.0;
    double springForce = 0.0;
    vec3 attachAccel;                  // body-frame acceleration of the mount point (last step)
    double slipRatio() const { return (omega * Re - Vx) / std::max({std::fabs(Vx), std::fabs(omega * Re), 0.5}); }
    double slipAngle() const { return std::atan2(-Vy, std::max(std::fabs(Vx), 0.5)); }
};

struct vehicle {
    vehicleParams P;
    std::unique_ptr<powertrain> pt;
    environment env;
    // the ground: nullptr is flat at z = 0. With a terrain, reset() puts the car at startPos (on the
    // surface) heading startYaw, nose up by startPitch; the barriers are solid
    const terrain *ground = nullptr;
    vec3 startPos;
    double startYaw = 0.0, startPitch = 0.0;
    double groundZ = 0.0;              // mean height of the four contact patches

    // body (sprung mass), origin at its CG
    vec3 pos, vel;                     // world
    quat q;                            // body -> world
    vec3 w;                            // body-frame angular velocity
    vec3 accelWorld, alphaBody;        // last step's accelerations
    std::array<cornerState, 4> c;
    // driveline
    double omegaC = 0.0, delta = 0.0;  // carrier speed, half the side gears' speed difference
    double twistL = 0.0, twistR = 0.0; // halfshaft wind-up, rad
    double carrierTorque = 0.0;        // N m on the carrier (after losses), averaged per step
    double lsdTorque = 0.0;
    // steering
    double roadAngle = 0.0;            // mean front road-wheel angle, rad
    double steeringTorque = 0.0;       // N m at the steering wheel (before assist), for force feedback
    // aids
    double tcTrim = 1.0, tcInt = 0.0;
    double absTimer = 0.0;
    bool absActive = false, tcActive = false;
    // geometry derived in setup()
    double ms = 0.0;                   // sprung mass
    double hs = 0.0;                   // sprung CG height at rest
    std::array<vec3, 4> mount;         // body-frame wheel centre at zero travel
    std::array<double, 4> preload{}, kSpring{}, cBump{}, cReb{}, mu{};
    double time = 0.0;
    double dt = 0.001;
    controls ctl;
    double accelFilt = 0.0;            // longitudinal, for the shift logic
    // averaged outputs
    vec3 aeroForce;
    bool wingUp = false;

    const axleParams &axle(int i) const { return i < 2 ? P.front : P.rear; }
    double side(int i) const { return (i == FL || i == RL) ? 1.0 : -1.0; }   // +1 left

    vehicle(const vehicleParams &p, std::unique_ptr<powertrain> powert) : P(p), pt(std::move(powert)) { setup(); }

    // place the car at rest on flat ground: static ride height, springs preloaded, tyres deflected
    void setup() {
        double m = P.mass;
        double muF = P.front.unsprungMass, muR = P.rear.unsprungMass;
        mu = {muF, muF, muR, muR};
        ms = m - 2 * muF - 2 * muR;
        double a = (1.0 - P.frontWeight) * P.wheelbase;   // total CG to front axle
        double b = P.frontWeight * P.wheelbase;
        double xs = -(2 * muF * a - 2 * muR * b) / ms;    // sprung CG relative to the total CG, along x
        double WF = m * G * P.frontWeight / 2.0, WR = m * G * (1.0 - P.frontWeight) / 2.0;   // static corner loads
        double RlF = P.front.tire.R0 - WF / P.front.tire.kz, RlR = P.rear.tire.R0 - WR / P.rear.tire.kz;
        hs = (m * P.cgHeight - 2 * muF * RlF - 2 * muR * RlR) / ms;
        for (int i = 0; i < 4; i++) {
            const axleParams &A = axle(i);
            double x = (i < 2 ? a : -b) - xs;
            double Rl = i < 2 ? RlF : RlR;
            mount[i] = {x, side(i) * A.halfTrack, Rl - hs};
            double W = i < 2 ? WF : WR;
            double mSprungCorner = W / G - mu[i];
            preload[i] = mSprungCorner * G;
            kSpring[i] = A.springRate > 0.0 ? A.springRate : mSprungCorner * sq(2.0 * PI * A.rideFreq);
            double crit = 2.0 * std::sqrt(kSpring[i] * mSprungCorner);
            cBump[i] = A.dampBump * crit;
            cReb[i] = A.dampRebound * crit;
        }
        reset();
    }

    void reset(bool engineRunning = true) {
        q = quat::axisAngle({0, 0, 1}, startYaw) * quat::axisAngle({0, 1, 0}, -startPitch);
        pos = startPos + q.matrix() * vec3{0.0, 0.0, hs};
        groundZ = startPos.z;
        for (int &h : wallHint) h = -1;
        vel = {};
        w = {};
        accelWorld = alphaBody = {};
        for (int i = 0; i < 4; i++) {
            cornerState &k = c[i];
            k = cornerState{};
            k.Re = axle(i).tire.R0;
        }
        omegaC = delta = twistL = twistR = 0.0;
        tcTrim = 1.0; tcInt = 0.0;
        time = 0.0;
        accelFilt = 0.0;
        roadAngle = 0.0;
        wingUp = false;
        if (pt) pt->reset(engineRunning);
    }

    // start rolling straight ahead at speed v (m/s): body, wheels and engine set to match
    void setSpeed(double v) {
        mat3 R = q.matrix();
        vel = R.col(0) * v;
        for (int i = 0; i < 4; i++) c[i].omega = v / c[i].Re;
        omegaC = v / c[RL].Re;
        if (pt) pt->rollingStart(omegaC);
        wingUp = P.aero.wingUpSpeed > 0.0 && v > P.aero.wingUpSpeed;
    }

    double speed() const { return len(vel); }
    vec3 forward() const { return q.matrix().col(0); }
    double vLong() const { return dot(vel, forward()); }
    double vLat() const { return dot(vel, q.matrix().col(1)); }
    vec3 accelBody() const { return q.matrix().transposed() * accelWorld; }
    double yawRate() const { return w.z; }
    void attitude(double &roll, double &pitch, double &yaw) const { q.euler(roll, pitch, yaw); }

    // ---------------------------------------------------------------------------------------------
    void step(const controls &in) {
        ctl = in;
        const mat3 R = q.matrix(), Rt = R.transposed();
        const double vx = dot(vel, R.col(0));

        // steering: rack position from the wheel, Ackermann per wheel, toe and bump steer
        double maxRoad = P.steering.maxRoad();
        roadAngle = clampd(in.steer / P.steering.ratio, -maxRoad, maxRoad);
        {
            double L = P.wheelbase, t = 2.0 * P.front.halfTrack;
            double inner = roadAngle, outer = roadAngle;
            if (std::fabs(roadAngle) > 1e-6) {
                double Rt_ = L / std::tan(std::fabs(roadAngle));
                double ai = std::atan(L / std::max(0.1, Rt_ - 0.5 * t)), ao = std::atan(L / (Rt_ + 0.5 * t));
                inner = sgn(roadAngle) * lerp(std::fabs(roadAngle), ai, P.steering.ackermann);
                outer = sgn(roadAngle) * lerp(std::fabs(roadAngle), ao, P.steering.ackermann);
            }
            bool left = roadAngle > 0.0;
            c[FL].steer = left ? inner : outer;
            c[FR].steer = left ? outer : inner;
            c[RL].steer = c[RR].steer = 0.0;
            for (int i = 0; i < 4; i++) {
                const axleParams &A = axle(i);
                double toeIn = A.staticToe + A.bumpSteer * c[i].s;
                c[i].steer += -side(i) * toeIn;   // toe-in points each wheel toward the centreline
            }
        }

        // corners: tyre load, contact frame and velocities from the body's pose
        for (int i = 0; i < 4; i++) {
            cornerState &k = c[i];
            const axleParams &A = axle(i);
            vec3 aB = mount[i] + vec3{0, 0, k.s};
            vec3 cw = pos + R * aB;
            vec3 vcw = vel + R * (cross(w, aB) + vec3{0, 0, k.sd});
            // the ground under the wheel: its normal, and the wheel centre's height above it along that
            vec3 n{0, 0, 1};
            double h = cw.z, grip = 1.0;
            k.surfaceDrag = 0.0;
            k.surface = "asphalt";
            if (ground) {
                terrainHit g = ground->at(cw.x, cw.y, k.hint);
                n = g.n;
                h = (cw.z - g.z) * n.z;
                grip = g.grip;
                k.surfaceDrag = g.drag;
                k.surface = g.what;
            }
            double defl = A.tire.R0 - h;
            k.deflection = std::max(0.0, defl);
            // (past ~10 cm the tyre has bottomed: a rolled car lands on its body, not on a spring)
            k.Fz = defl > 0.0 ? std::max(0.0, A.tire.kz * std::min(defl, 0.10) - A.tire.cz * dot(vcw, n)) : 0.0;
            k.Re = A.tire.R0 - k.deflection / 3.0;
            // heading of the wheel on the ground
            vec3 hb{std::cos(k.steer), std::sin(k.steer), 0.0};
            vec3 hw = R * hb;
            k.heading = normalize(hw - n * dot(hw, n));
            k.lateral = cross(n, k.heading);
            k.normal = n;
            // inclination: the wheel's left-pointing axle, tilted by the kinematic camber
            double camber = A.staticCamber + A.camberGain * k.s;      // negative: top leans in
            double inc = side(i) * camber;                            // + leans toward +y (left)
            vec3 axisB = vec3{-std::sin(k.steer), std::cos(k.steer), 0.0} * std::cos(inc) - vec3{0, 0, 1} * std::sin(inc);
            k.gamma = -std::asin(clampd(dot(R * axisB, n), -1.0, 1.0));
            k.contact = cw - n * std::max(0.0, h);
            vec3 rcB = Rt * (k.contact - pos);
            vec3 vcp = vel + R * cross(w, rcB);
            k.Vx = dot(vcp, k.heading);
            k.Vy = dot(vcp, k.lateral);
            k.curves = curvesAt(A.tire, k.Fz, k.gamma, env.mu * grip);
            relaxationLengths(A.tire, k.curves, k.tire.sigmaX, k.tire.sigmaY);
        }

        groundZ = 0.25 * (c[0].contact.z + c[1].contact.z + c[2].contact.z + c[3].contact.z);

        // brakes: pedal, ABS modulation, handbrake, and the hold an automatic box gives at a standstill
        driverAids(in, vx);
        double hold = (pt && pt->automatic() && in.throttle < 0.03 && std::fabs(vx) < 0.5) ? 0.35 : 0.0;
        for (int i = 0; i < 4; i++) {
            const axleParams &A = axle(i);
            double pedal = std::max(in.brake, hold);
            c[i].brakeCap = pedal * c[i].absPressure * A.brakeTorque + in.handbrake * A.handbrakeTorque;
        }

        // powertrain inputs for this step
        accelFilt += (dot(accelWorld, R.col(0)) - accelFilt) * std::min(1.0, dt / 0.5);
        if (pt) {
            powertrainInputs pi;
            pi.throttle = in.throttle;
            pi.brake = in.brake > 0.05 || hold > 0.0;
            pi.clutchPedal = in.clutchPedal;
            pi.shift = in.shift;
            pi.automatic = in.automatic;
            pi.sport = in.sport;
            pi.vCar = vx;
            pi.accel = accelFilt;
            pt->setInputs(pi, time);
            pt->setTorqueTrim(in.tc ? tcTrim : 1.0);
        }

        // substeps: driveline, wheel spin and tyre deflections
        double sdt = pt ? pt->substepDt() : 1.0 / 40000.0;
        int nSub = std::max(1, static_cast<int>(std::lround(dt / sdt)));
        sdt = dt / nSub;
        for (int i = 0; i < 4; i++) c[i].Fx = c[i].Fy = c[i].Mz = 0.0, c[i].driveTorque = 0.0;
        carrierTorque = lsdTorque = 0.0;
        for (int sub = 0; sub < nSub; sub++) substep(sdt);
        for (int i = 0; i < 4; i++) {
            c[i].Fx /= nSub; c[i].Fy /= nSub; c[i].Mz /= nSub; c[i].driveTorque /= nSub;
        }
        carrierTorque /= nSub;
        lsdTorque /= nSub;

        // forces on the body
        vec3 Fb, Tb;   // body frame
        vec3 gB = Rt * env.gravity;
        Fb += gB * ms;
        // aero, from the air-relative velocity (no wind)
        {
            vec3 vb = Rt * vel;
            double sp = len(vb);
            const aeroParams &AP = P.aero;
            if (AP.wingUpSpeed > 0.0) {
                if (vb.x > AP.wingUpSpeed) wingUp = true;
                else if (vb.x < AP.wingDownSpeed) wingUp = false;
            }
            double CdA = AP.CdA + (wingUp ? AP.wingCdA : 0.0);
            double ClAR = AP.ClARear + (wingUp ? AP.wingClA : 0.0);
            vec3 drag = vb * (-0.5 * P.aero.rho * CdA * sp);
            vec3 rcp{0, 0, P.aero.cpHeight - hs};
            Fb += drag;
            Tb += cross(rcp, drag);
            double qd = 0.5 * P.aero.rho * vb.x * vb.x;
            vec3 dfF{0, 0, -qd * AP.ClAFront}, dfR{0, 0, -qd * ClAR};
            vec3 rF{mount[FL].x, 0, 0}, rR{mount[RL].x, 0, 0};
            Fb += dfF + dfR;
            Tb += cross(rF, dfF) + cross(rR, dfR);
            aeroForce = drag + dfF + dfR;
        }
        if (ground) bodyContacts(R, Rt, Fb, Tb);
        // suspension corners
        std::array<double, 4> sdd{};
        for (int i = 0; i < 4; i++) {
            cornerState &k = c[i];
            const axleParams &A = axle(i);
            int other = i ^ 1;
            // spring, damper, bump and rebound stops, anti-roll bar (compression +, pushes body up)
            double Fs = preload[i] + kSpring[i] * k.s + (k.sd > 0.0 ? cBump[i] : cReb[i]) * k.sd;
            double knee = A.bumpTravel - A.stopLength;
            if (k.s > knee) Fs += A.bumpStopRate * sq(k.s - knee) / A.stopLength;
            double rknee = -A.reboundTravel + 0.01;
            if (k.s < rknee) Fs -= A.bumpStopRate * sq(rknee - k.s) / 0.01;
            Fs += A.arbRate * (k.s - c[other].s);
            k.springForce = Fs;
            // tyre force in the body frame
            vec3 Fw = k.heading * k.Fx + k.lateral * k.Fy + k.normal * k.Fz;
            vec3 Ft = Rt * Fw;
            // what the links pass: the horizontal force less what accelerates the unsprung mass, with
            // its line of action through the roll centre (jacking) and the anti-dive / anti-squat pole
            double yw = mount[i].y;
            double tanAnti = A.anti * P.cgHeight / P.wheelbase;
            double Flz = -Ft.y * A.rollCentre / yw + (i < 2 ? -Ft.x : Ft.x) * tanAnti;
            vec3 Flink{Ft.x - mu[i] * k.attachAccel.x, Ft.y - mu[i] * k.attachAccel.y, Flz};
            vec3 rMount = mount[i] + vec3{0, 0, k.s};
            vec3 rContact = Rt * (k.contact - pos);
            Fb += Flink + vec3{0, 0, Fs};
            Tb += cross(rContact, Flink) + cross(rMount, vec3{0, 0, Fs});
            Tb += Rt * (k.normal * k.Mz);
            // the wheel along the strut
            sdd[i] = (Ft.z - Fs - Flz) / mu[i] + gB.z - k.attachAccel.z;
        }
        // steering torque at the wheel: aligning moments plus mechanical trail
        {
            double kp = 0.0;
            for (int i = 0; i < 2; i++) kp += c[i].Mz - c[i].Fy * P.steering.casterTrail;
            steeringTorque = kp / P.steering.ratio;
        }

        // integrate the body (semi-implicit Euler) and the corners
        vec3 aB = Fb / ms;
        vec3 I{P.Ixx, P.Iyy, P.Izz};
        vec3 Iw{I.x * w.x, I.y * w.y, I.z * w.z};
        vec3 tq = Tb - cross(w, Iw);
        alphaBody = {tq.x / I.x, tq.y / I.y, tq.z / I.z};
        accelWorld = R * aB;
        vel += accelWorld * dt;
        pos += vel * dt;
        w += alphaBody * dt;
        q.integrateBody(w, dt);
        for (int i = 0; i < 4; i++) {
            cornerState &k = c[i];
            const axleParams &A = axle(i);
            vec3 r = mount[i];
            k.attachAccel = aB + cross(alphaBody, r) + cross(w, cross(w, r));
            k.sd += sdd[i] * dt;
            k.s += k.sd * dt;
            if (k.s > A.bumpTravel) { k.s = A.bumpTravel; k.sd = std::min(0.0, k.sd); }
            if (k.s < -A.reboundTravel) { k.s = -A.reboundTravel; k.sd = std::max(0.0, k.sd); }
        }
        time += dt;
    }

    // the body against the barriers and the ground (with a terrain only): points round its outline at
    // bumper height, and the roof's corners. A barrier pushes them back and the ground up (stiff damped
    // springs, the force capped as a crumpling body would), both with friction. Fb, Tb: body frame
    std::array<int, 12> wallHint{-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
    void bodyContacts(const mat3 &R, const mat3 &Rt, vec3 &Fb, vec3 &Tb) {
        const double nose = mount[FL].x + P.frontOverhang, tail = nose - P.length, mid = 0.5 * (nose + tail), hw = 0.5 * P.width;
        const double roof = P.height - hs - 0.05, rx = 0.22 * P.length, ry = 0.33 * P.width;
        const vec3 pts[12] = {{nose, hw, 0}, {nose, -hw, 0}, {tail, hw, 0}, {tail, -hw, 0}, {mid, hw, 0}, {mid, -hw, 0}, {nose, 0, 0}, {tail, 0, 0},
                              {mid + rx, ry, roof}, {mid + rx, -ry, roof}, {mid - rx, ry, roof}, {mid - rx, -ry, roof}};
        // N/m, N s/m (reached over the first 5 cm in), N
        const double k = 2.5e6, damp = 8e4, cap = 4e5, friction = 0.5;
        auto push = [&](const vec3 &r, const vec3 &n, double pen, bool horizontal) {
            vec3 vp = vel + R * cross(w, r);
            double vn = dot(vp, n);
            double Fn = clampd(k * pen - damp * std::min(1.0, pen / 0.05) * vn, 0.0, cap);
            vec3 vt = vp - n * vn;
            if (horizontal) vt.z = 0.0;
            double st = len(vt);
            vec3 F = n * Fn;
            if (st > 1e-3) F -= vt * (friction * Fn * std::min(1.0, st / 0.5) / st);
            vec3 FbJ = Rt * F;
            Fb += FbJ;
            Tb += cross(r, FbJ);
        };
        for (int j = 0; j < 12; j++) {
            vec3 p = pos + R * pts[j];
            terrainHit g = ground->at(p.x, p.y, wallHint[static_cast<std::size_t>(j)]);
            if (g.wall < 0.0) push(pts[j], g.wallN, -g.wall, true);
            double below = (g.z - p.z) * g.n.z;
            if (below > 0.0) push(pts[j], g.n, below, false);
        }
    }

    // ---------------------------------------------------------------------------------------------
    void substep(double h) {
        const drivelineParams &D = P.driveline;
        // driveline: carrier, side gears (with the LSD) and halfshafts to the driven wheels
        int dl = P.rear.driven ? RL : FL, dr = dl + 1;
        bool driven = P.rear.driven || P.front.driven;
        double Tin = 0.0;
        if (pt && driven) {
            double raw = pt->step(h, omegaC);
            Tin = raw * omegaC >= 0.0 ? raw * D.efficiency : raw / D.efficiency;
        }
        double TL = 0.0, TR = 0.0;
        if (driven) {
            double Ihs = axle(dl).wheelInertia;
            double kHs = D.halfshaftStiffness, cHs = 2.0 * D.halfshaftDampRatio * std::sqrt(kHs * Ihs);
            TL = kHs * twistL + cHs * (omegaC + delta - c[dl].omega);
            TR = kHs * twistR + cHs * (omegaC - delta - c[dr].omega);
            double Icc = D.diffInertia + 2.0 * D.sideGearInertia + (pt ? pt->reflectedInertia() : 0.0);
            omegaC += (Tin - TL - TR) / Icc * h;
            // the differential: the side gears' speed difference, held back by the LSD's friction
            double Is = 2.0 * D.sideGearInertia;
            double dFree = delta - (TL - TR) / Is * h;
            double cap = 0.0;
            switch (D.diff) {
            case diffType::open: cap = D.lsdPreload; break;
            case diffType::clutchLsd:
            case diffType::torsen: cap = D.lsdPreload + (Tin >= 0.0 ? D.lsdRampPower : D.lsdRampCoast) * std::fabs(Tin); break;
            case diffType::locked: cap = 1e12; break;
            }
            double need = Is * dFree / h;
            if (std::fabs(need) <= cap) { delta = 0.0; lsdTorque += need; }
            else { delta = dFree - sgn(dFree) * cap * h / Is; lsdTorque += sgn(dFree) * cap; }
            carrierTorque += Tin;
            c[dl].driveTorque += TL;
            c[dr].driveTorque += TR;
        }
        // wheels: shaft torque, tyre reaction, rolling resistance, brake clamp
        for (int i = 0; i < 4; i++) {
            cornerState &k = c[i];
            const axleParams &A = axle(i);
            double Tshaft = (driven && i == dl) ? TL : (driven && i == dr) ? TR : 0.0;
            double rr = (A.tire.crr + k.surfaceDrag) * k.Fz * k.Re * std::tanh(k.omega * k.Re / 0.3);
            double Iw = A.wheelInertia;
            double wFree = k.omega + (Tshaft - k.tire.Fx * k.Re - rr) / Iw * h;
            k.locked = false;
            if (k.brakeCap > 0.0) {
                double need = Iw * wFree / h;
                if (std::fabs(need) <= k.brakeCap) { k.omega = 0.0; k.locked = true; }
                else k.omega = wFree - sgn(wFree) * k.brakeCap * h / Iw;
            } else
                k.omega = wFree;
        }
        if (driven) {
            twistL += (omegaC + delta - c[dl].omega) * h;
            twistR += (omegaC - delta - c[dr].omega) * h;
        }
        // tyres: deflection states, then forces
        for (int i = 0; i < 4; i++) {
            cornerState &k = c[i];
            const tireParams &T = axle(i).tire;
            tireState &s = k.tire;
            if (k.Fz <= 0.0) {
                double f = std::exp(-h / 0.01);
                s.u *= f; s.v *= f;
                s.Fx = s.Fy = s.Mz = 0.0;
                continue;
            }
            double vr = k.omega * k.Re;
            double vref = std::max(std::fabs(k.Vx), std::fabs(vr));
            double ud = (vr - k.Vx) - vref / s.sigmaX * s.u;
            double xx = h * vref / s.sigmaX;
            s.u += ud * h * (xx < 1e-6 ? 1.0 : (1.0 - std::exp(-xx)) / xx);
            s.u = clampd(s.u, -1.05 * s.sigmaX, 1.05 * s.sigmaX);
            double vxa = std::fabs(k.Vx);
            double vd = -k.Vy - vxa / s.sigmaY * s.v;
            double xy = h * vxa / s.sigmaY;
            s.v += vd * h * (xy < 1e-6 ? 1.0 : (1.0 - std::exp(-xy)) / xy);
            s.v = clampd(s.v, -1.5 * s.sigmaY, 1.5 * s.sigmaY);
            s.kappa = s.u / s.sigmaX;
            s.alpha = std::atan(s.v / s.sigmaY);
            double Fx, Fy, Mz, grip;
            combinedForces(T, k.curves, k.Fz, s.kappa, s.v / s.sigmaY, k.gamma, Fx, Fy, Mz, grip);
            // low speed: damp the deflection springs so a stopped wheel does not ring
            double fade = clampd(1.0 - std::max(vxa, std::fabs(vr)) / T.vLowDamp, 0.0, 1.0);
            if (fade > 0.0) {
                Fx += fade * T.lowSpeedDamp * (k.curves.Kx / s.sigmaX) * ud;
                Fy += fade * T.lowSpeedDamp * (k.curves.Ky / s.sigmaY) * vd;
                Fx = clampd(Fx, -k.curves.fx.D, k.curves.fx.D);
                Fy = clampd(Fy, -k.curves.fy.D, k.curves.fy.D);
            }
            s.Fx = Fx; s.Fy = Fy; s.Mz = Mz; s.grip = grip;
            k.Fx += Fx; k.Fy += Fy; k.Mz += Mz;
        }
    }

    // ABS (slip control on each wheel's line pressure, with hydraulic lag) and traction control
    // (trims the engine on the driven wheels' slip), run every 5 ms like a real controller
    void driverAids(const controls &in, double vx) {
        const aidsParams &A = P.aids;
        double h = dt;
        absTimer += h;
        bool tick = absTimer >= 0.005 - 1e-9;
        if (tick) absTimer = 0.0;
        absActive = false;
        for (int i = 0; i < 4; i++) {
            cornerState &k = c[i];
            if (!(in.abs && A.abs) || in.brake < 0.02 || std::fabs(vx) < 2.0) { k.absCmd = 1.0; }
            else if (tick) {
                double kap = (k.omega * k.Re - k.Vx) / std::max(std::fabs(k.Vx), 1.0);
                // dump past the band, hold inside it, build pressure while the slip is short of the target
                if (kap < A.absTarget - A.absBand) k.absCmd -= A.absDumpRate * 0.005;
                else if (kap > A.absTarget) k.absCmd += A.absApplyRate * 0.005;
                k.absCmd = clampd(k.absCmd, 0.0, 1.0);
            }
            if (k.absCmd < 0.999) absActive = true;
            k.absPressure += (k.absCmd - k.absPressure) * std::min(1.0, h / A.absLag);
        }
        // traction control
        tcActive = false;
        if (!(in.tc && A.tc)) { tcTrim = 1.0; tcInt = 0.0; return; }
        int dl = P.rear.driven ? RL : FL;
        double slip = 0.0;
        for (int i = dl; i < dl + 2; i++) {
            const cornerState &k = c[i];
            double kap = (k.omega * k.Re - k.Vx) / std::max(std::fabs(k.Vx), 3.0);
            slip = std::max(slip, kap);
        }
        // PI on the driven wheels' slip: the I part winds up fast while they spin and gives the torque
        // back within a few tenths of a second once they grip, the P part cuts at once on a flare
        double err = slip - A.tcTarget;
        // below the target the cut is handed back at a steady rate as well, so one spike at the launch
        // does not hold the torque down for seconds afterwards
        double back = err < 0.0 ? A.tcRecover * h : 0.0;
        tcInt = clampd(tcInt + err * A.tcKi * h - back, 0.0, 1.0 - A.tcMinTrim);
        tcTrim = clampd(1.0 - tcInt - std::max(0.0, err) * A.tcKp, A.tcMinTrim, 1.0);
        tcActive = tcTrim < 0.999;
    }
};

}  // namespace cs
