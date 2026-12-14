// the powertrain seam: whatever turns the differential carrier. The vehicle hands it the carrier's
// speed every substep and gets back the torque on the carrier; the powertrain owns the engine, the
// clutch, the gearbox (ratios, shift logic) and the final drive. Two implementations:
//   - mapPowertrain (here): a torque-map engine, a friction clutch and a timed-shift gearbox. Plan
//     "Engine: torque map + rotating inertia". Needs nothing outside this project.
//   - engsimPowertrain (src/engsim_powertrain.hpp): the crank-angle engine, ECU, clutch and gearbox
//     logic of engine_simulator, 40 kHz, with its synthesised sound.
#pragma once
#include "math.hpp"
#include <string>
#include <vector>

namespace cs {

struct powertrainInputs {
    double throttle = 0.0;         // 0..1 pedal
    bool brake = false;            // brake pedal pressed (the automatic clutch opens when braking to a stop)
    bool clutchPedal = false;      // manual: held = disengaged
    int shift = 0;                 // +1 / -1 a shift request this step (edge), 0 none
    bool automatic = true;
    bool sport = false;            // automatic: sport shifts; manual: dual-clutch (DCT) shifts, no clutch pedal
    double vCar = 0.0;             // m/s along the car's heading (for the shift logic)
    double accel = 0.0;            // m/s^2, longitudinal
};

struct powertrain {
    virtual ~powertrain() = default;
    virtual std::string name() const = 0;
    virtual void reset(bool running) = 0;
    virtual void setInputs(const powertrainInputs &in, double now) = 0;
    // one substep: the carrier's speed in, the torque on the carrier out (positive drives forward)
    virtual double step(double dt, double omegaCarrier) = 0;
    // inertia that turns with the carrier now (the gearbox's input side through the ratio, when in gear)
    virtual double reflectedInertia() const = 0;
    virtual double substepDt() const = 0;           // the rate it must be stepped at
    virtual void setTorqueTrim(double trim) = 0;    // traction control: share of the torque allowed
    // state for the HUD, telemetry and the tests
    virtual double rpm() const = 0;
    virtual int gear() const = 0;                   // -1 R, 0 N, 1..
    virtual int gears() const = 0;
    virtual double totalRatio(int gear) const = 0;  // engine to carrier (gearbox x final drive), 0 in N
    virtual double clutch() const = 0;              // engagement 0..1
    virtual double engineTorque() const = 0;        // N m the engine makes now (brake torque)
    virtual double redline() const = 0;
    virtual double idleRpm() const = 0;
    virtual bool shifting() const = 0;
    virtual std::string message() const { return {}; }
    virtual void forceGear(int g) = 0;              // tests: put it in a gear (manual holds it)
    virtual bool automatic() const = 0;
    virtual void setIgnition(bool on) { (void)on; }
    virtual void crank(bool on) { (void)on; }       // starter
    virtual bool hasDct() const { return false; }       // manual + sport = dual-clutch shifts
    virtual bool hasStarter() const { return false; }   // can be started from stopped with crank()
    virtual bool running() const { return rpm() > 300.0; }
    // sound: the engine's audio samples produced since the last call (mono, at substep rate). Empty
    // when the powertrain has no sound
    virtual bool hasSound() const { return false; }
    // interactive mode: start playing the engine's own sound (false: this engine has none, or no audio device)
    virtual bool startSound() { return false; }
    virtual void setSoundMuted(bool muted) { (void)muted; }
    // tests that start at speed: pick the gear an automatic would be in at this carrier speed, with
    // the clutch closed and the engine turning at the matching rpm
    virtual void rollingStart(double omegaCarrier) = 0;
    // the gear an automatic would hold at a cruise rpm band of about 3000-6500
    int cruiseGear(double omegaCarrier) const {
        for (int g = gears(); g >= 1; g--) {
            double r = omegaCarrier * totalRatio(g) / RPM;
            if (r > 2500.0 && r < 7000.0) return g;
        }
        return 1;
    }
};

// ---------------------------------------------------------------------------------------------
// torque-map engine
// ---------------------------------------------------------------------------------------------
struct mapEngineParams {
    std::vector<std::pair<double, double>> wot;   // rpm, N m at full throttle (brake torque)
    double inertia = 0.15;                        // kg m^2, crank and flywheel
    double frictionIdle = 25.0, frictionRedline = 90.0;   // N m engine braking with the throttle shut
    double idleRpm = 900.0, revLimit = 7000.0, revResume = 6800.0;
    std::vector<double> ratios{3.6, 2.1, 1.45, 1.1, 0.9, 0.75};
    double reverse = 3.4, finalDrive = 3.9;
    double clutchCapacity = 600.0;                // N m
    double inputInertia = 0.02;                   // kg m^2
    double shiftTime = 0.15;                      // s with the drive interrupted
    double upRpm = 6800.0, downRpm = 2500.0;      // automatic at full throttle / at light load
    double launchRpm = 4500.0;
};

struct mapPowertrain final : powertrain {
    mapEngineParams P;
    double omega = 0.0, omegaIn = 0.0;
    int g = 1, target = 1;
    double clutchEng = 0.0, shiftTimer = 0.0, lastShift = -10.0;
    double trim = 1.0, torqueNow = 0.0, now = 0.0;
    powertrainInputs in;
    bool revCut = false;
    explicit mapPowertrain(const mapEngineParams &p) : P(p) {}

    std::string name() const override { return "torque map"; }
    void reset(bool running) override {
        omega = running ? P.idleRpm * RPM : 0.0;
        omegaIn = 0.0;
        g = target = 1;
        clutchEng = 0.0;
        shiftTimer = 0.0;
        trim = 1.0;
    }
    double wotTorque(double r) const {
        if (P.wot.empty()) return 0.0;
        if (r <= P.wot.front().first) return P.wot.front().second * clampd(r / P.wot.front().first, 0.0, 1.0);
        for (std::size_t i = 1; i < P.wot.size(); i++)
            if (r <= P.wot[i].first) {
                double t = (r - P.wot[i - 1].first) / (P.wot[i].first - P.wot[i - 1].first);
                return lerp(P.wot[i - 1].second, P.wot[i].second, t);
            }
        return P.wot.back().second;
    }
    double ratioOf(int gg) const {
        if (gg == 0) return 0.0;
        if (gg < 0) return -P.reverse;
        return P.ratios[gg - 1];
    }
    void setInputs(const powertrainInputs &i, double t) override {
        in = i;
        now = t;
        if (i.shift != 0 && shiftTimer <= 0.0) {
            int ng = std::clamp(g + i.shift, -1, static_cast<int>(P.ratios.size()));
            if (ng != g) { target = ng; shiftTimer = P.shiftTime; lastShift = t; }
        }
        // automatic schedule
        if (i.automatic && shiftTimer <= 0.0 && g >= 1 && t - lastShift > 0.6) {
            double r = rpm();
            double up = lerp(P.downRpm + 1500.0, P.upRpm, clampd(i.throttle, 0.0, 1.0));
            if (r > up && g < static_cast<int>(P.ratios.size()) && clutchEng > 0.99) { target = g + 1; shiftTimer = P.shiftTime; lastShift = t; }
            else if (r < P.downRpm && g > 1) { target = g - 1; shiftTimer = P.shiftTime; lastShift = t; }
            if (std::fabs(i.vCar) < 3.0 && g > 1) { target = 1; shiftTimer = P.shiftTime; lastShift = t; }
        }
    }
    double step(double dt, double omegaC) override {
        double r = rpm();
        if (r > P.revLimit) revCut = true;
        if (r < P.revResume) revCut = false;
        // gear change: the drive opens, the gear swaps half way
        if (shiftTimer > 0.0) {
            shiftTimer -= dt;
            if (shiftTimer < 0.5 * P.shiftTime) g = target;
        }
        // clutch: automatic take-off engagement from rpm, open while shifting
        double want;
        if (shiftTimer > 0.0 || g == 0) want = 0.0;
        else if (!in.automatic) want = in.clutchPedal ? 0.0 : 1.0;
        else if (in.brake && std::fabs(in.vCar) < 1.0 && in.throttle < 0.05) want = 0.0;
        else if (std::fabs(in.vCar) < 4.0 && g <= 1) want = clampd((r - P.idleRpm - 200.0) / (P.launchRpm - P.idleRpm), 0.0, 1.0);
        else want = 1.0;
        clutchEng += clampd(want - clutchEng, -dt / 0.05, dt / 0.08);
        // engine torque
        double thr = in.throttle;
        if (r < P.idleRpm && in.throttle < 0.2) thr = std::max(thr, clampd((P.idleRpm - r) / 300.0, 0.0, 0.25));
        double fric = lerp(P.frictionIdle, P.frictionRedline, clampd(r / P.revLimit, 0.0, 1.0)) * std::tanh(omega / 5.0);
        double drive = revCut ? 0.0 : thr * trim * (wotTorque(r) + fric);
        torqueNow = drive - fric;
        // clutch torque: stiff slip coupling capped by the engagement
        double ratio = ratioOf(g) * P.finalDrive;
        double side = g != 0 ? omegaC * ratio : omegaIn;
        double sideI = P.inputInertia;
        double k = std::min(800.0, 0.4 * std::min(P.inertia, sideI) / dt);
        double cap = clutchEng * P.clutchCapacity;
        double tc = clampd(k * (omega - side), -cap, cap);
        omega += (torqueNow - tc) / P.inertia * dt;
        if (omega < 0.0) omega = 0.0;
        if (g == 0) omegaIn += tc / P.inputInertia * dt;
        else omegaIn = side;
        return tc * ratio;
    }
    double reflectedInertia() const override { double r = ratioOf(g) * P.finalDrive; return P.inputInertia * r * r; }
    double substepDt() const override { return 1.0 / 40000.0; }
    void setTorqueTrim(double t) override { trim = clampd(t, 0.0, 1.0); }
    double rpm() const override { return omega / RPM; }
    int gear() const override { return g; }
    int gears() const override { return static_cast<int>(P.ratios.size()); }
    double totalRatio(int gg) const override { return ratioOf(gg) * P.finalDrive; }
    double clutch() const override { return clutchEng; }
    double engineTorque() const override { return torqueNow; }
    double redline() const override { return P.revLimit; }
    double idleRpm() const override { return P.idleRpm; }
    bool shifting() const override { return shiftTimer > 0.0; }
    void forceGear(int gg) override { g = target = gg; shiftTimer = 0.0; }
    bool automatic() const override { return in.automatic; }
    void rollingStart(double omegaC) override {
        g = target = cruiseGear(omegaC);
        omega = std::max(P.idleRpm * RPM, omegaC * totalRatio(g));
        omegaIn = omega;
        clutchEng = 1.0;
        shiftTimer = 0.0;
        lastShift = now;
    }
};

}  // namespace cs
