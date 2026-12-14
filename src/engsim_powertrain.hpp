// engine_simulator's engine as a car_simulator powertrain, used unchanged.
//
// engine_simulator runs its crank-angle engine, ECU, clutch and gearbox logic in engineSim::step at
// 40 kHz, and ends each step by moving a simple one-mass car (drivetrain::integrate). With
// drivetrain::tyreSlip on, that car's driven wheels have a speed of their own (vWheel), and the clutch
// torque engineSim computes depends only on the engine's speed and on vWheel through the gearbox. So
// each substep this adapter:
//   1. writes the real car's state into the drivetrain: vWheel from the differential carrier's speed,
//      v and accel from the car body (the automatic's shift logic reads them), and the brake pedal;
//   2. calls engineSim::step, which runs the engine, the ECU and the clutch and shift logic;
//   3. reads drivetrain::clutchTorque and hands clutchTorque x gear x final drive to the carrier;
//   4. writes the real car's state back, discarding the one-mass car's own integration.
// drivetrainParams::wheelInertia is set to the carrier's own inertia so the stiff-clutch stability cap
// in drivetrain::clutchTorqueFor matches what the clutch actually turns here.
#pragma once
#include "powertrain.hpp"

// engine_simulator, included as one translation unit the way it builds itself (engine_sim.cpp) and the
// way traffic_race uses it; -I$(ENGSIM) in the Makefile
#include "src/common.hpp"
#include "src/model.hpp"
#include "src/physics.hpp"
#include "src/engine_type.hpp"
#include "src/engines.hpp"
#include "engines/all.hpp"
#include "src/sound.hpp"
#include "src/wav.hpp"
#include "src/test_bike.hpp"   // the engine types refer to their --phystest functions
#include "src/test_car.hpp"

#include <filesystem>
#include <stdexcept>

namespace cs {

struct engsimOverrides {
    double finalDrive = 0.0;        // >0: replace the engine type's final drive
    double wheelRadius = 0.0;       // >0: replace its wheel radius (only the final drive matters here)
    double carrierInertia = 0.14;   // kg m^2: differential carrier and side gears, what the clutch drives
    double launchRpm = 0.0;         // >0: move the launch control's full-throttle hold to this rpm
};

struct engsimPowertrain final : powertrain {
    const engineType *type = nullptr;
    engineModel model;
    engineSim sim;
    engsimOverrides O;
    powertrainInputs in;
    double now = 0.0;
    std::string root;
    // interactive sound (startSound): engine_simulator's synthesis, one sample per 25 us substep,
    // resampled to 44.1 kHz on SFML's audio thread
    exhaustLayout soundLayout;
    std::unique_ptr<engineSound> snd;
    std::unique_ptr<engineAudio> audio;

    // root: engine_simulator's folder (meshes are loaded relative to it); id: an --engine-type id
    engsimPowertrain(const std::string &engsimRoot, const std::string &id, const engsimOverrides &o) : O(o), root(engsimRoot) {
        type = findEngineType(id);
        if (!type) throw std::runtime_error("engine_simulator has no engine type '" + id + "'");
        std::filesystem::path mesh = std::filesystem::path(engsimRoot) / type->meshFile;
        if (!std::filesystem::exists(mesh))
            throw std::runtime_error("missing " + mesh.string() + " (run `make meshes` in car_simulator, or `" +
                                     std::string(type->buildHint) + "` in engine_simulator)");
        model = loadEngine(mesh.string());
        setupSim(sim, model, *type, model.cyls[0].theta0);
        applyCalibrationEnv(sim.P);
        if (O.finalDrive > 0.0) sim.drive.P.finalDrive = O.finalDrive;
        if (O.launchRpm > 0.0 && sim.drive.P.launchPedal > 0.0)   // launchRpm = openRpm + launchPedal + biteSpan / 2
            sim.drive.P.launchPedal = std::max(100.0, O.launchRpm - sim.drive.P.openRpm - 0.5 * sim.drive.P.biteSpan);
        if (O.wheelRadius > 0.0) sim.drive.P.wheelRadius = O.wheelRadius;
        sim.drive.P.wheelInertia = O.carrierInertia;  // see top: the clutch's side inertia is then carrier / (gear x final)^2
        reset(true);
    }

    std::string name() const override { return std::string("engine_simulator: ") + type->id; }

    // engine stopped, or started and idling in 1st with the brake held (as a driver would start it)
    void reset(bool running) override {
        bool autoMode = true;
        sim.drive.reset(autoMode);
        sim.reset(model.cyls[0].theta0);
        sim.drive.tyreSlip = true;
        sim.hostTrim = 1.0;
        in = powertrainInputs{};
        sim.starter = false;
        sim.ignition = running;
        if (!running) return;
        sim.ignition = true;
        sim.starter = true;
        auto hold = [&] {
            sim.drive.v = sim.drive.vWheel = 0.0;
            sim.drive.accel = 0.0;
            sim.drive.brake = true;
        };
        for (int k = 0; k < 4 * 40000 && sim.rpm() < 550.0; k++) { hold(); sim.step(PHYS_DT); }
        sim.starter = false;
        for (int k = 0; k < 2 * 40000; k++) { hold(); sim.step(PHYS_DT); }
        sim.drive.brake = false;
        sim.time = 0.0;
        sim.drive.lastShift = -10.0;
        sim.drive.messageTime = -10.0;
    }

    void setInputs(const powertrainInputs &i, double t) override {
        drivetrain &d = sim.drive;
        // one sport switch: in automatic it is engine_simulator's sport mode, in manual its DCT (E/Q
        // shift, the box works the clutch). Set before the mode, so setAutomatic starts in the right one
        const bool wantDct = !i.automatic && i.sport;
        if (wantDct != d.dct) d.setDct(wantDct, sim.time);
        if (i.automatic != d.automatic) {
            d.setAutomatic(i.automatic, sim.rpm(), sim.time);
            if (!i.automatic)   // engine_simulator's message names its own key (Z); here it is X
                d.say(d.dct ? "MANUAL DCT: neutral. E for 1st, then the throttle (X: normal)"
                            : "MANUAL: neutral. Hold C, E for 1st, release C gently (X: DCT)", sim.time);
        }
        if (i.sport != d.sport) {
            if (i.automatic) d.setSport(i.sport, sim.time);
            else d.sport = i.sport;   // kept for automatic; setDct has said what changed
        }
        if (i.shift != 0) d.requestShift(i.shift, sim.time);
        d.clutchPedal = i.clutchPedal;
        d.brake = i.brake;
        sim.pedalTarget = clampd(i.throttle, 0.0, 1.0);
        in = i;
        now = t;
    }

    void writeHostState(double omegaC) {
        drivetrain &d = sim.drive;
        d.tyreSlip = true;
        d.v = in.vCar;
        d.vWheel = omegaC * d.P.wheelRadius;   // gearbox output = carrier speed x final drive
        d.accel = in.accel;
        d.grade = 0.0;
        d.extraResist = 0.0;
    }

    double step(double dt, double omegaC) override {
        writeHostState(omegaC);
        sim.step(dt);
        if (snd) {
            float smp = snd->sample(sim);
            audio->ring.push(audioFrame{smp, smp});
        }
        double t = sim.drive.coupled() ? sim.drive.clutchTorque * sim.drive.ratio() * sim.drive.P.finalDrive : 0.0;
        writeHostState(omegaC);
        return t;
    }

    double reflectedInertia() const override {
        const drivetrain &d = sim.drive;
        if (!d.coupled()) return 0.0;
        return d.P.inputInertia * sq(d.ratio() * d.P.finalDrive);
    }
    double substepDt() const override { return PHYS_DT; }
    void setTorqueTrim(double trim) override { sim.hostTrim = clampd(trim, 0.0, 1.0); }
    double rpm() const override { return sim.rpm(); }
    int gear() const override { return sim.drive.gear; }
    int gears() const override { return sim.drive.P.gears; }
    double totalRatio(int g) const override {
        const drivetrainParams &P = sim.drive.P;
        if (g == 0) return 0.0;
        double r = g > 0 ? P.ratios[g] : -P.reverseRatio;
        return P.primary * r * P.finalDrive;
    }
    double clutch() const override { return sim.drive.clutch; }
    double engineTorque() const override { return sim.drive.engineTorque; }
    double redline() const override { return sim.P.revLimit; }
    double idleRpm() const override { return sim.P.idleRpm; }
    bool shifting() const override { return sim.drive.shiftPhase != 0 || sim.drive.qsPhase != 0; }
    std::string message() const override { return sim.time - sim.drive.messageTime < 2.0 ? sim.drive.message : std::string(); }
    void forceGear(int g) override {
        sim.drive.gear = sim.drive.targetGear = g;
        sim.drive.shiftPhase = 0;
        sim.drive.clutch = g != 0 ? 1.0 : 0.0;
    }
    bool automatic() const override { return sim.drive.automatic; }
    void rollingStart(double omegaC) override {
        drivetrain &d = sim.drive;
        int g = cruiseGear(omegaC);
        d.gear = d.targetGear = g;
        d.shiftPhase = 0;
        d.clutch = 1.0;
        sim.omega = std::max(sim.P.idleRpm * RPM, omegaC * totalRatio(g));
        sim.rpmFilt = sim.rpm();
        d.omegaIn = sim.omega;
        d.v = in.vCar = omegaC * d.P.wheelRadius;
        d.lastShift = sim.time;
    }
    void setIgnition(bool on) override { sim.ignition = on; }
    void crank(bool on) override { sim.starter = on; }
    bool hasStarter() const override { return true; }
    bool hasDct() const override { return true; }
    bool hasSound() const override { return true; }
    bool startSound() override {
        if (audio) return true;
        if (type->exhaust) soundLayout = type->exhaust(model);
        const exhaustLayout *lay = type->exhaust ? &soundLayout : nullptr;
        snd = std::make_unique<engineSound>(1.0 / PHYS_DT, sim, lay);
        snd->setScene(model, lay);
        audio = std::make_unique<engineAudio>();
        audio->simPerOut = (1.0 / PHYS_DT) / engineAudio::RATE;
        audio->play();
        return true;
    }
    void setSoundMuted(bool m) override {
        if (audio) audio->muted = m;
    }
    ~engsimPowertrain() override {
        audio.reset();   // stop the stream before the synthesiser goes
        snd.reset();
    }
};

}  // namespace cs
