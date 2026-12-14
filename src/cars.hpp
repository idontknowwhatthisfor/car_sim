// the car list. Adding a car: write src/cars/<car>.hpp with a function that returns its vehicleParams
// (and, if it has no engine_simulator engine, a mapEngineParams), then add one entry below.
#pragma once
#include "vehicle.hpp"
#include "cars/lexus_lfa.hpp"
#ifdef CS_WITH_ENGSIM
#include "engsim_powertrain.hpp"
#endif
#include <functional>
#include <stdexcept>

#ifndef CS_ENGSIM_DIR
#define CS_ENGSIM_DIR "../engine_simulator"
#endif

namespace cs {

enum class engineKind { automatic, engsim, map };   // automatic: engine_simulator if built with it

struct carEntry {
    const char *id;
    const char *name;
    std::function<vehicleParams()> params;
    std::function<mapEngineParams()> mapEngine;   // the fallback engine
    const char *engsimType;                       // engine_simulator --engine-type id, or nullptr
    double finalDrive, rollingRadius;             // gearing overrides for the engine_simulator engine
    double launchRpm = 0.0;                       // >0: rpm its launch control holds at full throttle
};

inline const std::vector<carEntry> &carList() {
    static const std::vector<carEntry> cars = {
        {"lfa", "Lexus LFA", lexusLfa, lexusLfaMapEngine, "lfa", LFA_FINAL_DRIVE, LFA_ROLLING_RADIUS, LFA_LAUNCH_RPM},
    };
    return cars;
}

inline const carEntry &findCar(const std::string &id) {
    for (const carEntry &c : carList())
        if (id == c.id) return c;
    throw std::runtime_error("no car '" + id + "' (try --list)");
}

inline std::string engsimDir() {
    if (const char *e = std::getenv("ENGSIM_DIR")) return e;
    return CS_ENGSIM_DIR;
}

inline bool haveEngsim() {
#ifdef CS_WITH_ENGSIM
    return true;
#else
    return false;
#endif
}

inline std::unique_ptr<powertrain> makePowertrain(const carEntry &c, engineKind kind) {
    bool useEngsim = kind == engineKind::engsim || (kind == engineKind::automatic && haveEngsim() && c.engsimType);
#ifdef CS_WITH_ENGSIM
    if (useEngsim) {
        if (!c.engsimType) throw std::runtime_error(std::string(c.name) + " has no engine_simulator engine");
        engsimOverrides o;
        o.finalDrive = c.finalDrive;
        o.wheelRadius = c.rollingRadius;
        o.launchRpm = c.launchRpm;
        vehicleParams p = c.params();
        o.carrierInertia = p.driveline.diffInertia + 2.0 * p.driveline.sideGearInertia;
        return std::make_unique<engsimPowertrain>(engsimDir(), c.engsimType, o);
    }
#else
    if (useEngsim) throw std::runtime_error("this build has no engine_simulator (build with `make` and ENGSIM=...)");
#endif
    return std::make_unique<mapPowertrain>(c.mapEngine());
}

inline std::unique_ptr<vehicle> makeCar(const std::string &id, engineKind kind) {
    const carEntry &c = findCar(id);
    return std::make_unique<vehicle>(c.params(), makePowertrain(c, kind));
}

}  // namespace cs
