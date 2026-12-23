// car_simulator: a vehicle dynamics simulator. See README.md.
//   car_sim --test all            the plan's validation tests, headless
//   car_sim --drive               drive it in a window (builds with SFML)
//   car_sim --info                the car's parameters and where they come from
#include "src/tests.hpp"
#ifdef CS_WITH_SFML
#include "app/drive.hpp"
#endif
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using namespace cs;

// the whole of s as a number in [lo, hi], or exit with a message
static double numberIn(const std::string &opt, const std::string &s, double lo, double hi) {
    char *end = nullptr;
    double v = std::strtod(s.c_str(), &end);
    if (s.empty() || *end || !(v >= lo && v <= hi)) {
        std::fprintf(stderr, "%s: '%s' is not a number from %g to %g\n", opt.c_str(), s.c_str(), lo, hi);
        std::exit(2);
    }
    return v;
}

static void usage() {
    std::printf(
        "usage: car_sim [--car lfa] [--engine engsim|map] [options] <mode>\n"
        "modes:\n"
        "  --test <name|all>   validation tests: static ride coastdown accel topspeed braking skidpad\n"
        "                      stepsteer enginebraking slope numerics (exit code 1 if any is off)\n"
        "  --drive             interactive 3D window with engine sound (needs the SFML build)\n"
        "  --run <seconds>     full-throttle run from rest, telemetry to --csv (or stdout summary)\n"
        "  --screenshot <png>  the window drives itself for 6 s, saves a picture and quits\n"
        "  --info              parameters, published figures and estimates\n"
        "  --list              cars\n"
        "options:\n"
        "  --engine engsim     engine_simulator's engine (default when built with it)\n"
        "  --engine map        the car's torque-map engine (no engine_simulator needed)\n"
        "  --csv <dir>         write each test's telemetry as <dir>/<test>.csv\n"
        "  --dt <ms>           chassis step (default 1 ms)\n"
        "  --camera <name>     --drive, --screenshot: start in chase (default), bonnet, orbit, top or top-car\n"
        "  --assist off|<1-100> --drive: steering assist off, or the %% of front grip a held key or full stick uses (default 95)\n"
        "  --grip <0.1-3>      --drive: road grip multiplier (default 1 = dry asphalt)\n"
        "  --track <name>      --drive, --screenshot: circuit (default, from ../tracks) or flat (the proving ground)\n");
}

static void info(const std::string &id, engineKind k) {
    auto car = makeCar(id, k);
    const vehicleParams &P = car->P;
    std::printf("%s with %s\n", P.name.c_str(), car->pt->name().c_str());
    std::printf("  mass %.0f kg, %.1f%% front, CG %.2f m, wheelbase %.3f m, tracks %.3f / %.3f m\n", P.mass, 100 * P.frontWeight,
                P.cgHeight, P.wheelbase, 2 * P.front.halfTrack, 2 * P.rear.halfTrack);
    std::printf("  inertia (sprung) Ixx %.0f Iyy %.0f Izz %.0f kg m2, sprung mass %.0f kg\n", P.Ixx, P.Iyy, P.Izz, car->ms);
    for (int a = 0; a < 2; a++) {
        const axleParams &A = a == 0 ? P.front : P.rear;
        int i = a == 0 ? FL : RL;
        std::printf("  %s: tyre %s, spring %.0f N/mm at the wheel (%.2f Hz), ARB %.0f N/mm, RC %.0f mm, camber %.1f deg, brake %.0f N m\n",
                    a == 0 ? "front" : "rear ", A.tire.name, car->kSpring[i] / 1000, A.rideFreq, A.arbRate / 1000,
                    A.rollCentre * 1000, A.staticCamber / DEG, A.brakeTorque);
    }
    std::printf("  aero CdA %.2f m2 (+%.2f wing up), ClA front %.2f rear %.2f (+%.2f wing up)\n", P.aero.CdA, P.aero.wingCdA,
                P.aero.ClAFront, P.aero.ClARear, P.aero.wingClA);
    std::printf("  gearing:");
    for (int g = 1; g <= car->pt->gears(); g++)
        std::printf(" %d: %.0f km/h", g, car->pt->redline() * RPM / car->pt->totalRatio(g) * car->c[RL].Re / KMH);
    std::printf(" at %.0f rpm\n", car->pt->redline());
    for (const std::string &n : P.notes) std::printf("  %s\n", n.c_str());
}

int main(int argc, char **argv) {
    testContext ctx;
    std::string mode, arg, shot, camera, trackName = "circuit";
    double assistShare = 0.95, grip = 1.0;   // --drive: share of the front grip a held key uses (0: assist off), road grip
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", a.c_str()); std::exit(2); }
            return argv[++i];
        };
        if (a == "--car") ctx.car = next();
        else if (a == "--engine") {
            std::string e = next();
            if (e == "engsim") ctx.engine = engineKind::engsim;
            else if (e == "map") ctx.engine = engineKind::map;
            else { std::fprintf(stderr, "--engine engsim|map\n"); return 2; }
        } else if (a == "--csv") ctx.csvDir = next();
        else if (a == "--dt") ctx.dt = std::atof(next().c_str()) / 1000.0;
        else if (a == "--test") { mode = "test"; arg = next(); }
        else if (a == "--run") { mode = "run"; arg = next(); }
        else if (a == "--drive") mode = "drive";
        else if (a == "--screenshot") { mode = "drive"; shot = next(); }
        else if (a == "--camera") camera = next();
        else if (a == "--track") trackName = next();
        else if (a == "--assist") {
            std::string s = next();
            assistShare = s == "off" ? 0.0 : numberIn(a, s, 1, 100) / 100.0;
        } else if (a == "--grip") grip = numberIn(a, next(), 0.1, 3.0);
        else if (a == "--info") mode = "info";
        else if (a == "--list") mode = "list";
        else if (a == "-h" || a == "--help") { usage(); return 0; }
        else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); usage(); return 2; }
    }
    try {
        if (mode == "list") {
            for (const carEntry &c : carList())
                std::printf("%-6s %s%s\n", c.id, c.name, c.engsimType ? "  (engine_simulator engine)" : "");
            return 0;
        }
        if (mode == "info") { info(ctx.car, ctx.engine); return 0; }
        if (mode == "test") {
            testRunner t;
            t.ctx = ctx;
            return t.run(arg);
        }
        if (mode == "run") {
            testRunner t;
            t.ctx = ctx;
            auto r = t.accelRun(false, "run", std::atof(arg.c_str()));
            std::printf("0-100 km/h %.2f s, 0-200 %.2f s, quarter mile %.2f s at %.1f km/h, top %.1f km/h\n", r.t100, r.t200, r.tq,
                        r.vq / KMH, r.vmax / KMH);
            return 0;
        }
        if (mode == "drive") {
#ifdef CS_WITH_SFML
            return driveApp(ctx.car, ctx.engine, shot, camera, assistShare, grip, trackName);
#else
            std::fprintf(stderr, "this build has no window (build with `make`, which needs SFML 3)\n");
            return 2;
#endif
        }
    } catch (const std::exception &e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
    usage();
    return 2;
}
