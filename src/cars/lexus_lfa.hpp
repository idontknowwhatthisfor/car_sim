// Lexus LFA (2010-2012). Published figures where they exist, estimates where they don't; notes[]
// (shown by --info) says which is which.
//
// Published (Lexus / Toyota specification sheets, road tests):
//   wheelbase 2605 mm, track 1580 / 1570 mm, kerb 1480 kg, 48:52 weight distribution (Lexus),
//   steering ratio 14.3:1, 2.35 turns lock to lock, gears 3.231 2.188 1.609 1.233 0.970 0.795,
//   final drive 3.417 x counter gear 1.259 (= 4.302), tyres 265/35 R20 and 305/30 R20 (Bridgestone
//   Potenza), carbon-ceramic discs 390 mm front / 360 mm rear, Torsen limited-slip differential,
//   Cd 0.31 (CdA ~0.59 m^2), top speed 325 km/h, 0-100 km/h 3.7 s, double wishbone front, multi-link
//   rear, anti-roll bars both ends. Engine 1LR-GUE V10, 4805 cc, 412 kW at 8700 rpm, 480 N m at 6800.
#pragma once
#include "../powertrain.hpp"
#include "../vehicle_params.hpp"

namespace cs {

inline vehicleParams lexusLfa() {
    vehicleParams p;
    p.name = "Lexus LFA";
    p.mass = 1680.0;              // Edmunds weighed its car at 3546 lb (1608 kg) with fuel, plus a 75 kg driver
    p.length = 4.505; p.width = 1.895; p.height = 1.220; p.frontOverhang = 0.965;   // Lexus (overhang estimated)
    p.frontWeight = 0.49;         // Lexus quotes 48:52 dry, Edmunds weighed 50.1% front with fuel
    p.cgHeight = 0.45;            // estimate: low front-mid-engine car with a dry sump
    p.wheelbase = 2.605;
    p.Ixx = 430.0;                // estimates (sprung mass about its CG)
    p.Iyy = 1850.0;
    p.Izz = 2050.0;

    // tyres: Bridgestone Potenza 265/35 R20 (front), 305/30 R20 (rear). Coefficients are estimates for
    // a dry summer high-performance tyre, sized so the car makes ~1.0 g on a skidpad as tested
    tireParams tf;
    tf.name = "265/35 R20";
    tf.R0 = 0.347;
    tf.kz = 300e3;
    tf.Fz0 = 3800.0;
    tf.muY = 1.25; tf.muYLoad = -0.12; tf.Cy = 1.35; tf.Ey = -0.5;
    tf.Ky1 = 19.0; tf.Ky2 = 1.9;
    tf.muX = 1.38; tf.muXLoad = -0.10; tf.Cx = 1.5; tf.Kx1 = 21.0;
    tf.crr = 0.010;
    tireParams tr = tf;
    tr.name = "305/30 R20";
    tr.R0 = 0.346;
    tr.kz = 330e3;
    tr.Fz0 = 4100.0;
    tr.Ky1 = 21.0;
    tr.Kx1 = 22.0;

    axleParams &F = p.front;
    F.halfTrack = 1.580 / 2.0;
    F.unsprungMass = 40.0;
    F.wheelInertia = 1.10;
    F.rideFreq = 1.75;
    F.dampBump = 0.30; F.dampRebound = 0.60;
    F.bumpTravel = 0.055; F.reboundTravel = 0.070;
    F.arbRate = 65e3;
    F.rollCentre = 0.040;
    F.anti = 0.15;
    F.staticCamber = -1.8 * DEG;
    F.camberGain = -0.75 * DEG / 0.025;
    F.staticToe = 0.03 * DEG;
    F.bumpSteer = 0.0;
    F.brakeTorque = 3000.0;
    F.steered = true;
    F.tire = tf;

    axleParams &R = p.rear;
    R.halfTrack = 1.570 / 2.0;
    R.unsprungMass = 45.0;
    R.wheelInertia = 1.30;
    R.rideFreq = 1.95;
    R.dampBump = 0.30; R.dampRebound = 0.60;
    R.bumpTravel = 0.055; R.reboundTravel = 0.070;
    R.arbRate = 60e3;
    R.rollCentre = 0.080;
    R.anti = 0.30;
    R.staticCamber = -1.4 * DEG;
    R.camberGain = -0.6 * DEG / 0.025;
    R.staticToe = 0.12 * DEG;
    R.bumpSteer = 0.05 * DEG / 0.025;   // a little toe-in in bump: stable in roll
    R.brakeTorque = 1600.0;
    R.handbrakeTorque = 900.0;
    R.driven = true;
    R.tire = tr;

    p.aero.CdA = 0.59;            // Cd 0.31 (published, wing down)
    p.aero.ClAFront = 0.08;       // estimates: underbody and front splitter
    p.aero.ClARear = 0.04;
    p.aero.cpHeight = 0.50;
    // the rear wing rises above 80 km/h and drops below 40 km/h. Its drag is an estimate set so the
    // car tops out near Lexus's 325 km/h at the power peak rather than at the 6th-gear limiter (340)
    p.aero.wingUpSpeed = 80.0 * KMH;
    p.aero.wingDownSpeed = 40.0 * KMH;
    p.aero.wingCdA = 0.13;
    p.aero.wingClA = 0.14;

    p.steering.ratio = 14.3;
    p.steering.lockToLock = 2.35;
    p.steering.lockAngle = 65.0 * DEG;   // chosen for driving, not the real car's (2.35 turns at 14.3:1 is ~30 deg)
    p.steering.ackermann = 0.5;
    p.steering.casterTrail = 0.025;

    p.driveline.diff = diffType::torsen;
    p.driveline.lsdPreload = 30.0;
    p.driveline.lsdRampPower = 0.43;    // torque bias ratio ~2.5 (estimate)
    p.driveline.lsdRampCoast = 0.43;
    p.driveline.diffInertia = 0.12;
    p.driveline.halfshaftStiffness = 12000.0;
    p.driveline.efficiency = 0.88;   // transaxle with a counter gear and torque tube (estimate)

    p.brakeBiasFront = 3000.0 / (3000.0 + 1600.0);

    p.notes = {
        "published: wheelbase 2605 mm, tracks 1580/1570 mm, kerb 1480 kg, 48:52 weight, steering 14.3:1 and 2.35 turns,",
        "           gear ratios, final drive 3.417 x 1.259, tyre sizes, CdA 0.59, Torsen LSD",
        "estimated: CG height 0.45 m, inertias, unsprung masses, wheel inertias, ride frequencies, damping,",
        "           anti-roll bar rates, roll centres, anti-dive/squat, camber and toe, brake torques,",
        "           downforce (ClA 0.26 m^2 with the wing up), the wing's drag (CdA +0.13), tyre coefficients,",
        "           Torsen bias ratio 2.5, driveline efficiency 0.88",
        "mass is the 1608 kg Edmunds weighed (with fuel) plus a 75 kg driver: 1680 kg",
    };
    return p;
}

// gearing as the LFA has it: Lexus's own final drive and the tyres' effective rolling radius
constexpr double LFA_FINAL_DRIVE = 3.417 * 1.259;
constexpr double LFA_ROLLING_RADIUS = 0.340;
constexpr double LFA_LAUNCH_RPM = 3800.0;   // Edmunds: best launches near 3000 rpm, 4500 rpm "just smokes the tires"

// the torque-map engine for builds without engine_simulator: the 1LR-GUE's published curve, shaped
inline mapEngineParams lexusLfaMapEngine() {
    mapEngineParams e;
    e.wot = {{1000, 290}, {2000, 340}, {3000, 385}, {4000, 415}, {5000, 440}, {6000, 465},
             {6800, 480}, {7500, 475}, {8000, 468}, {8700, 452}, {9000, 435}};
    e.inertia = 0.14;
    e.frictionIdle = 25.0;
    e.frictionRedline = 95.0;
    e.idleRpm = 1000.0;
    e.revLimit = 9000.0;
    e.revResume = 8700.0;
    e.ratios = {3.231, 2.188, 1.609, 1.233, 0.970, 0.795};
    e.reverse = 3.25;
    e.finalDrive = LFA_FINAL_DRIVE;
    e.clutchCapacity = 720.0;
    e.inputInertia = 0.025;
    e.shiftTime = 0.15;
    e.upRpm = 8800.0;
    e.downRpm = 3000.0;
    e.launchRpm = LFA_LAUNCH_RPM;
    return e;
}

}  // namespace cs
