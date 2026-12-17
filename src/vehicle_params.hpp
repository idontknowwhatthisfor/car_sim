// everything that describes one car, in SI units. A car is a function that fills a vehicleParams
// (src/cars/*.hpp); the vehicle model (src/vehicle.hpp) never holds car-specific numbers.
#pragma once
#include "tire.hpp"
#include <string>
#include <vector>

namespace cs {

// one axle's suspension corners (left and right are mirror images)
struct axleParams {
    double halfTrack = 0.78;       // m, centreline to tyre centre
    double unsprungMass = 40.0;    // kg per corner: wheel, tyre, brake, upright, half the links
    double wheelInertia = 1.1;     // kg m^2 about the spin axis: wheel, tyre, disc
    // springs and dampers, as rates at the wheel
    double rideFreq = 1.8;         // Hz: the spring rate is set from it and the sprung corner mass
    double springRate = 0.0;       // N/m at the wheel; 0: from rideFreq
    double dampBump = 0.35, dampRebound = 0.75;   // damping ratios (of critical, sprung corner) in bump and rebound
    double bumpTravel = 0.060, reboundTravel = 0.070;   // m from static to the stops
    double bumpStopRate = 400e3;   // N/m, progressive (quadratic) over the last stopLength
    double stopLength = 0.020;     // m
    double arbRate = 0.0;          // N/m at the wheel per m of left-right travel difference
    // geometry
    double rollCentre = 0.05;      // m above the ground
    double anti = 0.10;            // anti-dive (front) / anti-squat and anti-lift (rear), fraction
    double staticCamber = -1.0 * DEG;    // rad (negative: top of the tyre leans in)
    double camberGain = -0.6 * DEG / 0.025;   // rad per m of bump travel
    double staticToe = 0.05 * DEG;      // rad per wheel, positive toe-in
    double bumpSteer = 0.0;        // rad of toe-in per m of bump
    // brakes: torque per wheel at full line pressure
    double brakeTorque = 2500.0;   // N m
    double handbrakeTorque = 0.0;  // N m per wheel
    bool steered = false, driven = false;
    tireParams tire;
};

struct aeroParams {
    double rho = 1.225;            // kg/m^3
    double CdA = 0.6;              // m^2
    double ClAFront = 0.0, ClARear = 0.0;  // m^2 of downforce (positive = down) at each axle
    double cpHeight = 0.45;        // m above ground where drag acts
    // an active rear wing (the LFA's rises above 80 km/h and drops below 40): extra drag and rear
    // downforce while it is up
    double wingUpSpeed = 0.0, wingDownSpeed = 0.0;   // m/s; 0: no active wing
    double wingCdA = 0.0, wingClA = 0.0;              // m^2 added while up
};

struct steeringParams {
    double ratio = 14.0;           // steering wheel angle / mean road-wheel angle
    double lockToLock = 2.5;       // turns
    double lockAngle = 0.0;        // rad, mean road-wheel angle at full lock; 0: from lockToLock and ratio
    double ackermann = 0.6;        // 0 parallel .. 1 full Ackermann
    double casterTrail = 0.020;    // m, mechanical trail
    double armLength = 0.14;       // m, steering arm
    double assistLow = 0.75, assistHigh = 0.25;   // share of the rack force the power steering takes
    // mean road-wheel angle at full lock, rad
    double maxRoad() const { return lockAngle > 0.0 ? lockAngle : lockToLock * PI / ratio; }
};

enum class diffType { open, clutchLsd, torsen, locked };

struct drivelineParams {
    diffType diff = diffType::open;
    double lsdPreload = 0.0;       // N m between the side gears
    double lsdRampPower = 0.0, lsdRampCoast = 0.0;  // locking torque per N m of input torque
    double diffInertia = 0.12;     // kg m^2 at the carrier: ring gear, carrier, gearbox output
    double sideGearInertia = 0.01; // kg m^2 each
    double halfshaftStiffness = 12000.0;  // N m/rad per side
    double halfshaftDampRatio = 0.25;
    double efficiency = 0.92;      // gearbox and final drive, applied in the direction of power flow
};

struct aidsParams {
    bool abs = true, tc = true;
    double absTarget = -0.12, absBand = 0.03;   // slip ratio: hold between target - band and target
    double absDumpRate = 8.0, absApplyRate = 1.5;   // line pressure share per s
    double absLag = 0.007;         // s, hydraulic lag
    double tcTarget = 0.11;        // slip ratio the driven wheels are held to
    double tcKp = 0.3;             // torque share cut per unit of slip over the target
    double tcKi = 5.0;             // per second per unit of slip error
    double tcRecover = 1.0;        // share per second handed back while the slip is under the target
    double tcMinTrim = 0.5;        // it never takes more than this share away (the engine must keep its revs)
};

struct vehicleParams {
    std::string name = "car";
    double mass = 1400.0;          // kg, total with driver and fuel
    double frontWeight = 0.55;     // share of the static weight on the front axle
    double cgHeight = 0.50;        // m
    double wheelbase = 2.6;        // m
    double length = 4.5, width = 1.85, height = 1.30, frontOverhang = 0.9;   // m, the body's outline (drawing only)
    double Ixx = 500, Iyy = 2000, Izz = 2200;   // kg m^2, sprung mass about its CG
    axleParams front, rear;
    aeroParams aero;
    steeringParams steering;
    drivelineParams driveline;
    aidsParams aids;
    double brakeBiasFront = 0.65;  // share of the total brake torque at the front (informative; per-axle torques set it)
    // where the published figures come from and what is estimated: shown by --info
    std::vector<std::string> notes;
};

}  // namespace cs
