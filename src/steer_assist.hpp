// keyboard steering assist: turns a left/right key into a road-wheel angle that works the front tyres
// at a set share (95 %) of their available grip.
//
// The front tyres make their force from their slip angle, the angle between where they point and where
// the front axle is going. So with a key held the assist steers to   road angle = front axle's velocity
// angle + target slip,   where the target slip is the one at which the lateral curve gives 95 % of its
// peak (on the rising side, reduced by whatever longitudinal slip braking takes), toward the key's side.
// With no key held the wheels go back to centre. It does nothing about slides: if the rear steps out,
// catching it is the driver's job (the other key gives 95 % grip the other way: countersteer).
// Run once per chassis step. Below walking pace slip angles mean nothing, so it steers by geometry.
#pragma once
#include "vehicle.hpp"

namespace cs {

// tan of the slip angle, on the rising side of the curve, where it gives the share f of its peak
inline double tanSlipForShare(const mfCurve &c, double f, double tanPk) {
    double lo = 0.0, hi = tanPk;
    for (int i = 0; i < 40; i++) {
        double m = 0.5 * (lo + hi);
        if (c(m) < f * c.D) lo = m; else hi = m;
    }
    return 0.5 * (lo + hi);
}

struct steerAssist {
    double share = 0.95;        // share of the front tyres' grip to use with a key held
    double rate = 3.0;          // rad/s: fastest road-wheel movement (about 2460 deg/s at a 14.3:1 wheel)
    double vLow = 2.0, vHigh = 5.0;   // m/s: geometric steering below vLow, full assist above vHigh

    double road = 0.0;          // road-wheel angle, rad (left +)
    // what it worked out last step, for the readout
    double alphaTarget = 0.0;

    void reset() { road = alphaTarget = 0.0; }

    // key: +1 left, -1 right, 0 none. Returns the steering-wheel angle for controls::steer.
    double update(const vehicle &car, int key, double dt) {
        const vehicleParams &P = car.P;
        const double maxRoad = P.steering.maxRoad();
        const double vx = car.vLong(), vy = car.vLat(), r = car.yawRate();
        const double geometric = key * maxRoad;
        double target = geometric;

        if (vx > vLow && key != 0) {
            // front tyres: the slip angle for the share of grip, load-weighted over the two
            double sumF = 0.0, sumTan = 0.0;
            for (int i : {FL, FR}) {
                const cornerState &k = car.c[i];
                if (k.Fz < 50.0) continue;
                const tireCurves &cv = k.curves;
                double tanPk = std::tan(cv.alphaPk);
                double rho = tanSlipForShare(cv.fy, share, tanPk) / tanPk;   // in units of the peak
                double kn = k.slipRatio() / cv.kappaPk;                      // braking uses some of it
                double an = std::sqrt(std::max(rho * rho - kn * kn, 0.0));
                sumTan += an * tanPk * k.Fz;
                sumF += k.Fz;
            }
            alphaTarget = sumF > 0.0 ? std::atan(sumTan / sumF) : 0.0;

            // the front axle's velocity angle in the body
            double a = car.mount[FL].x;
            double betaF = std::atan2(vy + r * a, vx);
            double assisted = betaF + key * alphaTarget;
            double w = clampd((vx - vLow) / (vHigh - vLow), 0.0, 1.0);
            target = lerp(geometric, assisted, w);
        } else {
            alphaTarget = 0.0;
        }
        target = clampd(target, -maxRoad, maxRoad);
        road += clampd(target - road, -rate * dt, rate * dt);
        return road * P.steering.ratio;
    }
};

}  // namespace cs
