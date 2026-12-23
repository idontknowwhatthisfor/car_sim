// steering assist: turns a left/right key, or a controller's stick, into a road-wheel angle that works
// the front tyres at a set share (95 %) of their available grip.
//
// The front tyres make their force from their slip angle, the angle between where they point and where
// the front axle is going. So with a key held the assist steers to   road angle = front axle's velocity
// angle + target slip,   where the target slip is the one at which the lateral curve gives 95 % of its
// peak (on the rising side, reduced by whatever longitudinal slip braking takes), toward the key's side.
// With no key held the wheels go back to centre. It does nothing about slides: if the rear steps out,
// catching it is the driver's job (the other key gives 95 % grip the other way: countersteer).
//
// A stick at the end of its travel is a held key, and part of the travel asks for that part of the force.
// There the wheels go to the angle that gives it in a steady turn instead of chasing the axle's velocity
// angle: chasing it holds the front force constant, which takes away the front tyres' share of the yaw
// damping, and above 150 km/h the car then weaves after every movement of the thumb. They follow the
// velocity angle only once it is further from the steady turn's than the car's own swinging takes it (a
// slide), so a little countersteer already points them where the car is going.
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
    double share = 0.95;        // share of the front tyres' grip to use with a key held or the stick at its end
    double rate = 3.0;          // rad/s: fastest road-wheel movement (about 2460 deg/s at a 14.3:1 wheel)
    double vLow = 2.0, vHigh = 5.0;   // m/s: geometric steering below vLow, full assist above vHigh
    // the stick: how far the velocity angle may be from the steady turn's before it counts as a slide (less
    // the further the stick is over), and the travel over which following a slide fades in from the centre
    double swing = 6.0 * DEG, centre = 0.25;

    double road = 0.0;          // road-wheel angle, rad (left +)
    // what it worked out last step, for the readout
    double alphaTarget = 0.0;

    void reset() { road = alphaTarget = 0.0; }

    // in: +1 left key, -1 right key, 0 none, a stick anywhere between. Returns the steering-wheel angle
    // for controls::steer.
    double update(const vehicle &car, double in, double dt) {
        const vehicleParams &P = car.P;
        const double maxRoad = P.steering.maxRoad();
        const double vx = car.vLong(), vy = car.vLat(), r = car.yawRate();
        const double geometric = in * maxRoad;
        const double amount = std::min(1.0, std::fabs(in));
        double target = geometric;

        if (vx > vLow && amount > 0.0) {
            // front tyres: the slip angle for the share of grip, load-weighted over the two
            double sumF = 0.0, sumTan = 0.0, peak = 0.0;
            for (int i : {FL, FR}) {
                const cornerState &k = car.c[i];
                if (k.Fz < 50.0) continue;
                const tireCurves &cv = k.curves;
                double tanPk = std::tan(cv.alphaPk);
                double full = tanSlipForShare(cv.fy, share, tanPk);
                double rho = full / tanPk;                                   // in units of the peak
                double kn = k.slipRatio() / cv.kappaPk;                      // braking uses some of it
                double an = std::sqrt(std::max(rho * rho - kn * kn, 0.0));
                double part = tanSlipForShare(cv.fy, share * amount, tanPk) / full;   // 1 with a key
                sumTan += an * part * tanPk * k.Fz;
                sumF += k.Fz;
                peak += cv.fy.D;
            }
            alphaTarget = sumF > 0.0 ? std::atan(sumTan / sumF) : 0.0;

            // the front axle's velocity angle in the body
            double a = car.mount[FL].x;
            double betaF = std::atan2(vy + r * a, vx);
            if (amount < 1.0) {
                double steady = sgn(in) * steadyAngle(car, share * amount * peak / (P.mass * P.frontWeight), vx);
                double off = betaF - steady, own = swing * (1.0 - amount);
                double fade = 1.0 - sq(1.0 - std::min(1.0, amount / centre));
                betaF = steady + fade * (off - clampd(off, -own, own));
            }
            double assisted = betaF + sgn(in) * alphaTarget;
            double w = clampd((vx - vLow) / (vHigh - vLow), 0.0, 1.0);
            target = lerp(geometric, assisted, w);
        } else {
            alphaTarget = 0.0;
        }
        target = clampd(target, -maxRoad, maxRoad);
        road += clampd(target - road, -rate * dt, rate * dt);
        return road * P.steering.ratio;
    }

private:
    // the front axle's velocity angle in a steady left turn at ay (m/s^2): the turn's own geometry less the
    // slip angle the rear tyres need for their share of the force
    static double steadyAngle(const vehicle &car, double ay, double vx) {
        const vehicleParams &P = car.P;
        double force = P.mass * (1.0 - P.frontWeight) * ay, peak = 0.0, sumF = 0.0, sumTan = 0.0;
        for (int i : {RL, RR}) peak += car.c[i].curves.fy.D;
        for (int i : {RL, RR}) {
            const cornerState &k = car.c[i];
            if (k.Fz < 50.0) continue;
            sumTan += tanSlipForShare(k.curves.fy, std::min(force / peak, 0.98), std::tan(k.curves.alphaPk)) * k.Fz;
            sumF += k.Fz;
        }
        return std::atan(P.wheelbase * ay / sq(vx)) - (sumF > 0.0 ? std::atan(sumTan / sumF) : 0.0);
    }
};

}  // namespace cs
