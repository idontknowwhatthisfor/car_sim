// tyre model: Pacejka Magic Formula force curves (lateral and longitudinal, with load sensitivity),
// combined slip by the normalised slip vector, camber as an equivalent slip angle, and a
// deflection-state transient model (relaxation lengths) so the tyre is a spring at standstill and lags
// realistically at speed. Plan sections "Tire model" and "Transients and low speed".
#pragma once
#include "math.hpp"

namespace cs {

struct tireParams {
    const char *name = "generic road tyre";
    double R0 = 0.33;            // m, unloaded radius
    double kz = 280e3;           // N/m, vertical stiffness
    double cz = 450.0;           // N s/m, vertical damping
    double Fz0 = 4000.0;         // N, rated (nominal) load
    // lateral: Fy = D sin(C atan(B a - E (B a - atan(B a)))), a = tan(slip angle)
    double Cy = 1.35;
    double muY = 1.05;           // peak friction at Fz0
    double muYLoad = -0.10;      // change of peak friction per unit of dfz = (Fz - Fz0) / Fz0
    double Ey = -0.6;
    double Ky1 = 18.0;           // cornering stiffness peak, in Fz0 per rad
    double Ky2 = 1.9;            // load (in Fz0) where the cornering stiffness peaks
    // longitudinal: same shape in the slip ratio
    double Cx = 1.65;
    double muX = 1.12;
    double muXLoad = -0.08;
    double Ex = 0.0;
    double Kx1 = 20.0;           // slip stiffness, in Fz per unit slip ratio
    // camber: thrust Cg * Fz per rad, folded into the lateral slip; and a small loss of peak grip
    double camberThrust = 0.9;
    double camberMuLoss = 2.0;   // peak mu x (1 - loss * gamma^2)
    // transients: relaxation lengths at Fz0 (they scale with the slip stiffness, i.e. grow with load)
    double sigmaX0 = 0.16, sigmaY0 = 0.45;   // m
    double lowSpeedDamp = 0.004;             // s: deflection-rate damping below vLowDamp
    double vLowDamp = 3.0;                   // m/s
    // aligning moment: pneumatic trail at small slip, at Fz0
    double trail0 = 0.040;       // m
    // rolling resistance coefficient
    double crr = 0.011;
    // surface grip multiplier is applied by the caller (mu of the road)
};

// the steady-state curve of one direction
struct mfCurve {
    double B = 10, C = 1.4, D = 1000, E = 0;
    double operator()(double s) const {
        double bs = B * s;
        return D * std::sin(C * std::atan(bs - E * (bs - std::atan(bs))));
    }
    // slip where the curve peaks: C atan(B s - E(...)) = pi/2, solved on B s
    double peakSlip() const {
        double target = std::tan(0.5 * PI / C);   // value of (B s - E(B s - atan B s)) at the peak
        double lo = 0.0, hi = 100.0;              // in units of B s
        for (int i = 0; i < 80; i++) {
            double m = 0.5 * (lo + hi);
            double f = m - E * (m - std::atan(m));
            if (f < target) lo = m; else hi = m;
        }
        return 0.5 * (lo + hi) / B;
    }
};

// per-wheel tyre state: the carcass deflections that carry the transient slips
struct tireState {
    double u = 0.0;     // m, longitudinal deflection (kappa' = u / sigmaX)
    double v = 0.0;     // m, lateral deflection (tan alpha' = v / sigmaY)
    // last outputs
    double Fx = 0, Fy = 0, Mz = 0;
    double kappa = 0, alpha = 0;       // transient slip ratio and slip angle (rad) the forces came from
    double sigmaX = 0.16, sigmaY = 0.45;
    double grip = 0;                   // 0..1: share of the available friction in use
};

struct tireCurves {
    mfCurve fx, fy;
    double Kx = 0, Ky = 0;             // slip stiffnesses (N per unit slip, N per rad)
    double kappaPk = 0.1, alphaPk = 0.1;
    double muX = 1, muY = 1;
};

// the curves at a given load, camber and road friction
inline tireCurves curvesAt(const tireParams &P, double Fz, double gamma, double roadMu) {
    tireCurves c;
    Fz = std::max(Fz, 1.0);
    double dfz = (Fz - P.Fz0) / P.Fz0;
    double camberLoss = std::max(0.5, 1.0 - P.camberMuLoss * gamma * gamma);
    c.muY = std::max(0.3, P.muY * (1.0 + P.muYLoad * dfz)) * camberLoss * roadMu;
    c.muX = std::max(0.3, P.muX * (1.0 + P.muXLoad * dfz)) * camberLoss * roadMu;
    c.Ky = P.Ky1 * P.Fz0 * std::sin(2.0 * std::atan(Fz / (P.Ky2 * P.Fz0)));
    c.Kx = P.Kx1 * Fz;
    c.fy.C = P.Cy; c.fy.D = c.muY * Fz; c.fy.E = P.Ey; c.fy.B = c.Ky / (P.Cy * c.fy.D);
    c.fx.C = P.Cx; c.fx.D = c.muX * Fz; c.fx.E = P.Ex; c.fx.B = c.Kx / (P.Cx * c.fx.D);
    c.alphaPk = c.fy.peakSlip();
    c.kappaPk = c.fx.peakSlip();
    return c;
}

// relaxation lengths at a load: proportional to the slip stiffness (constant carcass stiffness)
inline void relaxationLengths(const tireParams &P, const tireCurves &c, double &sx, double &sy) {
    double ky0 = P.Ky1 * P.Fz0 * std::sin(2.0 * std::atan(1.0 / P.Ky2));
    double kx0 = P.Kx1 * P.Fz0;
    sx = std::max(0.03, P.sigmaX0 * c.Kx / kx0);
    sy = std::max(0.08, P.sigmaY0 * c.Ky / ky0);
}

// steady (or transient) forces from slips: combined by the normalised slip vector.
// kappa: slip ratio, tanA: tan of the slip angle (positive: the tyre is pushed toward +lateral, i.e.
// the contact slides toward -lateral), gamma: inclination (rad, + leans toward +lateral)
inline void combinedForces(const tireParams &P, const tireCurves &c, double Fz, double kappa, double tanA, double gamma,
                           double &Fx, double &Fy, double &Mz, double &grip) {
    if (Fz <= 0.0) { Fx = Fy = Mz = grip = 0.0; return; }
    // camber thrust as an equivalent slip angle, so it saturates with the rest of the grip
    double tanEq = tanA + P.camberThrust * Fz * gamma / std::max(c.Ky, 1.0);
    double kn = kappa / c.kappaPk, an = tanEq / std::tan(c.alphaPk);
    double rho = std::sqrt(kn * kn + an * an);
    double Fx0, Fy0;
    if (rho < 1e-9) {
        Fx0 = c.Kx * kappa;
        Fy0 = c.Ky * tanEq;
    } else {
        Fx0 = c.fx(rho * c.kappaPk) * kn / rho;
        Fy0 = c.fy(rho * std::tan(c.alphaPk)) * an / rho;
    }
    Fx = Fx0;
    Fy = Fy0;
    grip = std::min(1.0, std::hypot(Fx / c.fx.D, Fy / c.fy.D));
    // aligning moment: pneumatic trail falls to zero at the lateral peak, so Mz peaks well before Fy
    double load = std::sqrt(Fz / P.Fz0);
    double a = std::fabs(an);
    double trail = P.trail0 * load * std::max(0.0, 1.0 - a * a);
    // the pure lateral part (camber thrust has almost no trail)
    double fyPure = Fy * (std::fabs(tanEq) > 1e-9 ? std::clamp(tanA / tanEq, -2.0, 2.0) : 1.0);
    Mz = -trail * fyPure;
}

}  // namespace cs
