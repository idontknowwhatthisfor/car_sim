// CSV telemetry: one row per call, the plan's "Telemetry" channels. Open the file in a spreadsheet
// or plot it (columns are named in the first row).
#pragma once
#include "vehicle.hpp"
#include <cstdio>
#include <string>

namespace cs {

struct telemetry {
    std::FILE *f = nullptr;
    explicit telemetry(const std::string &path) {
        f = std::fopen(path.c_str(), "w");
        if (!f) { std::perror(path.c_str()); return; }
        std::fprintf(f, "t,x,y,z,v_kmh,vx,vy,ax_g,ay_g,yaw_rate,roll_deg,pitch_deg,yaw_deg,steer_deg,road_deg,throttle,brake,"
                        "rpm,gear,clutch,engine_nm,carrier_nm,tc_trim,abs,wing");
        const char *w[4] = {"fl", "fr", "rl", "rr"};
        for (auto n : w)
            std::fprintf(f, ",fz_%s,fx_%s,fy_%s,slip_%s,alpha_deg_%s,omega_%s,susp_mm_%s,camber_deg_%s", n, n, n, n, n, n, n, n);
        std::fprintf(f, "\n");
    }
    ~telemetry() { if (f) std::fclose(f); }
    telemetry(const telemetry &) = delete;
    telemetry &operator=(const telemetry &) = delete;

    void row(const vehicle &v, const controls &c) {
        if (!f) return;
        double r, p, y;
        v.attitude(r, p, y);
        vec3 a = v.accelBody();
        std::fprintf(f, "%.4f,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.2f,%.2f,%.3f,%.3f,%.3f,%.0f,%d,%.3f,%.1f,%.1f,%.3f,%d,%d",
                     v.time, v.pos.x, v.pos.y, v.pos.z, v.speed() / KMH, v.vLong(), v.vLat(), a.x / G, a.y / G, v.yawRate(),
                     r / DEG, p / DEG, y / DEG, c.steer / DEG, v.roadAngle / DEG, c.throttle, c.brake,
                     v.pt ? v.pt->rpm() : 0.0, v.pt ? v.pt->gear() : 0, v.pt ? v.pt->clutch() : 0.0,
                     v.pt ? v.pt->engineTorque() : 0.0, v.carrierTorque, v.tcTrim, v.absActive ? 1 : 0, v.wingUp ? 1 : 0);
        for (int i = 0; i < 4; i++) {
            const cornerState &k = v.c[i];
            std::fprintf(f, ",%.0f,%.0f,%.0f,%.4f,%.3f,%.2f,%.2f,%.3f", k.Fz, k.Fx, k.Fy, k.tire.kappa, k.tire.alpha / DEG, k.omega,
                         k.s * 1000, k.gamma / DEG);
        }
        std::fprintf(f, "\n");
    }
};

}  // namespace cs
