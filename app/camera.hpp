// the cameras, cycled with V:
//   chase     behind the car, swinging round after it (halfway towards where it is going, so a slide
//             shows as an angle), steady in height so the body's own heave, pitch and roll are seen
//   bonnet    fixed to the body at the windscreen's foot: it moves with it
//   orbit     round the car at the angle and distance set with the mouse (drag, wheel)
//   top       from straight above, the map's north up
//   top, car  the same, turning with the car
#pragma once
#include "../src/vehicle.hpp"
#include "gfx.hpp"
#include <algorithm>
#include <functional>
#include <string>

namespace cs::gfx {

class cameraRig {
public:
    enum mode { CHASE, BONNET, ORBIT, TOP, TOP_CAR, MODES };
    mode current = CHASE;
    vec3 bonnetEye{0.9, 0, 0.6};   // body frame (carModel::bonnetEye)
    // the ground's height anywhere, so the cameras stay above it (flat by default)
    std::function<double(double, double)> groundAt = [](double, double) { return 0.0; };

    static const char *nameOf(int m) {
        static const char *names[] = {"chase", "bonnet", "orbit", "top", "top-car"};
        return names[m];
    }
    const char *name() const { return nameOf(current); }
    // false: no camera has that name
    bool choose(const std::string &n) {
        for (int m = 0; m < MODES; m++)
            if (n == nameOf(m)) { current = static_cast<mode>(m); return true; }
        return false;
    }
    void next() { current = static_cast<mode>((current + 1) % MODES); }
    void snap() { fresh = true; }

    // a mouse drag of (dx, dy) pixels: turns the orbit camera, and switches to it from the views it would
    // otherwise do nothing in, starting from where the chase camera is
    void drag(float dx, float dy) {
        if (current == CHASE || current == BONNET) {
            current = ORBIT;
            orbitYaw = 0.0;
            orbitPitch = 14.0 * DEG;
        }
        if (current != ORBIT) return;
        orbitYaw = std::remainder(orbitYaw - dx * 0.007, 2.0 * PI);
        orbitPitch = clampd(orbitPitch + dy * 0.005, 1.0 * DEG, 88.0 * DEG);
    }
    // >0 closer, in steps
    void zoom(double steps) {
        double k = std::pow(0.85, steps);
        if (current == CHASE) chaseDist = clampd(chaseDist * k, 4.0, 25.0);
        else if (current == ORBIT) orbitDist = clampd(orbitDist * k, 2.6, 60.0);
        else if (current != BONNET) topHeight = clampd(topHeight * k, 12.0, 700.0);
    }

    viewpoint update(const vehicle &car, double dt, float aspect) {
        double roll, pitch, yaw;
        car.attitude(roll, pitch, yaw);
        const double v = len(car.vel), vl = car.vLong();
        // where the chase camera swings to: between the heading and the direction of travel
        double drift = vl > 3.0 ? clampd(std::atan2(car.vLat(), vl), -0.9, 0.9) * std::min(1.0, (vl - 3.0) / 5.0) : 0.0;
        double to = yaw + 0.5 * drift;
        if (fresh) { swing = to; push = 0.0; fresh = false; }
        swing += std::remainder(to - swing, 2.0 * PI) * (1.0 - std::exp(-dt / 0.16));
        push += (clampd(car.accelBody().x / G, -1.3, 1.0) - push) * (1.0 - std::exp(-dt / 0.35));

        const vec3 at{car.pos.x, car.pos.y, car.groundZ + car.hs};
        auto above = [&](vec3 e, double clear) { e.z = std::max(e.z, groundAt(e.x, e.y) + clear); return e; };
        const vec3 up{0, 0, 1};
        auto dir = [](double a) { return vec3{std::cos(a), std::sin(a), 0}; };
        const double fast = std::min(1.0, v / 80.0);
        viewpoint p;
        switch (current) {
        case BONNET: {
            mat3 R = car.q.matrix();
            vec3 eye = car.pos + R * bonnetEye;
            p = viewpoint::lookAt(eye, eye + R * vec3{10, 0, -0.75}, R.col(2), static_cast<float>((52 + 10 * fast) * DEG), aspect);
            p.near = 0.08f;
            break;
        }
        case ORBIT: {
            vec3 to0 = at + up * 0.12;
            vec3 eye = to0 - dir(swing + orbitYaw) * (orbitDist * std::cos(orbitPitch)) + up * (orbitDist * std::sin(orbitPitch));
            eye = above(eye, 0.15);
            p = viewpoint::lookAt(eye, to0, up, static_cast<float>(42 * DEG), aspect);
            break;
        }
        case TOP:
        case TOP_CAR: {
            // look a little ahead of the car, more at speed
            vec3 f = car.forward();
            f.z = 0;
            vec3 c = at + normalize(f) * std::min(0.4 * topHeight, std::fabs(vl) * 0.35);
            p = viewpoint::lookAt(c + up * topHeight, c, current == TOP ? vec3{0, 1, 0} : normalize(f), static_cast<float>(40 * DEG), aspect);
            p.near = 1.f;
            break;
        }
        default: {
            double d = chaseDist * (1.0 + 0.10 * fast + 0.07 * push);
            vec3 f = dir(swing);
            vec3 eye = above(at - f * d + up * (0.24 * chaseDist + 0.15), 0.6);
            p = viewpoint::lookAt(eye, at + f * 3.0 - up * 0.15, up, static_cast<float>((44 + 14 * fast * fast) * DEG), aspect);
        }
        }
        return p;
    }

private:
    bool fresh = true;
    double swing = 0.0, push = 0.0;   // rad; g, smoothed
    double chaseDist = 6.4, orbitDist = 6.5, orbitYaw = 2.5, orbitPitch = 12.0 * DEG, topHeight = 75.0;
};

}  // namespace cs::gfx
