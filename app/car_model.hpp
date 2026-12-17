// the car's 3D model, built in code: nothing is loaded from disk.
//
// The body is lofted through cross-sections whose outline follows a handful of curves along the length
// (the LFA's, below). Windows, lamps, grilles and the wheel arches are then cut out of that surface with
// planes, so their edges are exact whatever the mesh under them. Only the left half is built; the right
// is its mirror image.
//
// The curves are in the LFA's own measure (x back from the nose, z up from the ground at rest) and are
// stretched to the car's length, width, height, wheelbase and overhangs, so another car gets a body with
// its own proportions until somebody writes curves for it.
//
// What moves is separate: each wheel turns, steers, cambers and travels as the simulation says, the
// brake calipers steer but do not turn, and the rear wing rises. All of it is drawn in the simulation's
// body frame (origin at the sprung mass's centre of gravity, x forward, y left, z up).
#pragma once
#include "../src/vehicle.hpp"
#include "gfx.hpp"
#include <algorithm>
#include <cstdio>
#include <utility>
#include <vector>

namespace cs::gfx {

// a smooth curve through (x, value) points that never overshoots them (monotone cubic)
struct curve {
    std::vector<std::pair<float, float>> k;
    float operator()(float x) const {
        if (x <= k.front().first) return k.front().second;
        if (x >= k.back().first) return k.back().second;
        std::size_t i = 0;
        while (x > k[i + 1].first) i++;
        auto secant = [&](std::size_t j) { return (k[j + 1].second - k[j].second) / (k[j + 1].first - k[j].first); };
        auto slope = [&](std::size_t j) {
            if (j == 0) return secant(0);
            if (j + 1 == k.size()) return secant(j - 1);
            float a = secant(j - 1), b = secant(j);
            return a * b <= 0.f ? 0.f : 2.f * a * b / (a + b);
        };
        float h = k[i + 1].first - k[i].first, t = (x - k[i].first) / h;
        float t2 = t * t, t3 = t2 * t;
        return (2 * t3 - 3 * t2 + 1) * k[i].second + (t3 - 2 * t2 + t) * h * slope(i) + (3 * t2 - 2 * t3) * k[i + 1].second +
               (t3 - t2) * h * slope(i + 1);
    }
};

// a convex piece of space: everywhere n . p <= d for all its planes
struct region {
    struct plane { f3 n; float d; };
    std::vector<plane> planes;
    region &below(f3 n, float d) { planes.push_back({n, d}); return *this; }
    region &xRange(float lo, float hi) { return below({-1, 0, 0}, -lo).below({1, 0, 0}, hi); }
    region &yRange(float lo, float hi) { return below({0, -1, 0}, -lo).below({0, 1, 0}, hi); }
    region &zRange(float lo, float hi) { return below({0, 0, -1}, -lo).below({0, 0, 1}, hi); }

    // a convex outline drawn in the plane of axes u and v and carried through along the third one
    static region prism(f3 u, f3 v, const std::vector<std::pair<float, float>> &pts) {
        region r;
        float area = 0;
        for (std::size_t i = 0; i < pts.size(); i++) {
            auto &a = pts[i], &b = pts[(i + 1) % pts.size()];
            area += a.first * b.second - b.first * a.second;
        }
        float s = area > 0 ? 1.f : -1.f;
        for (std::size_t i = 0; i < pts.size(); i++) {
            auto &a = pts[i], &b = pts[(i + 1) % pts.size()];
            f3 n = u * (s * (b.second - a.second)) + v * (-s * (b.first - a.first));
            r.below(n, dot(n, u * a.first + v * a.second));
        }
        return r;
    }
    static region side(const std::vector<std::pair<float, float>> &xz) { return prism({1, 0, 0}, {0, 0, 1}, xz); }
    static region top(const std::vector<std::pair<float, float>> &xy) { return prism({1, 0, 0}, {0, 1, 0}, xy); }
    static region end(const std::vector<std::pair<float, float>> &yz) { return prism({0, 1, 0}, {0, 0, 1}, yz); }
};

// what is inside the region takes the material (or is taken away, when there is none)
inline void cut(meshData &m, const region &r, const material *inside) {
    std::vector<vertex> out;
    out.reserve(m.v.size() + m.v.size() / 8);
    std::vector<vertex> piece, in, rest;
    auto fan = [&](const std::vector<vertex> &p) {
        for (std::size_t k = 1; k + 1 < p.size(); k++) {
            out.push_back(p[0]);
            out.push_back(p[k]);
            out.push_back(p[k + 1]);
        }
    };
    for (std::size_t t = 0; t < m.v.size(); t += 3) {
        // most triangles are wholly outside one plane: keep them as they are
        bool clear = false;
        for (const region::plane &pl : r.planes) {
            bool all = true;
            for (std::size_t k = 0; k < 3; k++) all = all && dot(pl.n, m.v[t + k].p) >= pl.d;
            if (all) { clear = true; break; }
        }
        if (clear) {
            out.insert(out.end(), {m.v[t], m.v[t + 1], m.v[t + 2]});
            continue;
        }
        piece.assign({m.v[t], m.v[t + 1], m.v[t + 2]});
        for (const region::plane &pl : r.planes) {
            in.clear();
            rest.clear();
            for (std::size_t k = 0; k < piece.size(); k++) {
                const vertex &a = piece[k], &b = piece[(k + 1) % piece.size()];
                float da = dot(pl.n, a.p) - pl.d, db = dot(pl.n, b.p) - pl.d;
                (da <= 0 ? in : rest).push_back(a);
                if ((da <= 0) != (db <= 0)) {
                    float s = da / (da - db);
                    vertex c{mix(a.p, b.p, s), unit(mix(a.n, b.n, s)), a.m};
                    in.push_back(c);
                    rest.push_back(c);
                }
            }
            fan(rest);
            piece.swap(in);
            if (piece.size() < 3) break;
        }
        if (piece.size() >= 3 && inside) {
            for (vertex &v : piece) v.m = *inside;
            fan(piece);
        }
    }
    m.v.swap(out);
}

// the LFA's shape. x: back from the nose; widths are half-widths; heights from the ground
struct bodyCurves {
    float length = 4.505f, halfWidth = 0.9475f, height = 1.22f, frontAxle = 0.965f, rearAxle = 3.570f;
    // the lower body: sill, the waist above it, the widest line, the shoulder, the top half way in, the middle
    curve sillY{{{0, .50f}, {.04f, .63f}, {.14f, .76f}, {.35f, .865f}, {.70f, .905f}, {1.25f, .905f}, {1.6f, .875f}, {2.3f, .875f}, {3.0f, .905f}, {3.9f, .915f}, {4.25f, .875f}, {4.42f, .83f}, {4.505f, .78f}}};
    curve sillZ{{{0, .185f}, {.14f, .145f}, {.6f, .135f}, {2.3f, .15f}, {3.4f, .16f}, {4.0f, .20f}, {4.505f, .33f}}};
    curve lowY{{{0, .53f}, {.04f, .67f}, {.14f, .80f}, {.35f, .895f}, {.70f, .930f}, {1.25f, .930f}, {1.65f, .872f}, {2.3f, .850f}, {2.8f, .878f}, {3.2f, .925f}, {3.9f, .935f}, {4.25f, .895f}, {4.42f, .85f}, {4.505f, .80f}}};
    curve lowZ{{{0, .30f}, {.35f, .33f}, {2.3f, .36f}, {3.5f, .40f}, {4.505f, .48f}}};
    curve maxY{{{0, .51f}, {.04f, .65f}, {.14f, .785f}, {.35f, .885f}, {.70f, .930f}, {1.25f, .928f}, {1.65f, .888f}, {2.3f, .880f}, {2.8f, .905f}, {3.2f, .940f}, {3.6f, .9475f}, {4.0f, .930f}, {4.25f, .895f}, {4.42f, .85f}, {4.505f, .80f}}};
    curve maxZ{{{0, .42f}, {.35f, .52f}, {.965f, .63f}, {1.6f, .63f}, {2.3f, .64f}, {3.0f, .69f}, {3.57f, .74f}, {4.505f, .72f}}};
    curve beltY{{{0, .43f}, {.04f, .55f}, {.14f, .675f}, {.35f, .775f}, {.70f, .825f}, {1.1f, .830f}, {1.6f, .800f}, {2.3f, .790f}, {2.9f, .800f}, {3.3f, .830f}, {3.7f, .840f}, {4.1f, .815f}, {4.42f, .76f}, {4.505f, .72f}}};
    curve beltZ{{{0, .505f}, {.14f, .595f}, {.35f, .675f}, {.70f, .765f}, {1.0f, .805f}, {1.4f, .825f}, {2.3f, .845f}, {2.9f, .885f}, {3.4f, .935f}, {3.8f, .945f}, {4.2f, .945f}, {4.42f, .930f}, {4.505f, .895f}}};
    curve innerY{{{0, .24f}, {.14f, .40f}, {.35f, .48f}, {1.4f, .52f}, {4.2f, .50f}, {4.505f, .44f}}};
    curve innerZ{{{0, .530f}, {.14f, .610f}, {.35f, .680f}, {.70f, .762f}, {1.0f, .812f}, {1.4f, .866f}, {2.3f, .885f}, {3.4f, .938f}, {3.8f, .955f}, {4.2f, .968f}, {4.42f, .962f}, {4.505f, .925f}}};
    curve midZ{{{0, .538f}, {.14f, .618f}, {.35f, .692f}, {.70f, .778f}, {1.0f, .828f}, {1.4f, .884f}, {2.3f, .900f}, {3.4f, .940f}, {3.8f, .958f}, {4.2f, .972f}, {4.42f, .968f}, {4.505f, .930f}}};
    // the cabin: the glass's foot, the roof's edge, the roof
    float cabinFront = 1.36f, cabinBack = 4.06f;
    curve footY{{{1.36f, .10f}, {1.39f, .30f}, {1.46f, .48f}, {1.60f, .63f}, {1.82f, .735f}, {2.3f, .775f}, {2.8f, .765f}, {3.2f, .715f}, {3.6f, .620f}, {3.9f, .52f}, {4.06f, .42f}}};
    curve footZ{{{1.36f, .84f}, {1.8f, .825f}, {2.3f, .835f}, {2.9f, .870f}, {3.4f, .915f}, {4.06f, .94f}}};
    curve eaveY{{{1.36f, .07f}, {1.39f, .22f}, {1.46f, .36f}, {1.60f, .475f}, {1.82f, .540f}, {2.2f, .570f}, {2.7f, .568f}, {3.1f, .535f}, {3.6f, .465f}, {3.9f, .40f}, {4.06f, .33f}}};
    curve eaveZ{{{1.36f, .866f}, {1.46f, .902f}, {1.60f, .955f}, {1.82f, 1.030f}, {2.1f, 1.105f}, {2.4f, 1.150f}, {2.65f, 1.160f}, {2.95f, 1.140f}, {3.3f, 1.080f}, {3.7f, .998f}, {4.06f, .942f}}};
    curve roofZ{{{1.36f, .868f}, {1.46f, .918f}, {1.60f, .983f}, {1.82f, 1.070f}, {2.1f, 1.160f}, {2.35f, 1.206f}, {2.6f, 1.220f}, {2.85f, 1.211f}, {3.15f, 1.172f}, {3.5f, 1.098f}, {3.8f, 1.020f}, {4.06f, .950f}}};

    // a section's outline from its foot to the middle, as points (y, z) evenly spread along a smooth line
    // through the given ones
    static std::vector<std::pair<float, float>> spline(const std::vector<std::pair<float, float>> &p, int per) {
        std::vector<std::pair<float, float>> out;
        auto P = [&](int i) {
            int n = static_cast<int>(p.size());
            if (i < 0) return std::pair<float, float>{2 * p[0].first - p[1].first, 2 * p[0].second - p[1].second};
            if (i >= n) {   // past the middle: the other half, so the top has no crease
                const auto &q = p[static_cast<std::size_t>(2 * (n - 1) - i)];
                return std::pair<float, float>{-q.first, q.second};
            }
            return p[static_cast<std::size_t>(i)];
        };
        for (int i = 0; i + 1 < static_cast<int>(p.size()); i++)
            for (int j = 0; j < per; j++) {
                float t = static_cast<float>(j) / static_cast<float>(per), t2 = t * t, t3 = t2 * t;
                auto c = [&](float a, float b, float d, float e) {
                    return 0.5f * (2 * b + (d - a) * t + (2 * a - 5 * b + 4 * d - e) * t2 + (3 * b - a - 3 * d + e) * t3);
                };
                auto a = P(i - 1), b = P(i), d = P(i + 1), e = P(i + 2);
                out.push_back({c(a.first, b.first, d.first, e.first), c(a.second, b.second, d.second, e.second)});
            }
        out.push_back(p.back());
        return out;
    }
    std::vector<std::pair<float, float>> lower(float x) const {
        return spline({{sillY(x), sillZ(x)}, {lowY(x), lowZ(x)}, {maxY(x), maxZ(x)}, {beltY(x), beltZ(x)}, {innerY(x), innerZ(x)}, {0.f, midZ(x)}}, 7);
    }
    std::vector<std::pair<float, float>> cabin(float x) const {
        float fy = footY(x), fz = footZ(x), ey = eaveY(x), ez = eaveZ(x);
        // the side glass, slightly barrelled
        return spline({{fy, fz}, {lerpf(fy, ey, .46f) + .012f, lerpf(fz, ez, .52f)}, {ey, ez}, {ey * .56f, lerpf(ez, roofZ(x), .76f)}, {0.f, roofZ(x)}}, 7);
    }
    static float lerpf(float a, float b, float t) { return a + (b - a) * t; }
    // the body's half-width at a height (its outermost there)
    float sideAt(float x, float z) const {
        auto s = lower(x);
        float y = 0.f;
        for (std::size_t i = 0; i + 1 < s.size(); i++) {
            float a = s[i].second, b = s[i + 1].second;
            if ((z - a) * (z - b) <= 0.f && std::fabs(b - a) > 1e-6f) y = std::max(y, lerpf(s[i].first, s[i + 1].first, (z - a) / (b - a)));
        }
        return z < s.front().second ? s.front().first : y;
    }
};

// lamp groups (material::lamp)
enum lampGroup { LAMP_BRAKE = 1, LAMP_HEAD = 2, LAMP_TAIL = 3 };

class carModel {
public:
    f3 paint{0.44f, 0.004f, 0.006f};
    // how the wheel's centre is held and turned, for one drawn frame
    struct wheelPose { m4 hub, spin; };

    void build(const vehicle &car) {
        const vehicleParams &P = car.P;
        axleX[0] = static_cast<float>(car.mount[FL].x);
        axleX[1] = static_cast<float>(car.mount[RL].x);
        groundZ = static_cast<float>(-car.hs);
        sx0 = static_cast<float>(P.frontOverhang) / S.frontAxle;
        sx1 = static_cast<float>(P.wheelbase) / (S.rearAxle - S.frontAxle);
        sx2 = static_cast<float>(P.length - P.wheelbase - P.frontOverhang) / (S.length - S.rearAxle);
        sy = static_cast<float>(P.width) * 0.5f / S.halfWidth;
        sz = static_cast<float>(P.height) / S.height;
        for (int a = 0; a < 2; a++) {
            const axleParams &A = a ? P.rear : P.front;
            int w = 0, aspect = 0, rim = 0;
            if (std::sscanf(A.tire.name, "%d/%d R%d", &w, &aspect, &rim) != 3) w = 245, rim = 18;
            tyreR[a] = static_cast<float>(A.tire.R0);
            tyreW[a] = static_cast<float>(w) / 1000.f;
            rimR[a] = std::min(static_cast<float>(rim) * 0.0127f, tyreR[a] - 0.04f);
            hubZ[a] = static_cast<float>(car.mount[a ? RL : FL].z) - groundZ;
        }
        buildBody();
        buildWing();
        for (int a = 0; a < 2; a++) buildWheel(a);
    }

    // the wing goes up and down in about a second, as the real one does
    void update(const vehicle &car, double dt) {
        double step = dt / 0.9;
        wingUp += clampd((car.wingUp ? 1.0 : 0.0) - wingUp, -step, step);
        for (int i = 0; i < 4; i++) angle[static_cast<std::size_t>(i)] = std::remainder(angle[static_cast<std::size_t>(i)] + car.c[static_cast<std::size_t>(i)].omega * dt, 2.0 * PI);
    }
    void reset() { wingUp = 0.0; angle = {}; }

    void shadow(renderer &r, const vehicle &car) const {
        m4 B = bodyPose(r, car);
        r.castShadow(body, B);
        r.castShadow(wing, B * wingPose());
        for (int i = 0; i < 4; i++) r.castShadow(tyre[i / 2], wheelPoseOf(r, car, i).hub);
    }
    // frameTime: to blur spokes that turn too far in one frame to be seen
    void draw(renderer &r, const vehicle &car, double frameTime) const {
        m4 B = bodyPose(r, car);
        r.mesh(body, B);
        r.mesh(wing, B * wingPose());
        for (int i = 0; i < 4; i++) {
            wheelPose w = wheelPoseOf(r, car, i);
            const int a = i / 2;
            r.mesh(tyre[a], w.spin);
            r.mesh(disc[a], w.spin);
            r.mesh(caliper[a], w.hub);
            // ten spokes: they repeat every 36 degrees, so past ~18 a frame the eye (and the screen) loses them
            float turn = static_cast<float>(std::fabs(car.c[static_cast<std::size_t>(i)].omega) * frameTime / (18.0 * DEG));
            float blur = std::min(1.f, std::max(0.f, turn - 0.5f) / 0.9f);
            r.mesh(spokes[a], w.spin, 1.f - blur);
            r.mesh(blurred[a], w.hub, 0.55f * blur);
        }
    }

    float tyreWidth(int i) const { return tyreW[i / 2]; }
    // where the driver's view over the bonnet is from (body frame)
    vec3 bonnetEye() const { return toBody(1.30f, 0.f, 1.06f); }

private:
    bodyCurves S;
    gpuBuffer body, wing, tyre[2], disc[2], spokes[2], blurred[2], caliper[2];
    float axleX[2] = {1.3f, -1.3f}, groundZ = -0.45f, sx0 = 1, sx1 = 1, sx2 = 1, sy = 1, sz = 1;
    float tyreR[2] = {0.34f, 0.34f}, tyreW[2] = {0.25f, 0.25f}, rimR[2] = {0.25f, 0.25f}, hubZ[2] = {0.33f, 0.33f};
    double wingUp = 0.0;
    std::array<double, 4> angle{};

    // the curves' measure -> the body frame
    float bodyX(float x) const {
        if (x < S.frontAxle) return axleX[0] + (S.frontAxle - x) * sx0;
        if (x < S.rearAxle) return axleX[0] - (x - S.frontAxle) * sx1;
        return axleX[1] - (x - S.rearAxle) * sx2;
    }
    f3 place(float x, float y, float z) const { return {bodyX(x), y * sy, z * sz + groundZ}; }
    vec3 toBody(float x, float y, float z) const {
        f3 p = place(x, y, z);
        return {p.x, p.y, p.z};
    }

    static m4 bodyPose(const renderer &r, const vehicle &car) { return frame(car.q.matrix(), r.rel(car.pos)); }
    m4 wingPose() const { return translation({static_cast<float>(-0.035 * wingUp), 0.f, static_cast<float>(0.125 * wingUp)}); }
    wheelPose wheelPoseOf(const renderer &r, const vehicle &car, int i) const {
        const std::size_t n = static_cast<std::size_t>(i);
        const cornerState &k = car.c[n];
        const axleParams &A = car.axle(i);
        // the same axle direction the chassis uses for the tyre's inclination (vehicle::step)
        double inc = car.side(i) * (A.staticCamber + A.camberGain * k.s);
        vec3 axis = vec3{-std::sin(k.steer), std::cos(k.steer), 0.0} * std::cos(inc) - vec3{0, 0, 1} * std::sin(inc);
        vec3 ahead{std::cos(k.steer), std::sin(k.steer), 0.0};
        mat3 R = car.q.matrix();
        f3 y = toFloat(R * axis), x = toFloat(R * ahead), z = cross(x, y);
        f3 at = r.rel(car.pos + R * (car.mount[n] + vec3{0, 0, k.s}));
        float out = static_cast<float>(car.side(i));   // the outer face is drawn towards +y: mirrored on the right
        m4 flip = m4::identity();
        flip.at(1, 1) = out;
        wheelPose w;
        w.hub = frame(x, y, z, at) * flip;
        w.spin = frame(x, y, z, at) * rotationY(static_cast<float>(angle[n])) * flip;
        return w;
    }

    // a surface through sections: points and smooth normals, as triangles
    void loft(meshData &m, const std::vector<std::vector<f3>> &g, const material &mat) const {
        auto N = [&](std::size_t i, std::size_t j) {
            const std::size_t ni = g.size(), nj = g[0].size();
            f3 du = g[std::min(i + 1, ni - 1)][j] - g[i ? i - 1 : 0][j];
            f3 dv = j + 1 < nj ? g[i][j + 1] - g[i][j ? j - 1 : 0] : f3{0, -1, 0};   // the middle: level across
            return unit(cross(dv, du));
        };
        for (std::size_t i = 0; i + 1 < g.size(); i++)
            for (std::size_t j = 0; j + 1 < g[0].size(); j++)
                m.smoothQuad({g[i][j], N(i, j), mat}, {g[i + 1][j], N(i + 1, j), mat}, {g[i + 1][j + 1], N(i + 1, j + 1), mat}, {g[i][j + 1], N(i, j + 1), mat});
    }
    static void mirror(meshData &m) {
        std::size_t n = m.v.size();
        m.v.reserve(2 * n);
        for (std::size_t i = 0; i < n; i++) {
            vertex v = m.v[i];
            v.p.y = -v.p.y;
            v.n.y = -v.n.y;
            m.v.push_back(v);
        }
    }

    void buildBody() {
        const material pnt{paint, 1.f}, glass{{0.010f, 0.012f, 0.015f}, 1.f}, black{{0.012f, 0.012f, 0.013f}, 0.25f};
        const material mesh{{0.006f, 0.006f, 0.007f}, 0.f}, seam{{0.02f, 0.004f, 0.004f}, 0.f}, carbon{{0.022f, 0.023f, 0.026f}, 0.6f};
        const material lens{{0.55f, 0.58f, 0.62f}, 1.f, LAMP_HEAD}, housing{{0.03f, 0.032f, 0.036f}, 1.f};
        const material brake{{0.34f, 0.008f, 0.005f}, 0.8f, LAMP_BRAKE}, tail{{0.34f, 0.008f, 0.005f}, 0.8f, LAMP_TAIL};
        const material metal{{0.36f, 0.36f, 0.38f}, 0.9f}, plate{{0.34f, 0.34f, 0.33f}, 0.15f};
        // everything in the curves' measure first; placed at the end
        meshData low, cab, extra;
        std::vector<std::vector<f3>> g, floorG;
        std::vector<float> xs;
        for (float x : {0.f, .008f, .02f, .04f, .065f, .095f}) xs.push_back(x);
        for (float x = .13f; x < S.length - .16f; x += .03f) xs.push_back(x);
        for (float d : {.16f, .125f, .09f, .06f, .035f, .015f, 0.f}) xs.push_back(S.length - d);
        for (float x : xs) {
            std::vector<f3> row;
            for (auto [y, z] : S.lower(x)) row.push_back({x, y, z});
            floorG.push_back({{x, S.sillY(x), S.sillZ(x)}, {x, S.sillY(x) * .5f, S.sillZ(x)}, {x, 0.f, S.sillZ(x)}});
            g.push_back(row);
        }
        loft(low, g, pnt);
        for (int e = 0; e < 2; e++) {   // close the nose and the tail, across from the edge to the middle
            const auto &row = e ? g.back() : g.front();
            const f3 ahead{e ? 1.f : -1.f, 0, 0};
            auto at = [&](std::size_t j, float s) {   // s: 0 on the middle line, 1 at the edge, where the normals meet the sides'
                f3 d = row[std::min(j + 1, row.size() - 1)] - row[j ? j - 1 : 0], p = row[j];
                f3 out = unit({0, d.z, -d.y});
                p.y *= s;
                return vertex{p, unit(ahead + out * (e ? .25f : .85f) * (s * s)), pnt};
            };
            for (std::size_t j = 0; j + 1 < row.size(); j++)
                for (float s : {0.f, .25f, .5f, .75f}) low.smoothQuad(at(j, s), at(j, s + .25f), at(j + 1, s + .25f), at(j + 1, s));
        }
        g.clear();
        for (float x = S.cabinFront; x < S.cabinBack + .001f; x += x < 1.6f ? .012f : .03f) {
            std::vector<f3> row;
            for (auto [y, z] : S.cabin(x)) row.push_back({x, y, z});
            g.push_back(row);
        }
        loft(cab, g, pnt);

        // ---- the cabin's glass: windscreen, side window, rear window
        cut(cab, region::top({{1.30f, -.01f}, {1.30f, .60f}, {1.615f, .60f}, {2.06f, .500f}, {2.16f, .30f}, {2.19f, -.01f}}).below({0, 0, -1}, -.80f), &glass);
        cut(cab, region::side({{1.70f, .862f}, {2.04f, 1.052f}, {2.28f, 1.112f}, {2.62f, 1.128f}, {2.66f, .878f}, {2.30f, .868f}}).yRange(.50f, 2.f), &glass);
        cut(cab, region::side({{2.70f, .880f}, {2.66f, 1.127f}, {2.88f, 1.112f}, {3.16f, 1.048f}, {3.34f, .965f}, {3.20f, .915f}}).yRange(.46f, 2.f), &glass);
        cut(cab, region::top({{3.02f, -.01f}, {3.04f, .30f}, {3.12f, .435f}, {3.72f, .345f}, {3.80f, .20f}, {3.82f, -.01f}}), &glass);

        // ---- the nose: the spindle of intakes low down, the lamps swept back over the wings
        cut(low, region::end({{-.01f, .205f}, {.40f, .205f}, {.47f, .300f}, {.40f, .365f}, {-.01f, .365f}}).xRange(-1.f, .50f), &mesh);
        cut(low, region::end({{.53f, .215f}, {.80f, .225f}, {.83f, .400f}, {.74f, .420f}, {.58f, .345f}}).xRange(-1.f, .50f), &mesh);
        cut(low, region::side({{.10f, .515f}, {.20f, .495f}, {.50f, .640f}, {.66f, .735f}, {.46f, .715f}, {.22f, .605f}}).yRange(.65f, 2.f), &housing);
        cut(low, region::side({{.16f, .540f}, {.21f, .525f}, {.33f, .585f}, {.35f, .640f}, {.24f, .595f}}).yRange(.55f, 2.f), &lens);
        // hot air out of the bonnet
        cut(low, region::top({{1.00f, .30f}, {1.09f, .20f}, {1.16f, .20f}, {1.10f, .44f}, {1.02f, .44f}}).below({0, 0, -1}, -.6f), &mesh);

        // ---- the sides: door, intake ahead of the rear wheel, black sill
        const std::pair<float, float> door[] = {{1.74f, .835f}, {1.66f, .60f}, {1.70f, .30f}, {1.78f, .235f}, {2.64f, .245f}, {2.78f, .42f}, {2.79f, .70f}, {2.72f, .870f}};
        for (std::size_t i = 0; i + 1 < std::size(door); i++) line(low, door[i], door[i + 1], .0035f, seam);
        cut(low, region::side({{2.86f, .40f}, {2.99f, .34f}, {3.08f, .42f}, {3.10f, .60f}, {3.02f, .69f}, {2.93f, .66f}}).yRange(.4f, 2.f), &mesh);
        cut(low, region::side({{-.1f, .0f}, {4.6f, .0f}, {4.6f, .205f}, {-.1f, .175f}}), &carbon);

        // ---- the tail: slim lamps, the outlets under them, the black panel and diffuser
        cut(low, region::end({{.34f, .792f}, {.38f, .858f}, {.87f, .850f}, {.95f, .790f}, {.82f, .750f}}).xRange(4.18f, 5.f), &housing);
        cut(low, region::end({{.39f, .806f}, {.41f, .838f}, {.63f, .836f}, {.63f, .797f}}).xRange(4.20f, 5.f), &tail);
        cut(low, region::end({{.645f, .796f}, {.645f, .835f}, {.85f, .830f}, {.890f, .793f}, {.82f, .772f}}).xRange(4.20f, 5.f), &brake);
        cut(low, region::end({{.48f, .475f}, {.54f, .690f}, {.78f, .700f}, {.92f, .640f}, {.90f, .480f}, {.78f, .440f}}).xRange(4.20f, 5.f), &mesh);
        cut(low, region::end({{-.01f, .0f}, {1.f, .0f}, {1.f, .400f}, {.46f, .425f}, {-.01f, .425f}}).xRange(4.36f, 5.f), &carbon);
        cut(low, region::end({{-.01f, .42f}, {.40f, .42f}, {.30f, .600f}, {-.01f, .610f}}).xRange(4.40f, 5.f), &carbon);
        cut(low, region::end({{-.01f, .655f}, {.17f, .655f}, {.17f, .735f}, {-.01f, .735f}}).xRange(4.40f, 5.f), &plate);

        // ---- the floor, and the wheel arches through everything
        loft(extra, floorG, black);
        for (int a = 0; a < 2; a++) {
            float cx = a ? S.rearAxle : S.frontAxle, cz = hubZ[a] / sz, R = tyreR[a] + .036f;
            // the arch is round on the car: an ellipse in the curves' measure if that is stretched
            float rxF = R / (a ? sx1 : sx0), rxR = R / (a ? sx2 : sx1), rz = R / sz;
            const int SEG = 56;
            auto rim = [&](int i, float grow) {
                float t = static_cast<float>(2 * PI) * static_cast<float>(i) / SEG, c = std::cos(t);
                return std::pair<float, float>{cx + (c < 0 ? rxF : rxR) * c * grow, cz + rz * std::sin(t) * grow};
            };
            std::vector<std::pair<float, float>> circle;
            for (int i = 0; i < SEG; i++) circle.push_back(rim(i, 1.f));
            const float in = .50f;
            cut(low, region::side(circle).yRange(in, 2.f), nullptr);
            cut(extra, region::side(circle).yRange(in, 2.f), nullptr);
            // the arch: a rolled lip at its edge, the liner behind it, the wall inside
            const material liner{{0.010f, 0.010f, 0.011f}, 0.f};
            for (int i = 0; i < SEG; i++) {
                auto p0 = rim(i, 1.f), p1 = rim(i + 1, 1.f), q0 = rim(i, 1.045f), q1 = rim(i + 1, 1.045f);
                float bottom = S.sillZ(cx);
                if (p0.second < bottom + .01f || p1.second < bottom + .01f) continue;
                float y0 = S.sideAt(p0.first, p0.second), y1 = S.sideAt(p1.first, p1.second);
                float u0 = S.sideAt(q0.first, q0.second), u1 = S.sideAt(q1.first, q1.second);
                f3 c{cx, 0, cz}, a0{p0.first, y0 + .006f, p0.second}, a1{p1.first, y1 + .006f, p1.second};
                f3 b0{q0.first, u0 + .0005f, q0.second}, b1{q1.first, u1 + .0005f, q1.second};
                f3 r0 = unit(f3{a0.x - c.x, 0, a0.z - c.z}), r1 = unit(f3{a1.x - c.x, 0, a1.z - c.z});
                f3 side{0, 1, 0};
                extra.smoothQuad({a0, unit(side - r0 * .5f), pnt}, {a1, unit(side - r1 * .5f), pnt}, {b1, unit(side + r1 * .15f), pnt}, {b0, unit(side + r0 * .15f), pnt});
                f3 k0{a0.x, y0 - .02f, a0.z}, k1{a1.x, y1 - .02f, a1.z}, l0{a0.x, in, a0.z}, l1{a1.x, in, a1.z};
                extra.smoothQuad({a0, r0 * -1.f, pnt}, {a1, r1 * -1.f, pnt}, {k1, r1 * -1.f, pnt}, {k0, r0 * -1.f, pnt});
                extra.smoothQuad({k0, r0 * -1.f, liner}, {k1, r1 * -1.f, liner}, {l1, r1 * -1.f, liner}, {l0, r0 * -1.f, liner});
                extra.flatTri({cx, in, cz}, l0, l1, liner);
            }
        }

        // ---- what stands proud of the surface
        {
            // door mirrors on their stalks
            f3 c{1.92f, .925f, .945f};
            extra.ellipsoid(c, {.055f, .105f, .062f}, pnt);
            extra.box({1.985f, .925f, .945f}, {.004f, .080f, .045f}, glass);
            extra.box({1.91f, .835f, .888f}, {.020f, .075f, .008f}, black, unit({1, 0, 0}), unit({0, 1, .35f}), unit({0, -.35f, 1}));
            // the diffuser's fins, the splitter's blade
            for (float y : {.16f, .40f, .62f}) extra.box({4.36f, y, .262f}, {.12f, .006f, .032f}, carbon);
            extra.box({.22f, .30f, .146f}, {.12f, .30f, .006f}, carbon);
            // wipers' cowl: the dark strip at the windscreen's foot
            extra.box({1.375f, .22f, .874f}, {.018f, .22f, .004f}, black);
        }
        // the three tailpipes, a triangle in the middle of the tail (the middle one lower). Built whole,
        // after the mirroring
        meshData pipes;
        for (auto [y, z] : {std::pair<float, float>{.062f, .515f}, {-.062f, .515f}, {0.f, .405f}}) {
            f3 p = place(S.length - .06f, 0.f, 0.f);
            f3 c{p.x, y, z * sz + groundZ};
            pipes.lathe(c, {-1, 0, 0}, {{.044f, 0.f}, {.052f, .05f}, {.052f, .085f}, {.046f, .088f}, {.043f, .04f}}, metal, 28);
            pipes.lathe(c, {-1, 0, 0}, {{.044f, .042f}, {.0f, .040f}}, mesh, 28);
        }

        meshData all;
        for (meshData *m : {&low, &cab, &extra}) all.v.insert(all.v.end(), m->v.begin(), m->v.end());
        for (vertex &v : all.v) {
            // normals by the inverse of the stretch (x also turns round: the curves run backwards)
            float kx = v.p.x < S.frontAxle ? sx0 : v.p.x < S.rearAxle ? sx1 : sx2;
            v.n = unit({-v.n.x / kx, v.n.y / sy, v.n.z / sz});
            v.p = place(v.p.x, v.p.y, v.p.z);
        }
        mirror(all);
        all.v.insert(all.v.end(), pipes.v.begin(), pipes.v.end());
        body.upload(all.v);
    }

    // a thin line on the side of the body between two (x, z) points
    static void line(meshData &m, std::pair<float, float> a, std::pair<float, float> b, float half, const material &mat) {
        float dx = b.first - a.first, dz = b.second - a.second, l = std::sqrt(dx * dx + dz * dz);
        float nx = -dz / l * half, nz = dx / l * half;
        cut(m, region::side({{a.first + nx, a.second + nz}, {b.first + nx, b.second + nz}, {b.first - nx, b.second - nz}, {a.first - nx, a.second - nz}}).yRange(.4f, 2.f), &mat);
    }

    // the active wing: at rest it closes the tail's upper edge, up it stands on two struts
    void buildWing() {
        const material pnt{paint, 1.f}, dark{{0.02f, 0.02f, 0.022f}, 0.5f};
        meshData m;
        // an aerofoil section, (back from its nose, height)
        const std::pair<float, float> top[] = {{0.f, 0.f}, {.02f, .012f}, {.07f, .020f}, {.14f, .021f}, {.20f, .019f}, {.255f, .022f}};
        const int SPAN = 24;
        auto at = [&](int i, int j, bool upper) {
            float s = static_cast<float>(i) / SPAN * 2.f - 1.f, y = s * .70f;
            float sweep = .035f * s * s, thin = std::sqrt(std::max(0.f, 1.f - std::pow(std::fabs(s), 12.f)));
            float h = upper ? top[j].second : top[j].second - .020f * std::sin(static_cast<float>(PI) * std::min(1.f, top[j].first / .255f)) - .002f;
            f3 p = place(4.155f - sweep + top[j].first, y, .9745f - .018f * s * s);
            return f3{p.x, p.y, p.z + h * thin};
        };
        for (bool upper : {true, false})
            for (int i = 0; i < SPAN; i++)
                for (int j = 0; j + 1 < static_cast<int>(std::size(top)); j++)
                    m.quad(at(i, j, upper), at(i + 1, j, upper), at(i + 1, j + 1, upper), at(i, j + 1, upper), upper ? pnt : dark);
        for (int i = 0; i < SPAN; i++) {
            int e = static_cast<int>(std::size(top)) - 1;
            m.quad(at(i, e, true), at(i + 1, e, true), at(i + 1, e, false), at(i, e, false), dark);
        }
        for (float y : {-.36f, .36f}) {
            f3 p = place(4.28f, y, .9745f);
            m.box({p.x, p.y, p.z - .068f}, {.045f, .010f, .070f}, dark);
        }
        wing.upload(m.v);
    }

    // one axle's wheel, its outer face towards +y, the centre of the tyre at the origin
    void buildWheel(int a) {
        const float R = tyreR[a], w = tyreW[a] * .5f, r = rimR[a];
        const f3 O{}, Y{0, 1, 0};
        const std::size_t n = static_cast<std::size_t>(a);
        const material rubber{{0.022f, 0.022f, 0.024f}, 0.10f}, wall{{0.028f, 0.028f, 0.030f}, 0.16f}, groove{{0.008f, 0.008f, 0.009f}, 0.f};
        const material alloy{{0.30f, 0.31f, 0.33f}, 0.85f}, barrel{{0.055f, 0.057f, 0.062f}, 0.5f}, dark{{0.02f, 0.02f, 0.022f}, 0.4f};
        const material ceramic{{0.10f, 0.10f, 0.105f}, 0.55f}, caliperMat{{0.02f, 0.02f, 0.022f}, 0.8f};
        meshData t, d, s, b, k;
        // tyre: inner wall, shoulder, tread, shoulder, outer wall
        t.lathe(O, Y, {{r, -w * .86f}, {r + .012f, -w * .97f}, {r + (R - r) * .55f, -w * 1.02f}, {R - .016f, -w * .95f}, {R - .004f, -w * .84f}}, wall, 64);
        t.lathe(O, Y, {{R - .004f, w * .84f}, {R - .016f, w * .95f}, {r + (R - r) * .55f, w * 1.02f}, {r + .012f, w * .97f}, {r, w * .86f}}, wall, 64);
        t.lathe(O, Y, {{R - .004f, -w * .84f}, {R, -w * .70f}, {R, w * .70f}, {R - .004f, w * .84f}}, rubber, 64);
        for (float y : {-.50f, -.17f, .17f, .50f}) t.lathe(O, Y, {{R + .0006f, w * y - .005f}, {R + .0006f, w * y + .005f}}, groove, 64);
        // rim: the barrel, its outer flange
        t.lathe(O, Y, {{r, -w * .86f}, {r - .020f, -w * .70f}, {r - .030f, w * .45f}, {r - .012f, w * .80f}}, barrel, 48);
        t.lathe(O, Y, {{r - .014f, w * .78f}, {r - .008f, w * .90f}, {r + .004f, w * .93f}, {r + .006f, w * .86f}}, alloy, 64);
        // brake disc and its bell
        const float dr = std::min(r - .035f, a ? .180f : .195f);
        d.lathe(O, Y, {{dr * .52f, -.004f}, {dr, -.004f}, {dr, .026f}, {dr * .52f, .026f}}, ceramic, 48);
        d.lathe(O, Y, {{0.f, .050f}, {dr * .46f, .048f}, {dr * .54f, .020f}}, dark, 32);
        // ten spokes: each a tapered bar from the hub out to the flange, dished inwards at the hub
        const float yHub = w * .62f, yRim = w * .84f;
        for (int i = 0; i < 10; i++) {
            float c = std::cos(static_cast<float>(2 * PI) * static_cast<float>(i) / 10.f), z = std::sin(static_cast<float>(2 * PI) * static_cast<float>(i) / 10.f);
            f3 out{c, 0, z}, across{-z, 0, c};
            auto P = [&](float rad, float side, float y) { return out * rad + across * side + Y * y; };
            const float r0 = .035f, r1 = r * .55f, r2 = r - .010f;
            const float h0 = .017f, h1 = .012f, h2 = .019f, y1 = bodyCurves::lerpf(yHub, yRim, .45f);
            auto bar = [&](float ra, float ha, float ya, float rb, float hb, float yb) {
                const float th = .022f;
                s.quad(P(ra, -ha * .62f, ya), P(ra, ha * .62f, ya), P(rb, hb * .62f, yb), P(rb, -hb * .62f, yb), alloy);
                for (float q : {-1.f, 1.f}) {
                    s.quad(P(ra, q * ha * .62f, ya), P(ra, q * ha, ya - .007f), P(rb, q * hb, yb - .007f), P(rb, q * hb * .62f, yb), alloy);
                    s.quad(P(ra, q * ha, ya - .007f), P(ra, q * ha, ya - th), P(rb, q * hb, yb - th), P(rb, q * hb, yb - .007f), barrel);
                }
            };
            bar(r0, h0, yHub, r1, h1, y1);
            bar(r1, h1, y1, r2, h2, yRim);
        }
        s.lathe(O, Y, {{.062f, yHub - .022f}, {.060f, yHub + .001f}, {.034f, yHub + .006f}, {.032f, yHub + .014f}, {0.f, yHub + .016f}}, alloy, 32);
        // the same spokes smeared round, for when they turn too fast to see
        b.lathe(O, Y, {{r - .012f, yRim}, {r * .55f, bodyCurves::lerpf(yHub, yRim, .45f)}, {.034f, yHub + .004f}, {0.f, yHub + .012f}}, {{0.15f, 0.155f, 0.165f}, 0.35f}, 48);
        // the caliper, behind the hub on the front axle, ahead of it on the rear
        {
            const float from = (a ? -32.f : 148.f) * static_cast<float>(DEG), span = 64.f * static_cast<float>(DEG);
            const int SEG = 10;
            auto P = [&](float rad, float t01, float y) {
                float g = from + span * t01;
                return f3{std::cos(g) * rad, y, std::sin(g) * rad};
            };
            const float ri = dr * .66f, ro = dr + .014f, yi = -.034f, yo = .056f;
            for (int i = 0; i < SEG; i++) {
                float t0 = static_cast<float>(i) / SEG, t1 = static_cast<float>(i + 1) / SEG;
                k.quad(P(ri, t0, yo), P(ro, t0, yo), P(ro, t1, yo), P(ri, t1, yo), caliperMat);
                k.quad(P(ro, t0, yi), P(ro, t0, yo), P(ro, t1, yo), P(ro, t1, yi), caliperMat);
                k.quad(P(ri, t0, yi), P(ri, t0, yo), P(ri, t1, yo), P(ri, t1, yi), caliperMat);
            }
            for (float e : {0.f, 1.f}) k.quad(P(ri, e, yi), P(ro, e, yi), P(ro, e, yo), P(ri, e, yo), caliperMat);
        }
        tyre[n].upload(t.v);
        disc[n].upload(d.v);
        spokes[n].upload(s.v);
        blurred[n].upload(b.v);
        caliper[n].upload(k.v);
    }
};

}  // namespace cs::gfx
