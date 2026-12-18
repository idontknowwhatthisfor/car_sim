// the world the car drives in: a flat proving ground with the circuit, the skidpad circle and the start
// line painted on it, marker posts and brake boards beside the track, and grass, trees and a few
// buildings beyond its edge.
//
// All of it is only drawn. The physics has one flat surface with the same dry-asphalt grip everywhere,
// the grass and the kerbs included, and nothing is solid.
#pragma once
#include "gfx.hpp"
#include <algorithm>
#include <vector>

namespace cs::gfx {

// the circuit's centre line: two identical halves (straight, chicane, straight, 180 degree left
// hairpin, short straight, an S that turns 0 net), so it closes on itself whatever the numbers
struct segment { double len, curv; };   // curvature 1/m, left positive
struct trackPoint { vec3 p; double curv = 0; };

inline std::vector<trackPoint> circuit() {
    std::vector<segment> half = {
        {260, 0},
        {45 * 30 * DEG, 1 / 45.0}, {45 * 60 * DEG, -1 / 45.0}, {45 * 30 * DEG, 1 / 45.0},
        {340, 0},
        {PI * 95, 1 / 95.0},
        {120, 0},
        {35 * 75 * DEG, -1 / 35.0}, {60 * 75 * DEG, 1 / 60.0},   // an S: right, then a longer left
    };
    half.push_back({60, 0});
    std::vector<trackPoint> pts;
    double x = -150, y = 0, h = 0;   // starts 150 m behind the car, which sits on the centre line
    for (int k = 0; k < 2; k++)
        for (auto &s : half) {
            int n = std::max(1, static_cast<int>(s.len / 2.0));
            double ds = s.len / n;
            for (int i = 0; i < n; i++) {
                pts.push_back({{x, y, 0}, s.curv});
                h += 0.5 * ds * s.curv;
                x += ds * std::cos(h);
                y += ds * std::sin(h);
                h += 0.5 * ds * s.curv;
            }
        }
    pts.push_back(pts.front());
    return pts;
}

class scene {
public:
    static constexpr double TRACK_HALF = 7.0;   // m, half the painted track's width

    void build(renderer &r) {
        line = circuit();
        double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
        for (const trackPoint &t : line) {
            x0 = std::min(x0, t.p.x); x1 = std::max(x1, t.p.x);
            y0 = std::min(y0, t.p.y); y1 = std::max(y1, t.p.y);
        }
        const double margin = 50.0;
        r.padX = 0.5 * (x0 + x1);
        r.padY = 0.5 * (y0 + y1);
        r.padHalfX = 0.5 * (x1 - x0) + margin;
        r.padHalfY = 0.5 * (y1 - y0) + margin;
        sun = r.sunDir;
        pad = {r.padX, r.padY, r.padHalfX, r.padHalfY};

        std::vector<decalVertex> d;
        paint(d);
        meshData m;
        trackside(m);
        buildings(m, d);
        trees(m, d);
        decals.upload(d);
        props.upload(m.v);
    }
    void drawGround(renderer &r) const { r.decals(decals); }
    void shadow(renderer &r) const { r.castShadow(props, translation(r.rel({0, 0, 0}))); }
    void draw(renderer &r) const { r.mesh(props, translation(r.rel({0, 0, 0}))); }

private:
    std::vector<trackPoint> line;
    gpuBuffer decals, props;
    f3 sun;
    struct { double x, y, hx, hy; } pad{};
    std::uint32_t seed = 20251;

    double rnd() {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<double>(seed >> 8) / 16777216.0;
    }
    double rnd(double a, double b) { return a + (b - a) * rnd(); }

    // the track's direction at a point of the line, and left of it
    vec3 along(std::size_t i) const {
        std::size_t n = line.size() - 1;   // the last point is the first again
        return normalize(line[(i + 1) % n].p - line[(i + n - 1) % n].p);
    }
    static vec3 leftOf(const vec3 &d) { return {-d.y, d.x, 0}; }

    struct rgba { float r, g, b, a = 1.f; };
    static void quad(std::vector<decalVertex> &d, const vec3 &a, const vec3 &b, const vec3 &c, const vec3 &e, rgba k) {
        auto v = [&](const vec3 &p) { return decalVertex{static_cast<float>(p.x), static_cast<float>(p.y), 0.f, k.r, k.g, k.b, k.a}; };
        for (const vec3 &p : {a, b, c, a, c, e}) d.push_back(v(p));
    }
    // a band between two offsets left of the track's centre line; `pick` colours each piece (alpha 0: none)
    template <class F> void band(std::vector<decalVertex> &d, double lo, double hi, F pick) const {
        for (std::size_t i = 0; i + 1 < line.size(); i++) {
            rgba k = pick(i);
            if (k.a <= 0.f) continue;
            std::size_t j = (i + 1) % (line.size() - 1);
            vec3 a = line[i].p, b = line[j].p, na = leftOf(along(i)), nb = leftOf(along(j));
            quad(d, a + na * lo, b + nb * lo, b + nb * hi, a + na * hi, k);
        }
    }
    static void ring(std::vector<decalVertex> &d, const vec3 &c, double radius, double width, rgba k, int seg = 180) {
        for (int i = 0; i < seg; i++) {
            double a = 2 * PI * i / seg, b = 2 * PI * (i + 1) / seg, r0 = radius - width / 2, r1 = radius + width / 2;
            vec3 u{std::cos(a), std::sin(a), 0}, w{std::cos(b), std::sin(b), 0};
            quad(d, c + u * r0, c + w * r0, c + w * r1, c + u * r1, k);
        }
    }

    void paint(std::vector<decalVertex> &d) const {
        const rgba white{0.74f, 0.74f, 0.72f}, red{0.52f, 0.035f, 0.030f}, yellow{0.80f, 0.50f, 0.045f};
        // the track: newer, darker asphalt, darker still where the tyres run
        band(d, -TRACK_HALF, TRACK_HALF, [](std::size_t) { return rgba{0.034f, 0.036f, 0.040f, 0.62f}; });
        // kerbs along both sides of the corners, red and white every 2 m
        for (double s : {-1.0, 1.0})
            band(d, s > 0 ? TRACK_HALF : -TRACK_HALF - 1.0, s > 0 ? TRACK_HALF + 1.0 : -TRACK_HALF, [&](std::size_t i) {
                return line[i].curv == 0.0 ? rgba{0, 0, 0, 0} : i % 2 ? red : white;
            });
        for (double s : {-1.0, 1.0}) band(d, s * TRACK_HALF - 0.125, s * TRACK_HALF + 0.125, [&](std::size_t) { return white; });
        // the start line, chequered, and the skidpad: a 300 ft circle left of the start
        vec3 s0 = line[0].p, f = along(0), l = leftOf(f);
        for (int a = 0; a < 2; a++)
            for (int b = 0; b < 14; b++) {
                vec3 p = s0 + f * (a * 1.0 - 1.0) + l * (b - 7.0);
                quad(d, p, p + f, p + f + l, p + l, (a + b) % 2 ? white : rgba{0.02f, 0.02f, 0.02f});
            }
        ring(d, {60, 80, 0}, 45.72, 0.30, yellow);
        ring(d, {60, 80, 0}, 0.35, 0.30, yellow, 24);
        // where the car starts
        for (double s : {-1.0, 1.0}) quad(d, {-2.6, s * 1.3 - 0.06, 0}, {2.6, s * 1.3 - 0.06, 0}, {2.6, s * 1.3 + 0.06, 0}, {-2.6, s * 1.3 + 0.06, 0}, white);
        quad(d, {2.6, -1.36, 0}, {2.72, -1.36, 0}, {2.72, 1.36, 0}, {2.6, 1.36, 0}, white);
    }

    void trackside(meshData &m) const {
        const material post{{0.62f, 0.62f, 0.60f}, 0.1f}, cap{{0.50f, 0.03f, 0.025f}, 0.1f}, steel{{0.10f, 0.105f, 0.115f}, 0.35f};
        const material white{{0.68f, 0.68f, 0.66f}, 0.05f}, black{{0.02f, 0.02f, 0.022f}, 0.05f};
        // marker posts every 40 m on both sides, a red band near the top
        for (std::size_t i = 10; i + 1 < line.size(); i += 20)
            for (double s : {-1.0, 1.0}) {
                vec3 f = along(i), p = line[i].p + leftOf(f) * (s * (TRACK_HALF + 2.5));
                f3 c = toFloat(p), x = toFloat(f), y = toFloat(leftOf(f));
                m.box(c + f3{0, 0, .42f}, {.030f, .060f, .42f}, post, x, y);
                m.box(c + f3{0, 0, .72f}, {.033f, .063f, .07f}, cap, x, y);
            }
        // brake boards before each corner, 150, 100 and 50 m out: three, two, one slanted bars
        for (std::size_t i = 1; i + 1 < line.size(); i++) {
            if (line[i].curv == 0.0 || line[i - 1].curv != 0.0) continue;
            for (int n = 1; n <= 3; n++) {
                std::size_t back = static_cast<std::size_t>(25 * n);
                if (back > i || line[i - back].curv != 0.0) continue;
                vec3 f = along(i - back), l = leftOf(f);
                double s = line[i].curv > 0 ? -1.0 : 1.0;   // on the outside of the corner
                f3 c = toFloat(line[i - back].p + l * (s * (TRACK_HALF + 4.0))), x = toFloat(f), y = toFloat(l);
                m.box(c + f3{0, 0, 1.15f}, {.02f, .42f, .62f}, white, x, y);
                for (int b = 0; b < n; b++) {
                    f3 up = unit(f3{0, 0, 1} + y * .55f), side = unit(cross(up, x));
                    m.box(c + f3{0, 0, 1.15f + .34f * (static_cast<float>(b) - .5f * static_cast<float>(n - 1))} - x * .022f, {.004f, .065f, .36f}, black, x, unit(side + up * 0.f), unit(y + f3{0, 0, .35f}));
                }
                for (float q : {-.3f, .3f}) m.box(c + y * q + f3{0, 0, .28f}, {.025f, .025f, .28f}, steel, x, y);
            }
        }
        // the gantry over the start line
        vec3 f = along(0), l = leftOf(f);
        f3 c = toFloat(line[0].p), x = toFloat(f), y = toFloat(l);
        for (float s : {-1.f, 1.f}) m.box(c + y * (s * 10.5f) + f3{0, 0, 3.2f}, {.18f, .18f, 3.2f}, steel, x, y);
        m.box(c + f3{0, 0, 6.2f}, {.25f, 10.7f, .55f}, steel, x, y);
        for (int i = 0; i < 34; i++)
            for (int j = 0; j < 2; j++)
                for (float s : {-1.f, 1.f})
                    m.box(c + x * (s * .26f) + y * ((static_cast<float>(i) - 16.5f) * .6f) + f3{0, 0, 5.95f + .5f * static_cast<float>(j)}, {.005f, .3f, .25f}, (i + j) % 2 ? white : black, x, y);
    }

    // the dark a thing leaves on the ground away from the sun, for what the shadow map does not reach
    void softShadow(std::vector<decalVertex> &d, const vec3 &foot, double height, double radius, float dark) const {
        vec3 away = normalize(vec3{-sun.x, -sun.y, 0}), side = leftOf(away);
        double reach = height * std::sqrt(sun.x * sun.x + sun.y * sun.y) / sun.z * 0.5;
        vec3 c = foot + away * reach;
        const int SEG = 14;
        for (int i = 0; i < SEG; i++) {
            double a = 2 * PI * i / SEG, b = 2 * PI * (i + 1) / SEG;
            auto rim = [&](double t) { return c + away * (std::cos(t) * (reach + radius * .4)) + side * (std::sin(t) * radius); };
            vec3 p = rim(a), q = rim(b);
            d.push_back({static_cast<float>(c.x), static_cast<float>(c.y), 0.f, .008f, .014f, .008f, dark});
            d.push_back({static_cast<float>(p.x), static_cast<float>(p.y), 0.f, .008f, .014f, .008f, 0.f});
            d.push_back({static_cast<float>(q.x), static_cast<float>(q.y), 0.f, .008f, .014f, .008f, 0.f});
        }
    }

    // pit garages and a control tower on the grass, along the near edge
    void buildings(meshData &m, std::vector<decalVertex> &d) const {
        const material wall{{0.46f, 0.46f, 0.44f}, 0.f}, roof{{0.085f, 0.090f, 0.10f}, 0.2f}, door{{0.16f, 0.17f, 0.19f}, 0.2f};
        const material glass{{0.02f, 0.026f, 0.032f}, 1.f}, trim{{0.42f, 0.03f, 0.025f}, 0.2f};
        const float y = static_cast<float>(pad.y - pad.hy) - 16.f, x = 60.f;
        m.box({x, y, 2.6f}, {48.f, 6.f, 2.6f}, wall);
        m.box({x, y + .6f, 5.4f}, {49.f, 7.4f, .22f}, roof);
        m.box({x, y + 6.02f, 4.55f}, {48.f, .04f, .30f}, trim);
        for (int i = 0; i < 12; i++) m.box({x - 44.f + 8.f * static_cast<float>(i), y + 6.02f, 1.9f}, {3.1f, .05f, 1.9f}, door);
        m.box({x - 62.f, y, 6.5f}, {4.f, 4.f, 6.5f}, wall);
        m.box({x - 62.f, y, 14.6f}, {5.2f, 5.2f, 1.7f}, glass);
        m.box({x - 62.f, y, 16.5f}, {5.7f, 5.7f, .25f}, roof);
        m.box({x - 62.f, y, 12.8f}, {5.4f, 5.4f, .2f}, trim);
        softShadow(d, {x - 62.f, y, 0}, 16, 6, .6f);
    }

    void trees(meshData &m, std::vector<decalVertex> &d) {
        for (int group = 0; group < 150; group++) {
            // a clump somewhere in a wide belt round the proving ground
            double ang = rnd(0, 2 * PI), out = 22.0 + 420.0 * rnd() * rnd();
            vec3 u{std::cos(ang), std::sin(ang), 0};
            double t = std::min((pad.hx + out) / std::max(1e-6, std::fabs(u.x)), (pad.hy + out) / std::max(1e-6, std::fabs(u.y)));
            vec3 c = vec3{pad.x, pad.y, 0} + u * t;
            bool pine = rnd() < 0.55;
            int n = 3 + static_cast<int>(rnd() * 6);
            for (int i = 0; i < n; i++) {
                vec3 p = c + vec3{rnd(-16, 16), rnd(-16, 16), 0};
                double off = std::max(std::fabs(p.x - pad.x) - pad.hx, std::fabs(p.y - pad.y) - pad.hy);
                bool nearBuildings = p.y < pad.y - pad.hy && p.y > pad.y - pad.hy - 40 && p.x > -25 && p.x < 125;
                if (off < 10 || nearBuildings) continue;
                double h = pine ? rnd(8, 15) : rnd(6, 11);
                tree(m, toFloat(p), static_cast<float>(h), pine);
                softShadow(d, p, h, pine ? h * .22 : h * .36, .55f);
            }
        }
    }
    void tree(meshData &m, f3 p, float h, bool pine) {
        const float tint = static_cast<float>(rnd(.75, 1.25));
        const material bark{{0.070f, 0.048f, 0.032f}, 0.f};
        const f3 up{0, 0, 1};
        m.lathe(p, up, {{h * .024f, 0.f}, {h * .016f, h * .45f}}, bark, 6);
        if (pine) {
            const material leaf{{0.026f * tint, 0.066f * tint, 0.030f * tint}, 0.f};
            for (int k = 0; k < 4; k++) {
                float z = h * (.16f + .20f * static_cast<float>(k)), r = h * (.21f - .042f * static_cast<float>(k));
                m.lathe(p, up, {{r * .25f, z + h * .03f}, {r, z}, {0.f, z + h * .30f}}, leaf, 9);
            }
        } else {
            const material leaf{{0.050f * tint, 0.098f * tint, 0.026f}, 0.f};
            for (int k = 0; k < 4; k++) {
                float a = static_cast<float>(rnd(0, 2 * PI)), o = k ? h * .17f : 0.f, r = h * static_cast<float>(rnd(.17, .24));
                m.ellipsoid(p + f3{o * std::cos(a), o * std::sin(a), h * (k ? .60f : .74f)}, {r, r, r * .85f}, leaf, 5, 8);
            }
        }
    }
};

}  // namespace cs::gfx
