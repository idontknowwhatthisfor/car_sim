// the circuit from ../tracks (track.hpp: a 5.4 km road course through hills, shared with
// motorcycle_sim): what the tyres feel there, and the road, the land, the barriers and the trees as
// meshes built from the same heights, so what you see is what the car is on.
//
// The chassis reads the same track through src/track_terrain.hpp.
#pragma once
#include "../src/track_terrain.hpp"
#include "gfx.hpp"
#include <memory>
#include <vector>

namespace cs {

namespace gfx {

class trackWorld {
public:
    void build(renderer &r, const moto::track &t) {
        r.flatGround = false;
        road(t);
        terrainMesh(t);
        mountains(t);
        barriers(t);
        gantry(t);
        forest(t);
    }
    // what casts a shadow near the car (the land and the road only receive them)
    void shadow(renderer &r, const vec3 &car) const {
        for (const auto &c : props)
            if (len(c->c - car) < c->r + 45.0) r.castShadow(c->buf, translation(r.rel({0, 0, 0})));
    }
    void drawGround(renderer &r) const {
        for (const auto &c : ground)
            if (r.wants(c->c, c->r, c->far)) r.world(c->buf);
    }
    void draw(renderer &r) const {
        for (const auto &c : props)
            if (r.wants(c->c, c->r, c->far)) r.mesh(c->buf, translation(r.rel({0, 0, 0})));
    }
    std::size_t vertices() const {
        std::size_t n = 0;
        for (const auto &c : ground) n += static_cast<std::size_t>(c->buf.count);
        for (const auto &c : props) n += static_cast<std::size_t>(c->buf.count);
        return n;
    }

private:
    struct chunk {
        gpuBuffer buf;
        vec3 c;
        double r = 0, far = 1e9;
    };
    std::vector<std::unique_ptr<chunk>> ground, props;
    std::uint32_t seed = 4711;

    double rnd() {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<double>(seed >> 8) / 16777216.0;
    }
    double rnd(double a, double b) { return a + (b - a) * rnd(); }

    void push(std::vector<std::unique_ptr<chunk>> &to, meshData &m, double far = 1e9) {
        if (m.v.empty()) return;
        f3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
        for (const vertex &v : m.v) {
            lo = {std::min(lo.x, v.p.x), std::min(lo.y, v.p.y), std::min(lo.z, v.p.z)};
            hi = {std::max(hi.x, v.p.x), std::max(hi.y, v.p.y), std::max(hi.z, v.p.z)};
        }
        auto c = std::make_unique<chunk>();
        c->c = {0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y), 0.5 * (lo.z + hi.z)};
        c->r = 0.5 * length(hi - lo);
        c->far = far;
        c->buf.upload(m.v);
        to.push_back(std::move(c));
        m = meshData{};
    }

    // colours (linear), as the flat proving ground's
    static material asphalt() { return {{0.074f, 0.074f, 0.077f}, 0.f}; }
    static material grass() { return {{0.058f, 0.090f, 0.030f}, 0.f}; }

    // the road and everything up to past the barriers: a strip of rows across the track, 2 m apart
    void road(const moto::track &t) {
        const int every = 2, rows = static_cast<int>(t.samples.size()) / every;
        const double K = moto::track::KERB;
        // across a row, right-positive (the track's lat): barrier .. verge .. kerb .. edge line .. asphalt
        auto across = [&](const moto::trackSample &a) {
            const double h = a.half, e = h - 0.15;
            // out from the road's edge, farthest first
            auto out = [&](double wall) { return std::vector<double>{wall + 3.0, wall, 0.5 * (h + 4.0 + wall), h + 4.0, h + K + 0.5, h + K, h + 0.5 * K, h}; };
            std::vector<double> l;
            for (double v : out(a.wallL)) l.push_back(-v);
            for (int c = 0; c <= 6; c++) l.push_back(-e + 2.0 * e * c / 6.0);
            std::vector<double> r = out(a.wallR);
            for (auto it = r.rbegin(); it != r.rend(); ++it) l.push_back(*it);
            return l;
        };
        const int COLS = static_cast<int>(across(t.samples[0]).size());
        std::vector<double> lat(static_cast<std::size_t>(rows) * COLS);
        std::vector<f3> pos(lat.size()), nor(lat.size());
        auto W = [&](int r, int c) { return static_cast<std::size_t>(((r % rows) + rows) % rows) * COLS + static_cast<std::size_t>(c); };
        for (int r = 0; r < rows; r++) {
            const moto::trackSample &a = t.samples[static_cast<std::size_t>(r) * every];
            std::vector<double> l = across(a);
            int hint = r * every;
            for (int c = 0; c < COLS; c++) {
                double x = a.x + a.ty * l[c], y = a.y - a.tx * l[c];
                lat[W(r, c)] = l[c];
                pos[W(r, c)] = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(t.height(x, y, hint))};
            }
        }
        for (int r = 0; r < rows; r++)
            for (int c = 0; c < COLS; c++) {
                f3 du = pos[W(r + 1, c)] - pos[W(r - 1, c)], dv = pos[W(r, std::min(c + 1, COLS - 1))] - pos[W(r, std::max(c - 1, 0))];
                f3 n = unit(cross(du, dv));
                nor[W(r, c)] = n.z < 0 ? n * -1.f : n;
            }
        const material white{{0.74f, 0.74f, 0.72f}, 0.f}, red{{0.52f, 0.035f, 0.030f}, 0.f};
        const material runoff{{0.105f, 0.105f, 0.110f}, 0.f}, gravel{{0.30f, 0.26f, 0.19f}, 0.f};
        meshData m;
        for (int r = 0; r < rows; r++) {
            const moto::trackSample &a = t.samples[static_cast<std::size_t>(r) * every];
            const bool startLine = t.wrap(t.startS - a.s) < every * t.step;
            for (int c = 0; c + 1 < COLS; c++) {
                double mid = 0.5 * (lat[W(r, c)] + lat[W(r, c + 1)]);
                double over = std::fabs(mid) - a.half;
                material k;
                if (over < -0.15) k = startLine ? white : asphalt();
                else if (over < 0.0) k = white;   // the edge line
                else switch (moto::track::surfaceOf(a, mid)) {
                    case moto::surface::kerb: k = (r & 1) ? red : white; break;
                    case moto::surface::runoff: k = runoff; break;
                    case moto::surface::gravel: k = gravel; break;
                    case moto::surface::asphalt: k = asphalt(); break;
                    default: k = grass();
                }
                auto v = [&](int rr, int cc) { return vertex{pos[W(rr, cc)], nor[W(rr, cc)], k}; };
                m.smoothQuad(v(r, c), v(r, c + 1), v(r + 1, c + 1), v(r + 1, c));
            }
            if (r % 48 == 47 || r + 1 == rows) push(ground, m, 3000.0);
        }
    }

    // the land, in 128 m squares: finer near the road, and sunk out of sight under the road's own strip
    void terrainMesh(const moto::track &t) {
        const double C = 128.0;
        const int nx = static_cast<int>((t.x1 - t.x0) / C), ny = static_cast<int>((t.y1 - t.y0) / C);
        auto H = [&](double x, double y) {
            int h = -1;
            moto::track::place p = t.locate(x, y, h);
            const moto::trackSample &a = t.samples[static_cast<std::size_t>(p.i)];
            double z = t.height(x, y, h);
            if (std::hypot(a.x - x, a.y - y) < 80.0) {
                double in = std::min(p.lat + a.wallL, a.wallR - p.lat) - 0.5;
                z -= 0.9 * moto::smooth01(in / 4.0);
            }
            return z;
        };
        const material g = grass();
        for (int cy = 0; cy < ny; cy++)
            for (int cx = 0; cx < nx; cx++) {
                double bx = t.x0 + cx * C, by = t.y0 + cy * C;
                moto::track::place mp = t.locate(bx + C / 2, by + C / 2, -1);
                const moto::trackSample &ms = t.samples[static_cast<std::size_t>(mp.i)];
                double d = std::hypot(ms.x - bx - C / 2, ms.y - by - C / 2);
                int n = d < 170.0 ? 16 : d < 600.0 ? 8 : 4;
                double q = C / n;
                std::vector<vertex> grid;
                for (int j = 0; j <= n; j++)
                    for (int i = 0; i <= n; i++) {
                        double x = bx + i * q, y = by + j * q, e = std::min(q, 8.0);
                        int h = -1;
                        double gx = (t.height(x + e, y, h) - t.height(x - e, y, h)) / (2 * e), gy = (t.height(x, y + e, h) - t.height(x, y - e, h)) / (2 * e);
                        grid.push_back({{static_cast<float>(x), static_cast<float>(y), static_cast<float>(H(x, y))}, unit(f3{static_cast<float>(-gx), static_cast<float>(-gy), 1.f}), g});
                    }
                auto G = [&](int i, int j) { return grid[static_cast<std::size_t>(j * (n + 1) + i)]; };
                meshData m;
                for (int j = 0; j < n; j++)
                    for (int i = 0; i < n; i++) m.smoothQuad(G(i, j), G(i + 1, j), G(i + 1, j + 1), G(i, j + 1));
                // skirts hide the cracks where a fine square meets a coarse one
                auto skirt = [&](int i0, int j0, int di, int dj) {
                    for (int k = 0; k < n; k++) {
                        vertex a = G(i0 + di * k, j0 + dj * k), b = G(i0 + di * (k + 1), j0 + dj * (k + 1)), a2 = a, b2 = b;
                        a2.p.z -= 3.f;
                        b2.p.z -= 3.f;
                        m.smoothQuad(a, b, b2, a2);
                    }
                };
                skirt(0, 0, 1, 0); skirt(0, n, 1, 0); skirt(0, 0, 0, 1); skirt(n, 0, 0, 1);
                push(ground, m);
            }
    }

    // past the land's edge, hazy ranges all round
    void mountains(const moto::track &t) {
        const material k{{0.060f, 0.082f, 0.040f}, 0.f};
        const int A = 160, R = 14;
        const double cx = 0.5 * (t.x0 + t.x1), cy = 0.5 * (t.y0 + t.y1);
        std::vector<f3> g;
        for (int r = 0; r < R; r++)
            for (int a = 0; a < A; a++) {
                double th = 2 * PI * a / A, f = static_cast<double>(r) / (R - 1), rad = 2150.0 + 5600.0 * f;
                double x = cx + rad * std::cos(th) * 1.05, y = cy + rad * std::sin(th);
                double n = 0.5 + 0.28 * std::sin(th * 5 + 1.1) + 0.2 * std::sin(th * 11 + 2.3 + f * 2) + 0.16 * std::sin(th * 23 + f * 5) + 0.1 * std::sin(th * 47 + f * 9);
                double edge = t.landHeight(clampd(x, t.x0 + 20, t.x1 - 20), clampd(y, t.y0 + 20, t.y1 - 20));
                double z = r == 0 ? edge - 40.0 : lerp(edge - 10.0, 90.0 + 620.0 * std::max(0.0, n) * std::sin(std::min(1.0, f * 1.15) * 1.9), moto::smooth01(f * 1.6));
                g.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)});
            }
        auto P = [&](int r, int a) { return g[static_cast<std::size_t>(r * A + (a % A))]; };
        meshData m;
        for (int r = 0; r + 1 < R; r++)
            for (int a = 0; a < A; a++) {
                auto v = [&](int rr, int aa) {
                    f3 du = P(rr, aa + 1) - P(rr, aa + A - 1), dv = P(std::min(rr + 1, R - 1), aa) - P(std::max(rr - 1, 0), aa);
                    f3 n = unit(cross(dv, du));
                    return vertex{P(rr, aa), n.z < 0 ? n * -1.f : n, k};
                };
                m.smoothQuad(v(r, a), v(r, a + 1), v(r + 1, a + 1), v(r + 1, a));
            }
        push(ground, m);
    }

    // concrete walls where the chassis finds the barriers (lat -wallL and +wallR)
    void barriers(const moto::track &t) {
        const material face{{0.20f, 0.20f, 0.19f}, 0.f}, foot{{0.10f, 0.10f, 0.10f}, 0.f}, top{{0.16f, 0.16f, 0.155f}, 0.f};
        const int every = 2, rows = static_cast<int>(t.samples.size()) / every, n = static_cast<int>(t.samples.size());
        const float HIGH = 0.95f, THICK = 0.35f;
        meshData m;
        for (double s : {-1.0, 1.0}) {
            for (int r = 0; r < rows; r++) {
                const moto::trackSample &a = t.sample(r * every), &b = t.sample((r + 1) * every);
                auto at = [&](const moto::trackSample &q, double extra, int idx) {
                    double l = s * ((s < 0 ? q.wallL : q.wallR) + extra);
                    double x = q.x + q.ty * l, y = q.y - q.tx * l;
                    int h = idx;
                    return moto::v3{x, y, t.height(x, y, h)};
                };
                // where another part of the circuit is nearer, the wall would cut across it
                moto::v3 pa = at(a, 0.0, r * every);
                int far = std::abs(t.locate(pa.x, pa.y, -1).i - r * every);
                if (std::min(far, n - far) > 80) continue;
                moto::v3 pb = at(b, 0.0, (r + 1) * every), qa = at(a, THICK, r * every), qb = at(b, THICK, (r + 1) * every);
                auto up = [](const moto::v3 &p, float z) { return f3{static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z) + z}; };
                const float sink = -0.3f, lo = 0.22f;
                m.quad(up(pa, sink), up(pb, sink), up(pb, lo), up(pa, lo), foot);
                m.quad(up(pa, lo), up(pb, lo), up(pb, HIGH), up(pa, HIGH), face);
                m.quad(up(pa, HIGH), up(pb, HIGH), up(qb, HIGH), up(qa, HIGH), top);
                m.quad(up(qa, sink), up(qb, sink), up(qb, HIGH), up(qa, HIGH), face);
                if (r % 40 == 39) push(props, m, 1200.0);
            }
            push(props, m, 1200.0);
        }
    }

    // the gantry over the start line
    void gantry(const moto::track &t) {
        const material steel{{0.10f, 0.105f, 0.115f}, 0.35f}, white{{0.68f, 0.68f, 0.66f}, 0.05f}, black{{0.02f, 0.02f, 0.022f}, 0.05f};
        moto::trackSample a = t.at(t.startS);
        f3 x{static_cast<float>(a.tx), static_cast<float>(a.ty), 0}, y{-x.y, x.x, 0};
        const float half = static_cast<float>(a.half) + 3.5f;
        meshData m;
        float zl = static_cast<float>(t.point(t.startS, -half).z), zr = static_cast<float>(t.point(t.startS, half).z), zc = static_cast<float>(a.z);
        f3 c{static_cast<float>(a.x), static_cast<float>(a.y), zc};
        m.box(c + y * half + f3{0, 0, zl - zc + 3.2f}, {.18f, .18f, 3.2f}, steel, x, y);
        m.box(c - y * half + f3{0, 0, zr - zc + 3.2f}, {.18f, .18f, 3.2f}, steel, x, y);
        float topZ = std::max(zl, zr) - zc + 6.2f;
        m.box(c + f3{0, 0, topZ}, {.25f, half + .2f, .55f}, steel, x, y);
        const int cols = static_cast<int>(2 * half / .6f) - 1;
        for (int i = 0; i < cols; i++)
            for (int j = 0; j < 2; j++)
                for (float s : {-1.f, 1.f})
                    m.box(c + x * (s * .26f) + y * ((static_cast<float>(i) - .5f * static_cast<float>(cols - 1)) * .6f) + f3{0, 0, topZ - .25f + .5f * static_cast<float>(j)},
                          {.005f, .3f, .25f}, (i + j) % 2 ? white : black, x, y);
        push(props, m);
    }

    // clumps of trees beyond the barriers, thinning out away from the circuit
    void forest(const moto::track &t) {
        const double TILE = 256.0;
        const int tx = static_cast<int>((t.x1 - t.x0) / TILE) + 1, ty = static_cast<int>((t.y1 - t.y0) / TILE) + 1;
        std::vector<meshData> tiles(static_cast<std::size_t>(tx * ty));
        for (int group = 0; group < 420; group++) {
            // somewhere near the circuit: a point beside a random stretch of it
            const moto::trackSample &a = t.sample(static_cast<int>(rnd() * static_cast<double>(t.samples.size())));
            double side = rnd() < 0.5 ? -1.0 : 1.0, out = (side < 0 ? a.wallL : a.wallR) + 12.0 + 260.0 * rnd() * rnd();
            moto::v3 c{a.x + a.ty * side * out, a.y - a.tx * side * out, 0};
            bool pine = rnd() < 0.55;
            int n = 3 + static_cast<int>(rnd() * 7);
            for (int i = 0; i < n; i++) {
                double x = c.x + rnd(-18, 18), y = c.y + rnd(-18, 18);
                if (x < t.x0 + 10 || x > t.x1 - 10 || y < t.y0 + 10 || y > t.y1 - 10) continue;
                int h = -1;
                moto::track::place p = t.locate(x, y, h);
                const moto::trackSample &q = t.samples[static_cast<std::size_t>(p.i)];
                if (std::hypot(q.x - x, q.y - y) < 80.0 && (p.lat > -q.wallL - 6.0 && p.lat < q.wallR + 6.0)) continue;
                double z = t.height(x, y, h);
                int ix = static_cast<int>((x - t.x0) / TILE), iy = static_cast<int>((y - t.y0) / TILE);
                tree(tiles[static_cast<std::size_t>(iy * tx + ix)], {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z) - 0.2f},
                     static_cast<float>(pine ? rnd(8, 15) : rnd(6, 11)), pine);
            }
        }
        for (meshData &m : tiles) push(props, m, 1700.0);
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

}  // namespace gfx
}  // namespace cs
