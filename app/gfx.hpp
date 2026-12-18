// the 3D renderer: OpenGL 2.1 (GLSL 1.20), so it shares the window with SFML's own drawing (the
// readouts), as engine_simulator does.
//
// World axes are the simulation's: x and y on the ground, z up, metres. Everything is drawn relative to
// the camera: positions are subtracted in double before they become floats, so the picture stays steady
// however far you drive.
//
// One frame: shadows() draws what casts a shadow into the sun's depth map; begin() draws the sky and the
// ground; decals() and marks() paint on the ground in order, without depth (it is flat and the camera is
// above it, so nothing on it can z-fight); mesh() draws solid things; smoke() last.
//
// With flatGround off (the circuit: hills, app/track_world.hpp) begin() draws only the sky, the land is
// world() meshes, and decals are depth-tested, pulled a little towards the camera.
#pragma once
#include "../src/math.hpp"
#include <SFML/OpenGL.hpp>
#ifndef __APPLE__
#include <GL/glext.h>
#endif
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#ifndef GL_TEXTURE_MAX_ANISOTROPY_EXT
#define GL_TEXTURE_MAX_ANISOTROPY_EXT 0x84FE
#endif

namespace cs::gfx {

// ---- maths in float, for what goes to the GPU --------------------------------------------------
struct f3 {
    float x = 0, y = 0, z = 0;
};
inline f3 operator+(f3 a, f3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline f3 operator-(f3 a, f3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline f3 operator*(f3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(f3 a, f3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline f3 cross(f3 a, f3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float length(f3 a) { return std::sqrt(dot(a, a)); }
inline f3 unit(f3 a) {
    float l = length(a);
    return l > 1e-9f ? a * (1.f / l) : f3{0, 0, 1};
}
inline f3 mix(f3 a, f3 b, float t) { return a + (b - a) * t; }
inline f3 toFloat(const vec3 &v) { return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)}; }

struct m4 {   // column-major, as GL takes it
    std::array<float, 16> m{};
    float &at(int r, int c) { return m[static_cast<std::size_t>(c * 4 + r)]; }
    float at(int r, int c) const { return m[static_cast<std::size_t>(c * 4 + r)]; }
    static m4 identity() {
        m4 a;
        for (int i = 0; i < 4; i++) a.at(i, i) = 1.f;
        return a;
    }
};
inline m4 operator*(const m4 &a, const m4 &b) {
    m4 r;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            for (int k = 0; k < 4; k++) r.at(i, j) += a.at(i, k) * b.at(k, j);
    return r;
}
inline m4 translation(f3 t) {
    m4 r = m4::identity();
    r.at(0, 3) = t.x; r.at(1, 3) = t.y; r.at(2, 3) = t.z;
    return r;
}
// columns x, y, z (the axes of the thing drawn) and where its origin is
inline m4 frame(f3 x, f3 y, f3 z, f3 t) {
    m4 r = m4::identity();
    r.at(0, 0) = x.x; r.at(1, 0) = x.y; r.at(2, 0) = x.z;
    r.at(0, 1) = y.x; r.at(1, 1) = y.y; r.at(2, 1) = y.z;
    r.at(0, 2) = z.x; r.at(1, 2) = z.y; r.at(2, 2) = z.z;
    r.at(0, 3) = t.x; r.at(1, 3) = t.y; r.at(2, 3) = t.z;
    return r;
}
inline m4 frame(const mat3 &R, f3 t) { return frame(toFloat(R.col(0)), toFloat(R.col(1)), toFloat(R.col(2)), t); }
inline m4 rotationY(float a) {
    float c = std::cos(a), s = std::sin(a);
    return frame({c, 0, -s}, {0, 1, 0}, {s, 0, c}, {});
}
// looking from eye along fwd: world -> GL's eye space (x right, y up, looking down -z)
inline m4 lookAlong(f3 eye, f3 fwd, f3 right, f3 up) {
    m4 r = m4::identity();
    r.at(0, 0) = right.x; r.at(0, 1) = right.y; r.at(0, 2) = right.z; r.at(0, 3) = -dot(right, eye);
    r.at(1, 0) = up.x;    r.at(1, 1) = up.y;    r.at(1, 2) = up.z;    r.at(1, 3) = -dot(up, eye);
    r.at(2, 0) = -fwd.x;  r.at(2, 1) = -fwd.y;  r.at(2, 2) = -fwd.z;  r.at(2, 3) = dot(fwd, eye);
    return r;
}
inline m4 perspective(float fovY, float aspect, float n, float f) {
    m4 r;
    float t = 1.f / std::tan(0.5f * fovY);
    r.at(0, 0) = t / aspect;
    r.at(1, 1) = t;
    r.at(2, 2) = (f + n) / (n - f);
    r.at(2, 3) = 2.f * f * n / (n - f);
    r.at(3, 2) = -1.f;
    return r;
}

// ---- meshes ------------------------------------------------------------------------------------
// a vertex's material: colour (linear), gloss (0 matte .. 1 clear-coated paint, glass), and which lamp
// it belongs to (0: none, 1..4: its colour also shines by renderer::lamps[group - 1])
struct material {
    f3 col{0.5f, 0.5f, 0.5f};
    float gloss = 0.f;
    float lamp = 0.f;
};
struct vertex {
    f3 p, n;
    material m;
};

// triangles being built on the CPU. Winding does not matter: the shader turns normals to the viewer
struct meshData {
    std::vector<vertex> v;

    void tri(const vertex &a, const vertex &b, const vertex &c) { v.push_back(a); v.push_back(b); v.push_back(c); }
    void flatTri(f3 a, f3 b, f3 c, const material &m) {
        f3 n = unit(cross(b - a, c - a));
        tri({a, n, m}, {b, n, m}, {c, n, m});
    }
    void quad(f3 a, f3 b, f3 c, f3 d, const material &m) {
        f3 n = unit(cross(c - a, d - b));
        tri({a, n, m}, {b, n, m}, {c, n, m});
        tri({a, n, m}, {c, n, m}, {d, n, m});
    }
    void smoothQuad(const vertex &a, const vertex &b, const vertex &c, const vertex &d) { tri(a, b, c); tri(a, c, d); }
    // a box: centre, half sizes along the axes x, y, z (unit vectors, any orientation)
    void box(f3 c, f3 half, const material &m, f3 x = {1, 0, 0}, f3 y = {0, 1, 0}, f3 z = {0, 0, 1}) {
        auto P = [&](float a, float b, float d) { return c + x * (a * half.x) + y * (b * half.y) + z * (d * half.z); };
        quad(P(-1, -1, -1), P(-1, 1, -1), P(-1, 1, 1), P(-1, -1, 1), m);
        quad(P(1, -1, -1), P(1, 1, -1), P(1, 1, 1), P(1, -1, 1), m);
        quad(P(-1, -1, -1), P(1, -1, -1), P(1, -1, 1), P(-1, -1, 1), m);
        quad(P(-1, 1, -1), P(1, 1, -1), P(1, 1, 1), P(-1, 1, 1), m);
        quad(P(-1, -1, -1), P(1, -1, -1), P(1, 1, -1), P(-1, 1, -1), m);
        quad(P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1), m);
    }
    // turn a profile (radius, distance along the axis) round the axis from c, smooth-shaded except where
    // two neighbouring profile pieces meet at more than ~35 degrees
    void lathe(f3 c, f3 axis, const std::vector<std::pair<float, float>> &prof, const material &m, int seg = 32) {
        f3 u = unit(std::fabs(axis.z) < 0.9f ? cross(axis, f3{0, 0, 1}) : cross(axis, f3{1, 0, 0})), w = cross(axis, u);
        for (std::size_t k = 0; k + 1 < prof.size(); k++) {
            auto slope = [&](std::size_t i) {   // profile normal (radial, axial) of piece i
                float dr = prof[i + 1].first - prof[i].first, dx = prof[i + 1].second - prof[i].second;
                float l = std::max(1e-9f, std::sqrt(dr * dr + dx * dx));
                return std::pair<float, float>{dx / l, -dr / l};
            };
            auto here = slope(k);
            auto blend = [&](std::size_t other) {
                auto o = slope(other);
                if (here.first * o.first + here.second * o.second < 0.82f) return here;
                return std::pair<float, float>{here.first + o.first, here.second + o.second};
            };
            auto n0 = k > 0 ? blend(k - 1) : here, n1 = k + 2 < prof.size() ? blend(k + 1) : here;
            for (int i = 0; i < seg; i++) {
                float a0 = static_cast<float>(2 * PI) * static_cast<float>(i) / static_cast<float>(seg);
                float a1 = static_cast<float>(2 * PI) * static_cast<float>(i + 1) / static_cast<float>(seg);
                auto at = [&](std::size_t j, float a, std::pair<float, float> n) {
                    f3 rad = u * std::cos(a) + w * std::sin(a);
                    return vertex{c + rad * prof[j].first + axis * prof[j].second, unit(rad * n.first + axis * n.second), m};
                };
                smoothQuad(at(k, a0, n0), at(k, a1, n0), at(k + 1, a1, n1), at(k + 1, a0, n1));
            }
        }
    }
    void ellipsoid(f3 c, f3 r, const material &m, int rings = 10, int seg = 16) {
        auto at = [&](int i, int j) {
            float th = static_cast<float>(PI) * static_cast<float>(i) / static_cast<float>(rings);
            float ph = static_cast<float>(2 * PI) * static_cast<float>(j) / static_cast<float>(seg);
            f3 d{std::sin(th) * std::cos(ph), std::sin(th) * std::sin(ph), std::cos(th)};
            return vertex{c + f3{d.x * r.x, d.y * r.y, d.z * r.z}, unit({d.x / r.x, d.y / r.y, d.z / r.z}), m};
        };
        for (int i = 0; i < rings; i++)
            for (int j = 0; j < seg; j++) smoothQuad(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
    }
};

// paint on the ground: position (world; z only counts without flatGround) and colour with alpha
struct decalVertex {
    float x, y, z, r, g, b, a;
};

struct gpuBuffer {
    GLuint vbo = 0;
    GLsizei count = 0;
    gpuBuffer() = default;
    gpuBuffer(const gpuBuffer &) = delete;
    gpuBuffer &operator=(const gpuBuffer &) = delete;
    ~gpuBuffer() { if (vbo) glDeleteBuffers(1, &vbo); }
    template <class V> void upload(const std::vector<V> &v, GLenum usage = GL_STATIC_DRAW) {
        if (!vbo) glGenBuffers(1, &vbo);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(v.size() * sizeof(V)), v.data(), usage);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        count = static_cast<GLsizei>(v.size());
    }
};

// tyre marks: a ring of quads kept on the GPU, so a frame only uploads the new ones
struct markRing {
    static constexpr int CAPACITY = 30000;
    gpuBuffer buf;
    int next = 0, used = 0;
    void clear() { next = used = 0; }
    // the quad between two edges across the tyre, each with its own darkness
    void add(const vec3 &l0, const vec3 &r0, float a0, const vec3 &l1, const vec3 &r1, float a1) {
        auto v = [](const vec3 &p, float a) {
            return decalVertex{static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z + 0.01), 0.012f, 0.012f, 0.013f, a};
        };
        const decalVertex q[6] = {v(l0, a0), v(r0, a0), v(r1, a1), v(l0, a0), v(r1, a1), v(l1, a1)};
        if (!buf.vbo) buf.upload(std::vector<decalVertex>(static_cast<std::size_t>(CAPACITY) * 6), GL_DYNAMIC_DRAW);
        glBindBuffer(GL_ARRAY_BUFFER, buf.vbo);
        glBufferSubData(GL_ARRAY_BUFFER, static_cast<GLintptr>(static_cast<std::size_t>(next) * sizeof q), sizeof q, q);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        next = (next + 1) % CAPACITY;
        used = std::min(used + 1, CAPACITY);
    }
};

struct smokePuff {
    vec3 pos, vel;
    float age = 0, life = 1, size = 0.3f, alpha = 0.3f, turn = 0;
};

// ---- where a frame is seen from ------------------------------------------------------------------
struct viewpoint {
    vec3 eye;                        // world
    f3 fwd{1, 0, 0}, right{0, -1, 0}, up{0, 0, 1};
    float fovY = 0.9f, aspect = 1.6f, near = 0.15f;

    // look from `from` at `to`, with `upHint` roughly up
    static viewpoint lookAt(const vec3 &from, const vec3 &to, const vec3 &upHint, float fov, float aspect) {
        viewpoint v;
        v.eye = from;
        vec3 f = normalize(to - from), r = normalize(cs::cross(f, upHint));
        v.fwd = toFloat(f);
        v.right = toFloat(r);
        v.up = toFloat(cs::cross(r, f));
        v.fovY = fov;
        v.aspect = aspect;
        return v;
    }
};

// ---- shaders ---------------------------------------------------------------------------------------
namespace glsl {

// the light and the air, shared by every fragment shader. Positions are relative to the camera
inline const char *COMMON = R"(#version 120
uniform vec3 uSun, uSunCol, uZenith, uHorizon, uSkyAmb, uGroundAmb, uGroundCol;
uniform sampler2DShadow uShadow;
uniform mat4 uShadowMat;
uniform float uShadowOn;

vec3 skyColour(vec3 d) {
    float h = clamp(d.z, 0.0, 1.0);
    vec3 c = mix(uHorizon, uZenith, 1.0 - pow(1.0 - h, 3.5));
    float s = max(dot(d, uSun), 0.0);
    return c + uSunCol * (0.05 * pow(s, 6.0) + 0.10 * pow(s, 60.0));
}
// what a shiny surface sees along d: the sky, a darker band of land on the horizon, the ground
vec3 surroundings(vec3 d) {
    vec3 land = mix(uHorizon * 0.45, uGroundCol, smoothstep(0.0, -0.25, d.z));
    return mix(land, skyColour(d), smoothstep(0.015, 0.06, d.z));
}
float sunlight(vec3 p) {
    if (uShadowOn < 0.5) return 1.0;
    vec3 q = (uShadowMat * vec4(p, 1.0)).xyz;
    vec2 e = abs(q.xy - 0.5) * 2.0;
    float edge = max(e.x, e.y);
    if (edge >= 1.0 || q.z >= 1.0) return 1.0;
    float s = 0.0;
    for (int i = -1; i <= 1; i++)
        for (int j = -1; j <= 1; j++) s += shadow2D(uShadow, q + vec3(float(i), float(j), 0.0) * (1.3 / 2048.0)).r;
    return mix(s / 9.0, 1.0, smoothstep(0.85, 1.0, edge));
}
vec3 haze(vec3 c, vec3 p) {
    float d = length(p);
    float f = 1.0 - exp(-d * d / (1900.0 * 1900.0));
    return mix(c, skyColour(normalize(vec3(p.xy, 0.0) + vec3(0.0, 0.0, 1e-4))), f);
}
vec3 display(vec3 c) {
    c *= 0.86;
    c = clamp(c * (2.51 * c + 0.03) / (c * (2.43 * c + 0.59) + 0.14), 0.0, 1.0);
    return pow(c, vec3(1.0 / 2.2));
}
)";

inline const char *MESH_VS = R"(#version 120
attribute vec3 aPos, aNor, aCol;
attribute vec2 aMat;
uniform mat4 uModel, uViewProj;
varying vec3 vPos, vNor, vCol;
varying vec2 vMat;
void main() {
    vec4 p = uModel * vec4(aPos, 1.0);
    vPos = p.xyz;
    vNor = mat3(uModel) * aNor;
    vCol = aCol;
    vMat = aMat;
    gl_Position = uViewProj * p;
}
)";
inline const char *MESH_FS = R"(
varying vec3 vPos, vNor, vCol;
varying vec2 vMat;
uniform vec4 uLamps;
uniform float uAlpha;
uniform sampler2D uNoise;
uniform float uGrain;             // 1: land and road, given the flat ground's grain (uWrap as there)
uniform vec2 uWrap;
void main() {
    vec3 v = normalize(-vPos), n = normalize(vNor);
    if (dot(n, v) < 0.0) n = -n;
    float lit = sunlight(vPos + n * 0.03 + uSun * 0.02);
    float sun = max(dot(n, uSun), 0.0) * lit;
    float gloss = vMat.x;
    // under clear coat the colour deepens towards the edges
    vec3 base = vCol * mix(1.0, 0.50 + 0.50 * max(dot(n, v), 0.0), gloss);
    if (uGrain > 0.5) {
        vec2 w = vPos.xy + uWrap;
        float grain = texture2D(uNoise, w / 1.25).g, broad = texture2D(uNoise, w / 160.0).b;
        float mid = 0.5 * (texture2D(uNoise, w * (75.0 / 1280.0)).r + texture2D(uNoise, w.yx * (29.0 / 1280.0)).b);
        base *= 0.20 + 0.60 * grain + 0.45 * mid + 0.45 * broad;
    }
    vec3 c = base * (uSunCol * sun + mix(uGroundAmb, uSkyAmb, n.z * 0.5 + 0.5));
    if (gloss > 0.0) {
        float f = (0.05 + 0.95 * pow(1.0 - clamp(dot(n, v), 0.0, 1.0), 5.0)) * gloss;
        vec3 r = reflect(-v, n);
        c = mix(c, surroundings(r), f);
        float s = max(dot(r, uSun), 0.0);
        c += uSunCol * lit * gloss * (1.6 * pow(s, 700.0) + 0.10 * pow(s, 40.0) * (vCol + 0.1));
    }
    float lamp = vMat.y > 3.5 ? uLamps.w : vMat.y > 2.5 ? uLamps.z : vMat.y > 1.5 ? uLamps.y : vMat.y > 0.5 ? uLamps.x : 0.0;
    c += vCol * lamp;
    gl_FragColor = vec4(display(haze(c, vPos)), uAlpha);
}
)";

inline const char *DEPTH_VS = R"(#version 120
attribute vec3 aPos;
uniform mat4 uModel, uViewProj;
void main() { gl_Position = uViewProj * (uModel * vec4(aPos, 1.0)); }
)";
inline const char *DEPTH_FS = "#version 120\nvoid main() { gl_FragColor = vec4(1.0); }\n";

inline const char *SKY_VS = R"(#version 120
attribute vec3 aPos;
uniform vec3 uFwd, uRight, uUp;   // right and up scaled by the half field of view
varying vec3 vDir;
void main() {
    vDir = uFwd + uRight * aPos.x + uUp * aPos.y;
    gl_Position = vec4(aPos.xy, 0.0, 1.0);
}
)";
inline const char *SKY_FS = R"(
varying vec3 vDir;
uniform sampler2D uNoise;
uniform vec2 uDrift;
void main() {
    vec3 d = normalize(vDir);
    vec3 c = skyColour(d);
    if (d.z > 0.0) {
        // thin clouds on a flat layer, fading towards the horizon
        vec2 p = d.xy / (d.z + 0.12);
        float n = texture2D(uNoise, p * 0.045 + uDrift).r * 0.65 + texture2D(uNoise, p * 0.17 + uDrift * 2.0).b * 0.35;
        float k = smoothstep(0.50, 0.78, n) * smoothstep(0.02, 0.22, d.z);
        c = mix(c, vec3(1.02, 1.03, 1.06) * (0.75 + 0.5 * n), k * 0.75);
        c += uSunCol * 30.0 * smoothstep(0.99988, 0.99996, dot(d, uSun));
    }
    // hills round the horizon, two ridges
    // (their heights read off the noise along a circle, which meets itself without a seam)
    vec2 az = normalize(d.xy + vec2(1e-6, 0.0));
    float far = 0.018 + 0.060 * texture2D(uNoise, az * 0.32 + 0.31).r;
    float close = 0.004 + 0.034 * texture2D(uNoise, az * 0.64 + 0.77).r;
    float w = max(fwidth(d.z), 1e-5);
    c = mix(c, mix(uHorizon, vec3(0.20, 0.30, 0.42), 0.50), 1.0 - smoothstep(far - w, far + w, d.z));
    c = mix(c, mix(uHorizon, vec3(0.10, 0.17, 0.13), 0.62), 1.0 - smoothstep(close - w, close + w, d.z));
    gl_FragColor = vec4(display(c), 1.0);
}
)";

// the ground (uPaint 0): asphalt on the proving ground's rounded rectangle, grass beyond; and paint on it
// (uPaint 1), coloured per vertex. uWrap is the camera's place modulo the pattern's period
inline const char *GROUND_VS = R"(#version 120
attribute vec3 aPos;
attribute vec4 aCol4;
uniform mat4 uViewProj;
uniform vec3 uOffset;
varying vec3 vPos;
varying vec4 vPaint;
void main() {
    vPos = aPos + uOffset;
    vPaint = aCol4;
    gl_Position = uViewProj * vec4(vPos, 1.0);
}
)";
inline const char *GROUND_FS = R"(
varying vec3 vPos;
varying vec4 vPaint;
uniform sampler2D uNoise;
uniform float uPaint;
uniform vec2 uWrap;
uniform vec2 uPadCentre, uPadHalf;
uniform vec2 uCar, uCarDir, uCarHalf;   // what sits close over the ground, for the dark under it
uniform float uCarClose;
void main() {
    vec2 w = vPos.xy + uWrap;
    // two sizes that only line up again after 1280 m, so no patch is seen to repeat
    float grain = texture2D(uNoise, w / 1.25).g, broad = texture2D(uNoise, w / 160.0).b;
    float mid = 0.5 * (texture2D(uNoise, w * (75.0 / 1280.0)).r + texture2D(uNoise, w.yx * (29.0 / 1280.0)).b);
    vec3 c;
    float alpha = 1.0;
    if (uPaint > 0.5) {
        c = vPaint.rgb * (0.80 + 0.40 * grain);
        alpha = vPaint.a * (0.86 + 0.28 * mid);
    } else {
        vec3 asphalt = vec3(0.074, 0.074, 0.076) * (0.45 + 0.62 * grain + 0.45 * mid + 0.45 * broad);
        // the slabs' joints, every 10 m
        vec2 g = abs(fract(w / 10.0 + 0.5) - 0.5) * 10.0, fw = max(fwidth(w), vec2(1e-4));
        vec2 j = (1.0 - smoothstep(vec2(0.03), vec2(0.03) + fw, g)) * min(vec2(1.0), 0.06 / fw);
        asphalt *= 1.0 - 0.38 * max(j.x, j.y);
        vec3 grass = mix(vec3(0.052, 0.088, 0.026), vec3(0.105, 0.118, 0.046), broad) * (0.55 + 0.5 * grain + 0.45 * mid);
        vec2 q = abs(vPos.xy - uPadCentre) - (uPadHalf - 40.0);
        float edge = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - 40.0 + (mid - 0.5) * 0.5;
        float fe = max(fwidth(edge), 0.05);
        c = mix(asphalt, grass, smoothstep(-fe, fe, edge));
    }
    vec2 r = vPos.xy - uCar;
    vec2 l = abs(vec2(dot(r, uCarDir), dot(r, vec2(-uCarDir.y, uCarDir.x)))) - uCarHalf;
    float under = 1.0 - smoothstep(-0.50, 0.45, length(max(l, 0.0)) + min(max(l.x, l.y), 0.0));
    vec3 v = normalize(-vPos);
    c *= uSunCol * uSun.z * sunlight(vPos) + uSkyAmb * (1.0 - 0.88 * under * uCarClose);
    // asphalt seen at a shallow angle takes on some of the sky
    c = mix(c, skyColour(reflect(-v, vec3(0.0, 0.0, 1.0))), 0.22 * pow(1.0 - v.z, 6.0) * (1.0 - uPaint));
    gl_FragColor = vec4(display(haze(c, vPos)), alpha);
}
)";

inline const char *SMOKE_VS = R"(#version 120
attribute vec3 aPos;
attribute vec4 aCol4;             // corner (x, y), alpha, turn
uniform mat4 uViewProj;
varying vec3 vPos;
varying vec4 vPuff;
void main() {
    vPos = aPos;
    vPuff = aCol4;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)";
inline const char *SMOKE_FS = R"(
varying vec3 vPos;
varying vec4 vPuff;
uniform sampler2D uNoise;
void main() {
    float r = length(vPuff.xy);
    if (r >= 1.0) discard;
    float s = sin(vPuff.w), k = cos(vPuff.w);
    float n = texture2D(uNoise, mat2(k, s, -s, k) * vPuff.xy * 0.11 + vPuff.w).r;
    float a = vPuff.z * smoothstep(1.0, 0.25, r + (0.5 - n) * 0.9);
    vec3 c = vec3(0.62) * (uSunCol * 0.42 + uSkyAmb);
    gl_FragColor = vec4(display(haze(c, vPos)), a);
}
)";

}  // namespace glsl

struct program {
    GLuint id = 0;
    std::unordered_map<std::string, GLint> locs;
    program() = default;
    program(const program &) = delete;
    program &operator=(const program &) = delete;
    ~program() { if (id) glDeleteProgram(id); }

    void build(const char *what, const std::string &vs, const std::string &fs) {
        auto compile = [&](GLenum kind, const std::string &src) {
            GLuint s = glCreateShader(kind);
            const char *p = src.c_str();
            glShaderSource(s, 1, &p, nullptr);
            glCompileShader(s);
            GLint ok = 0;
            glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
            if (!ok) {
                char log[2048] = {};
                glGetShaderInfoLog(s, sizeof log, nullptr, log);
                throw std::runtime_error(std::string(what) + (kind == GL_VERTEX_SHADER ? " vertex" : " fragment") + " shader: " + log);
            }
            return s;
        };
        GLuint v = compile(GL_VERTEX_SHADER, vs), f = compile(GL_FRAGMENT_SHADER, fs);
        id = glCreateProgram();
        glAttachShader(id, v);
        glAttachShader(id, f);
        glBindAttribLocation(id, 0, "aPos");
        glBindAttribLocation(id, 1, "aNor");
        glBindAttribLocation(id, 2, "aCol");
        glBindAttribLocation(id, 3, "aMat");
        glBindAttribLocation(id, 4, "aCol4");
        glLinkProgram(id);
        glDeleteShader(v);
        glDeleteShader(f);
        GLint ok = 0;
        glGetProgramiv(id, GL_LINK_STATUS, &ok);
        if (!ok) {
            char log[2048] = {};
            glGetProgramInfoLog(id, sizeof log, nullptr, log);
            throw std::runtime_error(std::string(what) + " program: " + log);
        }
    }
    GLint loc(const char *n) {
        auto it = locs.find(n);
        if (it == locs.end()) it = locs.emplace(n, glGetUniformLocation(id, n)).first;
        return it->second;
    }
    void set(const char *n, float a) { glUniform1f(loc(n), a); }
    void set(const char *n, int a) { glUniform1i(loc(n), a); }
    void set(const char *n, float a, float b) { glUniform2f(loc(n), a, b); }
    void set(const char *n, f3 a) { glUniform3f(loc(n), a.x, a.y, a.z); }
    void set(const char *n, const m4 &a) { glUniformMatrix4fv(loc(n), 1, GL_FALSE, a.m.data()); }
};

// ---- the renderer ------------------------------------------------------------------------------------
class renderer {
public:
    // the light: an afternoon sun
    f3 sunDir = unit({-0.42f, -0.55f, 0.66f});
    f3 sunCol{2.75f, 2.52f, 2.15f};
    f3 zenith{0.07f, 0.20f, 0.56f}, horizon{0.50f, 0.64f, 0.82f};
    f3 skyAmb{0.50f, 0.58f, 0.72f}, groundAmb{0.20f, 0.20f, 0.19f}, groundCol{0.15f, 0.155f, 0.165f};
    // the asphalt's outline, a rounded rectangle (world)
    double padX = 0, padY = 0, padHalfX = 500, padHalfY = 500;
    // false: no flat ground plane, the land is drawn with world()
    bool flatGround = true;
    // brightness of the lamp groups (material::lamp 1..4)
    std::array<float, 4> lamps{};

    ~renderer() {
        if (noiseTex) glDeleteTextures(1, &noiseTex);
        if (shadowTex) glDeleteTextures(1, &shadowTex);
        if (shadowFbo) glDeleteFramebuffers(1, &shadowFbo);
    }

    // needs the window's GL context to be current
    void init() {
        const std::string common = glsl::COMMON;
        meshProg.build("mesh", glsl::MESH_VS, common + glsl::MESH_FS);
        depthProg.build("depth", glsl::DEPTH_VS, glsl::DEPTH_FS);
        skyProg.build("sky", glsl::SKY_VS, common + glsl::SKY_FS);
        groundProg.build("ground", glsl::GROUND_VS, common + glsl::GROUND_FS);
        smokeProg.build("smoke", glsl::SMOKE_VS, common + glsl::SMOKE_FS);
        makeNoise();
        makeShadowMap();
        // the ground: rings round the camera, so no triangle is both huge and close
        std::vector<f3> g;
        const float radii[] = {0, 4, 16, 64, 256, 1024, 4096, 12000};
        const int SEG = 48;
        for (int k = 0; k + 1 < 8; k++)
            for (int i = 0; i < SEG; i++) {
                float a0 = static_cast<float>(2 * PI) * static_cast<float>(i) / SEG, a1 = static_cast<float>(2 * PI) * static_cast<float>(i + 1) / SEG;
                f3 d0{std::cos(a0), std::sin(a0), 0}, d1{std::cos(a1), std::sin(a1), 0};
                for (f3 p : {d0 * radii[k], d0 * radii[k + 1], d1 * radii[k + 1], d0 * radii[k], d1 * radii[k + 1], d1 * radii[k]}) g.push_back(p);
            }
        groundMesh.upload(g);
        skyMesh.upload(std::vector<f3>{{-1, -1, 0}, {3, -1, 0}, {-1, 3, 0}});
    }

    // set where the frame is seen from (before shadows())
    void setView(const viewpoint &v, int width, int height) {
        view = v;
        viewW = width;
        viewH = height;
        viewProj = perspective(v.fovY, v.aspect, v.near, 14000.f) * lookAlong({}, v.fwd, v.right, v.up);
        shadowOn = false;
    }
    // a world position as the GPU sees it
    f3 rel(const vec3 &p) const { return toFloat(p - view.eye); }

    // the shadow pass: everything within SHADOW_HALF of `centre` that castShadow() draws until endShadows()
    void beginShadows(const vec3 &centre) {
        f3 side = unit(cross(sunDir, f3{0, 0, 1})), up = cross(side, sunDir);
        // moved in whole texels, so the shadows' edges do not crawl as the car moves
        const double texel = 2.0 * SHADOW_HALF / SHADOW_RES;
        auto snap = [&](f3 axis) {
            double a = centre.x * axis.x + centre.y * axis.y + centre.z * axis.z;
            return static_cast<float>(std::floor(a / texel) * texel - a);
        };
        f3 c = rel(centre) + side * snap(side) + up * snap(up);
        m4 ortho = m4::identity();
        const float h = SHADOW_HALF, reach = 120.f;
        ortho.at(0, 0) = ortho.at(1, 1) = 1.f / h;
        ortho.at(2, 2) = -1.f / reach;
        lightViewProj = ortho * lookAlong(c, sunDir * -1.f, side * -1.f, up);
        m4 bias = m4::identity();
        for (int k = 0; k < 3; k++) bias.at(k, k) = bias.at(k, 3) = 0.5f;
        shadowMat = bias * lightViewProj;
        glGetIntegerv(GL_FRAMEBUFFER_BINDING, &savedFbo);
        glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo);
        glViewport(0, 0, SHADOW_RES, SHADOW_RES);
        resetState();
        glClear(GL_DEPTH_BUFFER_BIT);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.5f, 4.f);
        glUseProgram(depthProg.id);
        depthProg.set("uViewProj", lightViewProj);
    }
    void castShadow(const gpuBuffer &b, const m4 &model) {
        depthProg.set("uModel", model);
        glBindBuffer(GL_ARRAY_BUFFER, b.vbo);
        attrib(0, 3, sizeof(vertex), 0);
        glDrawArrays(GL_TRIANGLES, 0, b.count);
        attribsOff();
    }
    void endShadows() {
        glDisable(GL_POLYGON_OFFSET_FILL);
        glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(savedFbo));
        shadowOn = true;
    }

    // sky and ground. car, carYaw: what darkens the ground under it; close 0..1 how near the ground it is
    void begin(const vec3 &car, double carYaw, float halfLength, float halfWidth, float close, double time) {
        glViewport(0, 0, viewW, viewH);
        resetState();
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        float t = std::tan(0.5f * view.fovY);
        use(skyProg);
        skyProg.set("uFwd", view.fwd);
        skyProg.set("uRight", view.right * (t * view.aspect));
        skyProg.set("uUp", view.up * t);
        skyProg.set("uDrift", static_cast<float>(time * 0.0006), static_cast<float>(time * 0.0002));
        plain(skyMesh);

        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        if (!flatGround) return;
        use(groundProg);
        f3 c = rel(car), pad = rel({padX, padY, 0});
        groundProg.set("uWrap", wrap(view.eye.x), wrap(view.eye.y));
        groundProg.set("uPadCentre", pad.x, pad.y);
        groundProg.set("uPadHalf", static_cast<float>(padHalfX), static_cast<float>(padHalfY));
        groundProg.set("uCar", c.x, c.y);
        groundProg.set("uCarDir", static_cast<float>(std::cos(carYaw)), static_cast<float>(std::sin(carYaw)));
        groundProg.set("uCarHalf", halfLength, halfWidth);
        groundProg.set("uCarClose", close);
        groundProg.set("uPaint", 0.f);
        groundProg.set("uOffset", f3{0, 0, static_cast<float>(-view.eye.z)});
        plain(groundMesh);
    }
    // paint on the ground, in the order it is drawn
    void decals(const gpuBuffer &b, GLint first = 0, GLsizei count = -1) {
        if (count < 0) count = b.count;
        if (!count) return;
        use(groundProg);
        groundProg.set("uPaint", 1.f);
        groundProg.set("uOffset", rel({0, 0, 0}));
        if (flatGround) glDisable(GL_DEPTH_TEST);
        else {
            glDepthMask(GL_FALSE);
            glEnable(GL_POLYGON_OFFSET_FILL);
            glPolygonOffset(-1.f, -4.f);
        }
        blend(true);
        glBindBuffer(GL_ARRAY_BUFFER, b.vbo);
        attrib(0, flatGround ? 2 : 3, sizeof(decalVertex), 0);
        attrib(4, 4, sizeof(decalVertex), 3 * sizeof(float));
        glDrawArrays(GL_TRIANGLES, first, count);
        attribsOff();
        blend(false);
        glDisable(GL_POLYGON_OFFSET_FILL);
        glDepthMask(GL_TRUE);
        glEnable(GL_DEPTH_TEST);
    }
    void marks(const markRing &r) { decals(r.buf, 0, r.used * 6); }

    void mesh(const gpuBuffer &b, const m4 &model, float alpha = 1.f, bool grain = false) {
        if (!b.count || alpha <= 0.f) return;
        use(meshProg);
        meshProg.set("uModel", model);
        meshProg.set("uAlpha", alpha);
        meshProg.set("uGrain", grain ? 1.f : 0.f);
        meshProg.set("uWrap", wrap(view.eye.x), wrap(view.eye.y));
        glUniform4fv(meshProg.loc("uLamps"), 1, lamps.data());
        if (alpha < 1.f) blend(true);
        glBindBuffer(GL_ARRAY_BUFFER, b.vbo);
        attrib(0, 3, sizeof(vertex), offsetof(vertex, p));
        attrib(1, 3, sizeof(vertex), offsetof(vertex, n));
        attrib(2, 3, sizeof(vertex), offsetof(vertex, m));
        attrib(3, 2, sizeof(vertex), offsetof(vertex, m) + offsetof(material, gloss));
        glDrawArrays(GL_TRIANGLES, 0, b.count);
        attribsOff();
        if (alpha < 1.f) blend(false);
    }
    // the land and the road (world coordinates), with the ground's grain
    void world(const gpuBuffer &b) { mesh(b, translation(rel({0, 0, 0})), 1.f, true); }
    // is a sphere (world) at least partly in front of the camera, and nearer than far?
    bool wants(const vec3 &c, double radius, double far = 1e9) const {
        vec3 d = c - view.eye;
        double ahead = d.x * view.fwd.x + d.y * view.fwd.y + d.z * view.fwd.z;
        return ahead > -radius && len(d) - radius < far;
    }

    template <class Puffs> void smoke(const Puffs &puffs) {
        if (puffs.empty()) return;
        struct sv { f3 p; float x, y, a, t; };
        std::vector<sv> v;
        v.reserve(puffs.size() * 6);
        for (const smokePuff &s : puffs) {
            float k = s.age / s.life, a = s.alpha * (1.f - k) * (1.f - k) * std::min(1.f, s.age * 12.f);
            f3 c = rel(s.pos);
            auto corner = [&](float x, float y) { return sv{c + view.right * (x * s.size) + view.up * (y * s.size), x, y, a, s.turn}; };
            for (const sv &q : {corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, -1), corner(1, 1), corner(-1, 1)}) v.push_back(q);
        }
        smokeBuf.upload(v, GL_STREAM_DRAW);
        use(smokeProg);
        glDepthMask(GL_FALSE);
        blend(true);
        glBindBuffer(GL_ARRAY_BUFFER, smokeBuf.vbo);
        attrib(0, 3, sizeof(sv), 0);
        attrib(4, 4, sizeof(sv), sizeof(f3));
        glDrawArrays(GL_TRIANGLES, 0, smokeBuf.count);
        attribsOff();
        blend(false);
        glDepthMask(GL_TRUE);
    }

    // leave GL as SFML expects to find it (then call resetGLStates on the window)
    void end() {
        glUseProgram(0);
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, 0);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, 0);
        glDisable(GL_DEPTH_TEST);
    }

    static constexpr int SHADOW_RES = 2048;       // glsl::COMMON's sunlight() uses it too
    static constexpr float SHADOW_HALF = 26.f;    // m: the map covers this far either way (2.5 cm texels)
    static constexpr double PERIOD = 1280.0;      // m: a multiple of every ground pattern's size

private:
    program meshProg, depthProg, skyProg, groundProg, smokeProg;
    gpuBuffer groundMesh, skyMesh, smokeBuf;
    GLuint noiseTex = 0, shadowTex = 0, shadowFbo = 0;
    GLint savedFbo = 0;
    viewpoint view;
    int viewW = 1, viewH = 1;
    m4 viewProj = m4::identity(), lightViewProj = m4::identity(), shadowMat = m4::identity();
    bool shadowOn = false;

    static float wrap(double a) { return static_cast<float>(a - std::floor(a / PERIOD) * PERIOD); }
    static void attrib(GLuint i, GLint n, std::size_t stride, std::size_t off) {
        glEnableVertexAttribArray(i);
        glVertexAttribPointer(i, n, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(stride), reinterpret_cast<const void *>(off));
    }
    static void attribsOff() {
        for (GLuint i = 0; i < 5; i++) glDisableVertexAttribArray(i);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }
    static void plain(const gpuBuffer &b) {
        glBindBuffer(GL_ARRAY_BUFFER, b.vbo);
        attrib(0, 3, sizeof(f3), 0);
        glVertexAttrib4f(4, 1, 1, 1, 1);
        glDrawArrays(GL_TRIANGLES, 0, b.count);
        attribsOff();
    }
    static void blend(bool on) {
        if (on) {
            glEnable(GL_BLEND);
            glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);   // the picture itself stays opaque
        } else
            glDisable(GL_BLEND);
    }
    // SFML leaves client arrays, blending and no depth test behind
    static void resetState() {
        glDisableClientState(GL_VERTEX_ARRAY);
        glDisableClientState(GL_COLOR_ARRAY);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glDisable(GL_BLEND);
        glDisable(GL_CULL_FACE);
        glDisable(GL_SCISSOR_TEST);
        glDisable(GL_ALPHA_TEST);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
        glDepthMask(GL_TRUE);
        glClearDepth(1.0);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    }

    void use(program &p) {
        glUseProgram(p.id);
        p.set("uSun", sunDir);
        p.set("uSunCol", sunCol);
        p.set("uZenith", zenith);
        p.set("uHorizon", horizon);
        p.set("uSkyAmb", skyAmb);
        p.set("uGroundAmb", groundAmb);
        p.set("uGroundCol", groundCol);
        p.set("uViewProj", viewProj);
        p.set("uShadowMat", shadowMat);
        p.set("uShadowOn", shadowOn ? 1.f : 0.f);
        p.set("uNoise", 0);
        p.set("uShadow", 1);
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, shadowTex);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, noiseTex);
    }

    // a tiling texture of noise, mipmapped so the ground does not shimmer far away: r and b smooth
    // (several octaves), g a fine grain
    void makeNoise() {
        const int N = 512;
        std::uint32_t seed = 12345;
        auto rnd = [&] {
            seed = seed * 1664525u + 1013904223u;
            return static_cast<float>(seed >> 8) / 16777216.f;
        };
        std::array<std::vector<float>, 3> ch;
        for (int c = 0; c < 3; c++) {
            std::vector<float> &out = ch[static_cast<std::size_t>(c)];
            out.assign(static_cast<std::size_t>(N * N), 0.f);
            float amp = 1.f, total = 0.f;
            for (int cells = c == 1 ? 128 : 4; cells <= (c == 1 ? 512 : 128); cells *= 2) {
                std::vector<float> lat(static_cast<std::size_t>(cells * cells));
                for (float &x : lat) x = rnd();
                for (int y = 0; y < N; y++)
                    for (int x = 0; x < N; x++) {
                        float fx = static_cast<float>(x * cells) / N, fy = static_cast<float>(y * cells) / N;
                        int ix = static_cast<int>(fx), iy = static_cast<int>(fy);
                        float tx = fx - static_cast<float>(ix), ty = fy - static_cast<float>(iy);
                        tx = tx * tx * (3 - 2 * tx);
                        ty = ty * ty * (3 - 2 * ty);
                        auto L = [&](int a, int b) { return lat[static_cast<std::size_t>((b % cells) * cells + a % cells)]; };
                        float v = (L(ix, iy) * (1 - tx) + L(ix + 1, iy) * tx) * (1 - ty) + (L(ix, iy + 1) * (1 - tx) + L(ix + 1, iy + 1) * tx) * ty;
                        out[static_cast<std::size_t>(y * N + x)] += amp * v;
                    }
                total += amp;
                amp *= c == 1 ? 1.f : 0.55f;
            }
            // stretched to use the whole range: octaves added together bunch round the middle
            for (float &x : out) x = std::min(1.f, std::max(0.f, 0.5f + (x / total - 0.5f) * (c == 1 ? 1.5f : 1.9f)));
        }
        std::vector<std::uint8_t> px(static_cast<std::size_t>(N * N * 4), 255);
        for (std::size_t i = 0; i < static_cast<std::size_t>(N * N); i++)
            for (std::size_t c = 0; c < 3; c++) px[i * 4 + c] = static_cast<std::uint8_t>(ch[c][i] * 255.f);
        glGenTextures(1, &noiseTex);
        glBindTexture(GL_TEXTURE_2D, noiseTex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, N, N, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        glGenerateMipmap(GL_TEXTURE_2D);
        glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, 8.f);
        (void)glGetError();   // where anisotropic filtering does not exist, it is simply not used
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    void makeShadowMap() {
        GLint was = 0;
        glGetIntegerv(GL_FRAMEBUFFER_BINDING, &was);
        glGenTextures(1, &shadowTex);
        glBindTexture(GL_TEXTURE_2D, shadowTex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, SHADOW_RES, SHADOW_RES, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_R_TO_TEXTURE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
        glGenFramebuffers(1, &shadowFbo);
        glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTex, 0);
        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);
        bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
        glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(was));
        glBindTexture(GL_TEXTURE_2D, 0);
        if (!ok) throw std::runtime_error("this OpenGL cannot draw into a depth texture (shadow map)");
    }
};

}  // namespace cs::gfx
