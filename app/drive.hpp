// Interactive mode: drive the car in a window, seen from above, with engine_simulator's engine sound.
//
// The ground is flat dry asphalt everywhere; the circuit and the skidpad circle are painted lines to
// drive along, not walls. The chassis runs at its normal 1 ms step in real time (the engine inside it
// at 25 us), so what you feel is exactly what the headless tests measure.
//
// Keys (shown in the window with F1):
//   Up / W        throttle            Down / S     brake          Left/Right, A/D  steer
//   Space         handbrake           E / Q        shift up/down  M    automatic / manual
//   C             clutch (manual)     X            sport (auto) / DCT (manual)   T  traction control   B  ABS
//   R             back to the start   P            pause          V    rotate the view with the car
//   I             ignition on/off     Enter (hold) starter: the car starts with the engine off
//   G             steering assist on/off (on: a held key uses 95 % of the front grip)
//   + / -         zoom                H            sound on/off   F1   help           Esc quit
#pragma once
#include "../src/cars.hpp"
#include "../src/steer_assist.hpp"
#include <SFML/Graphics.hpp>
#include <SFML/Window.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace cs {

namespace drive_detail {

// the circuit's centre line: two identical halves (straight, chicane, straight, 180 degree left
// hairpin, short straight, an S that turns 0 net), so it closes on itself whatever the numbers
struct segment { double len, curv; };   // curvature 1/m, left positive

inline std::vector<vec3> circuit() {
    std::vector<segment> half = {
        {260, 0},
        {45 * 30 * DEG, 1 / 45.0}, {45 * 60 * DEG, -1 / 45.0}, {45 * 30 * DEG, 1 / 45.0},
        {340, 0},
        {PI * 95, 1 / 95.0},
        {120, 0},
        {35 * 75 * DEG, -1 / 35.0}, {60 * 75 * DEG, 1 / 60.0},   // an S: right, then a longer left
    };
    half.push_back({60, 0});
    std::vector<vec3> pts;
    double x = -150, y = 0, h = 0;   // starts 150 m behind the car, which sits on the centre line
    for (int k = 0; k < 2; k++)
        for (auto &s : half) {
            int n = std::max(1, static_cast<int>(s.len / 2.0));
            double ds = s.len / n;
            for (int i = 0; i < n; i++) {
                pts.push_back({x, y, 0});
                h += 0.5 * ds * s.curv;
                x += ds * std::cos(h);
                y += ds * std::sin(h);
                h += 0.5 * ds * s.curv;
            }
        }
    pts.push_back(pts.front());
    return pts;
}

struct skidMark { sf::Vector2f a, b; float alpha; };

inline sf::Vector2f px(const vec3 &p) { return {static_cast<float>(p.x), static_cast<float>(-p.y)}; }

inline std::string fmt(const char *f, double a) {
    char b[64];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

inline bool loadFont(sf::Font &font) {
    std::vector<std::filesystem::path> tries = {
        std::filesystem::path(engsimDir()) / "SpaceMono-Regular.ttf",
        "assets/DejaVuSansMono.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/TTF/DejaVuSansMono.ttf",
        "/System/Library/Fonts/Menlo.ttc",
        "C:/Windows/Fonts/consola.ttf",
    };
    for (auto &p : tries)
        if (std::filesystem::exists(p) && font.openFromFile(p)) return true;
    return false;
}

// a band of the given width along a polyline, as a triangle strip
inline sf::VertexArray band(const std::vector<vec3> &pts, double offset, double width, sf::Color col) {
    sf::VertexArray va(sf::PrimitiveType::TriangleStrip);
    for (std::size_t i = 0; i < pts.size(); i++) {
        const vec3 &a = pts[i == 0 ? 0 : i - 1], &b = pts[std::min(i + 1, pts.size() - 1)];
        vec3 d = normalize(b - a);
        vec3 n{-d.y, d.x, 0};
        va.append(sf::Vertex{px(pts[i] + n * (offset - width / 2)), col});
        va.append(sf::Vertex{px(pts[i] + n * (offset + width / 2)), col});
    }
    return va;
}

}  // namespace drive_detail

// screenshot: drive itself for `scriptSeconds` (full throttle, then a turn), save the window there and quit
inline int driveApp(const std::string &carId, engineKind kind, const std::string &screenshot = {}, double scriptSeconds = 6.0) {
    using namespace drive_detail;
    using K = sf::Keyboard::Key;
    std::unique_ptr<vehicle> car = makeCar(carId, kind);
    const vehicleParams &P = car->P;

    sf::RenderWindow window(sf::VideoMode({1280u, 800u}), "car_simulator: " + P.name);
    window.setVerticalSyncEnabled(true);
    window.setKeyRepeatEnabled(false);   // a held E/Q is one shift, not a burst
    sf::Font font;
    bool haveFont = loadFont(font);
    if (!haveFont) std::fprintf(stderr, "no monospace font found: the window runs without its readouts\n");

    const bool scripted = !screenshot.empty();
    // the engine starts off, as a parked car would: I for the ignition, hold Enter to crank it. Engines
    // without a starter (the torque map) and the screenshot run start running
    const bool startOff = !scripted && car->pt->hasStarter();
    bool ignitionOn = !startOff;
    if (startOff) car->reset(false);
    bool sound = scripted ? false : car->pt->startSound();
    bool muted = false;

    // the scene
    const std::vector<vec3> line = circuit();
    sf::VertexArray asphaltTrack = band(line, 0, 14, sf::Color(70, 72, 76));
    sf::VertexArray edgeL = band(line, 7, 0.25, sf::Color(235, 235, 235));
    sf::VertexArray edgeR = band(line, -7, 0.25, sf::Color(235, 235, 235));
    std::vector<vec3> pad;   // skidpad: 300 ft circle, centred to the left of the start
    for (int i = 0; i <= 180; i++) {
        double a = 2 * PI * i / 180;
        pad.push_back({60 + 45.72 * std::cos(a), 80 + 45.72 * std::sin(a), 0});
    }
    sf::VertexArray padLine = band(pad, 0, 0.3, sf::Color(240, 200, 60));

    std::deque<skidMark> skids;
    std::array<vec3, 4> lastContact{};
    std::array<bool, 4> marking{};

    // controls as the keyboard builds them up
    controls ctl;
    double throttle = 0, brake = 0, steerWheel = 0;
    steerAssist assist;          // keyboard steering that works the front tyres at 95 % of their grip
    bool assistOn = true;
    int steerKey = 0;
    bool paused = false, rotateView = false, help = true;
    float zoom = 12.f;   // pixels per metre
    const double lock = P.steering.maxRoad() * P.steering.ratio;   // steering wheel rad at full lock

    // g-g trail
    std::deque<sf::Vector2f> gg;

    // keys held down, tracked from the window's press/release events: sf::Keyboard::isKeyPressed reads
    // the keyboard globally, which macOS only allows with Input Monitoring permission (without it every
    // key reads as up), while window events need no permission
    std::array<bool, sf::Keyboard::KeyCount> down{};

    sf::Clock clock;
    double simLag = 0.0;
    int slowFrames = 0;
    while (window.isOpen()) {
        while (const std::optional ev = window.pollEvent()) {
            if (ev->is<sf::Event::Closed>()) window.close();
            if (const auto *r = ev->getIf<sf::Event::Resized>())
                (void)r;
            if (ev->is<sf::Event::FocusLost>()) down = {};
            if (const auto *k = ev->getIf<sf::Event::KeyReleased>())
                if (k->code != K::Unknown) down[static_cast<std::size_t>(k->code)] = false;
            if (const auto *k = ev->getIf<sf::Event::KeyPressed>()) {
                if (k->code != K::Unknown) down[static_cast<std::size_t>(k->code)] = true;
                switch (k->code) {
                    case K::Escape: window.close(); break;
                    case K::E: ctl.shift = +1; break;
                    case K::Q: ctl.shift = -1; break;
                    case K::M: ctl.automatic = !ctl.automatic; break;
                    case K::X: ctl.sport = !ctl.sport; break;
                    case K::T: ctl.tc = !ctl.tc; break;
                    case K::B: ctl.abs = !ctl.abs; break;
                    case K::P: paused = !paused; break;
                    case K::I:
                        ignitionOn = !ignitionOn;
                        car->pt->setIgnition(ignitionOn);
                        break;
                    case K::V: rotateView = !rotateView; break;
                    case K::G:
                        assistOn = !assistOn;
                        assist.road = steerWheel / P.steering.ratio;   // take over from where the wheel is
                        break;
                    case K::F1: help = !help; break;
                    case K::H:
                        muted = !muted;
                        car->pt->setSoundMuted(muted);
                        break;
                    case K::Equal: case K::Add: zoom = std::min(40.f, zoom * 1.25f); break;
                    case K::Hyphen: case K::Subtract: zoom = std::max(1.f, zoom / 1.25f); break;
                    case K::R:
                        car->reset(!startOff);
                        ignitionOn = !startOff;
                        skids.clear();
                        gg.clear();
                        throttle = brake = steerWheel = 0;
                        assist.reset();
                        marking = {};
                        break;
                    default: break;
                }
            }
        }
        double frame = std::min(clock.restart().asSeconds(), 0.1f);
        if (scripted) frame = 1.0 / 60.0;   // a fixed frame, so the picture does not depend on the machine

        // keyboard to pedals and steering wheel, ramped as a foot and hands would move them
        auto held = [&](K a, K b) { return down[static_cast<std::size_t>(a)] || down[static_cast<std::size_t>(b)]; };
        bool gas = held(K::Up, K::W), stop = held(K::Down, K::S);
        bool left = held(K::Left, K::A), right = held(K::Right, K::D);
        if (scripted) {   // full throttle, then a part-throttle left turn
            gas = car->time < scriptSeconds * 0.6;
            left = !gas;
            help = false;
        }
        throttle = clampd(throttle + (gas ? 6.0 : -10.0) * frame, 0.0, 1.0);
        if (scripted && left) throttle = 0.3;
        brake = clampd(brake + (stop ? 5.0 : -10.0) * frame, 0.0, 1.0);
        double v = std::fabs(car->vLong());
        // keyboard steering aims at the road-wheel angle of a ~1 g steady turn at this speed (geometry,
        // understeer and a small margin), so a held key is a firm turn rather than full lock at 200 km/h
        double aim = std::min(lock, (P.wheelbase * 1.0 * G / std::max(sq(v), 1e-3) + 2.0 * DEG) * P.steering.ratio);
        double want = left ? aim : right ? -aim : 0.0;
        double rate = (want == 0.0 ? 9.0 : 6.0) * frame;   // rad/s of steering wheel
        steerKey = left ? 1 : right ? -1 : 0;
        if (!assistOn) steerWheel += clampd(want - steerWheel, -rate, rate);
        ctl.throttle = throttle;
        ctl.brake = brake;
        ctl.steer = steerWheel;
        ctl.handbrake = held(K::Space, K::Space) ? 1.0 : 0.0;
        ctl.clutchPedal = held(K::C, K::C);
        const bool cranking = held(K::Enter, K::Enter) && car->pt->hasStarter();
        car->pt->crank(cranking);

        // physics in real time; if the computer cannot keep up, time slows down instead of piling up
        if (!paused) {
            simLag += frame;
            int steps = 0;
            const int maxSteps = static_cast<int>(0.05 / car->dt);
            while (simLag >= car->dt && steps < maxSteps) {
                // the assist steers every chassis step, so it can catch a slide as it starts
                if (assistOn) ctl.steer = steerWheel = assist.update(*car, steerKey, car->dt);
                car->step(ctl);
                ctl.shift = 0;
                simLag -= car->dt;
                steps++;
                // skid marks: a mark under each tyre that slides
                for (int i = 0; i < 4; i++) {
                    const cornerState &k = car->c[i];
                    double sl = std::fabs(k.slipRatio()), al = std::fabs(k.slipAngle());
                    bool slide = k.Fz > 300 && std::fabs(k.Vx) > 1.0 && (sl > 0.2 || al > 9 * DEG || k.locked);
                    if (slide && marking[i] && len(k.contact - lastContact[i]) > 0.15) {
                        float a = static_cast<float>(std::min(1.0, 0.35 + std::max(sl, al / (15 * DEG)) * 0.6));
                        skids.push_back({px(lastContact[i]), px(k.contact), a});
                        if (skids.size() > 30000) skids.pop_front();
                        lastContact[i] = k.contact;
                    } else if (slide && !marking[i]) {
                        lastContact[i] = k.contact;
                    }
                    marking[i] = slide;
                }
            }
            if (steps == maxSteps) { simLag = 0.0; slowFrames++; }
            vec3 ab = car->accelBody();
            gg.push_back({static_cast<float>(-ab.y / G), static_cast<float>(-ab.x / G)});
            if (gg.size() > 240) gg.pop_front();
        }

        // ---- draw: world ----
        window.clear(sf::Color(52, 54, 58));
        sf::Vector2u ws = window.getSize();
        double roll, pitch, yaw;
        car->attitude(roll, pitch, yaw);
        sf::View view;
        view.setSize({ws.x / zoom, ws.y / zoom});
        // look a little ahead of the car, more at speed
        vec3 ahead = car->pos + car->forward() * std::min(25.0, v * 0.35);
        view.setCenter(px(rotateView ? car->pos + car->forward() * (ws.y / zoom * 0.25) : ahead));
        if (rotateView) view.setRotation(sf::degrees(static_cast<float>(-yaw / DEG + 90.0)));
        window.setView(view);

        // grid every 10 m (only around the view)
        {
            sf::VertexArray grid(sf::PrimitiveType::Lines);
            float span = std::max(ws.x, ws.y) / zoom * 1.5f;
            float cx = static_cast<float>(car->pos.x), cy = static_cast<float>(-car->pos.y);
            sf::Color gc(62, 64, 68);
            for (float gx = std::floor((cx - span) / 10) * 10; gx < cx + span; gx += 10) {
                grid.append(sf::Vertex{{gx, cy - span}, gc});
                grid.append(sf::Vertex{{gx, cy + span}, gc});
            }
            for (float gy = std::floor((cy - span) / 10) * 10; gy < cy + span; gy += 10) {
                grid.append(sf::Vertex{{cx - span, gy}, gc});
                grid.append(sf::Vertex{{cx + span, gy}, gc});
            }
            window.draw(grid);
        }
        window.draw(asphaltTrack);
        window.draw(edgeL);
        window.draw(edgeR);
        window.draw(padLine);
        // start line
        {
            sf::RectangleShape sl({1.0f, 14.f});
            sl.setOrigin({0.5f, 7.f});
            sl.setPosition(px(line.front()));
            sl.setFillColor(sf::Color(235, 235, 235));
            window.draw(sl);
        }
        // skid marks
        {
            sf::VertexArray sk(sf::PrimitiveType::Triangles);
            for (const skidMark &m : skids) {
                sf::Vector2f d = m.b - m.a;
                float l = std::sqrt(d.x * d.x + d.y * d.y);
                if (l < 1e-4f) continue;
                sf::Vector2f n{-d.y / l * 0.12f, d.x / l * 0.12f};
                sf::Color c(20, 20, 22, static_cast<std::uint8_t>(m.alpha * 200));
                sf::Vertex q[6] = {{m.a + n, c}, {m.a - n, c}, {m.b + n, c}, {m.a - n, c}, {m.b - n, c}, {m.b + n, c}};
                for (auto &x : q) sk.append(x);
            }
            window.draw(sk);
        }
        // the car: body, then wheels coloured by how hard each tyre works
        {
            float yawDeg = static_cast<float>(-yaw / DEG);
            double rearOverhang = P.length - P.wheelbase - P.frontOverhang;
            double a = (1.0 - P.frontWeight) * P.wheelbase;   // CG to front axle
            sf::RectangleShape body({static_cast<float>(P.length), static_cast<float>(P.width)});
            body.setOrigin({static_cast<float>(rearOverhang + P.wheelbase - a), static_cast<float>(P.width / 2)});
            body.setPosition(px(car->pos));
            body.setRotation(sf::degrees(yawDeg));
            body.setFillColor(sf::Color(200, 30, 35));
            body.setOutlineColor(sf::Color(20, 20, 20));
            body.setOutlineThickness(0.04f);
            // a wheel, coloured by how hard its tyre works; front wheels sit on top of the body with an
            // arrow along the way they point, so the steer angle reads at a glance
            auto drawWheel = [&](int i) {
                const cornerState &k = car->c[i];
                const axleParams &A = car->axle(i);
                sf::RectangleShape wh({static_cast<float>(2 * A.tire.R0), i < 2 ? 0.265f : 0.305f});
                wh.setOrigin({static_cast<float>(A.tire.R0), i < 2 ? 0.1325f : 0.1525f});
                wh.setPosition(px(k.contact));
                wh.setRotation(sf::degrees(static_cast<float>(-(yaw + k.steer) / DEG)));
                double use = k.tire.grip;   // 0..1 share of the tyre's grip in use
                sf::Color c = k.locked ? sf::Color(255, 60, 60)
                                       : sf::Color(static_cast<std::uint8_t>(30 + 220 * clampd(use, 0, 1)),
                                                   static_cast<std::uint8_t>(30 + 120 * clampd(1 - use, 0, 1)), 30);
                wh.setFillColor(c);
                if (i < 2) {
                    wh.setOutlineColor(sf::Color(235, 235, 235));
                    wh.setOutlineThickness(0.03f);
                }
                window.draw(wh);
                if (i < 2) {
                    // arrow from the wheel centre along the wheel's heading
                    double h = yaw + k.steer;
                    vec3 f{std::cos(h), std::sin(h), 0}, l{-std::sin(h), std::cos(h), 0};
                    // at least ~40 px long whatever the zoom
                    double ppm = std::max(static_cast<double>(zoom), 1e-3);   // pixels per metre
                    double len = std::max(1.6, 40.0 / ppm), hw = std::max(0.03, 1.2 / ppm), head = std::max(0.12, 6.0 / ppm);
                    vec3 tip = k.contact + f * len, base = tip - f * (2.5 * head);
                    sf::Color ac(240, 220, 60);
                    sf::VertexArray ar(sf::PrimitiveType::Triangles);
                    vec3 q[9] = {k.contact + l * hw, k.contact - l * hw, base + l * hw,
                                 k.contact - l * hw, base - l * hw, base + l * hw,
                                 tip, base + l * head, base - l * head};
                    for (const vec3 &v : q) ar.append(sf::Vertex{px(v), ac});
                    window.draw(ar);
                }
            };
            drawWheel(RL);
            drawWheel(RR);
            window.draw(body);
            // windscreen and wing, so the direction reads at a glance
            sf::RectangleShape glass({0.55f, static_cast<float>(P.width * 0.8)});
            glass.setOrigin({-static_cast<float>(a - P.wheelbase * 0.18), static_cast<float>(P.width * 0.4)});
            glass.setPosition(px(car->pos));
            glass.setRotation(sf::degrees(yawDeg));
            glass.setFillColor(sf::Color(40, 50, 70));
            window.draw(glass);
            sf::RectangleShape wing({car->wingUp ? 0.35f : 0.12f, static_cast<float>(P.width * 0.75)});
            wing.setOrigin({static_cast<float>(P.wheelbase - a + rearOverhang * 0.75), static_cast<float>(P.width * 0.375)});
            wing.setPosition(px(car->pos));
            wing.setRotation(sf::degrees(yawDeg));
            wing.setFillColor(car->wingUp ? sf::Color(25, 25, 25) : sf::Color(140, 20, 25));
            window.draw(wing);
            drawWheel(FL);
            drawWheel(FR);
        }

        // ---- draw: readouts ----
        window.setView(window.getDefaultView());
        window.setView(sf::View(sf::FloatRect({0.f, 0.f}, {static_cast<float>(ws.x), static_cast<float>(ws.y)})));
        float W = static_cast<float>(ws.x), H = static_cast<float>(ws.y);
        // rev bar
        {
            double rpm = car->pt->rpm(), red = car->pt->redline();
            float bw = std::min(560.f, W - 40.f), x0 = (W - bw) / 2, y0 = H - 46;
            sf::RectangleShape bg({bw, 14.f});
            bg.setPosition({x0, y0});
            bg.setFillColor(sf::Color(25, 25, 28, 220));
            window.draw(bg);
            float f = static_cast<float>(clampd(rpm / (red * 1.02), 0, 1));
            sf::RectangleShape fg({bw * f, 14.f});
            fg.setPosition({x0, y0});
            fg.setFillColor(rpm > red - 600 ? sf::Color(230, 50, 40) : rpm > red - 2000 ? sf::Color(240, 190, 40) : sf::Color(80, 200, 120));
            window.draw(fg);
            // pedals
            auto pedal = [&](float x, double val, sf::Color c) {
                sf::RectangleShape p({10.f, 60.f});
                p.setPosition({x, H - 110});
                p.setFillColor(sf::Color(25, 25, 28, 220));
                window.draw(p);
                sf::RectangleShape q({10.f, static_cast<float>(60 * val)});
                q.setPosition({x, H - 50 - static_cast<float>(60 * val)});
                q.setFillColor(c);
                window.draw(q);
            };
            pedal(x0 - 28, car->ctl.brake, sf::Color(230, 60, 50));
            pedal(x0 - 14, car->ctl.throttle * (car->tcActive ? car->tcTrim : 1.0), sf::Color(80, 200, 120));
        }
        // g-g diagram
        {
            float R = 70, cx = W - R - 24, cy = H - R - 30;
            sf::CircleShape ring1(R);
            ring1.setOrigin({R, R});
            ring1.setPosition({cx, cy});
            ring1.setFillColor(sf::Color(25, 25, 28, 200));
            ring1.setOutlineColor(sf::Color(120, 120, 120));
            ring1.setOutlineThickness(1);
            window.draw(ring1);
            sf::CircleShape half(R / 2);
            half.setOrigin({R / 2, R / 2});
            half.setPosition({cx, cy});
            half.setFillColor(sf::Color::Transparent);
            half.setOutlineColor(sf::Color(80, 80, 80));
            half.setOutlineThickness(1);
            window.draw(half);
            sf::VertexArray tr(sf::PrimitiveType::LineStrip);
            for (std::size_t i = 0; i < gg.size(); i++) {
                auto c = sf::Color(240, 190, 40, static_cast<std::uint8_t>(40 + 200 * i / std::max<std::size_t>(1, gg.size())));
                tr.append(sf::Vertex{{cx + gg[i].x * R / 1.5f, cy + gg[i].y * R / 1.5f}, c});
            }
            window.draw(tr);
        }
        if (haveFont) {
            auto text = [&](const std::string &s, float x, float y, unsigned size, sf::Color c = sf::Color(230, 230, 230)) {
                sf::Text t(font, s, size);
                t.setPosition({x, y});
                t.setFillColor(c);
                t.setOutlineColor(sf::Color(0, 0, 0, 160));
                t.setOutlineThickness(1.f);
                window.draw(t);
            };
            int g = car->pt->gear();
            std::string gear = g < 0 ? "R" : g == 0 ? "N" : std::to_string(g);
            float bw = std::min(560.f, W - 40.f), x0 = (W - bw) / 2;
            text(fmt("%3.0f", v / KMH), x0, H - 112, 44);
            text("km/h", x0 + 86, H - 92, 16);
            text(gear, x0 + 170, H - 112, 44, sf::Color(240, 190, 40));
            text(std::string(ctl.automatic ? (ctl.sport ? "auto sport" : "auto") : (ctl.sport && car->pt->hasDct() ? "manual DCT" : "manual")),
                 x0 + 205, H - 92, 16);
            text(fmt("%5.0f rpm", car->pt->rpm()), x0 + bw - 120, H - 92, 16);
            vec3 ab = car->accelBody();
            text(fmt("long %+5.2f g", ab.x / G) + fmt("   lat %+5.2f g", ab.y / G), W - 290, H - 190, 14);
            std::string aids = std::string(ctl.tc ? (car->tcActive ? "[TC]" : " TC ") : " tc off ") + "  " +
                               (ctl.abs ? (car->absActive ? "[ABS]" : " ABS ") : " abs off ");
            text(aids, x0 + 300, H - 112, 16, car->tcActive || car->absActive ? sf::Color(240, 190, 40) : sf::Color(160, 160, 160));
            std::string msg = car->pt->message();
            if (!msg.empty()) text(msg, x0, H - 140, 18, sf::Color(240, 190, 40));
            text(P.name + "  |  " + car->pt->name() + (sound ? (muted ? "  |  sound muted (H)" : "  |  sound on (H)") : scripted ? "" : "  |  no sound with this engine"),
                 12, 10, 14);
            std::string tyres = "slip angle F " + fmt("%4.1f", 0.5 * (car->c[FL].slipAngle() + car->c[FR].slipAngle()) / DEG) +
                                "  R " + fmt("%4.1f", 0.5 * (car->c[RL].slipAngle() + car->c[RR].slipAngle()) / DEG) + " deg" +
                                "   front wheels " + fmt("%+5.1f", car->roadAngle / DEG) + " deg";
            if (assistOn)
                tyres += "   |   steer assist (G): target slip " + fmt("%4.1f", assist.alphaTarget / DEG) + " deg";
            else
                tyres += "   |   steer assist off (G)";
            text(tyres, 12, 30, 14, sf::Color(170, 170, 170));
            if (car->pt->hasStarter()) {
                std::string eng = cranking ? "STARTER" : !ignitionOn ? "IGNITION OFF" : car->pt->running() ? "" : "ENGINE OFF";
                if (!car->pt->running() && !cranking)
                    eng += ignitionOn ? "   hold Enter to start" : "   I: ignition on, then hold Enter to start";
                if (!eng.empty()) text(eng, x0, H - 164, 18, sf::Color(240, 120, 60));
            }
            if (paused) text("PAUSED (P)", W / 2 - 60, 60, 22, sf::Color(240, 190, 40));
            if (slowFrames > 30) text("the computer is slower than real time: time is running slow", 12, 50, 14, sf::Color(230, 80, 60));
            if (help)
                text("I ignition   Enter (hold) starter   Up/W throttle   Down/S brake   Left/Right steer   Space handbrake   E/Q shift\n"
                     "M auto/manual   C clutch   G steer assist   "
                     "X sport/DCT   T traction control   B ABS   R reset   P pause   V rotate view   +/- zoom   H sound   F1 hide help   Esc quit",
                     12, H - 200 > 80 ? 52.f : 30.f, 13, sf::Color(200, 200, 200));
        }
        if (scripted && car->time >= scriptSeconds) {
            sf::Texture tex(sf::Vector2u{ws.x, ws.y});
            tex.update(window);
            bool ok = tex.copyToImage().saveToFile(screenshot);
            std::printf("%s %s at %.1f s, %.0f km/h\n", ok ? "saved" : "could not save", screenshot.c_str(), car->time, v / KMH);
            return ok ? 0 : 1;
        }
        window.display();
    }
    return 0;
}

}  // namespace cs
