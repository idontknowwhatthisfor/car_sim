// Interactive mode: drive the car in a 3D window, with engine_simulator's engine sound.
//
// The car drives on the circuit from ../tracks (app/track_world.hpp): hills, banked corners, kerbs,
// run-off, gravel and grass with their own grip, and solid barriers. With track "flat" it is the old
// proving ground instead: flat dry asphalt everywhere (the grass included), the circuit and the skidpad
// circle only painted lines. The chassis runs at its normal 1 ms step in real time (the
// engine inside it at 25 us), so what you feel is exactly what the headless tests measure, and what you
// see is its state: the body's heave, pitch and roll, each wheel's travel, steer, camber and spin.
//
// Keys (shown in the window with F1):
//   Up / W        throttle            Down / S     brake          Left/Right, A/D  steer
//   Space         handbrake           E / Q        shift up/down  M    automatic / manual
//   C             clutch (manual)     X            sport (auto) / DCT (manual)   T  traction control   B  ABS
//   R             back to the start   P            pause          V    next camera (app/camera.hpp)
//   I             ignition on/off     Enter (hold) starter: the car starts with the engine off
//   G             steering assist on/off (on: a held key uses 95 % of the front grip)
//   + / -, wheel  zoom                mouse drag   look round the car
//   H             sound on/off        F1           help           Esc quit
//
// A PS5 controller (app/gamepad.hpp) works beside the keys: left stick steer, R2 throttle, L2 brake, right
// stick look round, and buttons that each stand for a key (PAD_KEYS below).
#pragma once
#include "../src/cars.hpp"
#include "../src/steer_assist.hpp"
#include "camera.hpp"
#include "car_model.hpp"
#include "gamepad.hpp"
#include "scene.hpp"
#include "track_world.hpp"
#include <SFML/Graphics.hpp>
#include <SFML/Window.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace cs {

namespace drive_detail {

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

// what a sliding tyre leaves: a mark on the ground and, when it scrubs hard enough, smoke
struct tyreTrail {
    bool marking = false;
    vec3 last, left, right;   // where the mark has got to, and its edges there
    float dark = 0.f;
    double heat = 0.0;        // J of scrubbing not yet turned into smoke
};

// the controller's buttons and the keys they stand for
struct padKey {
    gamepad::button button;
    sf::Keyboard::Key key;
};
inline constexpr padKey PAD_KEYS[] = {
    {gamepad::TRIANGLE, sf::Keyboard::Key::E},      // shift up
    {gamepad::R3, sf::Keyboard::Key::Q},            // shift down
    {gamepad::CROSS, sf::Keyboard::Key::Space},     // handbrake
    {gamepad::CIRCLE, sf::Keyboard::Key::C},        // clutch
    {gamepad::SQUARE, sf::Keyboard::Key::Enter},    // starter (and it turns the ignition on)
    {gamepad::R1, sf::Keyboard::Key::V},            // next camera
    {gamepad::LEFT, sf::Keyboard::Key::M},          // automatic / manual
    {gamepad::RIGHT, sf::Keyboard::Key::X},         // sport / DCT
    {gamepad::UP, sf::Keyboard::Key::T},            // traction control
    {gamepad::DOWN, sf::Keyboard::Key::B},          // ABS
    {gamepad::OPTIONS, sf::Keyboard::Key::P},       // pause
    {gamepad::CREATE, sf::Keyboard::Key::R},        // back to the start
};

}  // namespace drive_detail

// assistShare: share of the front grip a held steering key uses, 0 starts with the assist off; grip: road mu
// screenshot: drive itself for `scriptSeconds` (full throttle, then a turn), save the window there and quit
inline int driveApp(const std::string &carId, engineKind kind, const std::string &screenshot = {}, const std::string &camera = {},
                    double assistShare = 0.95, double grip = 1.0, const std::string &trackName = "circuit", double scriptSeconds = 6.0) {
    using namespace drive_detail;
    using K = sf::Keyboard::Key;
    std::unique_ptr<vehicle> car = makeCar(carId, kind);
    const vehicleParams &P = car->P;
    car->env.mu = grip;
    // the circuit: the car on its grid, the barriers solid (track "flat": the proving ground)
    std::unique_ptr<trackTerrain> circuit;
    if (trackName == "circuit") {
        circuit = std::make_unique<trackTerrain>();
        circuit->placeOnGrid(*car);
    } else if (trackName != "flat") {
        std::fprintf(stderr, "no track '%s': circuit (../tracks) or flat\n", trackName.c_str());
        return 2;
    }

    gfx::cameraRig rig;
    if (circuit) rig.groundAt = [&](double x, double y) { return circuit->height(x, y); };
    if (!camera.empty() && !rig.choose(camera)) {
        std::fprintf(stderr, "no camera '%s':", camera.c_str());
        for (int m = 0; m < gfx::cameraRig::MODES; m++) std::fprintf(stderr, " %s", gfx::cameraRig::nameOf(m));
        std::fprintf(stderr, "\n");
        return 2;
    }

    sf::ContextSettings gl;
    gl.depthBits = 24;
    gl.antiAliasingLevel = 4;
    gl.majorVersion = 2;
    gl.minorVersion = 1;
    sf::RenderWindow window(sf::VideoMode({1280u, 800u}), "car_simulator: " + P.name, sf::Style::Default, sf::State::Windowed, gl);
    if (!window.setActive(true)) throw std::runtime_error("no OpenGL context for the window");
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

    // the world and the car in it
    gfx::renderer ren;
    ren.init();
    gfx::scene world;
    gfx::trackWorld trackMesh;
    if (circuit) trackMesh.build(ren, circuit->t);
    else world.build(ren);
    gfx::carModel model;
    model.build(*car);
    rig.bonnetEye = model.bonnetEye();

    gfx::markRing marks;
    std::array<tyreTrail, 4> trails{};
    std::deque<gfx::smokePuff> puffs;
    std::minstd_rand dice;   // for the smoke's looks only

    // controls as the keyboard builds them up, and the controller beside it
    controls ctl;
    double throttle = 0, brake = 0, steerWheel = 0;
    gamepad pad;
    steerAssist assist;          // steering that works the front tyres at a share of their grip
    bool assistOn = assistShare > 0.0;
    if (assistOn) assist.share = assistShare;   // otherwise G turns it on at its default
    double steerIn = 0;          // +1 left key, -1 right key, or the stick between them
    bool paused = false, help = true;
    const double lock = P.steering.maxRoad() * P.steering.ratio;   // steering wheel rad at full lock

    // g-g trail
    std::deque<sf::Vector2f> gg;

    // keys held down, tracked from the window's press/release events: sf::Keyboard::isKeyPressed reads
    // the keyboard globally, which macOS only allows with Input Monitoring permission (without it every
    // key reads as up), while window events need no permission
    std::array<bool, sf::Keyboard::KeyCount> down{};
    std::optional<sf::Vector2i> dragFrom;   // the mouse, while its left button is held

    sf::Clock clock;
    double simLag = 0.0;
    int slowFrames = 0;
    // quitting leaves the loop with the window still open: what is on the GPU has to go before its context
    bool quit = false;
    // what a key does as it goes down, or the controller's button that stands for it
    auto press = [&](K key) {
        switch (key) {
            case K::Escape: quit = true; break;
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
            case K::V: rig.next(); break;
            case K::G:
                assistOn = !assistOn;
                assist.road = steerWheel / P.steering.ratio;   // take over from where the wheel is
                break;
            case K::F1: help = !help; break;
            case K::H:
                muted = !muted;
                car->pt->setSoundMuted(muted);
                break;
            case K::Equal: case K::Add: rig.zoom(1); break;
            case K::Hyphen: case K::Subtract: rig.zoom(-1); break;
            case K::R:
                car->reset(!startOff);
                ignitionOn = !startOff;
                marks.clear();
                puffs.clear();
                trails = {};
                gg.clear();
                model.reset();
                rig.snap();
                throttle = brake = steerWheel = 0;
                assist.reset();
                break;
            default: break;
        }
    };
    while (!quit) {
        while (const std::optional ev = window.pollEvent()) {
            if (ev->is<sf::Event::Closed>()) quit = true;
            if (const auto *m = ev->getIf<sf::Event::MouseButtonPressed>())
                if (m->button == sf::Mouse::Button::Left) dragFrom = m->position;
            if (const auto *m = ev->getIf<sf::Event::MouseButtonReleased>())
                if (m->button == sf::Mouse::Button::Left) dragFrom.reset();
            if (const auto *m = ev->getIf<sf::Event::MouseMoved>())
                if (dragFrom) {
                    rig.drag(static_cast<float>(m->position.x - dragFrom->x), static_cast<float>(m->position.y - dragFrom->y));
                    dragFrom = m->position;
                }
            if (const auto *m = ev->getIf<sf::Event::MouseWheelScrolled>()) rig.zoom(0.5 * m->delta);
            if (ev->is<sf::Event::FocusLost>()) {
                down = {};
                dragFrom.reset();
            }
            if (const auto *k = ev->getIf<sf::Event::KeyReleased>())
                if (k->code != K::Unknown) down[static_cast<std::size_t>(k->code)] = false;
            if (const auto *k = ev->getIf<sf::Event::KeyPressed>()) {
                if (k->code != K::Unknown) down[static_cast<std::size_t>(k->code)] = true;
                press(k->code);
            }
        }
        if (quit) break;
        if (!scripted) pad.update(window.hasFocus());
        for (const padKey &p : PAD_KEYS)
            if (pad.pressed[p.button]) press(p.key);
        if (pad.pressed[gamepad::SQUARE] && !ignitionOn) press(K::I);   // one button starts the car
        double frame = std::min(clock.restart().asSeconds(), 0.1f);
        if (scripted) frame = 1.0 / 60.0;   // a fixed frame, so the picture does not depend on the machine

        // keyboard to pedals and steering wheel, ramped as a foot and hands would move them
        auto held = [&](K a, K b) {
            for (const padKey &p : PAD_KEYS)
                if (pad.down[p.button] && (p.key == a || p.key == b)) return true;
            return down[static_cast<std::size_t>(a)] || down[static_cast<std::size_t>(b)];
        };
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
        // without the assist, steering aims at the road-wheel angle of a ~1 g steady turn at this speed (geometry,
        // understeer and a small margin), so a held key (or the stick at its end) is a firm turn rather than full lock at 200 km/h
        double aim = std::min(lock, (P.wheelbase * 1.0 * G / std::max(sq(v), 1e-3) + 2.0 * DEG) * P.steering.ratio);
        steerIn = left ? 1.0 : right ? -1.0 : pad.steer;
        double want = steerIn * aim;
        double rate = (want == 0.0 ? 9.0 : 6.0) * frame;   // rad/s of steering wheel
        if (!assistOn) steerWheel += clampd(want - steerWheel, -rate, rate);
        ctl.throttle = std::max(throttle, pad.throttle);   // the triggers are pedals already: no ramp
        ctl.brake = std::max(brake, pad.brake);
        ctl.steer = steerWheel;
        ctl.handbrake = held(K::Space, K::Space) ? 1.0 : 0.0;
        ctl.clutchPedal = held(K::C, K::C);
        const bool cranking = held(K::Enter, K::Enter) && car->pt->hasStarter();
        car->pt->crank(cranking);
        if (pad.lookX != 0.0 || pad.lookY != 0.0)   // as a mouse drag of up to 340 pixels a second
            rig.drag(static_cast<float>(pad.lookX * 340.0 * frame), static_cast<float>(pad.lookY * 340.0 * frame));

        // physics in real time; if the computer cannot keep up, time slows down instead of piling up
        double simulated = 0.0;   // s of it in this frame
        if (!paused) {
            simLag += frame;
            int steps = 0;
            const int maxSteps = static_cast<int>(0.05 / car->dt);
            while (simLag >= car->dt && steps < maxSteps) {
                // the assist steers every chassis step, so it can catch a slide as it starts
                if (assistOn) ctl.steer = steerWheel = assist.update(*car, steerIn, car->dt);
                car->step(ctl);
                ctl.shift = 0;
                simLag -= car->dt;
                steps++;
                for (int i = 0; i < 4; i++) {
                    const cornerState &k = car->c[i];
                    tyreTrail &t = trails[i];
                    double sl = std::fabs(k.slipRatio()), al = std::fabs(k.slipAngle());
                    bool slide = k.Fz > 300 && std::fabs(k.Vx) > 1.0 && (sl > 0.2 || al > 9 * DEG || k.locked);
                    // the power the sliding tyre turns into heat
                    double scrub = slide ? std::fabs(k.Fx * (k.omega * k.Re - k.Vx)) + std::fabs(k.Fy * k.Vy) : 0.0;
                    t.heat = scrub > 12e3 ? t.heat + scrub * car->dt : 0.0;
                    if (!slide) { t.marking = false; continue; }
                    // the mark is as wide as the tread across the way the tyre moves, so a ribbon whose
                    // pieces share their edges
                    auto edges = [&](const vec3 &way) {
                        vec3 across{-way.y, way.x, 0};
                        double along = std::fabs(dot(way, k.heading)), half = 0.5 * (model.tyreWidth(i) * 0.9 * along + 0.18 * (1.0 - along));
                        t.left = k.contact + across * half;
                        t.right = k.contact - across * half;
                        t.last = k.contact;
                    };
                    vec3 move = k.contact - t.last;
                    if (!t.marking) {
                        vec3 going = k.heading * k.Vx + k.lateral * k.Vy;
                        edges(normalize(going));
                        t.dark = 0.f;
                        t.marking = true;
                    } else if (len(move) > 0.15) {
                        vec3 l0 = t.left, r0 = t.right;
                        float was = t.dark;
                        t.dark = static_cast<float>(std::min(0.80, 0.25 + std::max(sl, al / (15 * DEG)) * 0.5));
                        edges(normalize(move));
                        marks.add(l0, r0, was, t.left, t.right, t.dark);
                    }
                }
            }
            simulated = steps * car->dt;
            if (steps == maxSteps) { simLag = 0.0; slowFrames++; }
            vec3 ab = car->accelBody();
            gg.push_back({static_cast<float>(-ab.y / G), static_cast<float>(-ab.x / G)});
            if (gg.size() > 240) gg.pop_front();
        }

        // tyre smoke: a puff for every so much heat, drifting with the car's wake
        {
            auto rnd = [&](double a, double b) { return a + (b - a) * static_cast<double>(dice() % 10000) / 9999.0; };
            for (int i = 0; i < 4; i++) {
                const cornerState &k = car->c[i];
                for (tyreTrail &t = trails[i]; t.heat > 1500.0; t.heat -= 1500.0) {
                    gfx::smokePuff s;
                    s.pos = k.contact + vec3{rnd(-0.12, 0.12), rnd(-0.12, 0.12), 0.10};
                    s.vel = car->vel * rnd(0.10, 0.28) + vec3{rnd(-0.5, 0.5), rnd(-0.5, 0.5), rnd(0.3, 0.9)};
                    s.life = static_cast<float>(rnd(0.9, 2.0));
                    s.size = static_cast<float>(rnd(0.18, 0.32));
                    s.alpha = static_cast<float>(rnd(0.10, 0.22));
                    s.turn = static_cast<float>(rnd(0.0, 6.28));
                    puffs.push_back(s);
                }
            }
            while (puffs.size() > 500) puffs.pop_front();
            for (gfx::smokePuff &s : puffs) {
                s.age += static_cast<float>(simulated);
                s.pos += s.vel * simulated;
                s.vel *= std::exp(-1.6 * simulated);
                s.size += static_cast<float>(simulated) * 0.95f;
            }
            std::erase_if(puffs, [](const gfx::smokePuff &s) { return s.age >= s.life; });
        }

        // ---- draw: world ----
        sf::Vector2u ws = window.getSize();
        if (!ws.x || !ws.y) continue;
        (void)window.setActive(true);
        model.update(*car, simulated);
        gfx::viewpoint eye = rig.update(*car, paused ? 0.0 : frame, static_cast<float>(ws.x) / static_cast<float>(ws.y));
        const bool braking = car->ctl.brake > 0.02;
        ren.lamps = {braking ? 12.f : 0.f, ignitionOn ? 2.5f : 0.f, ignitionOn ? 1.2f : 0.f, 0.f};
        ren.setView(eye, static_cast<int>(ws.x), static_cast<int>(ws.y));
        ren.beginShadows(car->pos);
        if (circuit) trackMesh.shadow(ren, car->pos);
        else world.shadow(ren);
        model.shadow(ren, *car);
        ren.endShadows();
        double roll, pitch, yaw;
        car->attitude(roll, pitch, yaw);
        float lifted = static_cast<float>(std::max(0.0, car->pos.z - car->groundZ - car->hs) / 0.6);
        ren.begin(car->pos, yaw, static_cast<float>(P.length * 0.5), static_cast<float>(P.width * 0.5), std::max(0.f, 1.f - lifted), car->time);
        if (circuit) trackMesh.drawGround(ren);
        else world.drawGround(ren);
        ren.marks(marks);
        if (circuit) trackMesh.draw(ren);
        else world.draw(ren);
        model.draw(ren, *car, paused ? 0.0 : frame);
        ren.smoke(puffs);
        ren.end();
        window.resetGLStates();

        // ---- draw: readouts ----
        window.setView(window.getDefaultView());
        window.setView(sf::View(sf::FloatRect({0.f, 0.f}, {static_cast<float>(ws.x), static_cast<float>(ws.y)})));
        float W = static_cast<float>(ws.x), H = static_cast<float>(ws.y);
        const float bw = std::min(560.f, std::max(300.f, W - 400.f)), x0 = (W - bw) / 2;   // the middle cluster: speed, gear, revs
        // dark glass behind the readouts, so they read over bright ground and sky
        auto panel = [&](float x, float y, float w, float h) {
            sf::RectangleShape p({w, h});
            p.setPosition({x, y});
            p.setFillColor(sf::Color(12, 14, 18, 150));
            window.draw(p);
        };
        panel(x0 - 40, H - 122, bw + 56, 102);
        panel(W - 176, H - 218, 164, 210);
        // the tyres from above: turned as the road wheels are, green to red by how much of its grip each
        // one uses (bright red: locked), with a bar for the load it carries (the tick: its share at rest)
        {
            const float px = 12, py = H - 218, pw = 132, ph = 210, scale = 30.f;   // pixels per metre
            panel(px, py, pw, ph);
            const float cx = px + pw / 2, cy = py + ph / 2, middle = static_cast<float>(0.5 * (car->mount[FL].x + car->mount[RL].x));
            for (int i = 0; i < 4; i++) {
                const cornerState &k = car->c[i];
                const float x = cx - static_cast<float>(car->mount[i].y) * scale * 1.25f, y = cy - (static_cast<float>(car->mount[i].x) - middle) * scale * 1.35f;
                const float w = model.tyreWidth(i) * scale * 1.7f, l = static_cast<float>(2 * car->axle(i).tire.R0) * scale * 1.7f;
                sf::RectangleShape t({w, l});
                t.setOrigin({w / 2, l / 2});
                t.setPosition({x, y});
                t.setRotation(sf::degrees(static_cast<float>(-k.steer / DEG)));
                const double use = clampd(k.tire.grip, 0, 1);
                t.setFillColor(k.locked && v > 0.5 ? sf::Color(255, 70, 60)
                                                   : sf::Color(static_cast<std::uint8_t>(50 + 190 * use), static_cast<std::uint8_t>(60 + 130 * (1 - use)), 55));
                window.draw(t);
                const double rest = P.mass * G * (i < 2 ? P.frontWeight : 1.0 - P.frontWeight) / 2.0;
                const float full = 44, load = static_cast<float>(clampd(k.Fz / (2.5 * rest), 0, 1)) * full;
                const float bx = x + static_cast<float>(-car->side(i)) * 23.f - 2.f;
                sf::RectangleShape bar({4.f, full});
                bar.setPosition({bx, y - full / 2});
                bar.setFillColor(sf::Color(60, 64, 70, 200));
                window.draw(bar);
                sf::RectangleShape now({4.f, load});
                now.setPosition({bx, y + full / 2 - load});
                now.setFillColor(sf::Color(200, 205, 212));
                window.draw(now);
                sf::RectangleShape tick({8.f, 1.f});
                tick.setPosition({bx - 2.f, y + full / 2 - full / 2.5f});
                tick.setFillColor(sf::Color(240, 190, 40));
                window.draw(tick);
            }
        }
        // rev bar
        {
            double rpm = car->pt->rpm(), red = car->pt->redline();
            const float y0 = H - 46;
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
            auto width = [&](const std::string &s, unsigned size) { return sf::Text(font, s, size).getLocalBounds().size.x; };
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
            text(fmt("%3.0f", v / KMH), x0, H - 112, 44);
            text("km/h", x0 + 86, H - 92, 16);
            text(gear, x0 + 170, H - 112, 44, sf::Color(240, 190, 40));
            text(std::string(ctl.automatic ? (ctl.sport ? "auto sport" : "auto") : (ctl.sport && car->pt->hasDct() ? "manual DCT" : "manual")),
                 x0 + 205, H - 92, 16);
            text(fmt("%5.0f rpm", car->pt->rpm()), x0 + bw - 120, H - 92, 16);
            vec3 ab = car->accelBody();
            text(fmt("long %+5.2f g", ab.x / G) + fmt("\nlat  %+5.2f g", ab.y / G), W - 150, H - 212, 14);
            std::string aids = std::string(ctl.tc ? (car->tcActive ? "[TC]" : " TC ") : " tc off ") + "  " +
                               (ctl.abs ? (car->absActive ? "[ABS]" : " ABS ") : " abs off ");
            text(aids, x0 + 300, H - 112, 16, car->tcActive || car->absActive ? sf::Color(240, 190, 40) : sf::Color(160, 160, 160));
            std::string msg = car->pt->message();
            if (!msg.empty()) text(msg, x0, H - 140, 18, sf::Color(240, 190, 40));
            std::string tyres = "slip angle F " + fmt("%4.1f", 0.5 * (car->c[FL].slipAngle() + car->c[FR].slipAngle()) / DEG) +
                                "  R " + fmt("%4.1f", 0.5 * (car->c[RL].slipAngle() + car->c[RR].slipAngle()) / DEG) + " deg" +
                                "   front wheels " + fmt("%+5.1f", car->roadAngle / DEG) + " deg";
            if (assistOn)
                tyres += "   |   steer assist (G): target slip " + fmt("%4.1f", assist.alphaTarget / DEG) + " deg";
            else
                tyres += "   |   steer assist off (G)";
            const std::string title = P.name + "  |  " + car->pt->name() + (sound ? (muted ? "  |  sound muted (H)" : "  |  sound on (H)") : scripted ? "" : "  |  no sound with this engine") +
                                      "  |  " + rig.name() + " camera (V)" + (pad.connected ? "  |  controller" : "");
            std::string keys = "I ignition   Enter (hold) starter   Up/W throttle   Down/S brake   Left/Right steer   Space handbrake   E/Q shift\n"
                               "M auto/manual   C clutch   G steer assist   X sport/DCT   T traction control   B ABS   R reset   P pause\n"
                               "V camera   mouse drag look round   wheel or +/- zoom   H sound   F1 hide help   Esc quit";
            float helpEnd = 102.f;
            if (pad.connected) {
                keys += "\nController: left stick steer   R2 throttle   L2 brake   Triangle/R3 shift up/down   Cross handbrake   Circle clutch   Square (hold) start\n"
                        "R1 camera   right stick look round   D-pad left auto/manual, right sport/DCT, up TC, down ABS   Options pause   Create reset";
                helpEnd += 2.f * font.getLineSpacing(13);
            }
            panel(6, 6, std::max({width(title, 14), width(tyres, 14), help ? width(keys, 13) : 0.f}) + 14, help ? helpEnd : 46.f);
            text(title, 12, 10, 14);
            text(tyres, 12, 30, 14, sf::Color(185, 185, 185));
            if (car->pt->hasStarter()) {
                std::string eng = cranking ? "STARTER" : !ignitionOn ? "IGNITION OFF" : car->pt->running() ? "" : "ENGINE OFF";
                if (!car->pt->running() && !cranking)
                    eng += pad.connected ? "   hold Square (or I, then hold Enter) to start"
                           : ignitionOn  ? "   hold Enter to start"
                                         : "   I: ignition on, then hold Enter to start";
                if (!eng.empty()) text(eng, x0, H - 164, 18, sf::Color(240, 120, 60));
            }
            if (paused) text("PAUSED (P)", W / 2 - 60, 60, 22, sf::Color(240, 190, 40));
            if (slowFrames > 30) text("the computer is slower than real time: time is running slow", 12, help ? helpEnd + 10.f : 56.f, 14, sf::Color(230, 80, 60));
            if (help) text(keys, 12, 52, 13, sf::Color(205, 205, 205));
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
