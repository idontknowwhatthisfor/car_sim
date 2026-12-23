// the PS5 controller (DualSense) for the drive window: its sticks, triggers and buttons, once a frame.
//
// It is read through macOS's GameController framework, not SFML's joysticks. Over Bluetooth macOS switches
// the controller to a report of its own format, and the values SFML polls freeze; the framework reads it the
// same by cable and by Bluetooth, and needs no Input Monitoring permission. It is an Objective-C framework,
// but the few calls needed go through the Objective-C runtime's C functions, so this stays a C++ header.
// Any other controller macOS has a full layout for works too, under the DualSense's button names. Elsewhere
// than on macOS nothing is ever connected.
#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#ifdef __APPLE__
#include <objc/message.h>
#include <objc/runtime.h>
#endif

namespace cs {

struct gamepad {
    enum button { CROSS, CIRCLE, SQUARE, TRIANGLE, R1, R3, UP, DOWN, LEFT, RIGHT, CREATE, OPTIONS, BUTTONS };

    bool connected = false;
    double steer = 0.0;                    // left stick, -1 .. 1, left + (as controls::steer)
    double throttle = 0.0, brake = 0.0;    // R2 and L2, 0 .. 1
    double lookX = 0.0, lookY = 0.0;       // right stick, -1 .. 1, right + and down + (as a mouse moves)
    std::array<bool, BUTTONS> down{};      // held now
    std::array<bool, BUTTONS> pressed{};   // went down since the last update

    // call after the window's events: handling those is also what brings the controller's in. listening
    // false (the window is not in front): everything reads as let go, whatever it was when macOS cut it off
    void update(bool listening) {
        const std::array<bool, BUTTONS> before = down;
        *this = gamepad{};
        read();
        if (!listening) {
            const bool there = connected;
            *this = gamepad{};
            connected = there;
        }
        for (std::size_t b = 0; b < BUTTONS; b++) pressed[b] = down[b] && !before[b];
    }

private:
#ifdef __APPLE__
    // [to selector: args...]
    template <class R, class... A> static R send(id to, const char *selector, A... args) {
        return reinterpret_cast<R (*)(id, SEL, A...)>(objc_msgSend)(to, sel_registerName(selector), args...);
    }
    static id classNamed(const char *name) { return reinterpret_cast<id>(objc_getClass(name)); }

    void read() {
        id pool = send<id>(send<id>(classNamed("NSAutoreleasePool"), "alloc"), "init");
        id all = send<id>(classNamed("GCController"), "controllers");
        id pad = nullptr;
        for (unsigned long i = 0, n = send<unsigned long>(all, "count"); i < n && !pad; i++)
            pad = send<id>(send<id>(all, "objectAtIndex:", i), "extendedGamepad");
        if (pad) {
            connected = true;
            // the framework has already taken out the sticks' dead zones: 0 is let go, +-1 the end of the travel
            auto value = [](id axis) { return static_cast<double>(send<float>(axis, "value")); };
            id left = send<id>(pad, "leftThumbstick"), right = send<id>(pad, "rightThumbstick");
            steer = -value(send<id>(left, "xAxis"));
            throttle = value(send<id>(pad, "rightTrigger"));
            brake = value(send<id>(pad, "leftTrigger"));
            id dpad = send<id>(pad, "dpad");
            auto held = [&](button b, id of, const char *name) { down[b] = send<BOOL>(send<id>(of, name), "isPressed"); };
            held(CROSS, pad, "buttonA");
            held(CIRCLE, pad, "buttonB");
            held(SQUARE, pad, "buttonX");
            held(TRIANGLE, pad, "buttonY");
            held(R1, pad, "rightShoulder");
            held(R3, pad, "rightThumbstickButton");
            held(UP, dpad, "up");
            held(DOWN, dpad, "down");
            held(LEFT, dpad, "left");
            held(RIGHT, dpad, "right");
            held(CREATE, pad, "buttonOptions");
            held(OPTIONS, pad, "buttonMenu");
            // pressing the right stick (R3) tips it too: it looks round only past a third of its travel, and
            // never while it is pressed
            const double x = value(send<id>(right, "xAxis")), y = -value(send<id>(right, "yAxis")), tip = std::hypot(x, y), slack = 0.35;
            if (tip > slack && !down[R3]) {
                const double k = (tip - slack) / (1.0 - slack) / tip;
                lookX = x * k;
                lookY = y * k;
            }
        }
        send<void>(pool, "drain");
    }
#else
    void read() {}
#endif
};

}  // namespace cs
