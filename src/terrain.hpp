// what the tyres stand on when it is not flat ground: a height, a normal, a grip and a rolling drag
// anywhere on the map, and how far the barrier is. The drive window's circuit (app/track_world.hpp,
// from ../tracks) is one; with none set the chassis runs on flat ground at z = 0 (the tests).
#pragma once
#include "math.hpp"

namespace cs {

struct terrainHit {
    double z = 0.0;                 // m, the surface's height here
    vec3 n{0, 0, 1};                // its normal
    double grip = 1.0;              // times the tyre's dry-asphalt friction
    double drag = 0.0;              // extra rolling resistance, share of the load (gravel, grass)
    double wall = 1e9;              // m left to the barrier (< 0: through it)
    vec3 wallN{0, 0, 0};            // the barrier's face, pointing back to the track
    const char *what = "asphalt";
};

struct terrain {
    virtual ~terrain() = default;
    // hint: the caller's own memo of where it last was, for a fast search (start it at -1)
    virtual terrainHit at(double x, double y, int &hint) const = 0;
};

}  // namespace cs
