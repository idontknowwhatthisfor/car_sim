// the circuit from ../tracks (track.hpp: a 5.4 km road course through hills, shared with
// motorcycle_sim) as the chassis feels it: the surface's height and normal under each wheel (with its
// small bumps), the grip and rolling drag of asphalt, kerb, run-off, gravel and grass, and the
// barriers, which are solid. app/track_world.hpp draws the same track.
#pragma once
#include "terrain.hpp"
#include "vehicle.hpp"
#include "track.hpp"   // ../tracks (the Makefile's TRACKS)

namespace cs {

class trackTerrain final : public terrain {
public:
    moto::track t;

    terrainHit at(double x, double y, int &hint) const override {
        moto::groundHit g = t.at(x, y, hint);
        const moto::surfaceProps &sp = moto::propsOf(g.surf);
        terrainHit r;
        r.z = g.z + moto::roughness(g.surf, x, y);
        r.n = {g.n.x, g.n.y, g.n.z};
        r.grip = sp.grip;
        r.drag = sp.drag;
        r.wall = g.wall;
        r.wallN = {g.wallN.x, g.wallN.y, g.wallN.z};
        r.what = sp.name;
        return r;
    }
    double height(double x, double y) const {
        int h = -1;
        return t.height(x, y, h);
    }
    // put the car on the grid, `back` m before the start line, and make that where R takes it
    void placeOnGrid(vehicle &car, double back = 30.0) const {
        double s = t.startS - back;
        moto::trackSample a = t.at(s);
        moto::v3 p = t.point(s, 0.0);
        car.ground = this;
        car.startPos = {p.x, p.y, p.z};
        car.startYaw = std::atan2(a.ty, a.tx);
        car.startPitch = std::atan(a.grade);
        car.reset();
    }
};

}  // namespace cs
