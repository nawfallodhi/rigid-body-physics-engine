#pragma once
#include <cstddef>
#include <vector>

#include "engine/body.hpp"

namespace phys {

class World {
public:
    Vec3 gravity{0.0, -9.81, 0.0};
    double floorY = 0.0;

    // Closing speeds below this are treated as resting contact (no bounce), so piles settle.
    double restThreshold = 0.2;

    // Velocity damping in 1/s. A stand-in for friction until M4; 0 means none.
    double linearDamping = 0.0;

    // Contact solver settings.
    int solverIterations = 4;
    double penetrationSlop = 0.001;   // overlap we tolerate before correcting
    double correctionPercent = 0.8;   // fraction of the overlap fixed per pass

    std::vector<Body> bodies;

    std::size_t addSphere(const Vec3& position, double radius, double mass, double restitution);

    // Advance the simulation by a fixed dt (seconds).
    void step(double dt);

private:
    void collideFloor(Body& b) const;
    void collidePair(Body& a, Body& b) const;
};

}  // namespace phys