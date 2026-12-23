#pragma once
#include <cstddef>
#include <vector>

#include "engine/body.hpp"

namespace phys {

class World {
public:
    Vec3 gravity{0.0, -9.81, 0.0};
    double floorY = 0.0;
    // After a bounce, vertical speeds below this are zeroed so resting bodies settle.
    double restThreshold = 0.2;

    std::vector<Body> bodies;

    std::size_t addSphere(const Vec3& position, double radius, double mass, double restitution);

    // Advance the simulation by a fixed dt (seconds), semi-implicit Euler.
    void step(double dt);
};

}  // namespace phys
