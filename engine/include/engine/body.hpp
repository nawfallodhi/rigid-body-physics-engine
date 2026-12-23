#pragma once
#include "engine/vec3.hpp"

namespace phys {

// A sphere for now. invMass == 0 means the body is static.
struct Body {
    Vec3 position;
    Vec3 velocity;
    double radius = 0.5;
    double invMass = 1.0;
    double restitution = 0.6;
};

}  // namespace phys
