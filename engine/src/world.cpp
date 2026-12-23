#include "engine/world.hpp"

namespace phys {

std::size_t World::addSphere(const Vec3& position, double radius, double mass, double restitution) {
    Body b;
    b.position = position;
    b.radius = radius;
    b.invMass = mass > 0.0 ? 1.0 / mass : 0.0;
    b.restitution = restitution;
    bodies.push_back(b);
    return bodies.size() - 1;
}

void World::step(double dt) {
    for (Body& b : bodies) {
        if (b.invMass == 0.0) continue;

        // Semi-implicit Euler: update velocity first, then position with the new velocity.
        b.velocity += gravity * dt;
        b.position += b.velocity * dt;

        // Floor collision (plane y = floorY, normal +y).
        const double penetration = floorY - (b.position.y - b.radius);
        if (penetration > 0.0) {
            b.position.y += penetration;
            if (b.velocity.y < 0.0) {
                b.velocity.y = -b.restitution * b.velocity.y;
                if (b.velocity.y < restThreshold) b.velocity.y = 0.0;
            }
        }
    }
}

}  // namespace phys
