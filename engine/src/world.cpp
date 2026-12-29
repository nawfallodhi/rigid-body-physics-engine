#include "engine/world.hpp"

#include <algorithm>
#include <cmath>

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

void World::collideFloor(Body& b) const {
    if (b.invMass == 0.0) return;
    const double penetration = floorY - (b.position.y - b.radius);
    if (penetration <= 0.0) return;

    b.position.y += penetration;
    if (b.velocity.y < 0.0) {
        b.velocity.y = -b.restitution * b.velocity.y;
        if (b.velocity.y < restThreshold) b.velocity.y = 0.0;
    }
}

void World::collidePair(Body& a, Body& b) const {
    const double invMassSum = a.invMass + b.invMass;
    if (invMassSum == 0.0) return;  // two static bodies

    const Vec3 d = b.position - a.position;
    const double distSq = lengthSq(d);
    const double radiusSum = a.radius + b.radius;
    if (distSq >= radiusSum * radiusSum) return;  // not touching

    const double dist = std::sqrt(distSq);
    // Contact normal points from a to b. If the centers coincide, pick any direction.
    const Vec3 n = dist > 1e-12 ? d * (1.0 / dist) : Vec3{0.0, 1.0, 0.0};

    // 1) Positional correction: push the bodies apart in proportion to 1/mass.
    const double penetration = radiusSum - dist;
    const double correction = std::max(penetration - penetrationSlop, 0.0) * correctionPercent / invMassSum;
    a.position -= n * (correction * a.invMass);
    b.position += n * (correction * b.invMass);

    // 2) Impulse along the normal, but only if the bodies are approaching.
    const double vn = dot(b.velocity - a.velocity, n);
    if (vn > 0.0) return;

    double e = std::min(a.restitution, b.restitution);
    if (-vn < restThreshold) e = 0.0;  // resting contact: don't bounce

    const double j = -(1.0 + e) * vn / invMassSum;
    a.velocity -= n * (j * a.invMass);
    b.velocity += n * (j * b.invMass);
}

void World::findPairs(PairList& out) {
    if (broadphase == BroadphaseType::Naive)
        findPairsNaive(bodies, broadphaseMargin, out);
    else
        hash_.findPairs(bodies, broadphaseMargin, out);
}

void World::step(double dt) {
    // Semi-implicit Euler: velocity first, then position with the new velocity.
    for (Body& b : bodies) {
        if (b.invMass == 0.0) continue;
        b.velocity += gravity * dt;
        if (linearDamping > 0.0) b.velocity *= 1.0 / (1.0 + linearDamping * dt);
        b.position += b.velocity * dt;
    }

    // Find candidate pairs once, then run the solver over them a few times so stacked
    // bodies settle.
    findPairs(pairs_);
    for (int it = 0; it < solverIterations; ++it) {
        for (const auto& pair : pairs_) collidePair(bodies[pair.first], bodies[pair.second]);
        for (Body& b : bodies) collideFloor(b);
    }
}

}  // namespace phys