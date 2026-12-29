#include <algorithm>
#include <cmath>
#include <cstdio>

#include "engine/world.hpp"

static int failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

static const double kDt = 1.0 / 240.0;

static phys::World spaceWorld() {
    phys::World w;
    w.gravity = {0, 0, 0};
    w.floorY = -1000.0;  // out of the way
    return w;
}

static phys::Vec3 momentum(const phys::World& w) {
    phys::Vec3 p;
    for (const phys::Body& b : w.bodies)
        if (b.invMass > 0.0) p += b.velocity * (1.0 / b.invMass);
    return p;
}

// Equal masses, e = 1, head-on: velocities swap and kinetic energy is unchanged.
static void testHeadOnEqualMass() {
    phys::World w = spaceWorld();
    w.addSphere({-2, 0, 0}, 0.5, 1.0, 1.0);
    w.addSphere({2, 0, 0}, 0.5, 1.0, 1.0);
    w.bodies[0].velocity = {3, 0, 0};
    w.bodies[1].velocity = {-1, 0, 0};
    const phys::Vec3 p0 = momentum(w);

    for (int i = 0; i < 240 * 2; ++i) w.step(kDt);

    const phys::Vec3 p1 = momentum(w);
    CHECK(std::abs(p1.x - p0.x) < 1e-9);
    CHECK(std::abs(w.bodies[0].velocity.x - (-1.0)) < 1e-9);
    CHECK(std::abs(w.bodies[1].velocity.x - 3.0) < 1e-9);
}

// Unequal masses, e = 0.5: momentum conserved, and the separation speed is e times
// the approach speed.
static void testUnequalMassRestitution() {
    phys::World w = spaceWorld();
    const double e = 0.5;
    w.addSphere({-2, 0, 0}, 0.5, 1.0, e);
    w.addSphere({2, 0, 0}, 0.5, 3.0, e);
    w.bodies[0].velocity = {4, 0, 0};
    w.bodies[1].velocity = {-2, 0, 0};
    const phys::Vec3 p0 = momentum(w);
    const double approach = w.bodies[0].velocity.x - w.bodies[1].velocity.x;  // 6

    for (int i = 0; i < 240 * 2; ++i) w.step(kDt);

    const phys::Vec3 p1 = momentum(w);
    const double separation = w.bodies[1].velocity.x - w.bodies[0].velocity.x;
    CHECK(std::abs(p1.x - p0.x) < 1e-9);
    CHECK(std::abs(separation - e * approach) < 1e-9);
}

// A static sphere never moves; a ball hitting it reverses direction.
static void testStaticSphere() {
    phys::World w = spaceWorld();
    w.addSphere({0, 0, 0}, 1.0, 0.0, 1.0);  // mass 0 => static
    w.addSphere({-4, 0, 0}, 0.5, 1.0, 1.0);
    w.bodies[1].velocity = {5, 0, 0};

    for (int i = 0; i < 240 * 2; ++i) w.step(kDt);

    CHECK(w.bodies[0].position.x == 0.0 && w.bodies[0].velocity.x == 0.0);
    CHECK(std::abs(w.bodies[1].velocity.x - (-5.0)) < 1e-9);
}

// A small pile on the floor should settle without spheres sinking into each other
// or the floor.
static void testPileStaysSeparated() {
    phys::World w;
    w.linearDamping = 0.5;  // no friction yet, so damp sliding to let the pile settle
    for (int i = 0; i < 12; ++i)
        w.addSphere({0.03 * (i % 3), 1.0 + 1.1 * i, 0.02 * (i % 4)}, 0.5, 1.0, 0.3);

    double worstOverlap = 0.0, lowest = 1e9, maxSpread = 0.0;
    for (int step = 0; step < 240 * 20; ++step) {
        w.step(kDt);
        if (step < 240 * 10) continue;  // measure after it has had time to settle
        for (std::size_t i = 0; i < w.bodies.size(); ++i) {
            lowest = std::min(lowest, w.bodies[i].position.y - w.bodies[i].radius);
            maxSpread = std::max(maxSpread, std::abs(w.bodies[i].position.x));
            for (std::size_t j = i + 1; j < w.bodies.size(); ++j) {
                const double dist = phys::length(w.bodies[j].position - w.bodies[i].position);
                worstOverlap = std::max(worstOverlap, w.bodies[i].radius + w.bodies[j].radius - dist);
            }
        }
    }
    std::printf("pile: worst overlap = %.4f, lowest = %.4f, max |x| = %.2f\n", worstOverlap, lowest, maxSpread);
    CHECK(worstOverlap < 0.05);
    CHECK(lowest > -1e-6);
    CHECK(maxSpread < 15.0);  // stayed together as a pile
    for (const phys::Body& b : w.bodies) CHECK(std::isfinite(b.position.x + b.position.y + b.position.z));
}

int main() {
    testHeadOnEqualMass();
    testUnequalMassRestitution();
    testStaticSphere();
    testPileStaysSeparated();
    if (failures == 0) std::puts("all collision tests passed");
    return failures == 0 ? 0 : 1;
}