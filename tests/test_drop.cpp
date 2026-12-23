// M1 exit tests: free fall, bounce height, and settling.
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

// Free fall for 1 s from rest: v = -g t exactly, y within Euler error of the analytic answer.
static void testFreeFall() {
    phys::World w;
    w.addSphere({0, 100, 0}, 0.5, 1.0, 0.5);
    for (int i = 0; i < 240; ++i) w.step(kDt);
    const double analyticY = 100.0 - 0.5 * 9.81 * 1.0 * 1.0;
    CHECK(std::abs(w.bodies[0].velocity.y + 9.81) < 1e-9);
    CHECK(std::abs(w.bodies[0].position.y - analyticY) < 0.05);
}

// Drop from height H above the floor with restitution e: the first rebound should
// peak at about e^2 * H above the floor.
static void testBounceHeight() {
    const double r = 0.5, H = 5.0, e = 0.8;
    phys::World w;
    w.addSphere({0, r + H, 0}, r, 1.0, e);

    bool bounced = false;
    double apex = 0.0, prevVy = 0.0;
    for (int i = 0; i < 240 * 10; ++i) {
        w.step(kDt);
        const double vy = w.bodies[0].velocity.y;
        if (!bounced && prevVy < 0.0 && vy > 0.0) bounced = true;
        if (bounced) {
            if (w.bodies[0].position.y > apex) apex = w.bodies[0].position.y;
            if (vy <= 0.0) break;
        }
        prevVy = vy;
    }
    CHECK(bounced);
    const double expected = r + e * e * H;
    std::printf("bounce apex = %.4f, expected = %.4f\n", apex, expected);
    CHECK(std::abs(apex - expected) < 0.1);
}

// A bouncing ball should come to rest exactly on the floor.
static void testSettles() {
    const double r = 0.5;
    phys::World w;
    w.addSphere({0, 6, 0}, r, 1.0, 0.5);
    for (int i = 0; i < 240 * 30; ++i) w.step(kDt);
    CHECK(std::abs(w.bodies[0].position.y - r) < 1e-6);
    CHECK(std::abs(w.bodies[0].velocity.y) < 1e-9);
}

int main() {
    testFreeFall();
    testBounceHeight();
    testSettles();
    if (failures == 0) std::puts("all tests passed");
    return failures == 0 ? 0 : 1;
}
