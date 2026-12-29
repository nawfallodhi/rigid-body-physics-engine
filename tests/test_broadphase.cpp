// M3 exit tests: the spatial hash finds exactly the same pairs as the naive O(n^2) check,
// and a simulation gives bit-identical results with either one.
#include <cstdio>
#include <random>

#include "engine/world.hpp"

static int failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                      \
        }                                                                    \
    } while (0)

static std::vector<phys::Body> randomBodies(int n, double half, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> pos(-half, half);
    std::uniform_real_distribution<double> rad(0.3, 0.8);
    std::vector<phys::Body> bodies(static_cast<std::size_t>(n));
    for (phys::Body& b : bodies) {
        b.position = {pos(rng), pos(rng), pos(rng)};
        b.radius = rad(rng);
    }
    return bodies;
}

static void testSamePairs() {
    for (double margin : {0.0, 0.05, 0.5}) {
        const std::vector<phys::Body> bodies = randomBodies(400, 6.0, 7);  // includes negative coords
        phys::PairList naive, hashed;
        phys::SpatialHash hash;
        phys::findPairsNaive(bodies, margin, naive);
        hash.findPairs(bodies, margin, hashed);
        std::printf("margin %.2f: %zu pairs (naive), %zu pairs (hash)\n", margin, naive.size(), hashed.size());
        CHECK(!naive.empty());
        CHECK(naive == hashed);
    }
}

static phys::World makeWorld(phys::BroadphaseType type) {
    phys::World w;
    w.broadphase = type;
    w.linearDamping = 0.2;
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> pos(-3.0, 3.0), h(1.0, 9.0);
    for (int i = 0; i < 150; ++i) w.addSphere({pos(rng), h(rng), pos(rng)}, 0.5, 1.0, 0.5);
    return w;
}

static void testIdenticalSimulation() {
    phys::World a = makeWorld(phys::BroadphaseType::Naive);
    phys::World b = makeWorld(phys::BroadphaseType::SpatialHash);
    for (int i = 0; i < 600; ++i) {
        a.step(1.0 / 240.0);
        b.step(1.0 / 240.0);
    }
    bool same = true;
    for (std::size_t i = 0; i < a.bodies.size(); ++i)
        if (a.bodies[i].position.x != b.bodies[i].position.x || a.bodies[i].position.y != b.bodies[i].position.y ||
            a.bodies[i].position.z != b.bodies[i].position.z)
            same = false;
    CHECK(same);
}

int main() {
    testSamePairs();
    testIdenticalSimulation();
    if (failures == 0) std::puts("all broadphase tests passed");
    return failures == 0 ? 0 : 1;
}