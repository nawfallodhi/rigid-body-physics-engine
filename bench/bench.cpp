// Step-time benchmark: naive O(n^2) broadphase vs spatial hash, at growing body counts.
// Bodies are packed at constant density with small random velocities, no gravity.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>

#include "engine/world.hpp"

static phys::World makeWorld(int n, phys::BroadphaseType type) {
    phys::World w;
    w.gravity = {0, 0, 0};
    w.floorY = -1.0e6;  // out of the way
    w.broadphase = type;

    std::mt19937 rng(42);
    const double half = std::cbrt(double(n)) * 1.6 / 2.0;  // keeps density constant as n grows
    std::uniform_real_distribution<double> pos(-half, half), vel(-1.0, 1.0);
    for (int i = 0; i < n; ++i) {
        const std::size_t id = w.addSphere({pos(rng), pos(rng), pos(rng)}, 0.5, 1.0, 0.5);
        w.bodies[id].velocity = {vel(rng), vel(rng), vel(rng)};
    }
    return w;
}

// Average milliseconds per step().
static double timeSteps(phys::World& w, int steps) {
    const double dt = 1.0 / 120.0;
    for (int i = 0; i < 5; ++i) w.step(dt);  // warm up
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < steps; ++i) w.step(dt);
    const auto t1 = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(t1 - t0).count() / steps;
}

int main() {
    const int sizes[] = {250, 500, 1000, 2000, 4000, 8000, 16000};
    std::printf("%8s %14s %14s %10s\n", "bodies", "naive ms/step", "hash ms/step", "speedup");
    for (int n : sizes) {
        const int steps = n <= 4000 ? 30 : 10;
        phys::World naive = makeWorld(n, phys::BroadphaseType::Naive);
        phys::World hashed = makeWorld(n, phys::BroadphaseType::SpatialHash);
        const double a = timeSteps(naive, steps);
        const double b = timeSteps(hashed, steps);
        std::printf("%8d %14.3f %14.3f %9.1fx\n", n, a, b, a / b);
        std::fflush(stdout);
    }
    std::printf("\n60 FPS budget = 16.7 ms per frame.\n");
    return 0;
}