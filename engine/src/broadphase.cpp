#include "engine/broadphase.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace phys {

namespace {

bool nearEnough(const Body& a, const Body& b, double margin) {
    const double r = a.radius + b.radius + margin;
    return lengthSq(b.position - a.position) < r * r;
}

std::uint32_t hashCell(int x, int y, int z) {
    return (std::uint32_t(x) * 73856093u) ^ (std::uint32_t(y) * 19349663u) ^ (std::uint32_t(z) * 83492791u);
}

}  // namespace

void findPairsNaive(const std::vector<Body>& bodies, double margin, PairList& out) {
    out.clear();
    for (std::size_t i = 0; i < bodies.size(); ++i)
        for (std::size_t j = i + 1; j < bodies.size(); ++j)
            if (nearEnough(bodies[i], bodies[j], margin)) out.emplace_back(i, j);
}

void SpatialHash::findPairs(const std::vector<Body>& bodies, double margin, PairList& out) {
    out.clear();
    const std::size_t n = bodies.size();
    if (n < 2) return;

    // A cell is at least one full "touching distance" wide, so two bodies that are
    // close enough to count as a pair are always in the same cell or in adjacent cells.
    double maxRadius = 0.0;
    for (const Body& b : bodies) maxRadius = std::max(maxRadius, b.radius);
    const double invCell = 1.0 / (2.0 * maxRadius + margin);

    std::size_t tableSize = 64;
    while (tableSize < 2 * n) tableSize <<= 1;
    const std::uint32_t mask = std::uint32_t(tableSize - 1);

    head_.assign(tableSize, -1);
    next_.assign(n, -1);
    cells_.resize(3 * n);

    for (std::size_t i = 0; i < n; ++i) {
        const Vec3& p = bodies[i].position;
        const int cx = int(std::floor(p.x * invCell));
        const int cy = int(std::floor(p.y * invCell));
        const int cz = int(std::floor(p.z * invCell));
        cells_[3 * i] = cx;
        cells_[3 * i + 1] = cy;
        cells_[3 * i + 2] = cz;
        const std::uint32_t bucket = hashCell(cx, cy, cz) & mask;
        next_[i] = head_[bucket];
        head_[bucket] = int(i);
    }

    // For each body, look through the 27 surrounding cells. Different cells can land in
    // the same bucket, so collect the distinct buckets first and walk each one once.
    for (std::size_t i = 0; i < n; ++i) {
        std::array<std::uint32_t, 27> buckets;
        int count = 0;
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dz = -1; dz <= 1; ++dz)
                    buckets[count++] =
                        hashCell(cells_[3 * i] + dx, cells_[3 * i + 1] + dy, cells_[3 * i + 2] + dz) & mask;
        std::sort(buckets.begin(), buckets.end());
        const auto last = std::unique(buckets.begin(), buckets.end());

        for (auto it = buckets.begin(); it != last; ++it) {
            for (int j = head_[*it]; j != -1; j = next_[j]) {
                if (std::size_t(j) > i && nearEnough(bodies[i], bodies[std::size_t(j)], margin))
                    out.emplace_back(i, std::size_t(j));
            }
        }
    }

    std::sort(out.begin(), out.end());  // same order as the naive version
}

}  // namespace phys