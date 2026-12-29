#pragma once
#include <cstddef>
#include <utility>
#include <vector>

#include "engine/body.hpp"

namespace phys {

// Candidate pairs (i < j), always sorted, so results are deterministic.
using PairList = std::vector<std::pair<std::size_t, std::size_t>>;

// Every pair whose spheres are within `margin` of touching. Checks all pairs: O(n^2).
void findPairsNaive(const std::vector<Body>& bodies, double margin, PairList& out);

// Same result as findPairsNaive, but buckets bodies into a uniform grid first, so each
// body is only compared with bodies in nearby cells.
class SpatialHash {
public:
    void findPairs(const std::vector<Body>& bodies, double margin, PairList& out);

private:
    std::vector<int> head_;   // hash bucket -> first body in that bucket
    std::vector<int> next_;   // body -> next body in the same bucket
    std::vector<int> cells_;  // 3 ints (cell x, y, z) per body
};

}  // namespace phys