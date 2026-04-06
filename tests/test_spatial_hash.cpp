/**
 * @file test_spatial_hash.cpp
 * @brief TDD tests for spatial hash neighbor search.
 */
#include <gtest/gtest.h>
#include "simulation/spatial_hash.h"
#include <random>
#include <set>
#include <chrono>

using namespace sloshing;

/// All neighbors within radius should be found (no false negatives).
TEST(SpatialHash, NoFalseNegatives) {
    float cell_size = 0.1f;
    float radius = 0.1f;
    SpatialHash hash(cell_size);

    // Create a grid of points
    std::vector<glm::vec3> positions;
    for (float x = 0; x < 1.0f; x += 0.05f)
        for (float y = 0; y < 1.0f; y += 0.05f)
            for (float z = 0; z < 1.0f; z += 0.05f)
                positions.push_back({x, y, z});

    uint32_t n = static_cast<uint32_t>(positions.size());
    hash.build(positions.data(), n);

    // Check a query point
    glm::vec3 query(0.5f, 0.5f, 0.5f);
    std::vector<uint32_t> result;
    hash.query(query, radius, positions.data(), n, result);

    // Brute-force reference
    std::set<uint32_t> expected;
    for (uint32_t i = 0; i < n; ++i) {
        if (glm::distance(positions[i], query) < radius) {
            expected.insert(i);
        }
    }

    std::set<uint32_t> result_set(result.begin(), result.end());
    for (uint32_t idx : expected) {
        EXPECT_TRUE(result_set.count(idx))
            << "Missing neighbor " << idx << " at distance "
            << glm::distance(positions[idx], query);
    }
}

/// No points outside radius should be returned (no false positives).
TEST(SpatialHash, NoFalsePositives) {
    float cell_size = 0.1f;
    float radius = 0.1f;
    SpatialHash hash(cell_size);

    std::vector<glm::vec3> positions;
    for (float x = 0; x < 1.0f; x += 0.05f)
        for (float y = 0; y < 1.0f; y += 0.05f)
            for (float z = 0; z < 1.0f; z += 0.05f)
                positions.push_back({x, y, z});

    uint32_t n = static_cast<uint32_t>(positions.size());
    hash.build(positions.data(), n);

    glm::vec3 query(0.5f, 0.5f, 0.5f);
    std::vector<uint32_t> result;
    hash.query(query, radius, positions.data(), n, result);

    for (uint32_t idx : result) {
        float dist = glm::distance(positions[idx], query);
        EXPECT_LT(dist, radius)
            << "False positive: index " << idx << " at distance " << dist;
    }
}

/// Performance: 10k random points should build + query in under 50ms.
TEST(SpatialHash, Performance) {
    std::mt19937 rng(42);
    std::uniform_real_distribution<float> dist(0.0f, 1.0f);

    std::vector<glm::vec3> positions(10000);
    for (auto& p : positions) p = {dist(rng), dist(rng), dist(rng)};

    SpatialHash hash(0.05f);
    uint32_t n = static_cast<uint32_t>(positions.size());

    auto start = std::chrono::high_resolution_clock::now();
    hash.build(positions.data(), n);

    std::vector<uint32_t> result;
    for (int q = 0; q < 100; ++q) {
        result.clear();
        glm::vec3 query(dist(rng), dist(rng), dist(rng));
        hash.query(query, 0.05f, positions.data(), n, result);
    }
    auto end = std::chrono::high_resolution_clock::now();

    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    EXPECT_LT(ms, 50) << "Build + 100 queries took " << ms << "ms";
}

/// Empty input should not crash.
TEST(SpatialHash, EmptyInput) {
    SpatialHash hash(0.1f);
    hash.build(nullptr, 0);
    std::vector<uint32_t> result;
    hash.query(glm::vec3(0), 0.1f, nullptr, 0, result);
    EXPECT_TRUE(result.empty());
}
