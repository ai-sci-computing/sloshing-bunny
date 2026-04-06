/**
 * @file spatial_hash.cpp
 * @brief Implementation of SpatialHash — counting-sort based spatial hashing.
 */
#include "simulation/spatial_hash.h"
#include <algorithm>
#include <cmath>

namespace sloshing {

SpatialHash::SpatialHash(float cell_size, uint32_t table_size)
    : cell_size_(cell_size)
    , inv_cell_size_(1.0f / cell_size)
    , table_size_(table_size)
{
}

uint32_t SpatialHash::hash_cell(int cx, int cy, int cz) const {
    // Large primes for spatial hashing (Teschner et al. 2003)
    uint32_t h = static_cast<uint32_t>(
        (cx * 73856093) ^ (cy * 19349663) ^ (cz * 83492791));
    return h % table_size_;
}

glm::ivec3 SpatialHash::to_cell(const glm::vec3& p) const {
    return glm::ivec3(
        static_cast<int>(std::floor(p.x * inv_cell_size_)),
        static_cast<int>(std::floor(p.y * inv_cell_size_)),
        static_cast<int>(std::floor(p.z * inv_cell_size_))
    );
}

void SpatialHash::build(const glm::vec3* positions, uint32_t count) {
    // Reset counts
    cell_start_.assign(table_size_, 0);
    cell_end_.assign(table_size_, 0);
    sorted_indices_.resize(count);

    if (count == 0) return;

    // Phase 1: count particles per bucket
    std::vector<uint32_t> bucket(count);
    for (uint32_t i = 0; i < count; ++i) {
        auto c = to_cell(positions[i]);
        bucket[i] = hash_cell(c.x, c.y, c.z);
        cell_start_[bucket[i]]++;
    }

    // Phase 2: prefix sum to get start offsets
    uint32_t sum = 0;
    for (uint32_t i = 0; i < table_size_; ++i) {
        uint32_t cnt = cell_start_[i];
        cell_start_[i] = sum;
        cell_end_[i] = sum;
        sum += cnt;
    }

    // Phase 3: scatter particles into sorted order
    for (uint32_t i = 0; i < count; ++i) {
        uint32_t b = bucket[i];
        sorted_indices_[cell_end_[b]] = i;
        cell_end_[b]++;
    }
}

void SpatialHash::query(const glm::vec3& query_pos, float radius,
                        const glm::vec3* positions, uint32_t count,
                        std::vector<uint32_t>& result) const {
    if (count == 0) return;

    float r2 = radius * radius;
    glm::ivec3 min_cell = to_cell(query_pos - glm::vec3(radius));
    glm::ivec3 max_cell = to_cell(query_pos + glm::vec3(radius));

    for (int cz = min_cell.z; cz <= max_cell.z; ++cz) {
        for (int cy = min_cell.y; cy <= max_cell.y; ++cy) {
            for (int cx = min_cell.x; cx <= max_cell.x; ++cx) {
                uint32_t h = hash_cell(cx, cy, cz);
                for (uint32_t idx = cell_start_[h]; idx < cell_end_[h]; ++idx) {
                    uint32_t pi = sorted_indices_[idx];
                    glm::vec3 diff = positions[pi] - query_pos;
                    if (glm::dot(diff, diff) < r2) {
                        result.push_back(pi);
                    }
                }
            }
        }
    }
}

} // namespace sloshing
