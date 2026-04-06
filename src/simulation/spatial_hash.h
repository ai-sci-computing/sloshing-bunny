/**
 * @file spatial_hash.h
 * @brief Counting-sort spatial hash grid for O(1) amortized neighbor lookups.
 *
 * The hash grid partitions 3D space into uniform cells whose edge length matches
 * the SPH kernel support radius. This ensures that all neighbors within the
 * smoothing radius lie in the queried cell or one of its 26 adjacent cells.
 *
 * Internally uses a counting-sort approach: particle indices are reordered into
 * a flat sorted array so that all particles in the same hash bucket are
 * contiguous in memory, yielding cache-friendly iteration during neighbor queries.
 */
#pragma once

#include <glm/glm.hpp>
#include <vector>
#include <cstdint>
#include <span>

namespace sloshing {

/**
 * @class SpatialHash
 * @brief Uniform-grid spatial hashing with counting-sort for cache-coherent neighbor queries.
 *
 * Cell size equals the SPH smoothing radius h, so a neighbor query only needs to
 * check the 27 surrounding cells.
 */
class SpatialHash {
public:
    /**
     * @brief Construct with a given cell size.
     * @param cell_size  Grid cell edge length (should be >= smoothing radius h).
     * @param table_size Hash table bucket count. Should be prime and > 2 * max particles.
     */
    explicit SpatialHash(float cell_size = 0.06f, uint32_t table_size = 50021);

    /**
     * @brief Rebuild the hash from a set of positions.
     * @param positions Particle positions array.
     * @param count     Number of particles.
     */
    void build(const glm::vec3* positions, uint32_t count);

    /**
     * @brief Query all particle indices within radius of a point.
     *
     * Results are appended to the provided vector. The caller should clear it before
     * calling if they want only fresh results.
     *
     * @param query   Query position.
     * @param radius  Search radius.
     * @param positions The same positions array used in build().
     * @param count   Number of particles.
     * @param[out] result Indices of neighbors within radius.
     */
    void query(const glm::vec3& query, float radius,
               const glm::vec3* positions, uint32_t count,
               std::vector<uint32_t>& result) const;

private:
    /** @brief Hash a cell coordinate to a bucket index. */
    uint32_t hash_cell(int cx, int cy, int cz) const;

    /** @brief Convert world position to cell coordinate. */
    glm::ivec3 to_cell(const glm::vec3& p) const;

    float cell_size_;       ///< Edge length of each grid cell (world units).
    float inv_cell_size_;   ///< 1.0 / cell_size_ (avoids division in hot path).
    uint32_t table_size_;   ///< Number of hash table buckets (should be prime).

    /// Counting-sort arrays: cell_start_[bucket] .. cell_end_[bucket] are the
    /// range of indices into sorted_indices_ for that bucket.
    std::vector<uint32_t> cell_start_;
    std::vector<uint32_t> cell_end_;
    std::vector<uint32_t> sorted_indices_;
};

} // namespace sloshing
