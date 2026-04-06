/**
 * @file sdf.h
 * @brief Signed Distance Field (SDF) for mesh boundary collision detection.
 *
 * Builds a voxelised SDF from a closed triangle mesh using the generalised
 * winding number for robust inside/outside classification. At runtime, the
 * SDF provides O(1) distance and gradient queries via trilinear interpolation
 * and central differences, respectively. This is used for:
 *   - Pushing particles back inside the container (boundary enforcement).
 *   - Computing boundary normals for velocity projection and friction.
 *   - Clamping the Zhu-Bridson level set to the container interior.
 */
#pragma once

#include "geometry/mesh.h"
#include "geometry/aabb.h"
#include <glm/glm.hpp>
#include <vector>

namespace sloshing {

/**
 * @class SDF
 * @brief Voxelised signed distance field built from a closed triangle mesh.
 *
 * Positive values are outside the mesh, negative inside.
 * Uses generalized winding number for robust inside/outside classification.
 */
class SDF {
public:
    SDF() = default;

    /**
     * @brief Build the SDF from a mesh.
     * @param mesh       The source triangle mesh (must be closed).
     * @param resolution Grid resolution along each axis.
     * @param padding    Extra padding around the mesh bounding box (in world units).
     */
    void build(const Mesh& mesh, int resolution = 128, float padding = 0.05f);

    /**
     * @brief Build the SDF from an analytical sphere (for testing).
     * @param center     Sphere center.
     * @param radius     Sphere radius.
     * @param resolution Grid resolution along each axis.
     */
    void build_sphere(const glm::vec3& center, float radius, int resolution = 64);

    /**
     * @brief Sample the SDF at a world-space point (trilinear interpolation).
     * @return Signed distance: negative inside, positive outside.
     */
    float sample(const glm::vec3& p) const;

    /**
     * @brief Compute the SDF gradient at a world-space point (central differences).
     * @return Approximate outward-pointing gradient (not necessarily unit length).
     */
    glm::vec3 gradient(const glm::vec3& p) const;

    /** @brief The bounding box used for the SDF grid. */
    const AABB& bounds() const { return bounds_; }

    /** @brief Grid resolution (same along all axes). */
    int resolution() const { return resolution_; }

private:
    /** @brief Convert world position to grid index (float, for interpolation). */
    glm::vec3 world_to_grid(const glm::vec3& p) const;

    /** @brief Read a grid cell clamped to valid range. */
    float at(int ix, int iy, int iz) const;

    std::vector<float> grid_;              ///< Flat 3D array of signed distance values (row-major: x + y*res + z*res*res).
    AABB bounds_;                          ///< World-space bounding box of the SDF grid.
    int resolution_ = 0;                  ///< Grid resolution along each axis (uniform).
    glm::vec3 cell_size_{0.0f};           ///< Size of one voxel in world units.
    glm::vec3 inv_cell_size_{0.0f};       ///< 1.0 / cell_size_ for fast world-to-grid conversion.
};

} // namespace sloshing
