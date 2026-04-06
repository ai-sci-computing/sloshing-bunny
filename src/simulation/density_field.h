/**
 * @file density_field.h
 * @brief Evaluates SPH density or Zhu-Bridson particle level set on a uniform grid
 *        for Marching Cubes surface extraction.
 *
 * Two evaluation modes are provided:
 *   1. **SPH density** (evaluate): sums kernel contributions from nearby particles
 *      at each grid vertex. Supports position smoothing and wall ghost density.
 *   2. **Zhu-Bridson particle level set** (evaluate_zhu_bridson): computes a signed
 *      distance field as particle_radius minus the distance to the kernel-weighted
 *      centroid of nearby particles. This produces smoother surfaces than raw density
 *      thresholding. Reference: Zhu & Bridson, "Animating Sand as a Fluid",
 *      SIGGRAPH 2005.
 *
 * Both modes support temporal blending with the previous frame's values to reduce
 * frame-to-frame surface jitter in the Marching Cubes mesh.
 */
#pragma once

#include "geometry/marching_cubes.h"
#include "geometry/aabb.h"
#include "simulation/spatial_hash.h"
#include "simulation/sdf.h"
#include <glm/glm.hpp>

namespace sloshing {

/**
 * @class DensityField
 * @brief Evaluates the SPH density field at grid vertices using a spatial hash.
 *
 * Supports both isotropic (legacy) and anisotropic kernel evaluation.
 * Anisotropic mode reshapes per-particle contributions into ellipsoids
 * aligned with the local particle distribution for flat free surfaces.
 */
class DensityField {
public:
    /**
     * @brief Evaluate the density field and populate an MCGrid.
     * @param positions        Particle positions.
     * @param count            Number of particles.
     * @param smoothing_radius SPH kernel support radius (h).
     * @param bounds           Bounding box to evaluate within (padded by h internally).
     * @param cell_size        Grid cell spacing (smaller = smoother but slower).
     * @param grid             Output grid (resized and filled).
     * @param sdf              Container SDF for wall ghost density (sharper creases).
     * @param rest_density     Rest density for ghost density scaling.
     * @param temporal_blend   Blend factor with previous frame [0=no smoothing, 1=frozen].
     * @param smooth_passes    Number of position smoothing passes.
     */
    void evaluate(const glm::vec3* positions, uint32_t count,
                  float smoothing_radius, const AABB& bounds,
                  float cell_size, MCGrid& grid,
                  const SDF* sdf = nullptr, float rest_density = 0.0f,
                  float temporal_blend = 0.5f, int smooth_passes = 3);

    /**
     * @brief Evaluate a Zhu-Bridson particle level set on the grid.
     *
     * For each grid point, finds nearby particles, computes their
     * kernel-weighted average position (centroid), and sets
     * phi = particle_radius - distance_to_centroid.
     * Positive inside the fluid, negative outside.
     *
     * @param positions        Particle positions.
     * @param count            Number of particles.
     * @param smoothing_radius Kernel support radius (h).
     * @param particle_radius  Effective particle radius for SDF offset.
     * @param bounds           Bounding box to evaluate within.
     * @param cell_size        Grid cell spacing.
     * @param grid             Output grid (resized and filled).
     * @param container_sdf    Container SDF — clamp fluid to interior.
     * @param temporal_blend   Blend with previous frame [0..1].
     */
    void evaluate_zhu_bridson(const glm::vec3* positions, uint32_t count,
                              float smoothing_radius, float particle_radius,
                              const AABB& bounds, float cell_size,
                              MCGrid& grid, const SDF* container_sdf = nullptr,
                              float temporal_blend = 0.5f);

private:
    /**
     * @brief Iteratively smooth particle positions using kernel-weighted averaging.
     *
     * Reduces high-frequency noise in the density field by shifting each particle
     * toward the centroid of its neighbors. The original positions are not modified;
     * results are stored in smoothed_pos_.
     *
     * @param raw              Original particle positions.
     * @param count            Number of particles.
     * @param smoothing_radius Kernel support radius for neighbor weighting.
     * @param passes           Number of smoothing iterations.
     */
    void smooth_positions(const glm::vec3* raw, uint32_t count,
                          float smoothing_radius, int passes);

    /**
     * @brief Single pass of Laplacian-style position smoothing.
     * @param src              Input positions.
     * @param dst              Output smoothed positions.
     * @param count            Number of particles.
     * @param smoothing_radius Kernel support radius.
     */
    void smooth_pass(const glm::vec3* src, glm::vec3* dst, uint32_t count,
                     float smoothing_radius);

    SpatialHash hash_{0.08f};              ///< Spatial hash for neighbor queries during grid evaluation.
    std::vector<glm::vec3> smoothed_pos_;  ///< Buffer for smoothed particle positions.
    std::vector<glm::vec3> smooth_tmp_;    ///< Temporary buffer for ping-pong smoothing passes.
    std::vector<float> prev_values_;       ///< Previous frame's grid values for temporal blending.
    glm::ivec3 prev_resolution_{0};        ///< Grid resolution of the previous frame (for blend validity check).
};

} // namespace sloshing
