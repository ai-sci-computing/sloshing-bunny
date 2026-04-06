/**
 * @file particle_system.h
 * @brief Structure-of-Arrays (SoA) particle storage and volume seeding.
 *
 * Stores all per-particle attributes (position, velocity, density, etc.) in
 * separate contiguous arrays rather than an array of structs. This layout is
 * cache-friendly for the solver, which iterates over one attribute at a time
 * across all particles.
 *
 * Particles are classified as either Bulk (fluid interior) or Spray (detached
 * droplets near the surface with few neighbors), enabling hybrid rendering.
 */
#pragma once

#include "simulation/sdf.h"
#include <glm/glm.hpp>
#include <vector>
#include <cstdint>

namespace sloshing {

/**
 * @enum ParticleType
 * @brief Classification for hybrid rendering and solver behaviour.
 *
 * Bulk particles are part of the connected fluid volume and contribute to
 * Marching Cubes surface extraction. Spray particles are detached droplets
 * (classified by low neighbor count near the surface) rendered as point
 * sprites and excluded from the MC isosurface.
 */
enum class ParticleType : uint8_t {
    Bulk  = 0, ///< Interior/connected fluid particle.
    Spray = 1  ///< Detached surface droplet.
};

/**
 * @class ParticleSystem
 * @brief Owns all per-particle data in cache-friendly SoA layout.
 */
class ParticleSystem {
public:
    std::vector<glm::vec3> positions;      ///< Current world-space positions.
    std::vector<glm::vec3> predicted;      ///< Predicted positions (used during constraint solve).
    std::vector<glm::vec3> velocities;     ///< Current velocities (m/s).
    std::vector<float>     densities;      ///< SPH density estimate at each particle (kg/m^3).
    std::vector<float>     lambdas;        ///< Lagrange multiplier / pressure coefficient per particle.
    std::vector<glm::vec3> delta_p;        ///< Accumulated position corrections per substep.
    std::vector<ParticleType> types;       ///< Per-particle Bulk vs Spray classification.

    /** @brief Number of particles. */
    uint32_t count() const { return static_cast<uint32_t>(positions.size()); }

    /** @brief Remove all particles. */
    void clear();

    /**
     * @brief Fill the container to a given level with uniformly spaced particles.
     * @param sdf             The container's signed distance field.
     * @param fill_level      Fraction of the container height to fill [0, 1].
     * @param particle_radius Spacing between particles (= particle_radius).
     */
    void fill_volume(const SDF& sdf, float fill_level, float particle_radius);

    /** @brief Resize all arrays consistently to n particles. */
    void resize(uint32_t n);

    /**
     * @brief Add a single particle with given position and optional velocity.
     * @param pos Initial world-space position.
     * @param vel Initial velocity (defaults to zero).
     */
    void add(const glm::vec3& pos, const glm::vec3& vel = glm::vec3(0.0f));
};

} // namespace sloshing
