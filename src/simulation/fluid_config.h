/**
 * @file fluid_config.h
 * @brief All tuneable simulation parameters for the DFSPH fluid solver.
 *
 * Collected in a single POD-like struct for easy serialisation, GUI binding,
 * and hot-reloading. Sensible defaults are provided for a water-like fluid
 * at desktop resolution.
 */
#pragma once
#include <cstdint>

namespace sloshing {

/**
 * @struct FluidConfig
 * @brief All tuneable parameters for the DFSPH fluid solver.
 *
 * Grouped into: basic SPH, DFSPH convergence, and splash/surface detection.
 * The rest_density value is auto-computed by the solver from the initial particle
 * configuration and must not be overwritten by GUI config updates.
 */
struct FluidConfig {
    // --- Basic SPH parameters ---

    float particle_radius   = 0.013f;   ///< Visual/collision radius of each particle (m).
    float smoothing_radius  = 0.052f;   ///< SPH kernel support radius h (typically 4 * particle_radius).
    float rest_density      = 1000.0f;  ///< Target fluid density rho0 (kg/m^3). Auto-computed by solver at init.
    float epsilon           = 100.0f;   ///< Constraint Force Mixing (CFM) relaxation parameter for pressure solve stability.
    int   solver_iterations = 3;        ///< Jacobi iterations per substep (legacy PBF; DFSPH uses max_*_iterations instead).
    int   substeps          = 3;        ///< Number of simulation substeps per rendered frame.
    float dt                = 1.0f / 60.0f; ///< Frame delta time in seconds (subdivided by substeps internally).
    float gravity           = 9.81f;    ///< Gravity magnitude (m/s^2), applied along the container's down axis.
    float vorticity_epsilon = 0.0f;     ///< Vorticity confinement strength (0 = disabled).
    float viscosity_c       = 0.005f;   ///< XSPH artificial viscosity coefficient [0..1]. Higher values produce more cohesive, viscous fluid.

    // --- Tensile instability correction (Monaghan 2000) ---

    float scorr_k           = 0.1f;     ///< Strength of the artificial pressure term that prevents particle clustering.
    float scorr_n           = 4.0f;     ///< Exponent for the kernel ratio in the tensile correction.
    float scorr_dq          = 0.2f;     ///< Reference distance for the correction kernel, as a fraction of h.

    // --- Boundary and volume ---

    float fill_level        = 0.35f;    ///< Initial container fill fraction [0, 1] used during particle seeding.
    float friction           = 0.3f;    ///< Tangential friction coefficient applied at container boundaries [0, 1].
    float max_velocity_factor = 0.1f;   ///< Velocity clamping threshold: |v| < factor * h / dt_substep.
    float adhesion            = 0.0f;   ///< Wall adhesion strength [0, 1]. Non-zero values create a meniscus (contact angle effect).

    // --- DFSPH convergence parameters ---

    int   max_density_iterations    = 8;     ///< Maximum iterations for the constant-density pressure correction loop.
    int   max_divergence_iterations = 8;     ///< Maximum iterations for the divergence-free velocity correction loop.
    float density_error_threshold   = 0.01f; ///< Convergence criterion: avg |rho* - rho0| / rho0.
    float divergence_error_threshold = 0.01f; ///< Convergence criterion: avg |div(v)| relative to a reference scale.

    // --- Splash / surface detection parameters ---

    uint32_t splash_full_nbrs  = 25;  ///< Neighbor count at which a particle is considered fully interior (receives full pressure correction).
    uint32_t splash_min_nbrs   = 12;  ///< Below this neighbor count, pressure correction is attenuated to zero (particle is nearly detached).
    uint32_t surface_threshold = 20;  ///< Particles with neighbor count <= this are classified as surface particles.
    float    splash_boost      = 0.5f; ///< Outward velocity boost magnitude applied at impact zones [0, 2].
    float    splash_speed_min  = 0.3f; ///< Minimum inward speed (m/s) required to trigger a splash boost.
};

} // namespace sloshing
