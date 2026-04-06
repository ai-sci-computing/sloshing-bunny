/**
 * @file dfsph_solver.h
 * @brief Divergence-Free SPH solver.
 *
 * Implements the DFSPH algorithm from:
 *   Bender & Koschier, "Divergence-Free Smoothed Particle Hydrodynamics",
 *   Proc. ACM SIGGRAPH / Eurographics SCA, 2015.
 *
 * DFSPH corrects particle velocities (not positions) via two iterative pressure
 * solvers that enforce (1) zero velocity divergence and (2) constant density.
 * A precomputed per-particle alpha factor accelerates convergence, and stiffness
 * values (kappa) are warm-started from the previous frame.
 */
#pragma once

#include "simulation/particle_system.h"
#include "simulation/spatial_hash.h"
#include "simulation/sdf.h"
#include "simulation/fluid_config.h"
#include "simulation/thread_pool.h"
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <functional>

namespace sloshing {

/** @brief Per-frame splash diagnostics for tuning. */
struct SplashDiagnostics {
    uint32_t num_surface    = 0;  ///< Particles with cnt <= surface_threshold.
    uint32_t num_spray      = 0;  ///< Particles classified as Spray.
    float    max_surface_speed = 0.0f; ///< Fastest surface particle (m/s).
    float    avg_completeness  = 0.0f; ///< Mean completeness of surface particles.
    float    max_kappa_atten   = 0.0f; ///< Largest kappa attenuation (1 - completeness).
    float    max_div_surface   = 0.0f; ///< Largest positive divergence at surface.
    float    avg_surface_speed = 0.0f; ///< Mean speed of surface particles.
    uint32_t num_boosted       = 0;    ///< Particles that received a splash boost this frame.
};

/**
 * @class DFSPHSolver
 * @brief Implements the Divergence-Free SPH algorithm with SDF boundary enforcement.
 *
 * DFSPH corrects velocities (not positions) using two pressure solvers:
 * 1. Divergence-free correction — removes velocity divergence
 * 2. Constant density correction — enforces rho = rho0
 *
 * Both converge faster than PBF's position-based constraint loop, producing
 * significantly less particle jitter.
 */
class DFSPHSolver {
public:
    /**
     * @brief Construct the DFSPH solver.
     * @param particles Mutable reference to the particle system (positions, velocities, densities are updated in-place).
     * @param sdf       The container's signed distance field for boundary enforcement.
     * @param config    Simulation parameters (copied; mutable via config()).
     */
    DFSPHSolver(ParticleSystem& particles, const SDF& sdf, const FluidConfig& config = {});

    /** @brief Advance the simulation by one frame. */
    void step();

    /** @brief Set the container orientation (affects gravity direction). */
    void set_orientation(const glm::quat& q) { orientation_ = q; }

    /** @brief Current container orientation. */
    const glm::quat& orientation() const { return orientation_; }

    /** @brief Set external acceleration (from container drag). */
    void set_external_acceleration(const glm::vec3& a) { external_accel_ = a; }

    /** @brief Mutable access to config for GUI tweaking. */
    FluidConfig& config() { return config_; }
    const FluidConfig& config() const { return config_; }

    /** @brief Last frame's splash diagnostics. */
    const SplashDiagnostics& splash_diagnostics() const { return splash_diag_; }

    /**
     * @brief Read-only access to the flat neighbor index buffer.
     *
     * For particle i, neighbors are stored at indices
     * neighbor_data_[neighbor_offsets_[i] .. neighbor_offsets_[i] + neighbor_counts_[i]).
     * This layout is shared with the density field evaluator for surface reconstruction.
     */
    const std::vector<uint32_t>& neighbor_data() const { return neighbor_data_; }

    /// @brief Per-particle start offset into neighbor_data().
    const std::vector<uint32_t>& neighbor_offsets() const { return neighbor_offsets_; }

    /// @brief Per-particle neighbor count.
    const std::vector<uint32_t>& neighbor_counts() const { return neighbor_counts_; }

private:
    /**
     * @brief One-time rest density computation from initial particle configuration.
     *
     * Samples the SPH density estimator at the initial particle positions and takes the
     * average as rho0. This value is never overwritten by GUI config updates.
     */
    void compute_rest_density();

    /**
     * @brief Execute a single simulation substep of duration dt.
     *
     * Pipeline: predict velocities -> build neighbors -> compute densities/alpha ->
     * correct divergence -> advect -> rebuild neighbors -> correct density ->
     * apply viscosity -> classify particles -> enforce boundaries.
     * @param dt Substep time delta (frame dt / substeps).
     */
    void substep(float dt);

    /**
     * @brief Semi-implicit Euler: apply gravity + external forces to velocities.
     * @param dt Substep time delta.
     */
    void predict_velocities(float dt);

    /**
     * @brief Advect particle positions: x += v * dt.
     * @param dt Substep time delta.
     */
    void advect(float dt);

    /**
     * @brief Build the spatial hash and populate flat neighbor lists for n particles.
     *
     * Uses the SpatialHash counting-sort structure; results are stored in
     * neighbor_data_, neighbor_offsets_, and neighbor_counts_.
     * @param n Number of active particles.
     */
    void build_neighbors(uint32_t n);

    /**
     * @brief Compute SPH densities and the DFSPH alpha factor for every particle.
     *
     * alpha_i = -1 / (sum_j |grad W_ij|^2 + |sum_j grad W_ij|^2)
     *
     * The alpha factor is the diagonal preconditioner for the pressure correction;
     * it only depends on particle configuration, not velocities.
     */
    void compute_densities_and_alpha();

    /**
     * @brief Cache spiky kernel gradients for all neighbor pairs.
     *
     * Stored in neighbor_grads_ with the same layout as neighbor_data_.
     * Computing gradients once and reusing them across correction iterations
     * avoids redundant sqrt and normalization.
     */
    void cache_neighbor_gradients();

    /**
     * @brief Iterative divergence-free velocity correction (DFSPH solver 1).
     *
     * Enforces div(v) = 0 by iteratively adjusting velocities using the precomputed
     * alpha factors and warm-started kappa_v values. Converges when the average
     * velocity divergence drops below divergence_error_threshold.
     * @param dt Substep time delta (used to scale the correction magnitude).
     */
    void correct_divergence_error(float dt);

    /**
     * @brief Iterative constant-density correction (DFSPH solver 2).
     *
     * Predicts the density at the next time step (density_adv_) and corrects
     * velocities to enforce rho* = rho0. Warm-starts from kappa_ (stiffness
     * from the previous frame). Converges when the average density error
     * drops below density_error_threshold.
     * @param dt Substep time delta.
     */
    void correct_density_error(float dt);

    /**
     * @brief Project particles back inside the container SDF.
     *
     * Any particle with sdf.sample(p) > 0 is pushed inward along the SDF gradient
     * to the zero isosurface.
     * @param pos Position array to clamp (modified in-place).
     */
    void clamp_to_container(std::vector<glm::vec3>& pos);

    /**
     * @brief Remove the normal component of velocity for particles near boundaries.
     *
     * Prevents particles from penetrating the container wall by zeroing the
     * velocity component pointing into the boundary surface.
     */
    void project_boundary_velocities();

    /**
     * @brief Hard position correction for particles that penetrated the boundary.
     *
     * Pushes any particle with positive SDF value back to the container surface
     * and applies tangential friction.
     */
    void enforce_boundary_positions();

    /**
     * @brief Apply XSPH artificial viscosity to smooth the velocity field.
     *
     * v_i += viscosity_c * sum_j (v_j - v_i) * W(r_ij, h) / rho_j
     *
     * Promotes coherent fluid motion and suppresses high-frequency noise.
     */
    void apply_viscosity();

    /**
     * @brief Classify particles as Bulk or Spray based on neighbor count.
     *
     * Particles near the surface with few neighbors and high velocity are
     * reclassified as Spray for separate rendering (e.g., as point sprites).
     */
    void classify_particles();

    /**
     * @brief Gather per-frame splash statistics into splash_diag_.
     *
     * Collects surface particle counts, speeds, completeness, divergence,
     * and kappa attenuation for diagnostic display and tuning.
     */
    void collect_splash_diagnostics();

    /**
     * @brief Apply outward velocity boost to surface particles at impact zones.
     *
     * When a surface particle is moving inward faster than splash_speed_min,
     * its velocity is boosted outward to simulate splash/spray generation.
     * @param dt Substep time delta.
     */
    void apply_splash_boost(float dt);

    ParticleSystem& particles_;           ///< Reference to the shared particle system.
    const SDF& sdf_;                      ///< Container signed distance field for boundary handling.
    FluidConfig config_;                  ///< Simulation parameters (mutable for GUI tweaking).
    SpatialHash hash_;                    ///< Counting-sort spatial hash for neighbor queries.
    glm::quat orientation_{1.0f, 0.0f, 0.0f, 0.0f}; ///< Container orientation quaternion (rotates gravity).
    glm::vec3 external_accel_{0.0f};     ///< External acceleration from container drag (world space).

    /// Flat neighbor storage (same layout as PBF for cache efficiency).
    std::vector<uint32_t> neighbor_data_;
    std::vector<uint32_t> neighbor_offsets_;
    std::vector<uint32_t> neighbor_counts_;

    /// Cached spiky gradients per neighbor pair (same layout as neighbor_data_).
    /// Computed once per correction phase; reused across all iterations.
    std::vector<glm::vec3> neighbor_grads_;

    /// DFSPH per-particle data.
    std::vector<float> alpha_;       ///< Precomputed alpha factor for pressure solve.
    std::vector<float> kappa_;       ///< Density correction stiffness.
    std::vector<float> kappa_v_;     ///< Divergence correction stiffness.
    std::vector<float> density_adv_; ///< Predicted density (for density correction).
    std::vector<float> div_v_;       ///< Cached velocity divergence (for convergence check).
    std::vector<glm::vec3> surface_normals_; ///< Outward-pointing surface normal (from gradient sum).

    /// Reusable buffer for XSPH viscosity (avoids per-substep allocation).
    std::vector<glm::vec3> smoothed_vel_;

    SplashDiagnostics splash_diag_;

    /// Persistent thread pool (workers created once, reused across all calls).
    ThreadPool pool_;

    /// Per-substep timing (ms), updated each substep, printed periodically.
    float t_nbr1_ms_ = 0, t_dens1_ms_ = 0, t_density_solve_ms_ = 0;
    float t_advect_ms_ = 0, t_nbr2_ms_ = 0, t_dens2_ms_ = 0;
    float t_div_solve_ms_ = 0, t_visc_ms_ = 0;
    int last_density_iters_ = 0, last_div_iters_ = 0;
};

} // namespace sloshing
