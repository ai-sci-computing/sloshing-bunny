/**
 * @file dfsph_solver.cpp
 * @brief Implementation of the Divergence-Free SPH solver.
 *
 * Reference: Bender & Koschier, "Divergence-Free Smoothed Particle
 *            Hydrodynamics", SCA 2015.
 */
#include "simulation/dfsph_solver.h"
#include "simulation/kernels.h"
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <atomic>

namespace sloshing {

// ---------------------------------------------------------------------------
DFSPHSolver::DFSPHSolver(ParticleSystem& particles, const SDF& sdf, const FluidConfig& config)
    : particles_(particles)
    , sdf_(sdf)
    , config_(config)
    , hash_(config.smoothing_radius)
    , pool_(std::max(1u, std::thread::hardware_concurrency()))
{
    compute_rest_density();
}

// ---------------------------------------------------------------------------
// compute_rest_density — same as PBF: sample interior particles
// ---------------------------------------------------------------------------
void DFSPHSolver::compute_rest_density() {
    uint32_t n = particles_.count();
    if (n < 2) return;

    float h = config_.smoothing_radius;
    hash_.build(particles_.positions.data(), n);

    double total_density = 0.0;
    int samples = 0;
    uint32_t step = std::max(1u, n / 50u);
    std::vector<uint32_t> nbrs;

    for (uint32_t i = 0; i < n; i += step) {
        float rho = 0.0f;
        nbrs.clear();
        hash_.query(particles_.positions[i], h, particles_.positions.data(), n, nbrs);
        for (uint32_t j : nbrs) {
            glm::vec3 diff = particles_.positions[i] - particles_.positions[j];
            rho += kernels::poly6(glm::dot(diff, diff), h);
        }
        if (nbrs.size() > 5) {
            total_density += rho;
            samples++;
        }
    }

    if (samples > 0) {
        config_.rest_density = static_cast<float>(total_density / samples);
        std::cout << "Auto rest_density = " << config_.rest_density
                  << " (sampled " << samples << " particles)\n";
    }
}

// ---------------------------------------------------------------------------
void DFSPHSolver::step() {
    float sub_dt = config_.dt / static_cast<float>(config_.substeps);
    for (int s = 0; s < config_.substeps; ++s) {
        substep(sub_dt);
    }
    classify_particles();
    collect_splash_diagnostics();
}

// ---------------------------------------------------------------------------
// substep — DFSPH main loop
// ---------------------------------------------------------------------------
void DFSPHSolver::substep(float dt) {
    uint32_t n = particles_.count();
    if (n == 0) return;

    // Ensure per-particle arrays are sized (no-op if size unchanged)
    if (alpha_.size() != n) {
        alpha_.resize(n, 0.0f);
        kappa_.resize(n, 0.0f);
        kappa_v_.resize(n, 0.0f);
        density_adv_.resize(n, 0.0f);
        div_v_.resize(n, 0.0f);
        surface_normals_.resize(n, glm::vec3(0.0f));
        smoothed_vel_.resize(n);
    }

    // 1. Build neighbors from current positions
    hash_.build(particles_.positions.data(), n);
    build_neighbors(n);

    // 2. Compute densities and alpha factors
    compute_densities_and_alpha();

    // 2b. Cache gradients for correction loops (positions won't change
    //     until advection, so gradients are constant across iterations)
    cache_neighbor_gradients();

    // 2c. Classify particles — spray particles skip pressure correction
    classify_particles();

    // 3. Predict velocities (non-pressure forces)
    predict_velocities(dt);

    // 4. Correct density error (constant density solver)
    correct_density_error(dt);

    // 5. Advect particles
    advect(dt);
    clamp_to_container(particles_.positions);

    // 6. Recompute densities and alpha at new positions using existing neighbors.
    //    Skipping neighbor rebuild: particles move a small fraction of h per
    //    substep, so the neighbor lists are still valid.
    compute_densities_and_alpha();

    // 6b. Recompute gradients at new positions
    cache_neighbor_gradients();

    // 7. Correct divergence error (divergence-free solver)
    correct_divergence_error(dt);

    // 7b. Splash velocity boost at impact zones
    if (config_.splash_boost > 0.0f) {
        apply_splash_boost(dt);
    }

    // 8. Apply XSPH viscosity
    apply_viscosity();

    // 9. Enforce boundaries (velocity reflection + friction)
    enforce_boundary_positions();
}

// ---------------------------------------------------------------------------
// predict_velocities — apply gravity and external forces
// ---------------------------------------------------------------------------
void DFSPHSolver::predict_velocities(float dt) {
    glm::vec3 world_gravity(0.0f, -config_.gravity, 0.0f);
    glm::vec3 local_gravity = glm::inverse(orientation_) * world_gravity;
    glm::vec3 inertial = glm::inverse(orientation_) * (-external_accel_ * 50.0f);
    glm::vec3 total_accel = local_gravity + inertial;

    uint32_t n = particles_.count();
    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            particles_.velocities[i] += dt * total_accel;
        }
    });
}

// ---------------------------------------------------------------------------
// advect — move particles by velocity
// ---------------------------------------------------------------------------
void DFSPHSolver::advect(float dt) {
    uint32_t n = particles_.count();
    float max_vel = config_.max_velocity_factor * config_.smoothing_radius / dt;
    float max_vel2 = max_vel * max_vel;

    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            // Velocity clamping
            float v2 = glm::dot(particles_.velocities[i], particles_.velocities[i]);
            if (v2 > max_vel2) {
                particles_.velocities[i] *= max_vel / std::sqrt(v2);
            }
            particles_.positions[i] += dt * particles_.velocities[i];
        }
    });
}

// ---------------------------------------------------------------------------
// build_neighbors — parallel neighbor query with flat storage
// ---------------------------------------------------------------------------
void DFSPHSolver::build_neighbors(uint32_t n) {
    float h = config_.smoothing_radius;

    neighbor_offsets_.resize(n);
    neighbor_counts_.resize(n);

    unsigned int nt = std::max(1u, std::thread::hardware_concurrency());

    struct ThreadData {
        std::vector<std::vector<uint32_t>> per_particle_nbrs;
    };
    std::vector<ThreadData> thread_data(nt);

    uint32_t chunk = n / nt;
    uint32_t remainder = n % nt;

    std::vector<uint32_t> starts(nt), ends(nt);
    {
        uint32_t s = 0;
        for (unsigned int t = 0; t < nt; ++t) {
            starts[t] = s;
            ends[t] = s + chunk + (t < remainder ? 1 : 0);
            s = ends[t];
        }
    }

    // Use pool for the expensive query phase
    pool_.parallel_for(nt, [&](uint32_t tbegin, uint32_t tend) {
        for (uint32_t t = tbegin; t < tend; ++t) {
            uint32_t begin = starts[t];
            uint32_t end = ends[t];
            thread_data[t].per_particle_nbrs.resize(end - begin);
            for (uint32_t i = begin; i < end; ++i) {
                auto& nbrs = thread_data[t].per_particle_nbrs[i - begin];
                nbrs.clear();
                hash_.query(particles_.positions[i], h,
                            particles_.positions.data(), n, nbrs);
            }
        }
    });

    uint32_t total = 0;
    for (unsigned int t = 0; t < nt; ++t) {
        uint32_t begin = starts[t];
        uint32_t end = ends[t];
        for (uint32_t i = begin; i < end; ++i) {
            auto& nbrs = thread_data[t].per_particle_nbrs[i - begin];
            neighbor_offsets_[i] = total;
            neighbor_counts_[i] = static_cast<uint32_t>(nbrs.size());
            total += neighbor_counts_[i];
        }
    }

    neighbor_data_.resize(total);
    for (unsigned int t = 0; t < nt; ++t) {
        uint32_t begin = starts[t];
        uint32_t end = ends[t];
        for (uint32_t i = begin; i < end; ++i) {
            auto& nbrs = thread_data[t].per_particle_nbrs[i - begin];
            std::copy(nbrs.begin(), nbrs.end(),
                      neighbor_data_.begin() + neighbor_offsets_[i]);
        }
    }
}

// ---------------------------------------------------------------------------
// compute_densities_and_alpha — precompute for both correction loops
//
// Also caches spiky gradients for each neighbor pair into neighbor_grads_.
// These are constant across all correction iterations (positions don't
// change), eliminating redundant sqrt + normalization.
// ---------------------------------------------------------------------------
void DFSPHSolver::compute_densities_and_alpha() {
    uint32_t n = particles_.count();
    float h = config_.smoothing_radius;
    float h2 = h * h;
    float adhesion = config_.adhesion;
    float rho0 = config_.rest_density;
    neighbor_grads_.resize(neighbor_data_.size());
    kernels::SpikyCoeff sc(h);

    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            const glm::vec3 pi = particles_.positions[i];
            uint32_t off = neighbor_offsets_[i];
            uint32_t cnt = neighbor_counts_[i];

            // Compute density
            float rho = 0.0f;
            for (uint32_t k = 0; k < cnt; ++k) {
                glm::vec3 diff = pi - particles_.positions[neighbor_data_[off + k]];
                float r2 = glm::dot(diff, diff);
                if (r2 < h2) {
                    rho += kernels::poly6(r2, h);
                }
            }

            // Wall adhesion ghost density
            if (adhesion > 1e-6f) {
                float d = sdf_.sample(pi);
                float wall_dist = -d;
                if (wall_dist > 0.0f && wall_dist < h) {
                    float t = 1.0f - wall_dist / h;
                    rho += adhesion * rho0 * t * t * 0.5f;
                }
            }

            particles_.densities[i] = rho;

            // Compute alpha + cache gradients in one pass
            glm::vec3 sum_grad(0.0f);
            float sum_grad2 = 0.0f;

            for (uint32_t k = 0; k < cnt; ++k) {
                uint32_t j = neighbor_data_[off + k];
                if (j == i) {
                    neighbor_grads_[off + k] = glm::vec3(0.0f);
                    continue;
                }
                glm::vec3 diff = pi - particles_.positions[j];
                glm::vec3 grad = kernels::spiky_gradient(diff, sc);
                neighbor_grads_[off + k] = grad;
                sum_grad += grad;
                sum_grad2 += glm::dot(grad, grad);
            }
            sum_grad2 += glm::dot(sum_grad, sum_grad);

            if (sum_grad2 < 1e-6f) {
                alpha_[i] = 0.0f;
            } else {
                alpha_[i] = 1.0f / sum_grad2;
            }

            // Store outward surface normal
            float sg_len = glm::length(sum_grad);
            surface_normals_[i] = (sg_len > 1e-8f)
                ? sum_grad / sg_len : glm::vec3(0.0f);
        }
    });
}

// cache_neighbor_gradients is now merged into compute_densities_and_alpha
void DFSPHSolver::cache_neighbor_gradients() {
    // No-op: gradients are cached during compute_densities_and_alpha().
    // Kept as a function to maintain the substep call structure.
}

// ---------------------------------------------------------------------------
// correct_density_error — constant density solver
//
// Uses cached gradients from cache_neighbor_gradients().
// Convergence check uses density_adv_ computed during kappa phase
// (no recomputation needed).
// ---------------------------------------------------------------------------
void DFSPHSolver::correct_density_error(float dt) {
    uint32_t n = particles_.count();
    float rho0 = config_.rest_density;
    const float omega = 0.5f;

    // Warm-start: apply stored kappa from previous substep
    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            if (kappa_[i] == 0.0f) continue;
            if (particles_.types[i] == ParticleType::Spray) continue;
            uint32_t off = neighbor_offsets_[i];
            uint32_t cnt = neighbor_counts_[i];
            bool is_surface = (cnt <= config_.surface_threshold);

            glm::vec3 dv(0.0f);
            for (uint32_t k = 0; k < cnt; ++k) {
                uint32_t j = neighbor_data_[off + k];
                if (j == i) continue;
                const glm::vec3& grad = neighbor_grads_[off + k];
                if (is_surface) {
                    dv += kappa_[i] * grad;
                } else {
                    dv += (kappa_[i] + kappa_[j]) * grad;
                }
            }
            particles_.velocities[i] -= omega * dt * dv;
        }
    });
    project_boundary_velocities();

    for (int iter = 0; iter < config_.max_density_iterations; ++iter) {
        last_density_iters_ = iter + 1;

        // Compute predicted density change and kappa
        pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
            for (uint32_t i = begin; i < end; ++i) {
                const glm::vec3 vi = particles_.velocities[i];
                uint32_t off = neighbor_offsets_[i];
                uint32_t cnt = neighbor_counts_[i];

                float drho = 0.0f;
                for (uint32_t k = 0; k < cnt; ++k) {
                    uint32_t j = neighbor_data_[off + k];
                    if (j == i) continue;
                    drho += glm::dot(vi - particles_.velocities[j],
                                     neighbor_grads_[off + k]);
                }

                float rho_adv = particles_.densities[i] + dt * drho;
                density_adv_[i] = rho_adv;

                if (particles_.types[i] == ParticleType::Spray) {
                    kappa_[i] = 0.0f;
                } else if (alpha_[i] > 0.0f && dt > 1e-10f) {
                    float error = std::max(rho_adv - rho0, 0.0f);
                    kappa_[i] = error * alpha_[i] / (dt * dt);
                    // Attenuate for surface particles
                    if (cnt < config_.splash_full_nbrs) {
                        float completeness = std::clamp(
                            float(cnt) - float(config_.splash_min_nbrs),
                            0.0f,
                            float(config_.splash_full_nbrs - config_.splash_min_nbrs))
                            / float(config_.splash_full_nbrs - config_.splash_min_nbrs);
                        kappa_[i] *= completeness;
                    }
                } else {
                    kappa_[i] = 0.0f;
                }
            }
        });

        // Apply velocity correction
        pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
            for (uint32_t i = begin; i < end; ++i) {
                if (particles_.types[i] == ParticleType::Spray) continue;
                uint32_t off = neighbor_offsets_[i];
                uint32_t cnt = neighbor_counts_[i];
                bool is_surface = (cnt <= config_.surface_threshold);

                glm::vec3 dv(0.0f);
                for (uint32_t k = 0; k < cnt; ++k) {
                    uint32_t j = neighbor_data_[off + k];
                    if (j == i) continue;
                    const glm::vec3& grad = neighbor_grads_[off + k];
                    if (is_surface) {
                        dv += kappa_[i] * grad;
                    } else {
                        dv += (kappa_[i] + kappa_[j]) * grad;
                    }
                }
                particles_.velocities[i] -= omega * dt * dv;
            }
        });

        project_boundary_velocities();

        // Convergence check: use already-computed density_adv_ (parallel reduction)
        std::atomic<int64_t> total_error_fixed{0};
        pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
            double local_err = 0.0;
            for (uint32_t i = begin; i < end; ++i) {
                local_err += std::abs(density_adv_[i] / rho0 - 1.0f);
            }
            // Fixed-point: multiply by 1e6 to preserve precision in integer atomic
            total_error_fixed.fetch_add(
                static_cast<int64_t>(local_err * 1e6),
                std::memory_order_relaxed);
        });
        float avg_error = static_cast<float>(
            total_error_fixed.load(std::memory_order_relaxed) * 1e-6 / n);
        if (avg_error < config_.density_error_threshold) {
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// correct_divergence_error — divergence-free solver
//
// Uses cached gradients. Divergence values from the kappa phase are
// stored in div_v_ for the convergence check (avoids full recomputation).
// ---------------------------------------------------------------------------
void DFSPHSolver::correct_divergence_error(float dt) {
    uint32_t n = particles_.count();
    float rho0 = config_.rest_density;
    const float omega = 0.5f;

    // Warm-start
    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            if (kappa_v_[i] == 0.0f) continue;
            uint32_t off = neighbor_offsets_[i];
            uint32_t cnt = neighbor_counts_[i];

            glm::vec3 dv(0.0f);
            for (uint32_t k = 0; k < cnt; ++k) {
                uint32_t j = neighbor_data_[off + k];
                if (j == i) continue;
                dv += (kappa_v_[i] + kappa_v_[j]) * neighbor_grads_[off + k];
            }
            particles_.velocities[i] -= omega * dt * dv;
        }
    });
    project_boundary_velocities();

    for (int iter = 0; iter < config_.max_divergence_iterations; ++iter) {
        last_div_iters_ = iter + 1;

        // Compute divergence and kappa_v, cache div_v for convergence check
        pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
            for (uint32_t i = begin; i < end; ++i) {
                const glm::vec3 vi = particles_.velocities[i];
                uint32_t off = neighbor_offsets_[i];
                uint32_t cnt = neighbor_counts_[i];

                float div_v = 0.0f;
                for (uint32_t k = 0; k < cnt; ++k) {
                    uint32_t j = neighbor_data_[off + k];
                    if (j == i) continue;
                    div_v += glm::dot(vi - particles_.velocities[j],
                                      neighbor_grads_[off + k]);
                }
                div_v_[i] = div_v;

                if (alpha_[i] > 0.0f && dt > 1e-10f) {
                    bool is_surface = (cnt <= config_.surface_threshold);
                    if (is_surface && div_v > 0.0f) {
                        kappa_v_[i] = 0.0f;
                    } else {
                        kappa_v_[i] = div_v * alpha_[i] / dt;
                        if (cnt < config_.splash_full_nbrs) {
                            float completeness = std::clamp(
                                float(cnt) - float(config_.splash_min_nbrs),
                                0.0f,
                                float(config_.splash_full_nbrs - config_.splash_min_nbrs))
                                / float(config_.splash_full_nbrs - config_.splash_min_nbrs);
                            kappa_v_[i] *= completeness;
                        }
                    }
                } else {
                    kappa_v_[i] = 0.0f;
                }
            }
        });

        // Apply velocity correction
        pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
            for (uint32_t i = begin; i < end; ++i) {
                if (particles_.types[i] == ParticleType::Spray) continue;
                uint32_t off = neighbor_offsets_[i];
                uint32_t cnt = neighbor_counts_[i];
                bool is_surface = (cnt <= config_.surface_threshold);

                glm::vec3 dv(0.0f);
                for (uint32_t k = 0; k < cnt; ++k) {
                    uint32_t j = neighbor_data_[off + k];
                    if (j == i) continue;
                    const glm::vec3& grad = neighbor_grads_[off + k];
                    if (is_surface) {
                        dv += kappa_v_[i] * grad;
                    } else {
                        dv += (kappa_v_[i] + kappa_v_[j]) * grad;
                    }
                }
                particles_.velocities[i] -= omega * dt * dv;
            }
        });

        project_boundary_velocities();

        // Convergence check: use cached div_v_ (parallel reduction)
        std::atomic<int64_t> total_div_fixed{0};
        pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
            double local_div = 0.0;
            for (uint32_t i = begin; i < end; ++i) {
                local_div += std::abs(div_v_[i]);
            }
            total_div_fixed.fetch_add(
                static_cast<int64_t>(local_div * 1e6),
                std::memory_order_relaxed);
        });
        float avg_div = static_cast<float>(
            total_div_fixed.load(std::memory_order_relaxed) * 1e-6 / n);
        if (avg_div / rho0 < config_.divergence_error_threshold) {
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// project_boundary_velocities — kill outward-normal velocity near walls
// ---------------------------------------------------------------------------
void DFSPHSolver::project_boundary_velocities() {
    uint32_t n = particles_.count();
    float margin = config_.particle_radius;

    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            float d = sdf_.sample(particles_.positions[i]);
            float wall_dist = -d;
            if (wall_dist > 0.0f && wall_dist < margin) {
                glm::vec3 grad = sdf_.gradient(particles_.positions[i]);
                float glen = glm::length(grad);
                if (glen > 1e-8f) {
                    glm::vec3 normal = grad / glen;
                    float vn = glm::dot(particles_.velocities[i], normal);
                    if (vn > 0.0f) {
                        particles_.velocities[i] -= vn * normal;
                    }
                }
            }
        }
    });
}

// ---------------------------------------------------------------------------
// clamp_to_container
// ---------------------------------------------------------------------------
void DFSPHSolver::clamp_to_container(std::vector<glm::vec3>& pos) {
    uint32_t n = static_cast<uint32_t>(pos.size());
    const AABB& bounds = sdf_.bounds();

    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            pos[i] = glm::clamp(pos[i], bounds.min, bounds.max);

            float d = sdf_.sample(pos[i]);
            if (d > 0.0f) {
                glm::vec3 grad = sdf_.gradient(pos[i]);
                float glen = glm::length(grad);
                if (glen > 1e-8f) {
                    float margin = config_.particle_radius * 0.25f;
                    pos[i] -= (d + margin) * (grad / glen);
                }
            }
        }
    });
}

// ---------------------------------------------------------------------------
// enforce_boundary_positions
// ---------------------------------------------------------------------------
void DFSPHSolver::enforce_boundary_positions() {
    uint32_t n = particles_.count();
    float margin = config_.particle_radius * 0.25f;
    const AABB& bounds = sdf_.bounds();

    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            glm::vec3& pos = particles_.positions[i];
            pos = glm::clamp(pos, bounds.min, bounds.max);

            float d = sdf_.sample(pos);
            if (d > 0.0f) {
                glm::vec3 grad = sdf_.gradient(pos);
                float glen = glm::length(grad);
                if (glen > 1e-8f) {
                    glm::vec3 normal = grad / glen;
                    pos -= (d + margin) * normal;

                    float vn = glm::dot(particles_.velocities[i], normal);
                    if (vn > 0.0f) {
                        particles_.velocities[i] -= vn * normal;
                        particles_.velocities[i] *= (1.0f - config_.friction);
                    }
                }
            }
        }
    });
}

// ---------------------------------------------------------------------------
// apply_viscosity — XSPH damping (reuses member buffer)
// ---------------------------------------------------------------------------
void DFSPHSolver::apply_viscosity() {
    uint32_t n = particles_.count();
    float h = config_.smoothing_radius;
    float c = config_.viscosity_c;

    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            glm::vec3 avg(0.0f);
            uint32_t off = neighbor_offsets_[i];
            uint32_t cnt = neighbor_counts_[i];
            float rho_i = particles_.densities[i];
            if (rho_i < 1e-6f) rho_i = config_.rest_density;

            for (uint32_t k = 0; k < cnt; ++k) {
                uint32_t j = neighbor_data_[off + k];
                if (j == i) continue;
                glm::vec3 diff = particles_.positions[i] - particles_.positions[j];
                float w = kernels::poly6(glm::dot(diff, diff), h);
                avg += (w / rho_i) * (particles_.velocities[j] - particles_.velocities[i]);
            }
            if (particles_.types[i] == ParticleType::Spray)
                smoothed_vel_[i] = particles_.velocities[i];
            else
                smoothed_vel_[i] = particles_.velocities[i] + c * avg;
        }
    });

    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            particles_.velocities[i] = smoothed_vel_[i];
        }
    });
}

// ---------------------------------------------------------------------------
// classify_particles — tag each particle as Bulk or Spray
// ---------------------------------------------------------------------------
void DFSPHSolver::classify_particles() {
    uint32_t n = particles_.count();
    particles_.types.resize(n);

    uint32_t neighbor_threshold = config_.surface_threshold;
    constexpr float speed_threshold = 0.5f;
    float speed_threshold2 = speed_threshold * speed_threshold;

    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        for (uint32_t i = begin; i < end; ++i) {
            uint32_t nbr_count = neighbor_counts_[i];
            float v2 = glm::dot(particles_.velocities[i], particles_.velocities[i]);

            if (nbr_count <= neighbor_threshold && v2 > speed_threshold2) {
                particles_.types[i] = ParticleType::Spray;
            } else {
                particles_.types[i] = ParticleType::Bulk;
            }
        }
    });
}

// ---------------------------------------------------------------------------
// apply_splash_boost — velocity kick at impact zones
// ---------------------------------------------------------------------------
void DFSPHSolver::apply_splash_boost(float dt) {
    uint32_t n = particles_.count();
    float boost = config_.splash_boost;
    float speed_min = config_.splash_speed_min;
    float speed_min2 = speed_min * speed_min;
    uint32_t surf_thresh = config_.surface_threshold;
    std::atomic<uint32_t> boosted{0};

    pool_.parallel_for(n, [&](uint32_t begin, uint32_t end) {
        uint32_t local_boosted = 0;
        for (uint32_t i = begin; i < end; ++i) {
            if (particles_.types[i] == ParticleType::Spray) continue;
            uint32_t cnt = neighbor_counts_[i];
            if (cnt > surf_thresh) continue;

            const glm::vec3& ni = surface_normals_[i];
            if (glm::dot(ni, ni) < 0.5f) continue;

            const glm::vec3& vi = particles_.velocities[i];
            float speed2 = glm::dot(vi, vi);
            if (speed2 < speed_min2) continue;

            float v_inward = -glm::dot(vi, ni);
            if (v_inward <= 0.0f) continue;

            float deficiency = 1.0f - float(cnt) / float(surf_thresh);
            particles_.velocities[i] += boost * v_inward * deficiency * ni;
            ++local_boosted;
        }
        boosted.fetch_add(local_boosted, std::memory_order_relaxed);
    });
    splash_diag_.num_boosted = boosted.load(std::memory_order_relaxed);
}

// ---------------------------------------------------------------------------
// collect_splash_diagnostics — gather per-frame stats for tuning
//
// Uses cached div_v_ from the last divergence correction (no recomputation).
// ---------------------------------------------------------------------------
void DFSPHSolver::collect_splash_diagnostics() {
    uint32_t n = particles_.count();
    if (n == 0) { splash_diag_ = {}; return; }

    uint32_t num_surface = 0, num_spray = 0;
    float max_surface_speed = 0.0f;
    double total_completeness = 0.0;
    float max_atten = 0.0f;
    float max_div_surface = 0.0f;
    double total_surface_speed = 0.0;

    uint32_t full = config_.splash_full_nbrs;
    uint32_t minN = config_.splash_min_nbrs;
    float range = float(full - minN);

    for (uint32_t i = 0; i < n; ++i) {
        uint32_t cnt = neighbor_counts_[i];
        bool is_surface = (cnt <= config_.surface_threshold);

        if (particles_.types[i] == ParticleType::Spray) {
            ++num_spray;
        }

        if (is_surface) {
            ++num_surface;
            float speed2 = glm::dot(particles_.velocities[i], particles_.velocities[i]);
            float speed = std::sqrt(speed2);
            if (speed > max_surface_speed) max_surface_speed = speed;
            total_surface_speed += speed;

            float completeness = (range > 0.0f)
                ? std::clamp((float(cnt) - float(minN)) / range, 0.0f, 1.0f)
                : 1.0f;
            total_completeness += completeness;
            max_atten = std::max(max_atten, 1.0f - completeness);

            // Use cached divergence
            if (i < div_v_.size() && div_v_[i] > max_div_surface)
                max_div_surface = div_v_[i];
        }
    }

    splash_diag_.num_surface       = num_surface;
    splash_diag_.num_spray         = num_spray;
    splash_diag_.max_surface_speed = max_surface_speed;
    splash_diag_.avg_completeness  = num_surface > 0
        ? float(total_completeness / num_surface) : 1.0f;
    splash_diag_.max_kappa_atten   = max_atten;
    splash_diag_.max_div_surface   = max_div_surface;
    splash_diag_.avg_surface_speed = num_surface > 0
        ? float(total_surface_speed / num_surface) : 0.0f;
}

} // namespace sloshing
