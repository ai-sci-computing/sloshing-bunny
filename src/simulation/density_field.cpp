/**
 * @file density_field.cpp
 * @brief Evaluates SPH density on a grid for Marching Cubes surface extraction.
 */
#include "simulation/density_field.h"
#include "simulation/kernels.h"
#include <algorithm>
#include <thread>

namespace sloshing {

void DensityField::smooth_pass(const glm::vec3* src, glm::vec3* dst,
                                uint32_t count, float smoothing_radius) {
    float h = smoothing_radius;
    float h2 = h * h;

    hash_ = SpatialHash(h);
    hash_.build(src, count);

    unsigned int num_threads = std::max(1u, std::thread::hardware_concurrency());

    auto smooth_range = [&](uint32_t begin, uint32_t end) {
        std::vector<uint32_t> nbrs;
        for (uint32_t i = begin; i < end; ++i) {
            nbrs.clear();
            hash_.query(src[i], h, src, count, nbrs);

            glm::vec3 weighted_pos(0.0f);
            float total_weight = 0.0f;

            for (uint32_t j : nbrs) {
                glm::vec3 diff = src[i] - src[j];
                float r2 = glm::dot(diff, diff);
                if (r2 < h2) {
                    float w = kernels::poly6(r2, h);
                    weighted_pos += w * src[j];
                    total_weight += w;
                }
            }

            if (total_weight > 1e-10f) {
                dst[i] = weighted_pos / total_weight;
            } else {
                dst[i] = src[i];
            }
        }
    };

    if (num_threads <= 1 || count <= 1) {
        smooth_range(0, count);
    } else {
        unsigned int nt = std::min(num_threads, count);
        std::vector<std::thread> threads(nt);
        uint32_t chunk = count / nt;
        uint32_t remainder = count % nt;
        uint32_t start = 0;
        for (unsigned int t = 0; t < nt; ++t) {
            uint32_t end = start + chunk + (t < remainder ? 1 : 0);
            threads[t] = std::thread(smooth_range, start, end);
            start = end;
        }
        for (auto& th : threads) th.join();
    }
}

void DensityField::smooth_positions(const glm::vec3* raw, uint32_t count,
                                     float smoothing_radius, int passes) {
    smoothed_pos_.resize(count);
    smooth_tmp_.resize(count);

    // First pass: raw -> smoothed
    smooth_pass(raw, smoothed_pos_.data(), count, smoothing_radius);

    // Subsequent passes: ping-pong between smoothed and tmp
    for (int p = 1; p < passes; ++p) {
        if (p % 2 == 1) {
            smooth_pass(smoothed_pos_.data(), smooth_tmp_.data(), count, smoothing_radius);
        } else {
            smooth_pass(smooth_tmp_.data(), smoothed_pos_.data(), count, smoothing_radius);
        }
    }

    // Ensure result is in smoothed_pos_
    if (passes > 1 && (passes - 1) % 2 == 1) {
        std::swap(smoothed_pos_, smooth_tmp_);
    }
}

void DensityField::evaluate(const glm::vec3* positions, uint32_t count,
                            float smoothing_radius, const AABB& bounds,
                            float cell_size, MCGrid& grid,
                            const SDF* sdf, float rest_density,
                            float temporal_blend, int smooth_passes) {
    if (count == 0) return;

    float h = smoothing_radius;

    // Position smoothing (reduced or skipped with anisotropic kernels)
    const glm::vec3* pos;
    if (smooth_passes > 0) {
        smooth_positions(positions, count, h, smooth_passes);
        pos = smoothed_pos_.data();
    } else {
        pos = positions;
    }

    // Rebuild spatial hash from (possibly smoothed) positions for grid evaluation.
    hash_ = SpatialHash(h);
    hash_.build(pos, count);

    // Pad bounds by smoothing radius so the iso-surface is fully contained.
    AABB padded = bounds.padded(h);
    glm::vec3 size = padded.size();

    // Compute grid resolution from cell size.
    glm::ivec3 res;
    res.x = std::max(2, static_cast<int>(std::ceil(size.x / cell_size)) + 1);
    res.y = std::max(2, static_cast<int>(std::ceil(size.y / cell_size)) + 1);
    res.z = std::max(2, static_cast<int>(std::ceil(size.z / cell_size)) + 1);

    grid.resolution = res;
    grid.origin = padded.min;
    grid.cell_size = glm::vec3(cell_size);

    uint32_t total = static_cast<uint32_t>(res.x) * res.y * res.z;
    grid.values.assign(total, 0.0f);

    unsigned int num_threads = std::max(1u, std::thread::hardware_concurrency());
    int nz = res.z;

    float wall_range = h;  // full kernel radius for smooth wall transition
    float h2 = h * h;

    auto evaluate_slices = [&](int z_begin, int z_end) {
        std::vector<uint32_t> nbrs;
        for (int iz = z_begin; iz < z_end; ++iz) {
            for (int iy = 0; iy < res.y; ++iy) {
                for (int ix = 0; ix < res.x; ++ix) {
                    glm::vec3 gp = grid.position(ix, iy, iz);

                    nbrs.clear();
                    hash_.query(gp, h, pos, count, nbrs);

                    float rho = 0.0f;
                    for (uint32_t j : nbrs) {
                        glm::vec3 diff = gp - pos[j];
                        float r2 = glm::dot(diff, diff);
                        if (r2 < h2) {
                            rho += kernels::poly6(r2, h);
                        }
                    }

                    // Wall density supplement (DISABLED for debugging collar)
                    // if (sdf && rest_density > 0.0f && rho > 0.0f) {
                    //     ...
                    // }

                    grid.values[grid.index(ix, iy, iz)] = rho;
                }
            }
        }
    };

    if (num_threads <= 1 || nz <= 1) {
        evaluate_slices(0, nz);
    } else {
        unsigned int nt = std::min(static_cast<unsigned int>(nz), num_threads);
        std::vector<std::thread> threads(nt);
        int chunk = nz / static_cast<int>(nt);
        int remainder = nz % static_cast<int>(nt);
        int start = 0;
        for (unsigned int t = 0; t < nt; ++t) {
            int end = start + chunk + (static_cast<int>(t) < remainder ? 1 : 0);
            threads[t] = std::thread(evaluate_slices, start, end);
            start = end;
        }
        for (auto& th : threads) th.join();
    }

    // Temporal smoothing: blend with previous frame.
    bool can_blend = (temporal_blend > 0.0f &&
                      prev_resolution_ == res &&
                      prev_values_.size() == total);
    if (can_blend) {
        float alpha = 1.0f - temporal_blend;
        for (uint32_t i = 0; i < total; ++i) {
            grid.values[i] = alpha * grid.values[i] + temporal_blend * prev_values_[i];
        }
    }

    prev_values_ = grid.values;
    prev_resolution_ = res;
}

void DensityField::evaluate_zhu_bridson(
    const glm::vec3* positions, uint32_t count,
    float smoothing_radius, float particle_radius,
    const AABB& bounds, float cell_size,
    MCGrid& grid, const SDF* container_sdf,
    float temporal_blend)
{
    if (count == 0) return;

    float h = smoothing_radius;
    float h2 = h * h;

    // Build spatial hash
    hash_ = SpatialHash(h);
    hash_.build(positions, count);

    // Setup grid
    AABB padded = bounds.padded(h);
    glm::vec3 size = padded.size();
    glm::ivec3 res;
    res.x = std::max(2, static_cast<int>(std::ceil(size.x / cell_size)) + 1);
    res.y = std::max(2, static_cast<int>(std::ceil(size.y / cell_size)) + 1);
    res.z = std::max(2, static_cast<int>(std::ceil(size.z / cell_size)) + 1);

    grid.resolution = res;
    grid.origin = padded.min;
    grid.cell_size = glm::vec3(cell_size);

    uint32_t total = static_cast<uint32_t>(res.x) * res.y * res.z;
    grid.values.assign(total, -particle_radius);  // default: outside

    unsigned int num_threads = std::max(1u, std::thread::hardware_concurrency());
    int nz = res.z;

    auto evaluate_slices = [&](int z_begin, int z_end) {
        std::vector<uint32_t> nbrs;
        for (int iz = z_begin; iz < z_end; ++iz) {
            for (int iy = 0; iy < res.y; ++iy) {
                for (int ix = 0; ix < res.x; ++ix) {
                    glm::vec3 gp = grid.position(ix, iy, iz);

                    nbrs.clear();
                    hash_.query(gp, h, positions, count, nbrs);

                    if (nbrs.empty()) {
                        grid.values[grid.index(ix, iy, iz)] = -particle_radius;
                        continue;
                    }

                    // Kernel-weighted average position (centroid)
                    glm::vec3 centroid(0.0f);
                    float total_weight = 0.0f;

                    for (uint32_t j : nbrs) {
                        glm::vec3 diff = gp - positions[j];
                        float r2 = glm::dot(diff, diff);
                        if (r2 < h2) {
                            float w = kernels::poly6(r2, h);
                            centroid += w * positions[j];
                            total_weight += w;
                        }
                    }

                    float phi;
                    if (total_weight > 1e-10f) {
                        centroid /= total_weight;
                        float dist = glm::length(gp - centroid);
                        phi = particle_radius - dist;  // positive inside
                    } else {
                        phi = -particle_radius;  // outside
                    }

                    // Clamp against container: fluid can't exist outside container
                    // container_sdf: negative inside, so -container_sdf is positive inside
                    if (container_sdf) {
                        float wall_phi = -container_sdf->sample(gp);
                        phi = std::min(phi, wall_phi);
                    }

                    grid.values[grid.index(ix, iy, iz)] = phi;
                }
            }
        }
    };

    if (num_threads <= 1 || nz <= 1) {
        evaluate_slices(0, nz);
    } else {
        unsigned int nt = std::min(static_cast<unsigned int>(nz), num_threads);
        std::vector<std::thread> threads(nt);
        int chunk = nz / static_cast<int>(nt);
        int remainder = nz % static_cast<int>(nt);
        int start = 0;
        for (unsigned int t = 0; t < nt; ++t) {
            int end = start + chunk + (static_cast<int>(t) < remainder ? 1 : 0);
            threads[t] = std::thread(evaluate_slices, start, end);
            start = end;
        }
        for (auto& th : threads) th.join();
    }

    // Temporal smoothing
    bool can_blend = (temporal_blend > 0.0f &&
                      prev_resolution_ == res &&
                      prev_values_.size() == total);
    if (can_blend) {
        float alpha = 1.0f - temporal_blend;
        for (uint32_t i = 0; i < total; ++i) {
            grid.values[i] = alpha * grid.values[i] + temporal_blend * prev_values_[i];
        }
    }

    prev_values_ = grid.values;
    prev_resolution_ = res;
}

} // namespace sloshing
