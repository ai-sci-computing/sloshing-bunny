/**
 * @file sdf.cpp
 * @brief SDF construction via BVH-accelerated voxelisation with ray-cast sign.
 */
#include "simulation/sdf.h"
#include "geometry/bvh.h"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <thread>
#include <atomic>

namespace sloshing {

void SDF::build(const Mesh& mesh, int resolution, float padding) {
    resolution_ = resolution;
    bounds_ = mesh.bounding_box.padded(padding);

    glm::vec3 sz = bounds_.size();
    cell_size_ = sz / static_cast<float>(resolution_ - 1);
    inv_cell_size_ = 1.0f / cell_size_;

    int total = resolution_ * resolution_ * resolution_;
    grid_.resize(total);

    std::cout << "Building BVH (" << mesh.triangle_count() << " tris)...\n";
    BVH bvh;
    bvh.build(mesh);

    std::cout << "Building SDF (" << resolution_ << "^3 = " << total << " voxels, "
              << std::thread::hardware_concurrency() << " threads)...\n";

    // Multiple ray directions for robust inside/outside test.
    // Using 3 rays + majority vote handles thin geometry where one ray
    // might miss an intersection through a thin wall.
    const glm::vec3 ray_dirs[] = {
        glm::normalize(glm::vec3(0.9f, 0.3f, 0.7f)),
        glm::normalize(glm::vec3(-0.4f, 0.8f, -0.5f)),
        glm::normalize(glm::vec3(0.2f, -0.6f, 0.9f)),
    };
    constexpr int num_rays = 3;

    std::atomic<int> progress{0};
    int num_threads = static_cast<int>(std::thread::hardware_concurrency());
    if (num_threads < 1) num_threads = 1;

    auto worker = [&](int thread_id) {
        for (int iz = thread_id; iz < resolution_; iz += num_threads) {
            for (int iy = 0; iy < resolution_; ++iy) {
                for (int ix = 0; ix < resolution_; ++ix) {
                    glm::vec3 p = bounds_.min + glm::vec3(ix, iy, iz) * cell_size_;

                    // BVH-accelerated closest point → unsigned distance
                    glm::vec3 closest;
                    float dist2 = bvh.closest_point(p, closest);
                    float dist = std::sqrt(dist2);

                    // Majority-vote ray-cast sign: robust for thin geometry
                    int inside_votes = 0;
                    for (int r = 0; r < num_rays; ++r) {
                        int hits = bvh.ray_intersect_count(p, ray_dirs[r]);
                        if (hits % 2 == 1) inside_votes++;
                    }
                    if (inside_votes > num_rays / 2) dist = -dist;

                    grid_[(iz * resolution_ + iy) * resolution_ + ix] = dist;
                }
            }
            int done = ++progress;
            if (done % 16 == 0 || done == resolution_) {
                std::cout << "  SDF: " << done << " / " << resolution_ << " slices\r" << std::flush;
            }
        }
    };

    std::vector<std::thread> threads;
    for (int t = 0; t < num_threads; ++t) {
        threads.emplace_back(worker, t);
    }
    for (auto& t : threads) t.join();

    std::cout << "\nSDF built.\n";
}

void SDF::build_sphere(const glm::vec3& center, float radius, int resolution) {
    resolution_ = resolution;
    float pad = radius * 0.5f;
    bounds_.min = center - glm::vec3(radius + pad);
    bounds_.max = center + glm::vec3(radius + pad);

    glm::vec3 sz = bounds_.size();
    cell_size_ = sz / static_cast<float>(resolution_ - 1);
    inv_cell_size_ = 1.0f / cell_size_;

    int total = resolution_ * resolution_ * resolution_;
    grid_.resize(total);

    for (int iz = 0; iz < resolution_; ++iz) {
        for (int iy = 0; iy < resolution_; ++iy) {
            for (int ix = 0; ix < resolution_; ++ix) {
                glm::vec3 p = bounds_.min + glm::vec3(ix, iy, iz) * cell_size_;
                float dist = glm::length(p - center) - radius;
                grid_[(iz * resolution_ + iy) * resolution_ + ix] = dist;
            }
        }
    }
}

float SDF::sample(const glm::vec3& p) const {
    glm::vec3 g = world_to_grid(p);

    int x0 = static_cast<int>(std::floor(g.x));
    int y0 = static_cast<int>(std::floor(g.y));
    int z0 = static_cast<int>(std::floor(g.z));

    float fx = g.x - x0;
    float fy = g.y - y0;
    float fz = g.z - z0;

    float c000 = at(x0, y0, z0),     c100 = at(x0+1, y0, z0);
    float c010 = at(x0, y0+1, z0),   c110 = at(x0+1, y0+1, z0);
    float c001 = at(x0, y0, z0+1),   c101 = at(x0+1, y0, z0+1);
    float c011 = at(x0, y0+1, z0+1), c111 = at(x0+1, y0+1, z0+1);

    float c00 = c000*(1-fx) + c100*fx;
    float c10 = c010*(1-fx) + c110*fx;
    float c01 = c001*(1-fx) + c101*fx;
    float c11 = c011*(1-fx) + c111*fx;

    float c0 = c00*(1-fy) + c10*fy;
    float c1 = c01*(1-fy) + c11*fy;

    return c0*(1-fz) + c1*fz;
}

glm::vec3 SDF::gradient(const glm::vec3& p) const {
    float dx = cell_size_.x;
    float dy = cell_size_.y;
    float dz = cell_size_.z;

    float gx = sample(p + glm::vec3(dx,0,0)) - sample(p - glm::vec3(dx,0,0));
    float gy = sample(p + glm::vec3(0,dy,0)) - sample(p - glm::vec3(0,dy,0));
    float gz = sample(p + glm::vec3(0,0,dz)) - sample(p - glm::vec3(0,0,dz));

    return glm::vec3(gx, gy, gz) / (2.0f * glm::vec3(dx, dy, dz));
}

glm::vec3 SDF::world_to_grid(const glm::vec3& p) const {
    return (p - bounds_.min) * inv_cell_size_;
}

float SDF::at(int ix, int iy, int iz) const {
    ix = std::clamp(ix, 0, resolution_ - 1);
    iy = std::clamp(iy, 0, resolution_ - 1);
    iz = std::clamp(iz, 0, resolution_ - 1);
    return grid_[(iz * resolution_ + iy) * resolution_ + ix];
}

} // namespace sloshing
