/**
 * @file particle_system.cpp
 * @brief Implementation of ParticleSystem — particle storage and volume seeding.
 */
#include "simulation/particle_system.h"
#include <random>
#include <iostream>

namespace sloshing {

void ParticleSystem::clear() {
    positions.clear();
    predicted.clear();
    velocities.clear();
    densities.clear();
    lambdas.clear();
    delta_p.clear();
    types.clear();
}

void ParticleSystem::resize(uint32_t n) {
    positions.resize(n);
    predicted.resize(n);
    velocities.resize(n, glm::vec3(0.0f));
    densities.resize(n, 0.0f);
    lambdas.resize(n, 0.0f);
    delta_p.resize(n, glm::vec3(0.0f));
    types.resize(n, ParticleType::Bulk);
}

void ParticleSystem::add(const glm::vec3& pos, const glm::vec3& vel) {
    positions.push_back(pos);
    predicted.push_back(pos);
    velocities.push_back(vel);
    densities.push_back(0.0f);
    lambdas.push_back(0.0f);
    delta_p.push_back(glm::vec3(0.0f));
    types.push_back(ParticleType::Bulk);
}

void ParticleSystem::fill_volume(const SDF& sdf, float fill_level, float particle_radius) {
    clear();

    const AABB& bounds = sdf.bounds();
    float spacing = 2.0f * particle_radius;
    float y_min = bounds.min.y;
    float y_max = bounds.max.y;
    float y_target = y_min + fill_level * (y_max - y_min);

    std::mt19937 rng(42);
    std::uniform_real_distribution<float> jitter(-0.1f * particle_radius, 0.1f * particle_radius);

    int accepted = 0;
    for (float z = bounds.min.z + particle_radius; z < bounds.max.z; z += spacing) {
        for (float y = bounds.min.y + particle_radius; y < y_target; y += spacing) {
            for (float x = bounds.min.x + particle_radius; x < bounds.max.x; x += spacing) {
                glm::vec3 pos(x + jitter(rng), y + jitter(rng), z + jitter(rng));
                float d = sdf.sample(pos);
                if (d < -particle_radius) {
                    add(pos);
                    accepted++;
                }
            }
        }
    }

    std::cout << "Seeded " << accepted << " particles (fill=" << fill_level << ")\n";
}

} // namespace sloshing
