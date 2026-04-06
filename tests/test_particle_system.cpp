/**
 * @file test_particle_system.cpp
 * @brief TDD tests for particle system seeding.
 */
#include <gtest/gtest.h>
#include "simulation/particle_system.h"

using namespace sloshing;

/// Seeded particles should all be inside the SDF.
TEST(ParticleSystem, AllInsideSDF) {
    SDF sdf;
    sdf.build_sphere(glm::vec3(0), 0.5f, 64);

    ParticleSystem ps;
    ps.fill_volume(sdf, 0.5f, 0.02f);
    ASSERT_GT(ps.count(), 0u);

    for (uint32_t i = 0; i < ps.count(); ++i) {
        float d = sdf.sample(ps.positions[i]);
        EXPECT_LT(d, 0.0f)
            << "Particle " << i << " is outside SDF with d=" << d;
    }
}

/// Fill level should produce a reasonable number of particles.
TEST(ParticleSystem, ReasonableCount) {
    SDF sdf;
    sdf.build_sphere(glm::vec3(0), 0.5f, 64);

    ParticleSystem ps;
    ps.fill_volume(sdf, 0.5f, 0.03f);

    // Sphere volume = 4/3 pi r^3 ~ 0.524
    // Half fill ~ 0.26
    // Particle volume ~ (2*0.03)^3 = 2.16e-4
    // Expected ~ 0.26 / 2.16e-4 ~ 1200 (order of magnitude)
    EXPECT_GT(ps.count(), 100u);
    EXPECT_LT(ps.count(), 10000u);
}

/// Clear should remove all particles.
TEST(ParticleSystem, Clear) {
    ParticleSystem ps;
    ps.add(glm::vec3(0));
    ps.add(glm::vec3(1));
    EXPECT_EQ(ps.count(), 2u);
    ps.clear();
    EXPECT_EQ(ps.count(), 0u);
}

/// Resize should set consistent sizes.
TEST(ParticleSystem, Resize) {
    ParticleSystem ps;
    ps.resize(100);
    EXPECT_EQ(ps.count(), 100u);
    EXPECT_EQ(ps.velocities.size(), 100u);
    EXPECT_EQ(ps.densities.size(), 100u);
    EXPECT_EQ(ps.lambdas.size(), 100u);
    EXPECT_EQ(ps.delta_p.size(), 100u);
}
