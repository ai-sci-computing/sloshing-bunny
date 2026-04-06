/**
 * @file test_sdf.cpp
 * @brief TDD tests for signed distance field.
 */
#include <gtest/gtest.h>
#include "simulation/sdf.h"
#include <cmath>

using namespace sloshing;

/// Test SDF against analytical sphere.
TEST(SDF, SphereSample) {
    SDF sdf;
    glm::vec3 center(0.0f);
    float radius = 0.5f;
    sdf.build_sphere(center, radius, 64);

    // Center should be deeply inside (negative)
    EXPECT_LT(sdf.sample(center), -0.3f);

    // Point on surface should be near zero
    EXPECT_NEAR(sdf.sample(glm::vec3(radius, 0, 0)), 0.0f, 0.05f);

    // Point outside should be positive
    EXPECT_GT(sdf.sample(glm::vec3(1.0f, 0, 0)), 0.2f);

    // Point inside should be negative
    EXPECT_LT(sdf.sample(glm::vec3(0.2f, 0, 0)), 0.0f);
}

/// Gradient should point outward (away from center for a sphere).
TEST(SDF, SphereGradient) {
    SDF sdf;
    glm::vec3 center(0.0f);
    sdf.build_sphere(center, 0.5f, 64);

    // At a point inside, gradient should point outward (roughly +x for point at +x)
    glm::vec3 grad = sdf.gradient(glm::vec3(0.3f, 0, 0));
    EXPECT_GT(grad.x, 0.0f);
    EXPECT_NEAR(grad.y, 0.0f, 0.15f);
    EXPECT_NEAR(grad.z, 0.0f, 0.15f);

    // At -x point, gradient should point in -x
    grad = sdf.gradient(glm::vec3(-0.3f, 0, 0));
    EXPECT_LT(grad.x, 0.0f);
}

/// Trilinear interpolation accuracy.
TEST(SDF, InterpolationAccuracy) {
    SDF sdf;
    glm::vec3 center(0.0f);
    float radius = 0.5f;
    sdf.build_sphere(center, radius, 128);

    // Sample at many random-ish points and compare to analytical
    int errors = 0;
    for (float x = -0.4f; x <= 0.4f; x += 0.1f) {
        for (float y = -0.4f; y <= 0.4f; y += 0.1f) {
            for (float z = -0.4f; z <= 0.4f; z += 0.1f) {
                glm::vec3 p(x, y, z);
                float analytical = glm::length(p) - radius;
                float sampled = sdf.sample(p);
                if (std::abs(sampled - analytical) > 0.02f) errors++;
            }
        }
    }
    // Allow a small fraction of points to exceed tolerance (near surface)
    EXPECT_LT(errors, 10);
}
