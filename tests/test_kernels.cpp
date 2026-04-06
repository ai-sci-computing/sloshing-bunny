/**
 * @file test_kernels.cpp
 * @brief TDD tests for SPH kernel functions.
 */
#include <gtest/gtest.h>
#include "simulation/kernels.h"
#include <cmath>
#include <numbers>

using namespace sloshing::kernels;

/// Poly6 kernel should return 0 when r >= h.
TEST(Kernels, Poly6ZeroAtBoundary) {
    float h = 0.06f;
    EXPECT_FLOAT_EQ(poly6(h * h, h), 0.0f);
    EXPECT_FLOAT_EQ(poly6(h * h * 1.1f, h), 0.0f);
}

/// Poly6 kernel should be positive for r < h.
TEST(Kernels, Poly6PositiveInside) {
    float h = 0.06f;
    EXPECT_GT(poly6(0.0f, h), 0.0f);
    EXPECT_GT(poly6(0.001f, h), 0.0f);
}

/// Poly6 kernel should be maximal at r = 0.
TEST(Kernels, Poly6MaxAtZero) {
    float h = 0.06f;
    float at_zero = poly6(0.0f, h);
    float at_half = poly6(0.03f * 0.03f, h);
    EXPECT_GT(at_zero, at_half);
}

/// Poly6 should approximately integrate to 1 over 3D (numerical check).
TEST(Kernels, Poly6IntegratesToOne) {
    float h = 1.0f; // use h=1 for easier integration
    int N = 200;
    float dr = h / N;
    float integral = 0.0f;
    for (int i = 0; i < N; ++i) {
        float r = (i + 0.5f) * dr;
        float r2 = r * r;
        integral += poly6(r2, h) * 4.0f * std::numbers::pi_v<float> * r2 * dr;
    }
    EXPECT_NEAR(integral, 1.0f, 0.02f);
}

/// Spiky gradient should point from neighbor toward query (inward).
TEST(Kernels, SpikyGradientDirection) {
    float h = 0.06f;
    glm::vec3 r(0.03f, 0.0f, 0.0f); // vector from j to i
    glm::vec3 grad = spiky_gradient(r, h);
    // Gradient should point in -x direction (pushes particles apart)
    EXPECT_LT(grad.x, 0.0f);
    EXPECT_NEAR(grad.y, 0.0f, 1e-6f);
    EXPECT_NEAR(grad.z, 0.0f, 1e-6f);
}

/// Spiky gradient should be zero at boundary.
TEST(Kernels, SpikyGradientZeroAtBoundary) {
    float h = 0.06f;
    glm::vec3 r(h, 0.0f, 0.0f);
    glm::vec3 grad = spiky_gradient(r, h);
    EXPECT_NEAR(glm::length(grad), 0.0f, 1e-6f);
}

/// Spiky gradient should be zero for zero vector.
TEST(Kernels, SpikyGradientZeroForZero) {
    float h = 0.06f;
    glm::vec3 grad = spiky_gradient(glm::vec3(0.0f), h);
    EXPECT_NEAR(glm::length(grad), 0.0f, 1e-6f);
}

/// Spiky kernel value should be zero at boundary.
TEST(Kernels, SpikyZeroAtBoundary) {
    float h = 0.06f;
    EXPECT_FLOAT_EQ(spiky(h, h), 0.0f);
    EXPECT_FLOAT_EQ(spiky(h * 1.1f, h), 0.0f);
}
