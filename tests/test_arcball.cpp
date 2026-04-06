/**
 * @file test_arcball.cpp
 * @brief TDD tests for arcball rotation.
 */
#include <gtest/gtest.h>
#include "interaction/arcball.h"

using namespace sloshing;

/// No drag should yield identity orientation.
TEST(Arcball, InitialIdentity) {
    Arcball arcball;
    glm::quat q = arcball.orientation();
    EXPECT_NEAR(q.w, 1.0f, 1e-5f);
    EXPECT_NEAR(q.x, 0.0f, 1e-5f);
    EXPECT_NEAR(q.y, 0.0f, 1e-5f);
    EXPECT_NEAR(q.z, 0.0f, 1e-5f);
}

/// Drag from center to right edge should produce a rotation around Y.
TEST(Arcball, HorizontalDrag) {
    Arcball arcball;
    arcball.set_screen_size(800, 600);
    arcball.begin_drag(400, 300); // center
    arcball.end_drag(800, 300);   // right edge

    glm::quat q = arcball.orientation();
    // Should not be identity anymore
    EXPECT_LT(std::abs(q.w), 0.99f);
    // Should be normalized
    float len = glm::length(q);
    EXPECT_NEAR(len, 1.0f, 1e-4f);
}

/// Reset should return to identity.
TEST(Arcball, Reset) {
    Arcball arcball;
    arcball.set_screen_size(800, 600);
    arcball.begin_drag(400, 300);
    arcball.end_drag(600, 300);
    arcball.reset();

    glm::quat q = arcball.orientation();
    EXPECT_NEAR(q.w, 1.0f, 1e-5f);
}

/// Quaternion should always be normalized after drag.
TEST(Arcball, NormalizedAfterDrag) {
    Arcball arcball;
    arcball.set_screen_size(800, 600);

    for (int i = 0; i < 50; ++i) {
        arcball.begin_drag(100.0f + i * 10.0f, 200.0f);
        arcball.end_drag(110.0f + i * 10.0f, 210.0f);
        float len = glm::length(arcball.orientation());
        EXPECT_NEAR(len, 1.0f, 1e-3f);
    }
}
