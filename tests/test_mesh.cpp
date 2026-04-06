/**
 * @file test_mesh.cpp
 * @brief TDD tests for OBJ mesh loading.
 */
#include <gtest/gtest.h>
#include "geometry/mesh.h"

static const std::string ASSETS = ASSET_DIR "/";

TEST(Mesh, LoadBunny) {
    sloshing::Mesh mesh;
    ASSERT_TRUE(mesh.load_obj(ASSETS + "bunny.obj"));
    EXPECT_EQ(mesh.vertex_count(), 14290u);
    EXPECT_EQ(mesh.triangle_count(), 28576u);
}

TEST(Mesh, LoadFertility) {
    sloshing::Mesh mesh;
    ASSERT_TRUE(mesh.load_obj(ASSETS + "fertility.obj"));
    EXPECT_EQ(mesh.vertex_count(), 13422u);
    EXPECT_EQ(mesh.triangle_count(), 26856u);
}

TEST(Mesh, LoadPretzel) {
    sloshing::Mesh mesh;
    ASSERT_TRUE(mesh.load_obj(ASSETS + "prezel.obj"));
    EXPECT_EQ(mesh.vertex_count(), 6910u);
    EXPECT_EQ(mesh.triangle_count(), 13824u);
}

TEST(Mesh, BoundingBox) {
    sloshing::Mesh mesh;
    ASSERT_TRUE(mesh.load_obj(ASSETS + "bunny.obj"));
    // Bounding box should be reasonable (not degenerate)
    glm::vec3 size = mesh.bounding_box.size();
    EXPECT_GT(size.x, 0.1f);
    EXPECT_GT(size.y, 0.1f);
    EXPECT_GT(size.z, 0.1f);
}

TEST(Mesh, NormalsComputed) {
    sloshing::Mesh mesh;
    ASSERT_TRUE(mesh.load_obj(ASSETS + "bunny.obj"));
    EXPECT_EQ(mesh.normals.size(), mesh.vertices.size());
    // Normals should be unit length
    for (size_t i = 0; i < std::min(mesh.normals.size(), size_t(100)); ++i) {
        float len = glm::length(mesh.normals[i]);
        EXPECT_NEAR(len, 1.0f, 0.01f) << "Normal " << i << " has length " << len;
    }
}

TEST(Mesh, LoadNonexistent) {
    sloshing::Mesh mesh;
    EXPECT_FALSE(mesh.load_obj("nonexistent.obj"));
}
