/**
 * @file mc_renderer.cpp
 * @brief Renders Marching Cubes water surface with realistic shading.
 */
#include "rendering/mc_renderer.h"
#include <glm/gtc/type_ptr.hpp>

namespace sloshing {

MCRenderer::~MCRenderer() {
    if (vao_) glDeleteVertexArrays(1, &vao_);
    if (vbo_) glDeleteBuffers(1, &vbo_);
    if (ebo_) glDeleteBuffers(1, &ebo_);
}

void MCRenderer::init() {
    shader_.load("shaders/mc_water.vert", "shaders/mc_water.frag");

    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vbo_);
    glGenBuffers(1, &ebo_);

    glBindVertexArray(vao_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);

    // Position (location 0)
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    // Normal (location 1)
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);
    initialized_ = true;
}

void MCRenderer::update_mesh(const MCMesh& mesh) {
    if (!initialized_ || mesh.vertices.empty()) {
        index_count_ = 0;
        return;
    }

    // Interleave position + normal into a single buffer.
    struct Vertex { glm::vec3 pos; glm::vec3 normal; };
    std::vector<Vertex> verts(mesh.vertices.size());
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        verts[i] = {mesh.vertices[i], mesh.normals[i]};
    }

    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(verts.size() * sizeof(Vertex)),
                 verts.data(), GL_DYNAMIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(mesh.indices.size() * sizeof(uint32_t)),
                 mesh.indices.data(), GL_DYNAMIC_DRAW);

    index_count_ = static_cast<uint32_t>(mesh.indices.size());
}

void MCRenderer::render(const glm::mat4& model, const glm::mat4& view,
                        const glm::mat4& projection,
                        GLuint scene_texture, GLuint container_depth,
                        GLuint env_cubemap, int viewport_w, int viewport_h,
                        const glm::vec3& light_dir) {
    if (!initialized_ || index_count_ == 0) return;

    shader_.use();
    shader_.set_mat4("model", model);
    shader_.set_mat4("view", view);
    shader_.set_mat4("projection", projection);
    shader_.set_mat4("invView", glm::inverse(view));
    shader_.set_vec3("waterColor", water_color);
    shader_.set_float("waterAbsorption", water_absorption);
    shader_.set_vec3("lightDirection", light_dir);
    // viewport is a vec2 in the shader
    GLint loc = glGetUniformLocation(shader_.id(), "viewport");
    glUniform2f(loc, static_cast<float>(viewport_w), static_cast<float>(viewport_h));

    // Bind textures
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, scene_texture);
    shader_.set_int("sceneTex", 0);

    glActiveTexture(GL_TEXTURE1);
    if (container_depth) {
        glBindTexture(GL_TEXTURE_2D, container_depth);
        shader_.set_int("hasContainerDepth", 1);
    } else {
        shader_.set_int("hasContainerDepth", 0);
    }
    shader_.set_int("containerDepthTex", 1);

    glActiveTexture(GL_TEXTURE2);
    if (env_cubemap) {
        glBindTexture(GL_TEXTURE_CUBE_MAP, env_cubemap);
        shader_.set_int("hasEnvMap", 1);
    } else {
        shader_.set_int("hasEnvMap", 0);
    }
    shader_.set_int("envMap", 2);

    glBindVertexArray(vao_);
    glEnable(GL_DEPTH_TEST);
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(index_count_),
                   GL_UNSIGNED_INT, nullptr);
    glBindVertexArray(0);
}

} // namespace sloshing
