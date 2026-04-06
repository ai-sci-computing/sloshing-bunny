/**
 * @file particle_renderer.cpp
 * @brief Point-sprite particle rendering.
 */
#include "rendering/particle_renderer.h"
#include <glm/gtc/type_ptr.hpp>

namespace sloshing {

static const char* particle_vert = R"(
#version 410 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aVel;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;
uniform float pointScale;
uniform float alpha;

out vec3 vColor;
out float vAlpha;

void main() {
    vec4 viewPos = view * model * vec4(aPos, 1.0);
    gl_Position = projection * viewPos;

    // Point size inversely proportional to depth
    gl_PointSize = pointScale / (-viewPos.z);

    // Color by velocity magnitude (blue = still, white = fast)
    float speed = length(aVel);
    float t = clamp(speed / 5.0, 0.0, 1.0);
    vColor = mix(vec3(0.2, 0.4, 0.8), vec3(0.9, 0.95, 1.0), t);
    vAlpha = alpha;
}
)";

static const char* particle_frag = R"(
#version 410 core
in vec3 vColor;
in float vAlpha;
out vec4 FragColor;

void main() {
    vec2 coord = gl_PointCoord * 2.0 - 1.0;
    float r2 = dot(coord, coord);
    if (r2 > 1.0) discard;

    float shade = 1.0 - r2 * 0.5;
    FragColor = vec4(vColor * shade, vAlpha);
}
)";

ParticleRenderer::~ParticleRenderer() {
    if (vao_) glDeleteVertexArrays(1, &vao_);
    if (vbo_pos_) glDeleteBuffers(1, &vbo_pos_);
    if (vbo_vel_) glDeleteBuffers(1, &vbo_vel_);
}

void ParticleRenderer::init() {
    shader_.compile(particle_vert, particle_frag);

    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vbo_pos_);
    glGenBuffers(1, &vbo_vel_);

    glBindVertexArray(vao_);

    glBindBuffer(GL_ARRAY_BUFFER, vbo_pos_);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), nullptr);
    glEnableVertexAttribArray(0);

    glBindBuffer(GL_ARRAY_BUFFER, vbo_vel_);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), nullptr);
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);
    initialized_ = true;
}

void ParticleRenderer::update(const glm::vec3* positions, const glm::vec3* velocities,
                               uint32_t count) {
    count_ = count;
    if (count == 0) return;

    glBindBuffer(GL_ARRAY_BUFFER, vbo_pos_);
    glBufferData(GL_ARRAY_BUFFER, count * sizeof(glm::vec3), positions, GL_DYNAMIC_DRAW);

    glBindBuffer(GL_ARRAY_BUFFER, vbo_vel_);
    glBufferData(GL_ARRAY_BUFFER, count * sizeof(glm::vec3), velocities, GL_DYNAMIC_DRAW);
}

void ParticleRenderer::draw(const glm::mat4& model, const glm::mat4& view,
                             const glm::mat4& projection, float point_scale) {
    if (!initialized_ || count_ == 0) return;

    shader_.use();
    shader_.set_mat4("model", model);
    shader_.set_mat4("view", view);
    shader_.set_mat4("projection", projection);
    shader_.set_float("pointScale", point_scale);
    shader_.set_float("alpha", 1.0f);

    glEnable(GL_PROGRAM_POINT_SIZE);
    glBindVertexArray(vao_);
    glDrawArrays(GL_POINTS, 0, count_);
    glBindVertexArray(0);
    glDisable(GL_PROGRAM_POINT_SIZE);
}

void ParticleRenderer::draw_blended(const glm::mat4& model, const glm::mat4& view,
                                     const glm::mat4& projection, float point_scale,
                                     float alpha_value) {
    if (!initialized_ || count_ == 0) return;

    shader_.use();
    shader_.set_mat4("model", model);
    shader_.set_mat4("view", view);
    shader_.set_mat4("projection", projection);
    shader_.set_float("pointScale", point_scale);
    shader_.set_float("alpha", alpha_value);

    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_DEPTH_TEST);

    glBindVertexArray(vao_);
    glDrawArrays(GL_POINTS, 0, count_);
    glBindVertexArray(0);

    glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_PROGRAM_POINT_SIZE);
}

} // namespace sloshing
