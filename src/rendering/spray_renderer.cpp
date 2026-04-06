/**
 * @file spray_renderer.cpp
 * @brief Spray particle rendering — small, bright, alpha-blended droplets.
 */
#include "rendering/spray_renderer.h"
#include <glm/gtc/type_ptr.hpp>

namespace sloshing {

static const char* spray_vert = R"(
#version 410 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aVel;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;
uniform float pointScale;

out float vSpeed;
out vec3 vViewPos;

void main() {
    vec4 viewPos = view * model * vec4(aPos, 1.0);
    gl_Position = projection * viewPos;
    vViewPos = viewPos.xyz;

    // Visible droplets
    gl_PointSize = pointScale * 0.35 / (-viewPos.z);

    vSpeed = length(aVel);
}
)";

static const char* spray_frag = R"(
#version 410 core
in float vSpeed;
in vec3 vViewPos;
out vec4 FragColor;

void main() {
    vec2 coord = gl_PointCoord * 2.0 - 1.0;
    float r2 = dot(coord, coord);
    if (r2 > 1.0) discard;

    // Fake sphere normal from point coord
    vec3 normal = vec3(coord, sqrt(max(0.0, 1.0 - r2)));

    // Simple Phong-like shading for a water droplet look
    vec3 lightDir = normalize(vec3(0.3, 1.0, 0.5));
    float diffuse = max(dot(normal, lightDir), 0.0);
    vec3 viewDir = normalize(-vViewPos);
    vec3 halfDir = normalize(lightDir + viewDir);
    float spec = pow(max(dot(normal, halfDir), 0.0), 120.0);

    // Water-tinted color with specular highlight
    vec3 baseColor = vec3(0.15, 0.35, 0.55);
    vec3 color = baseColor * (0.3 + 0.7 * diffuse) + vec3(1.0) * spec * 0.8;

    // Soft edge falloff, high opacity for visibility
    float edge = 1.0 - r2 * r2;
    float alpha = edge * clamp(vSpeed / 2.0, 0.6, 1.0);

    FragColor = vec4(color, alpha);
}
)";

SprayRenderer::~SprayRenderer() {
    if (vao_) glDeleteVertexArrays(1, &vao_);
    if (vbo_pos_) glDeleteBuffers(1, &vbo_pos_);
    if (vbo_vel_) glDeleteBuffers(1, &vbo_vel_);
}

void SprayRenderer::init() {
    shader_.compile(spray_vert, spray_frag);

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

void SprayRenderer::update(const glm::vec3* positions, const glm::vec3* velocities,
                            uint32_t count) {
    count_ = count;
    if (count == 0) return;

    glBindBuffer(GL_ARRAY_BUFFER, vbo_pos_);
    glBufferData(GL_ARRAY_BUFFER, count * sizeof(glm::vec3), positions, GL_DYNAMIC_DRAW);

    glBindBuffer(GL_ARRAY_BUFFER, vbo_vel_);
    glBufferData(GL_ARRAY_BUFFER, count * sizeof(glm::vec3), velocities, GL_DYNAMIC_DRAW);
}

void SprayRenderer::render(const glm::mat4& model, const glm::mat4& view,
                            const glm::mat4& projection, float point_scale) {
    if (!initialized_ || count_ == 0) return;

    shader_.use();
    shader_.set_mat4("model", model);
    shader_.set_mat4("view", view);
    shader_.set_mat4("projection", projection);
    shader_.set_float("pointScale", point_scale);

    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);

    glBindVertexArray(vao_);
    glDrawArrays(GL_POINTS, 0, count_);
    glBindVertexArray(0);

    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glDisable(GL_PROGRAM_POINT_SIZE);
}

} // namespace sloshing
