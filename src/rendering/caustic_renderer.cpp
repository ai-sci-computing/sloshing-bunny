/**
 * @file caustic_renderer.cpp
 * @brief Light-space caustic map generation.
 */
#include "rendering/caustic_renderer.h"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

namespace sloshing {

// ---------------------------------------------------------------------------
// Caustic vertex shader: displace each water vertex to where its refracted
// ray hits the receiver plane.  The fragment shader outputs constant
// intensity; additive blending creates bright spots where triangles overlap
// (i.e., where refracted rays converge).
// ---------------------------------------------------------------------------
static const char* caustic_vert = R"(
#version 410 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;

uniform mat4 model;
uniform mat4 lightVP;
uniform vec3 lightDir;   // normalized, toward light (model space)
uniform float floorY;    // receiver plane Y (model space)
uniform float intensity;

out float vIntensity;

void main() {
    vec3 worldPos = (model * vec4(aPos, 1.0)).xyz;
    vec3 normal = normalize(mat3(transpose(inverse(model))) * aNormal);

    // Refract the light ray through the water surface (water IOR = 1.33)
    vec3 incidentDir = -lightDir;  // direction light travels (toward surface)
    vec3 refracted = refract(incidentDir, normal, 1.0 / 1.33);

    // If total internal reflection, collapse the triangle (no caustic)
    if (length(refracted) < 0.01) {
        gl_Position = vec4(0.0, 0.0, -2.0, 1.0);
        vIntensity = 0.0;
        return;
    }

    // Intersect refracted ray with the floor plane (y = floorY)
    // Ray: P = worldPos + t * refracted, solve for P.y = floorY
    float t = (floorY - worldPos.y) / refracted.y;
    t = max(t, 0.0);  // only forward intersections
    vec3 hitPos = worldPos + t * refracted;

    // Project hit position into the light-space orthographic map
    gl_Position = lightVP * vec4(hitPos, 1.0);

    // Intensity: brighter when the refraction bends more (more focusing)
    // Approximate by how much the normal deviates from vertical
    float bend = 1.0 - abs(dot(normal, vec3(0.0, 1.0, 0.0)));
    vIntensity = intensity * (0.3 + 1.5 * bend * bend);
}
)";

static const char* caustic_frag = R"(
#version 410 core
in float vIntensity;
out vec4 FragColor;

void main() {
    FragColor = vec4(vec3(vIntensity), 1.0);
}
)";

void CausticRenderer::init(int resolution) {
    resolution_ = resolution;
    fbo_.create(resolution, resolution, true, true);
    shader_.compile(caustic_vert, caustic_frag);
    initialized_ = true;
}

void CausticRenderer::render(GLuint water_vao, uint32_t index_count,
                              const glm::mat4& model,
                              const glm::vec3& light_dir,
                              float floor_y,
                              const glm::vec3& bounds_min,
                              const glm::vec3& bounds_max) {
    if (!initialized_ || index_count == 0) return;

    // Build orthographic projection covering the container from above.
    // Transform bounds to world space using the model matrix.
    glm::vec3 center = (bounds_min + bounds_max) * 0.5f;
    glm::vec3 extent = (bounds_max - bounds_min) * 0.5f;
    float pad = 0.05f;

    // World-space center
    glm::vec3 wCenter = glm::vec3(model * glm::vec4(center, 1.0f));
    float wExtX = extent.x + pad;
    float wExtZ = extent.z + pad;

    // Light view: look down from above along -Y (for simplicity, ignoring
    // the actual light direction for the projection — only the refraction
    // uses the real light direction)
    glm::mat4 lightView = glm::lookAt(
        wCenter + glm::vec3(0.0f, 1.0f, 0.0f),
        wCenter,
        glm::vec3(0.0f, 0.0f, -1.0f));
    glm::mat4 lightProj = glm::ortho(
        -wExtX, wExtX, -wExtZ, wExtZ, 0.01f, 3.0f);
    light_vp_ = lightProj * lightView;

    // Transform light direction to model space for refraction
    glm::vec3 modelLightDir = glm::normalize(
        glm::vec3(glm::inverse(model) * glm::vec4(light_dir, 0.0f)));

    // Render into caustic FBO
    fbo_.bind();
    glViewport(0, 0, resolution_, resolution_);
    glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // Additive blending: overlapping triangles = brighter caustics
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    glDisable(GL_DEPTH_TEST);

    shader_.use();
    shader_.set_mat4("model", model);
    shader_.set_mat4("lightVP", light_vp_);
    shader_.set_vec3("lightDir", glm::normalize(light_dir));
    shader_.set_float("floorY", glm::vec3(model * glm::vec4(0, floor_y, 0, 1)).y);
    shader_.set_float("intensity", intensity);

    glBindVertexArray(water_vao);
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(index_count),
                   GL_UNSIGNED_INT, nullptr);
    glBindVertexArray(0);

    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    fbo_.unbind();
}

} // namespace sloshing
