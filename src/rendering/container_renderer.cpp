/**
 * @file container_renderer.cpp
 * @brief Container mesh rendering with simple transparency.
 */
#include "rendering/container_renderer.h"
#include <glm/gtc/type_ptr.hpp>

namespace sloshing {

static const char* container_vert = R"(
#version 410 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

out vec3 vNormal;
out vec3 vFragPos;

void main() {
    vec4 worldPos = model * vec4(aPos, 1.0);
    vFragPos = worldPos.xyz;
    vNormal = mat3(transpose(inverse(model))) * aNormal;
    gl_Position = projection * view * worldPos;
}
)";

static const char* container_frag = R"(
#version 410 core
in vec3 vNormal;
in vec3 vFragPos;

uniform float alpha;
uniform vec3 viewPos;
uniform samplerCube envMap;
uniform int hasEnvMap;
uniform sampler2D causticTex;
uniform mat4 causticVP;
uniform int hasCaustics;
uniform float waterLevel;  // world-space Y of the water surface
uniform vec3 lightDir;

out vec4 FragColor;

void main() {
    vec3 normal = normalize(vNormal);
    vec3 viewDir = normalize(viewPos - vFragPos);

    // Fresnel (Schlick, glass n=1.5)
    float cosTheta = abs(dot(normal, viewDir));
    float R0 = 0.04; // (1-1.5)/(1+1.5) squared
    float fresnel = R0 + (1.0 - R0) * pow(1.0 - cosTheta, 5.0);

    // Environment reflection
    vec3 reflectDir = reflect(-viewDir, normal);
    vec3 reflectColor;
    if (hasEnvMap != 0) {
        reflectColor = texture(envMap, reflectDir).rgb;
    } else {
        reflectColor = vec3(0.3, 0.4, 0.5);
    }

    // Refraction approximation (slight offset for glass thickness)
    vec3 refractDir = refract(-viewDir, normal, 1.0 / 1.5);
    vec3 refractColor;
    if (hasEnvMap != 0) {
        refractColor = texture(envMap, refractDir).rgb * vec3(0.95, 0.97, 1.0);
    } else {
        refractColor = vec3(0.1, 0.12, 0.15);
    }

    // Lighting
    vec3 halfVec = normalize(lightDir + viewDir);
    float spec = pow(max(dot(normal, halfVec), 0.0), 256.0);

    // Glass: mix refraction and reflection by Fresnel
    vec3 glass = mix(refractColor, reflectColor, fresnel);
    glass += vec3(1.0) * spec * 0.5;

    // Subtle glass tint — slightly cool/blue-green, like real glass edges
    vec3 glassTint = vec3(0.82, 0.92, 0.88);
    float edgeFactor = 1.0 - cosTheta;  // stronger tint at edges
    glass = mix(glass, glass * glassTint, 0.15 + 0.35 * edgeFactor);

    // Rim highlight — bright edge to define the silhouette
    float rim = pow(edgeFactor, 3.0) * 0.4;
    glass += vec3(0.7, 0.85, 0.9) * rim;

    // Caustics: only apply below the water surface
    if (hasCaustics != 0 && vFragPos.y < waterLevel) {
        vec4 causticClip = causticVP * vec4(vFragPos, 1.0);
        vec2 causticUV = causticClip.xy * 0.5 + 0.5;
        if (causticUV.x >= 0.0 && causticUV.x <= 1.0 &&
            causticUV.y >= 0.0 && causticUV.y <= 1.0) {
            float c = texture(causticTex, causticUV).r;
            // Fade out near the water surface for a smooth transition
            float depth = clamp((waterLevel - vFragPos.y) * 20.0, 0.0, 1.0);
            glass += vec3(0.2, 0.3, 0.35) * c * depth;
        }
    }

    // Alpha: visible glass — higher base, strong at edges
    float a = mix(alpha * 0.6, alpha * 2.5, fresnel);
    a += rim * 0.5;
    a = clamp(a, 0.06, 0.8);

    FragColor = vec4(glass, a);
}
)";

ContainerRenderer::~ContainerRenderer() {
    if (vao_) glDeleteVertexArrays(1, &vao_);
    if (vbo_) glDeleteBuffers(1, &vbo_);
    if (ebo_) glDeleteBuffers(1, &ebo_);
}

void ContainerRenderer::init(const Mesh& mesh) {
    if (initialized_) {
        glDeleteVertexArrays(1, &vao_);
        glDeleteBuffers(1, &vbo_);
        glDeleteBuffers(1, &ebo_);
    }

    shader_.compile(container_vert, container_frag);

    // Interleave position + normal
    struct Vertex { glm::vec3 pos; glm::vec3 normal; };
    std::vector<Vertex> verts(mesh.vertices.size());
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        verts[i] = {mesh.vertices[i], mesh.normals[i]};
    }

    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vbo_);
    glGenBuffers(1, &ebo_);

    glBindVertexArray(vao_);

    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBufferData(GL_ARRAY_BUFFER, verts.size() * sizeof(Vertex), verts.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, mesh.indices.size() * sizeof(uint32_t),
                 mesh.indices.data(), GL_STATIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, normal));
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);
    index_count_ = static_cast<uint32_t>(mesh.indices.size());
    initialized_ = true;
}

void ContainerRenderer::draw(const glm::mat4& model, const glm::mat4& view,
                              const glm::mat4& projection, bool wireframe, float alpha,
                              GLuint env_cubemap,
                              GLuint caustic_tex, const glm::mat4& caustic_vp,
                              float water_level,
                              const glm::vec3& light_dir) {
    if (!initialized_) return;

    shader_.use();
    shader_.set_mat4("model", model);
    shader_.set_mat4("view", view);
    shader_.set_mat4("projection", projection);
    shader_.set_float("alpha", alpha);

    glm::mat4 inv_view = glm::inverse(view);
    shader_.set_vec3("viewPos", glm::vec3(inv_view[3]));

    // Bind environment cubemap
    glActiveTexture(GL_TEXTURE5);
    if (env_cubemap) glBindTexture(GL_TEXTURE_CUBE_MAP, env_cubemap);
    shader_.set_int("envMap", 5);
    shader_.set_int("hasEnvMap", env_cubemap != 0 ? 1 : 0);

    // Bind caustic map
    glActiveTexture(GL_TEXTURE6);
    if (caustic_tex) glBindTexture(GL_TEXTURE_2D, caustic_tex);
    shader_.set_int("causticTex", 6);
    shader_.set_int("hasCaustics", caustic_tex != 0 ? 1 : 0);
    shader_.set_mat4("causticVP", caustic_vp);
    shader_.set_float("waterLevel", water_level);
    shader_.set_vec3("lightDir", light_dir);

    glBindVertexArray(vao_);

    if (wireframe) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        glDrawElements(GL_TRIANGLES, index_count_, GL_UNSIGNED_INT, nullptr);
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    } else {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);

        // Draw back faces first, then front faces
        glEnable(GL_CULL_FACE);
        glCullFace(GL_FRONT);
        glDrawElements(GL_TRIANGLES, index_count_, GL_UNSIGNED_INT, nullptr);
        glCullFace(GL_BACK);
        glDrawElements(GL_TRIANGLES, index_count_, GL_UNSIGNED_INT, nullptr);
        glDisable(GL_CULL_FACE);

        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }

    glBindVertexArray(0);
}

void ContainerRenderer::draw_depth_only(const glm::mat4& model, const glm::mat4& view,
                                         const glm::mat4& projection) {
    if (!initialized_) return;

    shader_.use();
    shader_.set_mat4("model", model);
    shader_.set_mat4("view", view);
    shader_.set_mat4("projection", projection);
    shader_.set_float("alpha", 1.0f);
    glm::mat4 inv_view = glm::inverse(view);
    shader_.set_vec3("viewPos", glm::vec3(inv_view[3]));

    glBindVertexArray(vao_);

    // Depth-only: write depth, no color, front faces only
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK); // only front faces
    glDrawElements(GL_TRIANGLES, index_count_, GL_UNSIGNED_INT, nullptr);
    glDisable(GL_CULL_FACE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

    glBindVertexArray(0);
}

} // namespace sloshing
