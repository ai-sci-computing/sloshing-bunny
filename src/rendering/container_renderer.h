/**
 * @file container_renderer.h
 * @brief Renders the glass container mesh with Fresnel refraction, environment
 *        reflections, and caustic compositing.
 *
 * The container is rendered as a transparent glass surface using a physically-
 * based shading model:
 * - Fresnel equations determine the reflection/refraction blend at each fragment.
 * - The environment cubemap provides reflection color.
 * - Refracted rays sample the scene behind the glass.
 * - Caustic patterns from the CausticRenderer are composited onto the floor/walls.
 * - A water level uniform tints fragments below the waterline.
 *
 * Additionally, draw_depth_only() renders only front-face depth into an FBO,
 * which the MCRenderer uses to clip the fluid surface so water behind the glass
 * is visible through refraction rather than being occluded by the container.
 */
#pragma once

#include "geometry/mesh.h"
#include "rendering/shader.h"
#include <glad/glad.h>
#include <glm/glm.hpp>

namespace sloshing {

/**
 * @class ContainerRenderer
 * @brief Manages OpenGL buffers and a glass-shading program for rendering
 *        the container mesh with transparency, reflections, and caustics.
 *
 * The container is drawn after the fluid surface so that alpha blending
 * composites the glass over the water correctly. Supports both a wireframe
 * debug mode and a production transparent glass mode.
 */
class ContainerRenderer {
public:
    /// Default constructor. No GPU resources until init().
    ContainerRenderer() = default;

    /// Destroys the VAO, VBO, EBO, and shader program.
    ~ContainerRenderer();

    /**
     * @brief Upload the container mesh geometry to the GPU and compile the
     *        glass shading program.
     *
     * Creates a VAO with vertex positions and normals from the given Mesh,
     * uploads index data, and compiles the Fresnel glass shader.
     *
     * @param mesh  The container mesh (vertices with positions and normals,
     *              plus triangle indices).
     */
    void init(const Mesh& mesh);

    /**
     * @brief Draw the container with transparent glass shading.
     *
     * Renders the container mesh using Fresnel-based glass shading with
     * environment reflections, optional caustic overlay, and a water-level
     * tint effect. In wireframe mode, draws edges only for debugging.
     *
     * @param model        Model matrix positioning the container in world space.
     * @param view         Camera view matrix.
     * @param projection   Perspective projection matrix.
     * @param wireframe    If true, render as wireframe lines instead of filled
     *                     glass (default false).
     * @param alpha        Base glass opacity before Fresnel modulation (default 0.15).
     * @param env_cubemap  OpenGL cubemap texture ID for environment reflections
     *                     (0 to disable reflections).
     * @param caustic_tex  Caustic texture ID from CausticRenderer (0 to skip).
     * @param caustic_vp   Light-space view-projection matrix for caustic UV
     *                     lookup (identity if no caustics).
     * @param water_level  Y coordinate of the water surface in model space.
     *                     Fragments below this level receive a water tint.
     *                     Set to a large value (e.g. 100) to disable.
     * @param light_dir    World-space direction toward the dominant light source,
     *                     used for specular highlights and caustic orientation.
     */
    void draw(const glm::mat4& model, const glm::mat4& view, const glm::mat4& projection,
              bool wireframe = false, float alpha = 0.15f, GLuint env_cubemap = 0,
              GLuint caustic_tex = 0, const glm::mat4& caustic_vp = glm::mat4(1.0f),
              float water_level = 100.0f,
              const glm::vec3& light_dir = glm::vec3(0.5f, 1.0f, 0.8f));

    /**
     * @brief Render only front-face depth into the current framebuffer.
     *
     * Draws the container with color writes disabled and back-face culling,
     * writing only the front-face depth values. The resulting depth texture
     * is used by the MCRenderer to clip the water surface against the
     * container so that fluid behind the glass is visible through refraction.
     *
     * @param model       Model matrix positioning the container in world space.
     * @param view        Camera view matrix.
     * @param projection  Perspective projection matrix.
     */
    void draw_depth_only(const glm::mat4& model, const glm::mat4& view,
                         const glm::mat4& projection);

private:
    GLuint vao_ = 0;            ///< Vertex array object for the container mesh.
    GLuint vbo_ = 0;            ///< VBO storing interleaved vertex data (position + normal).
    GLuint ebo_ = 0;            ///< Element buffer object storing triangle indices.
    uint32_t index_count_ = 0;  ///< Number of triangle indices in the mesh.
    Shader shader_;              ///< Fresnel glass shading program.
    bool initialized_ = false;   ///< True after init() has completed.
};

} // namespace sloshing
