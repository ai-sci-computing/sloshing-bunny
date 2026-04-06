/**
 * @file mc_renderer.h
 * @brief Renders the Marching Cubes water surface mesh with realistic water shading.
 *
 * The production fluid renderer. Takes the triangle mesh extracted from the
 * Zhu-Bridson signed distance field by the Marching Cubes algorithm and renders
 * it with a physically-inspired water shader featuring:
 * - Fresnel reflections sampling the environment cubemap
 * - Refraction by sampling a pre-rendered scene texture (the container behind
 *   the water), offset by the surface normal
 * - Beer's law absorption tinting based on depth through the water volume
 * - Depth-tested clipping against the container front-face depth to avoid
 *   z-fighting and ensure correct glass-over-water compositing
 */
#pragma once

#include "geometry/marching_cubes.h"
#include "rendering/shader.h"
#include <glad/glad.h>
#include <glm/glm.hpp>

namespace sloshing {

/**
 * @class MCRenderer
 * @brief Manages GPU buffers and a water-shading program for the Marching Cubes
 *        fluid surface mesh.
 *
 * Each frame, update_mesh() re-uploads the latest MC mesh (which changes as the
 * fluid moves), and render() draws it with the realistic water shader. The mesh
 * is indexed (EBO) with per-vertex normals for smooth shading.
 */
class MCRenderer {
public:
    /// Default constructor. No GPU resources until init().
    MCRenderer() = default;

    /// Destroys the VAO, VBO, EBO, and shader program.
    ~MCRenderer();

    /**
     * @brief Initialise the water shader program and allocate the VAO/VBO/EBO.
     *
     * Compiles the Fresnel water shader (with refraction, reflection, and
     * absorption) and creates empty GPU buffers that will be filled by
     * update_mesh().
     */
    void init();

    /**
     * @brief Upload new Marching Cubes mesh data to the GPU.
     *
     * Replaces the contents of the VBO (positions + normals) and EBO (triangle
     * indices) with the latest extracted surface mesh. Called each frame (or
     * whenever the SDF is re-evaluated).
     *
     * @param mesh  The MCMesh containing vertex positions, normals, and triangle
     *              indices produced by the Marching Cubes extraction.
     */
    void update_mesh(const MCMesh& mesh);

    /**
     * @brief Render the water surface with realistic Fresnel water shading.
     *
     * Draws the MC mesh using a shader that computes:
     * - Fresnel reflection/refraction ratio from the view angle
     * - Reflection color from the environment cubemap
     * - Refraction color from the pre-rendered scene texture, offset by the
     *   surface normal and tinted by Beer's law absorption
     * - Depth comparison against the container front-face depth for clipping
     *
     * @param model           Model matrix (container transform).
     * @param view            Camera view matrix.
     * @param projection      Perspective projection matrix.
     * @param scene_texture   Color texture of the pre-rendered scene (container +
     *                        background) used for refraction sampling.
     * @param container_depth Depth texture of the container front faces, used to
     *                        clip water fragments that would poke through the glass.
     * @param env_cubemap     Environment cubemap texture for reflection sampling.
     * @param viewport_w      Current viewport width in pixels (for screen-space
     *                        texture coordinate computation).
     * @param viewport_h      Current viewport height in pixels.
     * @param light_dir       World-space direction toward the dominant light,
     *                        used for specular highlights on the water surface.
     */
    void render(const glm::mat4& model, const glm::mat4& view, const glm::mat4& projection,
                GLuint scene_texture, GLuint container_depth, GLuint env_cubemap,
                int viewport_w, int viewport_h,
                const glm::vec3& light_dir = glm::vec3(0.5f, 1.0f, 0.8f));

    /**
     * @brief Check whether the renderer has been initialised.
     * @return true if init() has been called successfully.
     */
    bool ready() const { return initialized_; }

    /**
     * @brief Get the VAO handle for the water mesh.
     *
     * Used by the CausticRenderer, which needs to draw the same mesh
     * geometry with a different shader (caustic projection).
     *
     * @return GLuint handle for the water surface VAO.
     */
    GLuint vao() const { return vao_; }

    /**
     * @brief Get the number of triangle indices in the current mesh.
     *
     * Used alongside vao() by the CausticRenderer to issue the draw call.
     *
     * @return Number of indices (multiple of 3).
     */
    uint32_t num_indices() const { return index_count_; }

    /// Base water color (linear RGB). Blended with the refracted scene color
    /// to tint the water. Adjustable at runtime via the GUI.
    glm::vec3 water_color{0.35f, 0.65f, 0.9f};

    /// Beer's law absorption coefficient. Controls how quickly light is
    /// absorbed as it travels through the water volume. Higher values make
    /// deeper regions more opaque and strongly tinted by @c water_color.
    float water_absorption = 2.0f;

private:
    GLuint vao_ = 0;            ///< Vertex array object for the MC mesh.
    GLuint vbo_ = 0;            ///< VBO storing interleaved position + normal data.
    GLuint ebo_ = 0;            ///< Element buffer object storing triangle indices.
    uint32_t index_count_ = 0;  ///< Number of triangle indices in the current mesh.
    Shader shader_;              ///< Fresnel water shading program.
    bool initialized_ = false;   ///< True after init() has completed.
};

} // namespace sloshing
