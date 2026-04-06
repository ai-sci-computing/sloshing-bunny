/**
 * @file caustic_renderer.h
 * @brief Light-space caustic map generation from the Marching Cubes water surface.
 *
 * Implements a caustic mapping technique where the water surface mesh is rendered
 * from the light's perspective, with each vertex displaced to the point where a
 * refracted light ray intersects the container floor plane. Additive blending
 * accumulates brightness where multiple refracted rays converge, producing
 * realistic caustic patterns (bright spots and lines on the floor).
 *
 * The resulting caustic texture is sampled by the ContainerRenderer to composite
 * caustic light patterns onto the container floor and walls.
 */
#pragma once

#include "rendering/shader.h"
#include "rendering/framebuffer.h"
#include <glad/glad.h>
#include <glm/glm.hpp>

namespace sloshing {

/**
 * @class CausticRenderer
 * @brief Generates a light-space caustic texture by projecting refracted rays
 *        from the water surface onto the container floor.
 *
 * The render pass works as follows:
 * 1. An orthographic light-space camera is set up looking down at the container.
 * 2. The water mesh vertices are transformed by refraction through the surface
 *    normal to find where each light ray hits the floor plane.
 * 3. The displaced mesh is rasterised with additive blending -- areas where
 *    triangles overlap (ray convergence) become brighter, creating caustic patterns.
 * 4. The resulting texture and light-space VP matrix are passed to the
 *    ContainerRenderer for compositing.
 */
class CausticRenderer {
public:
    /// Default constructor. No GPU resources until init().
    CausticRenderer() = default;

    /**
     * @brief Initialise the caustic FBO, shader, and render state.
     *
     * Creates an off-screen framebuffer at the given resolution and compiles
     * the caustic projection shader. The FBO uses a single-channel or RGB
     * color attachment for the caustic intensity map.
     *
     * @param resolution  Width and height of the square caustic texture in
     *                    pixels (default 256). Higher values produce sharper
     *                    caustic detail at the cost of fill rate.
     */
    void init(int resolution = 256);

    /**
     * @brief Generate the caustic map from the current water surface mesh.
     *
     * Renders the Marching Cubes water mesh into the caustic FBO using the
     * refraction-displacement technique. The vertex shader refracts each
     * vertex's light ray through the surface normal and projects it onto the
     * floor plane. Additive blending accumulates caustic brightness.
     *
     * @param water_vao    VAO of the Marching Cubes water mesh (positions + normals).
     * @param index_count  Number of triangle indices in the water mesh.
     * @param model        Model matrix transforming the water mesh to world space.
     * @param light_dir    World-space direction toward the light source.
     * @param floor_y      Y coordinate of the caustic receiver plane in model space
     *                     (typically the container floor).
     * @param bounds_min   Minimum corner of the container AABB in model space,
     *                     used to set up the light-space orthographic projection.
     * @param bounds_max   Maximum corner of the container AABB in model space.
     */
    void render(GLuint water_vao, uint32_t index_count,
                const glm::mat4& model,
                const glm::vec3& light_dir,
                float floor_y,
                const glm::vec3& bounds_min,
                const glm::vec3& bounds_max);

    /**
     * @brief Get the caustic texture for sampling in other shaders.
     * @return GLuint handle for the caustic color texture.
     */
    GLuint texture() const { return fbo_.color_texture(); }

    /**
     * @brief Get the light-space view-projection matrix.
     *
     * Used by the ContainerRenderer to transform world-space fragment
     * positions into the caustic texture's UV space for sampling.
     *
     * @return Const reference to the light-space orthographic VP matrix.
     */
    const glm::mat4& light_vp() const { return light_vp_; }

    /// Caustic brightness multiplier. Controls how prominently caustic
    /// patterns appear on the container surfaces. Range typically 0..2.
    float intensity = 0.7f;

private:
    Framebuffer fbo_;           ///< Off-screen FBO holding the caustic texture.
    Shader shader_;             ///< Caustic projection and accumulation shader.
    int resolution_ = 256;     ///< Square texture resolution in pixels.
    glm::mat4 light_vp_{1.0f}; ///< Light-space orthographic view-projection matrix.
    bool initialized_ = false;  ///< True after init() has completed.
};

} // namespace sloshing
