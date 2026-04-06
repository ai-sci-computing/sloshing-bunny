/**
 * @file spray_renderer.h
 * @brief Renders detached spray and splash particles as small alpha-blended
 *        point sprites.
 *
 * Spray particles are lightweight secondary particles that separate from the
 * main fluid body during splashing or fast flow. They are rendered as small,
 * bright, semi-transparent point sprites using additive alpha blending to
 * simulate airborne droplets and mist. Used in the SurfaceAndParticles
 * (hybrid) render mode alongside the Marching Cubes water surface.
 */
#pragma once

#include "rendering/shader.h"
#include <glad/glad.h>
#include <glm/glm.hpp>
#include <cstdint>

namespace sloshing {

/**
 * @class SprayRenderer
 * @brief Renders spray/splash particles as small alpha-blended point sprites.
 *
 * Similar to ParticleRenderer but tuned for spray: smaller point sizes,
 * brighter base color, and always rendered with alpha blending enabled.
 * Maintains separate VBOs for spray positions and velocities, which are
 * re-uploaded each frame from the spray detection pass.
 */
class SprayRenderer {
public:
    /// Default constructor. No GPU resources until init().
    SprayRenderer() = default;

    /// Destroys the VAO and VBOs.
    ~SprayRenderer();

    /**
     * @brief Initialise the spray shader program and allocate the VAO/VBOs.
     *
     * Compiles a point sprite shader similar to the particle shader but with
     * smaller point sizes and a bright, white-tinted color scheme suitable
     * for spray droplets.
     */
    void init();

    /**
     * @brief Upload new spray particle positions and velocities to the GPU.
     *
     * Streams spray data into VBOs each frame. The spray particle count may
     * vary significantly frame-to-frame as particles enter and leave the
     * spray state.
     *
     * @param positions   Pointer to an array of spray particle world-space positions.
     * @param velocities  Pointer to an array of spray particle velocities.
     * @param count       Number of spray particles in the arrays.
     */
    void update(const glm::vec3* positions, const glm::vec3* velocities, uint32_t count);

    /**
     * @brief Render all spray particles as alpha-blended point sprites.
     *
     * Enables additive alpha blending, disables depth writes, and draws the
     * spray points. Point size is controlled by @p point_scale and is
     * typically smaller than the main particle size.
     *
     * @param model        Model matrix (container transform).
     * @param view         Camera view matrix.
     * @param projection   Perspective projection matrix.
     * @param point_scale  Base point size multiplier for spray sprites.
     */
    void render(const glm::mat4& model, const glm::mat4& view, const glm::mat4& projection,
                float point_scale);

    /**
     * @brief Check whether the renderer has been initialised.
     * @return true if init() has been called successfully.
     */
    bool ready() const { return initialized_; }

private:
    GLuint vao_ = 0;        ///< Vertex array object for spray rendering.
    GLuint vbo_pos_ = 0;    ///< VBO storing spray particle positions.
    GLuint vbo_vel_ = 0;    ///< VBO storing spray particle velocities.
    uint32_t count_ = 0;    ///< Number of spray particles currently uploaded.
    Shader shader_;          ///< Point sprite shader program for spray.
    bool initialized_ = false; ///< True after init() has completed successfully.
};

} // namespace sloshing
