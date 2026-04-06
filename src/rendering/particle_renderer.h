/**
 * @file particle_renderer.h
 * @brief Debug / Phase 1 particle renderer using GL_POINTS colored by velocity.
 *
 * Renders each SPH particle as a screen-space point sprite. Point size is
 * scaled by particle radius and camera distance. Color is mapped from velocity
 * magnitude (low = blue, high = red) to quickly visualise flow patterns.
 * Used in the Particles and SurfaceAndParticles render modes.
 */
#pragma once

#include "rendering/shader.h"
#include <glad/glad.h>
#include <glm/glm.hpp>
#include <vector>

namespace sloshing {

/**
 * @class ParticleRenderer
 * @brief Renders SPH particles as GL_POINTS with velocity-based coloring.
 *
 * Maintains two VBOs (positions and velocities) which are re-uploaded each
 * frame via update(). The vertex shader sizes each point proportional to the
 * simulation particle radius divided by camera distance, and the fragment
 * shader maps velocity magnitude to a color ramp.
 *
 * Provides two draw modes:
 * - draw(): opaque points for the debug particle view.
 * - draw_blended(): alpha-blended semi-transparent points for the hybrid
 *   SurfaceAndParticles mode, where particles are overlaid on the MC surface.
 */
class ParticleRenderer {
public:
    /// Default constructor. No GPU resources until init().
    ParticleRenderer() = default;

    /// Destroys the VAO and VBOs.
    ~ParticleRenderer();

    /**
     * @brief Initialise the particle shader program and allocate the VAO/VBOs.
     *
     * Compiles the velocity-colored point sprite shader and creates the
     * vertex array object with position (location 0) and velocity (location 1)
     * vertex attributes.
     */
    void init();

    /**
     * @brief Upload new particle positions and velocities to the GPU.
     *
     * Streams position and velocity data into the VBOs each frame. Uses
     * GL_DYNAMIC_DRAW since particle data changes every simulation step.
     *
     * @param positions   Pointer to an array of particle world-space positions.
     * @param velocities  Pointer to an array of particle velocities (used for
     *                    color mapping in the fragment shader).
     * @param count       Number of particles in the arrays.
     */
    void update(const glm::vec3* positions, const glm::vec3* velocities, uint32_t count);

    /**
     * @brief Draw all particles as opaque GL_POINTS.
     *
     * Renders the full particle set with depth testing enabled and no blending.
     * Point size is scaled by @p point_scale and the projection.
     *
     * @param model       Model matrix (container transform).
     * @param view        Camera view matrix.
     * @param projection  Perspective projection matrix.
     * @param point_scale  Base point size multiplier (default 10.0).
     */
    void draw(const glm::mat4& model, const glm::mat4& view, const glm::mat4& projection,
              float point_scale = 10.0f);

    /**
     * @brief Draw all particles with alpha blending for a semi-transparent effect.
     *
     * Used in the SurfaceAndParticles hybrid mode to overlay translucent
     * particle sprites on top of the Marching Cubes water surface. Enables
     * GL_BLEND with additive-style alpha and disables depth writes.
     *
     * @param model        Model matrix (container transform).
     * @param view         Camera view matrix.
     * @param projection   Perspective projection matrix.
     * @param point_scale  Base point size multiplier.
     * @param alpha_value  Global alpha multiplier applied to all particles (0..1).
     */
    void draw_blended(const glm::mat4& model, const glm::mat4& view, const glm::mat4& projection,
                      float point_scale, float alpha_value);

private:
    GLuint vao_ = 0;        ///< Vertex array object for particle rendering.
    GLuint vbo_pos_ = 0;    ///< VBO storing particle world-space positions.
    GLuint vbo_vel_ = 0;    ///< VBO storing particle velocities (for color mapping).
    uint32_t count_ = 0;    ///< Number of particles currently uploaded.
    Shader shader_;          ///< Velocity-colored point sprite shader program.
    bool initialized_ = false; ///< True after init() has been called successfully.
};

} // namespace sloshing
