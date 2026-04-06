/**
 * @file environment.h
 * @brief HDR environment cubemap for image-based lighting, reflections, and skybox.
 *
 * Provides a cubemap texture used for:
 * - Water surface reflections (MCRenderer Fresnel term)
 * - Glass container reflections and refraction (ContainerRenderer)
 * - Skybox background rendering
 *
 * Supports two modes: a procedural sky gradient fallback, and loading an
 * equirectangular HDR image (.hdr) which is converted to a cubemap on the GPU.
 * When an HDR map is loaded, a dominant light direction is extracted for use
 * by the caustic and shading passes.
 */
#pragma once

#include <glad/glad.h>
#include <glm/glm.hpp>
#include <string>

namespace sloshing {

/**
 * @class Environment
 * @brief Manages an environment cubemap for reflections, image-based lighting,
 *        and skybox rendering in the real-time SPH fluid simulation.
 *
 * On init(), a simple procedural gradient cubemap is generated as a fallback.
 * loadHDR() replaces it with a high-quality cubemap converted from an
 * equirectangular HDR photograph, enabling physically-based reflections and
 * environment lighting. The cubemap is shared across all renderers via bind().
 */
class Environment {
public:
    /// Default constructor. No GPU resources are allocated until init() or loadHDR().
    Environment() = default;

    /// Destroys the cubemap texture, skybox VAO, and skybox shader program.
    ~Environment();

    /**
     * @brief Generate a procedural gradient cubemap as a fallback environment.
     *
     * Creates a simple sky-to-ground color gradient cubemap and initialises
     * the skybox rendering resources (VAO and shader). This is used when no
     * HDR environment map is available.
     *
     * @param resolution  Per-face resolution of the cubemap in pixels (default 64).
     */
    void init(int resolution = 64);

    /**
     * @brief Load an equirectangular HDR image and convert it to a cubemap.
     *
     * Reads a .hdr file (Radiance format), renders it onto each cubemap face
     * using an equirectangular-to-cubemap projection shader, and extracts the
     * dominant light direction from the brightest region for shading/caustic use.
     *
     * @param path             Filesystem path to the equirectangular .hdr image.
     * @param face_resolution  Per-face resolution of the resulting cubemap (default 512).
     * @return true if the HDR image was loaded and converted successfully.
     */
    bool loadHDR(const std::string& path, int face_resolution = 512);

    /**
     * @brief Render the environment cubemap as a full-screen skybox background.
     *
     * Draws a unit cube with the cubemap sampled via the view direction. The
     * depth is written at the far plane so all scene geometry draws in front.
     * Uses the internal skybox shader with tone mapping controlled by @c exposure.
     *
     * @param view        View matrix (rotation only -- translation is stripped).
     * @param projection  Perspective projection matrix.
     */
    void drawSkybox(const glm::mat4& view, const glm::mat4& projection);

    /**
     * @brief Bind the environment cubemap to a texture unit for sampling.
     *
     * Activates the specified texture unit and binds the cubemap. Other
     * shaders (water, glass) sample this cubemap for reflections and
     * environment lighting.
     *
     * @param unit  OpenGL texture unit index to bind to (default 4).
     */
    void bind(int unit = 4) const;

    /**
     * @brief Get the raw OpenGL cubemap texture ID.
     * @return GLuint handle for the cubemap texture, or 0 if uninitialized.
     */
    GLuint texture() const { return cubemap_; }

    /// HDR exposure multiplier applied during tone mapping in the skybox shader.
    float exposure = 1.8f;

    /// Dominant light direction extracted from the HDR environment map
    /// (points toward the light source). Used by caustic and shading passes.
    glm::vec3 light_dir{0.5f, 1.0f, 0.8f};

private:
    /**
     * @brief Initialise the skybox VAO and compile the skybox shader program.
     *
     * Creates a unit cube VAO and a minimal vertex/fragment shader that samples
     * the cubemap for background rendering.
     */
    void initSkybox();

    GLuint cubemap_ = 0;      ///< OpenGL cubemap texture handle.
    GLuint sky_vao_ = 0;      ///< VAO for the skybox unit cube.
    GLuint sky_program_ = 0;  ///< Shader program for skybox rendering.
};

} // namespace sloshing
