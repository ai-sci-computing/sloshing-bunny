/**
 * @file framebuffer.h
 * @brief OpenGL FBO wrapper for off-screen rendering with color and depth attachments.
 *
 * Used throughout the render pipeline for multi-pass effects:
 * - scene_fbo captures the container scene so the water shader can sample it
 *   for refraction.
 * - container_depth_fbo captures front-face depth so the fluid surface can be
 *   correctly clipped behind glass.
 * - The CausticRenderer uses an FBO to render the light-space caustic map.
 */
#pragma once

#include <glad/glad.h>

namespace sloshing {

/**
 * @class Framebuffer
 * @brief Manages an OpenGL framebuffer object (FBO) with optional color and
 *        depth texture attachments for off-screen render passes.
 *
 * Supports creating color-only, depth-only, or combined color+depth FBOs.
 * The attached textures can be bound as sampler inputs for subsequent passes.
 */
class Framebuffer {
public:
    /// Default-constructs an uninitialized framebuffer (no GPU resources).
    Framebuffer() = default;

    /// Destroys the FBO and any attached textures.
    ~Framebuffer();

    /**
     * @brief Create the FBO and allocate its texture attachments.
     *
     * Generates an OpenGL framebuffer object and attaches color and/or depth
     * textures at the specified resolution. The color attachment uses
     * GL_RGBA16F for HDR support; the depth attachment uses GL_DEPTH_COMPONENT24.
     *
     * @param width   Width of the framebuffer in pixels.
     * @param height  Height of the framebuffer in pixels.
     * @param color   If true, create and attach an RGBA color texture.
     * @param depth   If true, create and attach a depth texture.
     */
    void create(int width, int height, bool color = true, bool depth = true);

    /**
     * @brief Bind this FBO as the current render target.
     *
     * Subsequent draw calls will render into this framebuffer's attachments
     * instead of the default (screen) framebuffer. Also sets the viewport to
     * match the FBO dimensions.
     */
    void bind() const;

    /**
     * @brief Unbind this FBO, restoring the default (screen) framebuffer.
     *
     * After this call, draw commands render to the on-screen framebuffer.
     */
    void unbind() const;

    /**
     * @brief Resize the FBO and reallocate its texture attachments.
     *
     * Recreates the internal textures at the new resolution. Existing content
     * is discarded.
     *
     * @param width   New width in pixels.
     * @param height  New height in pixels.
     */
    void resize(int width, int height);

    /**
     * @brief Get the OpenGL texture ID of the color attachment.
     * @return GLuint handle for the color texture, or 0 if no color attachment.
     */
    GLuint color_texture() const { return color_tex_; }

    /**
     * @brief Get the OpenGL texture ID of the depth attachment.
     * @return GLuint handle for the depth texture, or 0 if no depth attachment.
     */
    GLuint depth_texture() const { return depth_tex_; }

    /**
     * @brief Get the framebuffer width.
     * @return Width in pixels.
     */
    int width() const { return width_; }

    /**
     * @brief Get the framebuffer height.
     * @return Height in pixels.
     */
    int height() const { return height_; }

private:
    GLuint fbo_ = 0;        ///< OpenGL framebuffer object handle.
    GLuint color_tex_ = 0;  ///< RGBA color texture attachment (0 if disabled).
    GLuint depth_tex_ = 0;  ///< Depth texture attachment (0 if disabled).
    int width_ = 0;         ///< Current width in pixels.
    int height_ = 0;        ///< Current height in pixels.
    bool has_color_ = false; ///< Whether this FBO has a color attachment.
    bool has_depth_ = false; ///< Whether this FBO has a depth attachment.
};

} // namespace sloshing
