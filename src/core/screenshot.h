/**
 * @file screenshot.h
 * @brief Save the current OpenGL framebuffer to a PNG file.
 *
 * Reads back the default framebuffer with glReadPixels, flips the image
 * vertically (OpenGL's origin is bottom-left), and writes it as an 8-bit
 * RGBA PNG using stb_image_write.
 */
#pragma once

#include <string>

namespace sloshing {

/**
 * @brief Capture the current default framebuffer and write it to a PNG file.
 *
 * Allocates a temporary RGBA buffer, calls glReadPixels on the default
 * framebuffer (GL_FRONT or GL_BACK depending on double-buffering state),
 * flips the rows so the image is top-down, and writes the result via
 * stbi_write_png(). The caller must ensure an OpenGL context is current.
 *
 * @param width   Framebuffer width in pixels (should match the actual
 *                framebuffer size, not the window size on HiDPI displays).
 * @param height  Framebuffer height in pixels.
 * @param path    Output file path. Should end in ".png".
 * @return true if the file was written successfully, false on failure
 *         (e.g. unable to open the file or allocate memory).
 */
bool save_screenshot(int width, int height, const std::string& path);

} // namespace sloshing
