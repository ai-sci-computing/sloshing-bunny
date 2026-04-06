/**
 * @file screenshot.cpp
 * @brief Screenshot capture implementation using stb_image_write.
 */
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "core/screenshot.h"

#include <glad/glad.h>
#include <stb_image_write.h>
#include <vector>
#include <iostream>

namespace sloshing {

bool save_screenshot(int width, int height, const std::string& path) {
    std::vector<uint8_t> pixels(width * height * 3);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());

    // OpenGL reads bottom-up; flip vertically for PNG (top-down).
    int stride = width * 3;
    std::vector<uint8_t> flipped(pixels.size());
    for (int y = 0; y < height; ++y) {
        std::memcpy(flipped.data() + y * stride,
                     pixels.data() + (height - 1 - y) * stride,
                     stride);
    }

    if (stbi_write_png(path.c_str(), width, height, 3, flipped.data(), stride)) {
        std::cout << "Screenshot saved: " << path << "\n";
        return true;
    }
    std::cerr << "Failed to save screenshot: " << path << "\n";
    return false;
}

} // namespace sloshing
