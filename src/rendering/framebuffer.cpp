/**
 * @file framebuffer.cpp
 * @brief Framebuffer implementation.
 */
#include "rendering/framebuffer.h"

namespace sloshing {

Framebuffer::~Framebuffer() {
    if (color_tex_) glDeleteTextures(1, &color_tex_);
    if (depth_tex_) glDeleteTextures(1, &depth_tex_);
    if (fbo_) glDeleteFramebuffers(1, &fbo_);
}

void Framebuffer::create(int width, int height, bool color, bool depth) {
    width_ = width;
    height_ = height;
    has_color_ = color;
    has_depth_ = depth;

    glGenFramebuffers(1, &fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);

    if (color) {
        glGenTextures(1, &color_tex_);
        glBindTexture(GL_TEXTURE_2D, color_tex_);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color_tex_, 0);
    }

    if (depth) {
        glGenTextures(1, &depth_tex_);
        glBindTexture(GL_TEXTURE_2D, depth_tex_);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, width, height, 0,
                     GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depth_tex_, 0);
    }

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void Framebuffer::bind() const {
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glViewport(0, 0, width_, height_);
}

void Framebuffer::unbind() const {
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void Framebuffer::resize(int width, int height) {
    if (width == width_ && height == height_) return;
    // Recreate textures
    if (color_tex_) glDeleteTextures(1, &color_tex_);
    if (depth_tex_) glDeleteTextures(1, &depth_tex_);
    if (fbo_) glDeleteFramebuffers(1, &fbo_);
    color_tex_ = depth_tex_ = fbo_ = 0;
    create(width, height, has_color_, has_depth_);
}

} // namespace sloshing
