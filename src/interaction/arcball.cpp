/**
 * @file arcball.cpp
 * @brief Arcball rotation implementation.
 */
#include "interaction/arcball.h"
#include <cmath>

namespace sloshing {

void Arcball::set_screen_size(int width, int height) {
    width_ = width;
    height_ = height;
}

void Arcball::set_camera_yaw(float yaw) {
    screen_to_world_ = glm::angleAxis(yaw, glm::vec3(0.0f, 1.0f, 0.0f));
}

glm::vec3 Arcball::project_to_sphere(float x, float y) const {
    // Normalise to [-1, 1]
    float nx = (2.0f * x / width_) - 1.0f;
    float ny = 1.0f - (2.0f * y / height_); // flip Y

    float len2 = nx * nx + ny * ny;
    glm::vec3 v;
    if (len2 <= 1.0f) {
        // On the sphere
        v = glm::vec3(nx, ny, std::sqrt(1.0f - len2));
    } else {
        // Outside — project onto the sphere edge
        float len = std::sqrt(len2);
        v = glm::vec3(nx / len, ny / len, 0.0f);
    }

    // Rotate from screen space to world space so rotation axes
    // align with the current camera view direction
    return screen_to_world_ * v;
}

void Arcball::begin_drag(float x, float y) {
    start_vec_ = project_to_sphere(x, y);
    drag_start_ = orientation_;
}

glm::quat Arcball::update_drag(float x, float y) const {
    glm::vec3 end_vec = project_to_sphere(x, y);

    // Rotation axis and angle from start to end
    glm::vec3 axis = glm::cross(start_vec_, end_vec);
    float dot = glm::dot(start_vec_, end_vec);

    if (glm::length(axis) < 1e-6f) {
        return drag_start_;
    }

    // Quaternion from axis-angle (half-angle encoding)
    glm::quat drag_rot = glm::quat(dot, axis.x, axis.y, axis.z);
    drag_rot = glm::normalize(drag_rot);

    return drag_rot * drag_start_;
}

void Arcball::end_drag(float x, float y) {
    orientation_ = update_drag(x, y);
}

} // namespace sloshing
