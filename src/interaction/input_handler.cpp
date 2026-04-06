/**
 * @file input_handler.cpp
 * @brief Input handling: arcball rotation, translation drag, zoom.
 */
#include "interaction/input_handler.h"
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <cmath>

namespace sloshing {

static InputHandler* s_handler = nullptr;

void InputHandler::init(GLFWwindow* window) {
    s_handler = this;
    glfwSetMouseButtonCallback(window, mouse_button_callback);
    glfwSetCursorPosCallback(window, cursor_pos_callback);
    glfwSetScrollCallback(window, scroll_callback);
    glfwSetKeyCallback(window, key_callback);
}

void InputHandler::update(GLFWwindow* window, Camera& camera) {
    glfwGetWindowSize(window, &screen_width_, &screen_height_);
    arcball_.set_screen_size(screen_width_, screen_height_);

    camera.zoom(scroll_delta_);
    scroll_delta_ = 0.0f;

    // Store yaw so callbacks can transform screen→world
    camera_yaw_ = camera.yaw;
    arcball_.set_camera_yaw(camera.yaw);

    // Arrow key orbit
    const float yaw_speed = 1.5f; // radians per second (approx at 60fps)
    if (arrow_left_)  camera.yaw -= yaw_speed / 60.0f;
    if (arrow_right_) camera.yaw += yaw_speed / 60.0f;

    // Compute drag acceleration from velocity change
    drag_accel_ = drag_velocity_ - prev_velocity_;
    prev_velocity_ = drag_velocity_;

    // Decay translation back to center when not dragging (spring effect)
    if (!translating_) {
        translation_ *= 0.95f;
        drag_velocity_ *= 0.9f;
    }
}

void InputHandler::mouse_button_callback(GLFWwindow* window, int button, int action, int mods) {
    ImGui_ImplGlfw_MouseButtonCallback(window, button, action, mods);
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (!s_handler) return;

    double x, y;
    glfwGetCursorPos(window, &x, &y);

    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        if (action == GLFW_PRESS) {
            s_handler->rotating_ = true;
            s_handler->arcball_.begin_drag(static_cast<float>(x), static_cast<float>(y));
        } else {
            s_handler->rotating_ = false;
            s_handler->arcball_.end_drag(static_cast<float>(x), static_cast<float>(y));
        }
    }

    if (button == GLFW_MOUSE_BUTTON_RIGHT) {
        if (action == GLFW_PRESS) {
            s_handler->translating_ = true;
            s_handler->last_mouse_ = glm::vec2(x, y);
            s_handler->drag_velocity_ = glm::vec3(0.0f);
        } else {
            s_handler->translating_ = false;
        }
    }
}

void InputHandler::cursor_pos_callback(GLFWwindow* window, double xpos, double ypos) {
    ImGui_ImplGlfw_CursorPosCallback(window, xpos, ypos);
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (!s_handler) return;

    glm::vec2 pos(xpos, ypos);

    if (s_handler->rotating_) {
        s_handler->arcball_.end_drag(static_cast<float>(xpos), static_cast<float>(ypos));
        s_handler->arcball_.begin_drag(static_cast<float>(xpos), static_cast<float>(ypos));
    }

    if (s_handler->translating_) {
        glm::vec2 delta = pos - s_handler->last_mouse_;
        s_handler->last_mouse_ = pos;

        // Convert pixel delta to world-space translation.
        // Camera right = (cos(yaw), 0, -sin(yaw)), up = (0,1,0).
        float scale = 3.0f / s_handler->screen_height_;
        float cy = std::cos(s_handler->camera_yaw_);
        float sy = std::sin(s_handler->camera_yaw_);
        glm::vec3 move(
            delta.x * scale * cy,
            -delta.y * scale,
            -delta.x * scale * sy
        );

        s_handler->translation_ += move;
        s_handler->drag_velocity_ = move * 60.0f; // approximate velocity at 60fps
    }
}

void InputHandler::scroll_callback(GLFWwindow* window, double xoffset, double yoffset) {
    ImGui_ImplGlfw_ScrollCallback(window, xoffset, yoffset);
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (!s_handler) return;

    s_handler->scroll_delta_ += static_cast<float>(yoffset);
}

void InputHandler::key_callback(GLFWwindow* window, int key, int scancode, int action, int mods) {
    ImGui_ImplGlfw_KeyCallback(window, key, scancode, action, mods);
    if (!s_handler) return;

    if (key == GLFW_KEY_F12 && action == GLFW_PRESS) {
        s_handler->screenshot_requested_ = true;
    }
    if (key == GLFW_KEY_LEFT) {
        s_handler->arrow_left_ = (action != GLFW_RELEASE);
    }
    if (key == GLFW_KEY_RIGHT) {
        s_handler->arrow_right_ = (action != GLFW_RELEASE);
    }
}

} // namespace sloshing
