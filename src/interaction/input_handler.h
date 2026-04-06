/**
 * @file input_handler.h
 * @brief GLFW mouse and keyboard input dispatching for the simulation.
 *
 * Bridges GLFW's C-style callbacks to the application's C++ subsystems:
 *
 * | Input              | Action                                                |
 * |--------------------|-------------------------------------------------------|
 * | Left mouse drag    | Rotate container via Arcball                          |
 * | Right mouse drag   | Translate container on the screen plane                |
 * | Scroll wheel       | Zoom camera in/out                                    |
 * | Arrow keys (L/R)   | Orbit camera yaw                                      |
 * | F12                | Capture screenshot                                    |
 *
 * Right-drag translation produces an inertial acceleration
 * (drag_acceleration()) that is fed into the solver as an external force,
 * creating the characteristic sloshing motion.
 */
#pragma once

#include "interaction/arcball.h"
#include "rendering/camera.h"
#include <glm/glm.hpp>

struct GLFWwindow;

namespace sloshing {

/**
 * @class InputHandler
 * @brief Connects GLFW input events to arcball rotation, container translation,
 *        camera zoom/orbit, and screenshot capture.
 *
 * Uses static GLFW callbacks that retrieve the InputHandler instance via
 * glfwGetWindowUserPointer(). Call init() once to register the callbacks,
 * then update() each frame to apply accumulated scroll deltas and arrow-key
 * camera orbiting.
 */
class InputHandler {
public:
    /**
     * @brief Register GLFW input callbacks on the given window.
     * @param window GLFW window handle. Its user pointer is set to `this`.
     *
     * Installs mouse button, cursor position, scroll, and key callbacks.
     * Must be called before the first frame.
     */
    void init(GLFWwindow* window);

    /**
     * @brief Per-frame update: apply scroll zoom and arrow-key camera orbit.
     * @param window GLFW window handle (used to query framebuffer size).
     * @param camera Camera to modify (zoom distance and yaw angle).
     *
     * Also computes drag_acceleration_ from the finite difference of
     * translation velocity, and forwards the current camera yaw to the
     * arcball so that rotation axes stay camera-relative.
     */
    void update(GLFWwindow* window, Camera& camera);

    /**
     * @brief Access the internal Arcball for reading orientation or resetting.
     * @return Mutable reference to the arcball.
     */
    Arcball& arcball() { return arcball_; }

    /**
     * @brief Get the accumulated container translation from right-mouse drag.
     * @return World-space translation offset (x = right, y = up, z = 0).
     *
     * This offset is applied to the container's model matrix so the
     * container visually moves. The corresponding inertial force is
     * obtained separately via drag_acceleration().
     */
    const glm::vec3& translation() const { return translation_; }

    /**
     * @brief Get the inertial acceleration caused by right-mouse dragging.
     * @return Approximate acceleration vector (m/s^2 in simulation units).
     *
     * Computed as the finite difference of the drag velocity between the
     * current and previous frame. Applied as an external body force in the
     * DFSPH solver to make the fluid slosh when the container is dragged.
     */
    glm::vec3 drag_acceleration() const { return drag_accel_; }

    /**
     * @brief Check (and consume) whether a screenshot was requested via F12.
     * @return true exactly once after the F12 key is pressed; false otherwise.
     *
     * Calling this function clears the internal flag, so a single F12 press
     * triggers exactly one screenshot.
     */
    bool consume_screenshot_request() {
        bool r = screenshot_requested_;
        screenshot_requested_ = false;
        return r;
    }

private:
    /**
     * @brief GLFW mouse button callback (static, delegates to instance).
     *
     * Left button starts/stops arcball rotation. Right button starts/stops
     * translation drag. Ignores input when ImGui wants mouse capture.
     */
    static void mouse_button_callback(GLFWwindow* window, int button, int action, int mods);

    /**
     * @brief GLFW cursor position callback (static, delegates to instance).
     *
     * During a left drag, forwards the position to arcball_.update_drag().
     * During a right drag, updates translation_ and drag_velocity_.
     */
    static void cursor_pos_callback(GLFWwindow* window, double xpos, double ypos);

    /**
     * @brief GLFW scroll callback (static, delegates to instance).
     *
     * Accumulates vertical scroll delta; consumed by update() to zoom camera.
     */
    static void scroll_callback(GLFWwindow* window, double xoffset, double yoffset);

    /**
     * @brief GLFW key callback (static, delegates to instance).
     *
     * Handles F12 (screenshot), left/right arrow keys (camera orbit), and
     * any other keyboard shortcuts.
     */
    static void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods);

    Arcball arcball_;                  ///< Arcball controller for container rotation.
    bool rotating_ = false;           ///< True while the left mouse button is held (arcball drag active).
    bool translating_ = false;        ///< True while the right mouse button is held (translation drag active).
    float scroll_delta_ = 0.0f;       ///< Accumulated scroll wheel delta since last update().

    // -- Translation drag state ------------------------------------------------
    glm::vec3 translation_{0.0f};     ///< Accumulated screen-plane translation of the container.
    glm::vec2 last_mouse_{0.0f};      ///< Last cursor position during a right-drag (pixels).
    glm::vec3 prev_velocity_{0.0f};   ///< Drag velocity from the previous frame (for acceleration finite diff).
    glm::vec3 drag_velocity_{0.0f};   ///< Current-frame drag velocity (world units / second).
    glm::vec3 drag_accel_{0.0f};      ///< Finite-difference acceleration of the container drag.
    int screen_width_ = 1;            ///< Cached viewport width (pixels), for normalising mouse deltas.
    int screen_height_ = 1;           ///< Cached viewport height (pixels).
    bool screenshot_requested_ = false;///< Set by F12 key callback, cleared by consume_screenshot_request().
    float camera_yaw_ = 0.0f;         ///< Current camera yaw in radians, forwarded to the arcball.
    bool arrow_left_ = false;         ///< True while the left-arrow key is held.
    bool arrow_right_ = false;        ///< True while the right-arrow key is held.
};

} // namespace sloshing
