/**
 * @file camera.h
 * @brief Orbit camera for 3D viewing of the fluid simulation scene.
 *
 * Provides a simple orbital camera model that revolves around a target point
 * at a configurable distance. The camera's position is controlled by yaw
 * (horizontal orbit angle) and elevation (vertical offset), making it suitable
 * for inspecting a container of fluid from any angle.
 */
#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <cmath>

namespace sloshing {

/**
 * @class Camera
 * @brief Simple orbit camera that revolves around a target point at a given
 *        distance, controlled by yaw and elevation parameters.
 *
 * The camera computes its eye position on a sphere centered at @c target.
 * The horizontal position is set by @c yaw (radians), the vertical offset by
 * @c elevation (fraction of distance above the target), and the radius by
 * @c distance. This model supports mouse-driven orbit and scroll-zoom input.
 */
class Camera {
public:
    /// @brief World-space point the camera orbits around and looks at.
    glm::vec3 target{0.0f};

    /// @brief Distance from the target point to the camera eye, in world units.
    float distance = 3.0f;

    /// @brief Vertical field of view in degrees.
    float fov = 45.0f;

    /// @brief Near clipping plane distance.
    float near_plane = 0.01f;

    /// @brief Far clipping plane distance.
    float far_plane = 100.0f;

    float elevation = 0.15f; ///< Vertical angle offset (fraction of distance). >0 looks down.
    float yaw = 0.0f;       ///< Horizontal orbit angle in radians.

    /**
     * @brief Compute the view (camera) matrix for the current orbit state.
     *
     * Calculates the eye position from yaw, elevation, and distance, then
     * builds a lookAt matrix targeting the orbit center with Y-up orientation.
     *
     * @return A 4x4 view matrix suitable for the OpenGL pipeline.
     */
    glm::mat4 view_matrix() const {
        float cx = std::sin(yaw) * distance;
        float cz = std::cos(yaw) * distance;
        float cy = distance * elevation;
        glm::vec3 eye = target + glm::vec3(cx, cy, cz);
        return glm::lookAt(eye, target, glm::vec3(0.0f, 1.0f, 0.0f));
    }

    /**
     * @brief Compute the perspective projection matrix.
     *
     * Uses the camera's FOV, near/far planes, and the given viewport aspect
     * ratio to build a standard perspective projection.
     *
     * @param aspect  Viewport width divided by height (e.g. 16/9).
     * @return A 4x4 perspective projection matrix.
     */
    glm::mat4 projection_matrix(float aspect) const {
        return glm::perspective(glm::radians(fov), aspect, near_plane, far_plane);
    }

    /**
     * @brief Adjust the orbit distance (zoom in/out).
     *
     * Positive delta zooms in (decreases distance), negative zooms out.
     * Distance is clamped to a minimum of 0.1 to prevent inverting.
     *
     * @param delta  Scroll or zoom input value. Scaled internally by 0.3.
     */
    void zoom(float delta) {
        distance = glm::max(0.1f, distance - delta * 0.3f);
    }
};

} // namespace sloshing
