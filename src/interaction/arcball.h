/**
 * @file arcball.h
 * @brief Shoemake arcball rotation for interactive container dragging.
 *
 * Implements the classic arcball interface: a virtual trackball sphere is
 * centred on the viewport. Mouse positions are projected onto this sphere
 * (or onto a hyperbolic sheet outside the sphere radius), and the great-arc
 * rotation between the start and current projected points becomes the
 * incremental quaternion rotation applied to the container.
 *
 * A camera-yaw correction (screen_to_world_) ensures that dragging always
 * feels natural regardless of the current camera orbit angle.
 */
#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace sloshing {

/**
 * @class Arcball
 * @brief Maps 2D mouse drags to 3D quaternion rotations using Shoemake's
 *        arcball algorithm.
 *
 * The typical call sequence each frame is:
 * 1. set_screen_size() once (or on resize).
 * 2. set_camera_yaw() each frame so rotation axes stay camera-relative.
 * 3. begin_drag() on mouse-button press.
 * 4. update_drag() on mouse move (returns the incremental rotation).
 * 5. end_drag() on mouse-button release (bakes the rotation).
 *
 * orientation() always returns the accumulated rotation that should be
 * applied to the container's model matrix.
 */
class Arcball {
public:
    /**
     * @brief Set the viewport dimensions used to normalise mouse coordinates.
     * @param width  Viewport width in pixels.
     * @param height Viewport height in pixels.
     *
     * Must be called at least once before any drag operations, and again
     * whenever the window is resized.
     */
    void set_screen_size(int width, int height);

    /**
     * @brief Begin an arcball drag gesture.
     * @param x Screen x-coordinate of the mouse press (pixels, origin top-left).
     * @param y Screen y-coordinate of the mouse press.
     *
     * Projects (x, y) onto the virtual trackball sphere and stores the
     * result as the drag start vector. Also snapshots the current
     * orientation so that update_drag() can compute a relative rotation.
     */
    void begin_drag(float x, float y);

    /**
     * @brief Compute the incremental rotation for the current mouse position.
     * @param x Current screen x-coordinate (pixels).
     * @param y Current screen y-coordinate (pixels).
     * @return Quaternion representing the rotation from the drag start point
     *         to the current point on the virtual sphere.
     *
     * Does not modify internal state -- safe to call repeatedly during a
     * drag without accumulating error.
     */
    glm::quat update_drag(float x, float y) const;

    /**
     * @brief End the drag gesture and bake the final rotation.
     * @param x Final screen x-coordinate (pixels).
     * @param y Final screen y-coordinate (pixels).
     *
     * Computes the final incremental rotation and multiplies it into the
     * accumulated orientation_ so that subsequent drags start from the
     * new orientation.
     */
    void end_drag(float x, float y);

    /**
     * @brief Get the accumulated container orientation.
     * @return Const reference to the unit quaternion representing the total
     *         rotation accumulated over all completed drag gestures.
     */
    const glm::quat& orientation() const { return orientation_; }

    /**
     * @brief Reset the accumulated orientation to identity (no rotation).
     */
    void reset() { orientation_ = glm::quat(1, 0, 0, 0); }

    /**
     * @brief Set the current camera yaw for camera-relative rotation.
     * @param yaw Camera yaw angle in radians.
     *
     * Builds a screen_to_world_ quaternion that rotates the arcball's
     * projected sphere vectors from screen space into world space. This
     * ensures that horizontal mouse drags always rotate around the
     * screen-vertical axis regardless of the camera's orbit position.
     */
    void set_camera_yaw(float yaw);

private:
    /**
     * @brief Project a screen-space point onto the virtual trackball sphere.
     * @param x Screen x-coordinate (pixels).
     * @param y Screen y-coordinate (pixels).
     * @return Unit-length 3D vector on (or near) the unit hemisphere.
     *
     * Normalises the screen coordinate to [-1, 1], then projects onto a
     * unit hemisphere. For points outside the sphere's silhouette the
     * projection falls back to a hyperbolic sheet so that large drags
     * still produce smooth rotations.
     */
    glm::vec3 project_to_sphere(float x, float y) const;

    int width_ = 1;                            ///< Viewport width in pixels.
    int height_ = 1;                           ///< Viewport height in pixels.
    glm::vec3 start_vec_{0, 0, 1};             ///< Projected sphere vector at the start of the current drag.
    glm::quat orientation_{1, 0, 0, 0};        ///< Accumulated rotation (product of all completed drags).
    glm::quat drag_start_{1, 0, 0, 0};         ///< Snapshot of orientation_ at the moment begin_drag() was called.
    glm::quat screen_to_world_{1, 0, 0, 0};    ///< Rotation from screen-space drag axes to world-space, derived from camera yaw.
};

} // namespace sloshing
