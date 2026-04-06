/**
 * @file timer.h
 * @brief Simple frame timer for delta-time tracking.
 *
 * Provides per-frame delta time, cumulative elapsed time, and an instantaneous
 * FPS estimate. Uses glfwGetTime() as the underlying clock source.
 */
#pragma once

namespace sloshing {

/**
 * @class Timer
 * @brief Tracks frame-to-frame delta time and elapsed time using GLFW's
 *        high-resolution monotonic clock (glfwGetTime()).
 *
 * Usage: call tick() exactly once at the top of each frame, then read dt(),
 * elapsed(), or fps() as needed during that frame.
 */
class Timer {
public:
    /**
     * @brief Advance the timer by one frame.
     *
     * Reads glfwGetTime(), computes delta time since the previous call,
     * and accumulates elapsed time. On the very first call (last_time_ < 0)
     * the delta is set to zero so there is no initial spike.
     */
    void tick();

    /**
     * @brief Get the time elapsed since the previous tick() call.
     * @return Delta time in seconds. Zero before the first tick.
     */
    float dt() const { return dt_; }

    /**
     * @brief Get the total wall-clock time since the first tick() call.
     * @return Cumulative elapsed time in seconds.
     */
    float elapsed() const { return elapsed_; }

    /**
     * @brief Compute an instantaneous frames-per-second estimate.
     * @return 1 / dt, or 0 if dt is zero (before the first tick).
     *
     * This is a simple reciprocal of the last frame's delta time, not a
     * windowed average. The caller may apply additional smoothing if desired.
     */
    float fps() const { return dt_ > 0.0f ? 1.0f / dt_ : 0.0f; }

private:
    double last_time_ = -1.0;  ///< glfwGetTime() value from the previous tick(); negative sentinel means "first call".
    float dt_ = 0.0f;          ///< Delta time for the current frame (seconds).
    float elapsed_ = 0.0f;     ///< Cumulative elapsed time since the first tick() (seconds).
};

} // namespace sloshing
