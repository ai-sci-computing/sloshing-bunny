/**
 * @file timer.cpp
 * @brief Implementation of the Timer class.
 */
#include "core/timer.h"
#include <GLFW/glfw3.h>

namespace sloshing {

void Timer::tick() {
    double now = glfwGetTime();
    if (last_time_ < 0.0) {
        last_time_ = now;
        dt_ = 0.0f;
        return;
    }
    dt_ = static_cast<float>(now - last_time_);
    // Clamp to avoid spiral-of-death after debugger pause
    if (dt_ > 0.1f) dt_ = 0.1f;
    elapsed_ += dt_;
    last_time_ = now;
}

} // namespace sloshing
