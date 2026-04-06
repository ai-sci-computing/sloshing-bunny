/**
 * @file gui_manager.h
 * @brief Dear ImGui control panel for runtime simulation parameter tuning.
 *
 * Renders a single ImGui window containing sliders, dropdowns, and read-only
 * performance counters. All mutable simulation parameters are exposed through
 * the FluidConfig reference so changes take effect on the next solver step.
 */
#pragma once

#include "simulation/fluid_config.h"
#include "simulation/dfsph_solver.h"
#include <string>
#include <vector>

namespace sloshing {

// Forward declaration (defined in rendering/renderer.h).
enum class FluidRenderMode;

/**
 * @class GuiManager
 * @brief Dear ImGui control panel for adjusting simulation parameters,
 *        choosing render modes, and monitoring performance.
 *
 * Stateless -- all mutable data is passed by reference through draw().
 * The class itself holds no persistent state between frames.
 */
class GuiManager {
public:
    /**
     * @brief Render the ImGui control panel for the current frame.
     *
     * Draws sliders and dropdowns for all runtime-tunable parameters
     * (viscosity, gravity scale, solver iterations, etc.), render mode
     * selector (particles / Marching Cubes / hybrid), performance
     * statistics (FPS, solver time, particle count), splash diagnostics,
     * and HDR exposure control.
     *
     * @param config            Mutable reference to the fluid simulation
     *                          configuration. Slider changes are written
     *                          directly here. Note: rest_density is auto-
     *                          computed at particle seeding time and must
     *                          not be overwritten by GUI updates.
     * @param fps               Current frames-per-second (displayed read-only).
     * @param particle_count    Number of active fluid particles (displayed read-only).
     * @param sim_time_ms       Wall-clock time of the last solver step in
     *                          milliseconds (displayed read-only).
     * @param refill_requested  Set to true when the user clicks the "Refill"
     *                          button (caller should reseed particles).
     * @param pause             In/out pause toggle. The user can pause/unpause
     *                          the simulation via a checkbox.
     * @param render_mode       In/out render mode enum (particles, MC surface,
     *                          hybrid).
     * @param splash_diag       Optional pointer to splash diagnostics from the
     *                          solver (may be nullptr if unavailable). Displayed
     *                          in a collapsible section.
     * @param sdf_spray_count   Number of particles classified as spray via SDF
     *                          distance (displayed read-only).
     * @param use_hdr           In/out toggle for HDR environment lighting.
     * @param env_changed       Set to true if use_hdr was toggled this frame
     *                          (signals the renderer to reload environment maps).
     * @param exposure          In/out HDR exposure value controlled by a slider.
     */
    void draw(FluidConfig& config, float fps, uint32_t particle_count,
              float sim_time_ms,
              bool& refill_requested, bool& pause,
              FluidRenderMode& render_mode,
              const SplashDiagnostics* splash_diag,
              uint32_t sdf_spray_count,
              bool& use_hdr, bool& env_changed,
              float& exposure);
};

} // namespace sloshing
