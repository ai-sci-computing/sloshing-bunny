/**
 * @file gui_manager.cpp
 * @brief ImGui control panel implementation.
 */
#include "gui/gui_manager.h"
#include "rendering/renderer.h"
#include <imgui.h>

namespace sloshing {

void GuiManager::draw(FluidConfig& config, float fps, uint32_t particle_count,
                      float sim_time_ms,
                      bool& refill_requested, bool& pause,
                      FluidRenderMode& render_mode,
                      const SplashDiagnostics* splash_diag,
                      uint32_t sdf_spray_count,
                      bool& use_hdr, bool& env_changed,
                      float& exposure) {
    ImGui::Begin("Sloshing Bunny");

    // Performance
    ImGui::Text("FPS: %.1f", fps);
    ImGui::Text("Particles: %u", particle_count);
    ImGui::Text("Sim time: %.1f ms", sim_time_ms);
    ImGui::Separator();

    // Fill level and particle size
    ImGui::SliderFloat("Fill Level", &config.fill_level, 0.1f, 0.9f);
    ImGui::SliderFloat("Particle Size", &config.particle_radius, 0.010f, 0.040f, "%.3f");
    if (ImGui::IsItemEdited()) {
        config.smoothing_radius = 4.0f * config.particle_radius;
    }
    refill_requested = ImGui::Button("Refill");
    ImGui::SameLine();
    ImGui::TextDisabled("(updates particle size)");
    ImGui::Separator();

    // Simulation controls
    ImGui::Checkbox("Pause", &pause);
    ImGui::SliderFloat("Gravity", &config.gravity, 0.0f, 30.0f);
    ImGui::SliderInt("Substeps", &config.substeps, 1, 6);
    ImGui::SliderInt("Density Iters", &config.max_density_iterations, 1, 8);
    ImGui::SliderInt("Divergence Iters", &config.max_divergence_iterations, 1, 8);
    ImGui::SliderFloat("Viscosity", &config.viscosity_c, 0.0f, 0.5f);
    ImGui::SliderFloat("Vorticity", &config.vorticity_epsilon, 0.0f, 0.1f);
    ImGui::SliderFloat("Wall Adhesion", &config.adhesion, 0.0f, 1.0f);
    ImGui::Separator();

    // Rendering mode
    const char* mode_names[] = {"Particles", "Marching Cubes", "Surface + Particles"};
    int mode_idx = static_cast<int>(render_mode);
    if (ImGui::Combo("Render Mode", &mode_idx, mode_names, 3)) {
        render_mode = static_cast<FluidRenderMode>(mode_idx);
    }

    env_changed = false;
    if (ImGui::Checkbox("Environment", &use_hdr)) {
        env_changed = true;
    }
    ImGui::SliderFloat("Exposure", &exposure, 0.5f, 5.0f);

    // Splash tuning
    if (ImGui::CollapsingHeader("Splash")) {
        int full = static_cast<int>(config.splash_full_nbrs);
        int minN = static_cast<int>(config.splash_min_nbrs);
        int surf = static_cast<int>(config.surface_threshold);
        if (ImGui::SliderInt("Full Nbrs", &full, 15, 30))
            config.splash_full_nbrs = static_cast<uint32_t>(full);
        if (ImGui::SliderInt("Min Nbrs", &minN, 0, 20))
            config.splash_min_nbrs = static_cast<uint32_t>(minN);
        if (ImGui::SliderInt("Surface Thresh", &surf, 10, 27))
            config.surface_threshold = static_cast<uint32_t>(surf);
        ImGui::SliderFloat("Boost", &config.splash_boost, 0.0f, 2.0f);
        ImGui::SliderFloat("Boost Min Speed", &config.splash_speed_min, 0.0f, 1.0f);

        if (splash_diag) {
            ImGui::Separator();
            ImGui::Text("Surface: %u  Spray(solver): %u", splash_diag->num_surface, splash_diag->num_spray);
            ImGui::Text("Spray(SDF): %u", sdf_spray_count);
            ImGui::Text("Max sfc speed: %.3f m/s", splash_diag->max_surface_speed);
            ImGui::Text("Avg sfc speed: %.3f m/s", splash_diag->avg_surface_speed);
            ImGui::Text("Avg completeness: %.2f", splash_diag->avg_completeness);
            ImGui::Text("Max atten: %.2f", splash_diag->max_kappa_atten);
            ImGui::Text("Max sfc div: %.1f", splash_diag->max_div_surface);
            ImGui::Text("Boosted: %u", splash_diag->num_boosted);
        }
    }

    ImGui::End();
}

} // namespace sloshing
