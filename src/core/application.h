/**
 * @file application.h
 * @brief Main application class -- owns the window, render loop, and all subsystems.
 *
 * The Application class is the top-level entry point for the sloshing fluid
 * simulation. It creates the GLFW window, initialises OpenGL 4.1 and Dear ImGui,
 * and owns every subsystem: frame timer, mesh loading, signed-distance field,
 * particle seeding, DFSPH solver, Marching Cubes surface reconstruction, GPU
 * renderer, input handling, and the ImGui control panel.
 *
 * The simulation runs in **container-local space**: rotating the container
 * rotates the gravity vector instead of the geometry, so the SDF never needs
 * recomputation after a mesh is loaded.
 */
#pragma once

#include "core/timer.h"
#include "geometry/mesh.h"
#include "geometry/marching_cubes.h"
#include "simulation/sdf.h"
#include "simulation/particle_system.h"
#include "simulation/dfsph_solver.h"
#include "simulation/fluid_config.h"
#include "simulation/density_field.h"
#include "rendering/renderer.h"
#include "interaction/input_handler.h"
#include "gui/gui_manager.h"

#include <string>
#include <memory>
#include <vector>

struct GLFWwindow;

namespace sloshing {

/**
 * @class Application
 * @brief Top-level orchestrator: creates the GLFW window, initialises OpenGL and ImGui,
 *        and runs the main loop (input -> simulate -> render -> swap).
 *
 * Owns all subsystems and manages the per-frame pipeline:
 * 1. Poll input (mouse drag -> arcball / translation, keyboard shortcuts).
 * 2. Step the DFSPH solver (pressure + divergence correction).
 * 3. Optionally reconstruct the fluid surface with Marching Cubes.
 * 4. Render particles or the MC surface mesh.
 * 5. Draw the ImGui control panel.
 * 6. Swap buffers.
 */
class Application {
public:
    /**
     * @brief Construct the application, creating the window and all subsystems.
     * @param mesh_path Path to the OBJ mesh file to use as the container.
     * @param title     Window title shown in the title bar.
     * @param width     Initial window width in screen coordinates.
     * @param height    Initial window height in screen coordinates.
     *
     * Calls init_glfw(), init_opengl(), and init_imgui() in sequence, then
     * loads the mesh and seeds particles inside it.
     */
    Application(const std::string& mesh_path,
                const std::string& title = "Sloshing Bunny",
                int width = 1280, int height = 720);

    /**
     * @brief Destructor. Tears down ImGui, destroys the GLFW window, and
     *        terminates GLFW.
     */
    ~Application();

    /// Non-copyable (owns OpenGL context and GPU resources).
    Application(const Application&) = delete;
    /// Non-copyable.
    Application& operator=(const Application&) = delete;

    /**
     * @brief Enter the main loop.
     *
     * Runs until the window is closed. Each iteration ticks the timer,
     * processes input, steps the simulation (unless paused), reconstructs
     * the Marching Cubes surface if that render mode is active, renders the
     * frame, and swaps buffers.
     */
    void run();

private:
    /**
     * @brief Create the GLFW window and set up the OpenGL context.
     * @param title  Window title.
     * @param width  Requested window width in screen coordinates.
     * @param height Requested window height in screen coordinates.
     */
    void init_glfw(const std::string& title, int width, int height);

    /**
     * @brief Load OpenGL function pointers (via GLAD) and set default GL state
     *        (depth test, blending, clear colour, etc.).
     */
    void init_opengl();

    /**
     * @brief Initialise Dear ImGui with the GLFW and OpenGL 3 backends.
     */
    void init_imgui();

    /**
     * @brief Shut down ImGui, destroy the window, and call glfwTerminate().
     */
    void shutdown();

    /**
     * @brief Load a container mesh and rebuild the SDF.
     * @param path Path to the OBJ file.
     *
     * Loads the OBJ file, voxelises it into a signed-distance field, and
     * reseeds particles inside the new container. Because the simulation
     * runs in container-local space, the SDF is computed once and reused
     * regardless of rotation.
     */
    void load_mesh(const std::string& path);

    /**
     * @brief Re-seed particles inside the current mesh container.
     *
     * Clears existing particles and fills the SDF interior with a Poisson-disk
     * or jittered-grid sampling, then resets the solver state (densities,
     * pressure stiffness, etc.). Rest density is auto-computed from the
     * initial particle distribution and must not be overwritten by GUI
     * config updates.
     */
    void refill_particles();

    GLFWwindow* window_ = nullptr;   ///< GLFW window handle.
    int fb_width_ = 0;               ///< Framebuffer width in pixels (may differ from window size on HiDPI).
    int fb_height_ = 0;              ///< Framebuffer height in pixels.

    // -- Subsystems --------------------------------------------------------
    Timer timer_;                             ///< Frame delta-time and FPS tracking.
    Mesh mesh_;                               ///< Currently loaded triangle mesh (container geometry).
    SDF sdf_;                                 ///< Signed-distance field voxelised from the mesh.
    ParticleSystem particles_;                ///< Fluid particle positions, velocities, and per-particle data.
    std::unique_ptr<DFSPHSolver> solver_;     ///< DFSPH pressure/divergence solver (heap-allocated for forward decl).
    FluidConfig config_;                      ///< Runtime-tunable simulation parameters (viscosity, gravity, etc.).
    Renderer renderer_;                       ///< OpenGL renderer for particles, mesh wireframe, and MC surface.
    InputHandler input_;                      ///< Mouse / keyboard input dispatcher.
    GuiManager gui_;                          ///< Dear ImGui control panel.

    // -- State -------------------------------------------------------------
    std::string mesh_path_;                   ///< Path to the currently loaded container mesh.
    bool paused_ = false;                     ///< True when the simulation is paused (rendering continues).
    float sim_time_ms_ = 0.0f;               ///< Wall-clock time spent in the solver last frame (milliseconds).
    bool use_hdr_ = true;                     ///< Whether HDR environment lighting is enabled.

    // -- Marching Cubes state ----------------------------------------------
    DensityField density_field_;              ///< Scalar field sampled from particle data for MC isosurface extraction.
    MCGrid mc_grid_;                          ///< Marching Cubes voxel grid (axis-aligned, covers the container AABB).
    MCMesh mc_mesh_;                          ///< Triangle mesh output of the Marching Cubes pass.
    float mc_cell_size_ = 0.04f;              ///< MC grid cell size (default = h/2).
    float mc_iso_value_ = 0.0f;              ///< MC iso-value (0 = auto from rest_density).

    // -- Spray / bulk separation buffers (reused each frame to avoid allocation) --
    std::vector<glm::vec3> bulk_positions_;   ///< Positions of particles classified as bulk fluid.
    std::vector<glm::vec3> spray_positions_;  ///< Positions of particles classified as spray / splash.
    std::vector<glm::vec3> spray_velocities_; ///< Velocities of spray particles (used for streak rendering).
    uint32_t sdf_spray_count_ = 0;            ///< Number of particles classified as spray via SDF distance.
    float render_zb_ms_ = 0.0f;              ///< Wall-clock time for Zhu-Bridson SDF evaluation (milliseconds).
};

} // namespace sloshing
