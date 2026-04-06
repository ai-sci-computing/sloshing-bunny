/**
 * @file application.cpp
 * @brief Implementation of the Application class.
 */
#include "core/application.h"

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/screenshot.h"

#include <stdexcept>
#include <iostream>
#include <chrono>
#include <filesystem>

namespace sloshing {

Application::Application(const std::string& mesh_path,
                         const std::string& title, int width, int height)
    : mesh_path_(mesh_path) {
    init_glfw(title, width, height);
    init_opengl();

    init_imgui();
    // Set up input handling AFTER ImGui — our callbacks override ImGui's
    // ImGui still gets input via ImGui_ImplGlfw_NewFrame() polling
    input_.init(window_);

    // Set up rendering
    renderer_.particles.init();
    renderer_.mc_fluid.init();
    renderer_.spray.init();
    renderer_.caustics.init(256);
    renderer_.scene_fbo.create(fb_width_, fb_height_, true, true);
    renderer_.container_depth_fbo.create(fb_width_, fb_height_, false, true);
    // Load environment map
    if (!renderer_.environment.loadHDR("hdr/ferndale_studio_01_4k.hdr", 512))
        renderer_.environment.init(256);
    renderer_.camera.distance = 4.0f;

    // Default config — tuned for stable fluid at ~20-30fps
    config_.particle_radius = 0.013f;
    config_.smoothing_radius = 0.052f;  // 4x particle radius

    // Load initial mesh
    load_mesh(mesh_path_);
}

Application::~Application() {
    shutdown();
}

void Application::load_mesh(const std::string& path) {
    std::cout << "Loading mesh: " << path << "\n";
    if (!mesh_.load_obj(path)) {
        std::cerr << "Failed to load mesh: " << path << "\n";
        return;
    }

    // Center and scale the mesh — diagonal=2.0 gives good particle density
    glm::vec3 center = mesh_.bounding_box.center();
    float scale = 2.0f / mesh_.bounding_box.diagonal();
    for (auto& v : mesh_.vertices) {
        v = (v - center) * scale;
    }
    mesh_.bounding_box = AABB{};
    for (const auto& v : mesh_.vertices) {
        mesh_.bounding_box.expand(v);
    }
    mesh_.compute_normals();

    // Set up container rendering
    renderer_.container.init(mesh_);

    // Build SDF
    std::cout << "Building SDF...\n";
    sdf_.build(mesh_, 128, 0.02f);
    std::cout << "SDF done.\n";

    // Fill with particles
    refill_particles();

    // Reset orientation
    input_.arcball().reset();
}

void Application::refill_particles() {
    particles_.clear();
    particles_.fill_volume(sdf_, config_.fill_level, config_.particle_radius);
    solver_ = std::make_unique<DFSPHSolver>(particles_, sdf_, config_);
    // DFSPH auto-computes rest_density — sync it back to our config
    config_.rest_density = solver_->config().rest_density;
}

// ---------------------------------------------------------------------------
void Application::init_glfw(const std::string& title, int width, int height) {
    if (!glfwInit()) {
        throw std::runtime_error("Failed to initialise GLFW");
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 4);

    window_ = glfwCreateWindow(width, height, title.c_str(), nullptr, nullptr);
    if (!window_) {
        glfwTerminate();
        throw std::runtime_error("Failed to create GLFW window");
    }

    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);
    glfwGetFramebufferSize(window_, &fb_width_, &fb_height_);
}

void Application::init_opengl() {
    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress))) {
        throw std::runtime_error("Failed to initialise GLAD");
    }

    std::cout << "OpenGL " << glGetString(GL_VERSION) << "\n";
    std::cout << "Renderer: " << glGetString(GL_RENDERER) << "\n";

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_MULTISAMPLE);
    glClearColor(0.08f, 0.08f, 0.1f, 1.0f);
}

void Application::init_imgui() {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window_, true);
    ImGui_ImplOpenGL3_Init("#version 410");
}

void Application::run() {
    while (!glfwWindowShouldClose(window_)) {
        glfwPollEvents();
        timer_.tick();

        glfwGetFramebufferSize(window_, &fb_width_, &fb_height_);
        glViewport(0, 0, fb_width_, fb_height_);

        // --- Input ---
        input_.update(window_, renderer_.camera);

        // --- ImGui ---
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        bool refill = false;
        bool env_changed = false;
        const SplashDiagnostics* sd = solver_ ? &solver_->splash_diagnostics() : nullptr;
        gui_.draw(config_, timer_.fps(), particles_.count(),
                  sim_time_ms_,
                  refill, paused_,
                  renderer_.render_mode, sd, sdf_spray_count_,
                  use_hdr_, env_changed,
                  renderer_.environment.exposure);

        if (refill) {
            refill_particles();
        }
        if (env_changed) {
            if (use_hdr_) {
                if (!renderer_.environment.loadHDR("hdr/ferndale_studio_01_4k.hdr", 512))
                    renderer_.environment.init(256);
            } else {
                renderer_.environment.init(256);
            }
        }

        // --- Simulation ---
        if (!paused_ && solver_) {
            auto t0 = std::chrono::high_resolution_clock::now();
            solver_->set_orientation(input_.arcball().orientation());
            solver_->set_external_acceleration(input_.drag_acceleration());
            float saved_rho0 = solver_->config().rest_density;
            solver_->config() = config_;
            solver_->config().rest_density = saved_rho0;
            solver_->step();
            auto t1 = std::chrono::high_resolution_clock::now();
            sim_time_ms_ = std::chrono::duration<float, std::milli>(t1 - t0).count();
        }

        // --- Render ---
        float aspect = fb_width_ > 0 ? static_cast<float>(fb_width_) / fb_height_ : 1.0f;
        glm::mat4 view = renderer_.camera.view_matrix();
        glm::mat4 proj = renderer_.camera.projection_matrix(aspect);
        // Model = translation from drag + rotation from arcball
        glm::mat4 model = glm::translate(glm::mat4(1.0f), input_.translation())
                        * glm::mat4_cast(input_.arcball().orientation());

        if (renderer_.render_mode == FluidRenderMode::MarchingCubes ||
            renderer_.render_mode == FluidRenderMode::SurfaceAndParticles) {
            // --- Marching Cubes fluid rendering with spray separation ---
            renderer_.scene_fbo.resize(fb_width_, fb_height_);
            renderer_.container_depth_fbo.resize(fb_width_, fb_height_);

            // Evaluate ZB SDF every other frame — the temporal blend (0.8)
            // already smooths between frames, so skipping one produces
            // nearly identical results at half the cost.
            {
                static int zb_frame = 0;
                bool do_zb = (zb_frame++ % 2 == 0) || mc_grid_.values.empty();

                if (do_zb) {
                    AABB particle_bounds;
                    for (uint32_t i = 0; i < particles_.count(); ++i)
                        particle_bounds.expand(particles_.positions[i]);

                    float render_h = config_.smoothing_radius * 1.5f;
                    float cs = render_h * 0.25f;

                    auto zb0 = std::chrono::high_resolution_clock::now();
                    density_field_.evaluate_zhu_bridson(
                        particles_.positions.data(), particles_.count(),
                        render_h, config_.particle_radius * 1.5f,
                        particle_bounds, cs, mc_grid_,
                        &sdf_, 0.8f);
                    auto zb1 = std::chrono::high_resolution_clock::now();
                    render_zb_ms_ = std::chrono::duration<float, std::milli>(zb1 - zb0).count();
                }

                // Classify for rendering purely by isosurface:
                // phi < 0 = outside surface = render as spray droplet
                // phi >= 0 = inside surface = represented by MC mesh
                bulk_positions_.clear();
                spray_positions_.clear();
                spray_velocities_.clear();
                sdf_spray_count_ = 0;
                for (uint32_t i = 0; i < particles_.count(); ++i) {
                    float phi = mc_grid_.sample(particles_.positions[i]);
                    if (phi < 0.0f) {
                        spray_positions_.push_back(particles_.positions[i]);
                        spray_velocities_.push_back(particles_.velocities[i]);
                        ++sdf_spray_count_;
                    } else {
                        bulk_positions_.push_back(particles_.positions[i]);
                    }
                }
            }

            // Zhu-Bridson SDF: iso = 0 (positive inside)
            auto rt0 = std::chrono::high_resolution_clock::now();
            marching_cubes(mc_grid_, 0.0f, mc_mesh_);
            auto rt1 = std::chrono::high_resolution_clock::now();

            // Pin wall vertices (where container SDF dominated) and
            // snap them onto the container surface
            float wall_thresh = config_.smoothing_radius * 0.5f;
            auto pinned = clamp_mesh_to_container(mc_mesh_, sdf_, wall_thresh);

            // Smooth crease tangentially on wall, smooth free surface separately
            smooth_crease_on_surface(mc_mesh_, pinned, sdf_, 10);
            auto rt2 = std::chrono::high_resolution_clock::now();
            smooth_mesh_free(mc_mesh_, pinned, 10, 0.5f);
            auto rt3 = std::chrono::high_resolution_clock::now();
            subdivide_mesh(mc_mesh_, &pinned);
            auto rt4 = std::chrono::high_resolution_clock::now();

            // Recompute normals; override wall vertices with container normal
            smooth_mesh(mc_mesh_, 0);
            auto rt5 = std::chrono::high_resolution_clock::now();


            for (uint32_t i = 0; i < mc_mesh_.vertices.size(); ++i) {
                if (i < pinned.size() && pinned[i]) {
                    glm::vec3 grad = sdf_.gradient(mc_mesh_.vertices[i]);
                    float glen = glm::length(grad);
                    if (glen > 1e-8f) {
                        mc_mesh_.normals[i] = -grad / glen;
                    }
                }
            }
            renderer_.mc_fluid.update_mesh(mc_mesh_);


            // Compute water level (world space) for caustic masking
            float water_level_local = -1e10f;
            for (uint32_t i = 0; i < particles_.count(); ++i) {
                if (particles_.positions[i].y > water_level_local)
                    water_level_local = particles_.positions[i].y;
            }
            float water_level_world = (model * glm::vec4(0, water_level_local, 0, 1)).y;

            // Caustic pass: render water mesh from light POV with refracted displacement
            glm::vec3 light_dir = glm::normalize(renderer_.environment.light_dir);
            {
                const AABB& bounds = sdf_.bounds();
                renderer_.caustics.render(
                    renderer_.mc_fluid.vao(),
                    renderer_.mc_fluid.num_indices(),
                    model, light_dir,
                    bounds.min.y,
                    bounds.min, bounds.max);
            }

            // Pass 1: container color for refraction background
            renderer_.scene_fbo.bind();
            glViewport(0, 0, fb_width_, fb_height_);
            glClearColor(0.08f, 0.08f, 0.1f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            renderer_.environment.drawSkybox(view, proj);
            renderer_.container.draw(model, view, proj, false, 0.2f,
                                     renderer_.environment.texture(),
                                     renderer_.caustics.texture(),
                                     renderer_.caustics.light_vp(),
                                     water_level_world, light_dir);
            renderer_.scene_fbo.unbind();

            // Pass 2: container depth for clipping
            renderer_.container_depth_fbo.bind();
            glViewport(0, 0, fb_width_, fb_height_);
            glClear(GL_DEPTH_BUFFER_BIT);
            renderer_.container.draw_depth_only(model, view, proj);
            renderer_.container_depth_fbo.unbind();

            // Pass 3: MC water mesh
            glViewport(0, 0, fb_width_, fb_height_);
            glClearColor(0.08f, 0.08f, 0.1f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            renderer_.environment.drawSkybox(view, proj);
            renderer_.mc_fluid.render(model, view, proj,
                                       renderer_.scene_fbo.color_texture(),
                                       renderer_.container_depth_fbo.depth_texture(),
                                       renderer_.environment.texture(),
                                       fb_width_, fb_height_, light_dir);
            renderer_.container.draw(model, view, proj, false, 0.18f,
                                     renderer_.environment.texture(),
                                     renderer_.caustics.texture(),
                                     renderer_.caustics.light_vp(),
                                     water_level_world, light_dir);

            // Pass 4: spray particles on top
            if (!spray_positions_.empty()) {
                float spray_scale = config_.particle_radius * 2000.0f;
                renderer_.spray.update(spray_positions_.data(),
                                       spray_velocities_.data(),
                                       static_cast<uint32_t>(spray_positions_.size()));
                renderer_.spray.render(model, view, proj, spray_scale);
            }

            // Pass 5: particle overlay (SurfaceAndParticles mode)
            if (renderer_.render_mode == FluidRenderMode::SurfaceAndParticles) {
                renderer_.particles.update(particles_.positions.data(),
                                           particles_.velocities.data(),
                                           particles_.count());
                float point_scale = config_.particle_radius * 2000.0f;
                renderer_.particles.draw_blended(model, view, proj, point_scale, 0.35f);
            }

        } else {
            // --- Particle rendering ---
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            renderer_.environment.drawSkybox(view, proj);
            renderer_.particles.update(particles_.positions.data(),
                                        particles_.velocities.data(),
                                        particles_.count());
            float point_scale = config_.particle_radius * 2000.0f;
            renderer_.particles.draw(model, view, proj, point_scale);
            renderer_.container.draw(model, view, proj, false, 0.18f, renderer_.environment.texture(),
                                     0, glm::mat4(1.0f), 100.0f, renderer_.environment.light_dir);
        }

        // --- ImGui render ---
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        // Screenshot (F12) — capture after ImGui so the GUI is included
        if (input_.consume_screenshot_request()) {
            std::filesystem::create_directories("screenshots");
            auto now = std::chrono::system_clock::now();
            auto epoch = std::chrono::duration_cast<std::chrono::seconds>(
                             now.time_since_epoch()).count();
            std::string path = "screenshots/shot_" + std::to_string(epoch) + ".png";
            save_screenshot(fb_width_, fb_height_, path);
        }

        glfwSwapBuffers(window_);
    }
}

void Application::shutdown() {
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    if (window_) {
        glfwDestroyWindow(window_);
        window_ = nullptr;
    }
    glfwTerminate();
}

} // namespace sloshing
