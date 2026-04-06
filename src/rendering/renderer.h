/**
 * @file renderer.h
 * @brief Top-level render orchestration for the real-time SPH fluid simulation.
 *
 * Owns all sub-renderers, framebuffers, the camera, and the environment map.
 * The main application loop drives rendering by accessing these members and
 * invoking their draw/render methods in the correct multi-pass order:
 *
 * 1. CausticRenderer generates the light-space caustic map from the water mesh.
 * 2. scene_fbo captures the container + skybox for use as a refraction source.
 * 3. container_depth_fbo captures front-face depth for fluid clipping.
 * 4. MCRenderer (or ParticleRenderer) draws the fluid.
 * 5. ContainerRenderer draws the transparent glass over everything.
 * 6. SprayRenderer overlays spray particles (hybrid mode only).
 */
#pragma once

#include "rendering/camera.h"
#include "rendering/container_renderer.h"
#include "rendering/particle_renderer.h"
#include "rendering/mc_renderer.h"
#include "rendering/spray_renderer.h"
#include "rendering/caustic_renderer.h"
#include "rendering/framebuffer.h"
#include "rendering/environment.h"

namespace sloshing {

/**
 * @enum FluidRenderMode
 * @brief Selects which fluid visualisation technique is active.
 */
enum class FluidRenderMode {
    Particles,            ///< Debug mode: render SPH particles as velocity-colored GL_POINTS.
    MarchingCubes,        ///< Production mode: render the Marching Cubes water surface with
                          ///<   Fresnel shading, refraction, and environment reflections.
    SurfaceAndParticles   ///< Hybrid mode: render the MC water surface plus semi-transparent
                          ///<   particles and spray sprites overlaid on top.
};

/**
 * @class Renderer
 * @brief Top-level aggregator that owns all rendering subsystems for the
 *        real-time SPH fluid simulation.
 *
 * This is a plain aggregate -- it does not contain orchestration logic itself.
 * The main render loop accesses the public members directly to execute the
 * multi-pass rendering pipeline in the correct order. FluidRenderMode controls
 * which combination of sub-renderers is invoked each frame.
 */
class Renderer {
public:
    /// Orbit camera controlling the viewpoint.
    Camera camera;

    /// Renders the glass container mesh (transparent shading + depth-only pass).
    ContainerRenderer container;

    /// Debug particle renderer (GL_POINTS colored by velocity).
    ParticleRenderer particles;

    /// Production Marching Cubes water surface renderer (Fresnel water shading).
    MCRenderer mc_fluid;

    /// Spray/splash particle renderer (small alpha-blended point sprites).
    SprayRenderer spray;

    /// Light-space caustic map generator (projects refracted rays onto the floor).
    CausticRenderer caustics;

    /// Off-screen FBO capturing the scene (container + skybox) for the water
    /// shader's refraction sampling. The water shader reads this as a texture
    /// to simulate looking through the water volume.
    Framebuffer scene_fbo;

    /// Off-screen FBO capturing the container's front-face depth. The water
    /// shader uses this to clip fluid fragments against the glass so that
    /// water behind the container is visible through refraction.
    Framebuffer container_depth_fbo;

    /// HDR environment cubemap for reflections, image-based lighting, and the
    /// skybox background.
    Environment environment;

    /// Currently active fluid rendering mode. Determines which sub-renderers
    /// are invoked in the main render loop.
    FluidRenderMode render_mode = FluidRenderMode::MarchingCubes;
};

} // namespace sloshing
