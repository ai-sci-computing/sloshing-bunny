# Sloshing Bunny

Real-time fluid sloshing simulation inside arbitrary 3D mesh containers,
written from scratch in C++20 with OpenGL 4.1.

Load any closed OBJ mesh as a container, fill it with water, then drag and
rotate to watch it slosh, splash, and settle. The simulation runs entirely on
the CPU while the GPU handles rendering with glass refraction, caustics, and
HDR environment lighting.

<p align="center">
  <img src="screenshot.png" alt="Sloshing Bunny screenshot" width="720">
</p>

## Features

- **DFSPH fluid solver** (Bender & Koschier 2015) with divergence-free
  velocity correction for stable, incompressible fluid at real-time rates
- **Zhu-Bridson surface reconstruction** on a voxel grid, extracted as a
  triangle mesh via Marching Cubes
- **Glass container rendering** with Fresnel refraction, environment reflections,
  and light-space caustic mapping
- **HDR image-based lighting** from a studio environment probe
- **Spray particles** classified by SDF proximity and launched on impact
- **SDF boundary handling** via generalized winding number on a 128^3 voxel
  grid -- O(1) per-particle collision with arbitrary non-convex geometry
- **Container-local physics** so the SDF is computed once; rotating the
  container rotates gravity, not the particles
- **ImGui control panel** for fill level, solver parameters, and rendering mode
- **Auto-computed rest density** that adapts to any particle/kernel radius
  without manual tuning

## Building

Requires CMake 3.20+, a C++20 compiler, and OpenGL 4.1. All other
dependencies are fetched automatically.

```bash
cmake -B build -DCMAKE_CXX_FLAGS="-O3 -march=native"
cmake --build build
./build/sloshing-bunny
```

This launches the simulation with the included Stanford bunny mesh. To use
a different container, pass any closed (watertight) OBJ file:

```bash
./build/sloshing-bunny path/to/mesh.obj
```

### Running Tests

```bash
cmake -B build -DBUILD_TESTS=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

## Controls

| Input | Action |
|-------|--------|
| Left drag | Rotate container (arcball) |
| Right drag | Pan / translate (creates sloshing force) |
| Scroll | Zoom in/out |
| Arrow keys | Camera rotation |
| F12 | Save screenshot |
| ImGui panel | Adjust all simulation and rendering parameters |

## Dependencies

Fetched via CMake FetchContent:

- [GLFW](https://www.glfw.org/) -- windowing and input
- [GLM](https://github.com/g-truc/glm) -- vector/matrix math
- [Dear ImGui](https://github.com/ocornut/imgui) -- GUI

Bundled in `external/`:

- [GLAD](https://glad.dav1d.de/) -- OpenGL loader
- [tinyobjloader](https://github.com/tinyobjloader/tinyobjloader) -- OBJ mesh loading
- [stb_image](https://github.com/nothings/stb) -- HDR image loading

## Blog Post

A detailed write-up of the simulation, rendering pipeline, and the problems
solved along the way:
[Real-Time Fluid in a Glass Bunny -- SPH Simulation from Scratch](https://coding.wirbellinie.de/real-time-fluid-in-a-glass-bunny-sph-simulation-from-scratch/)

## License

Free for personal, academic, and research use. No warranty. Commercial use requires written permission from the author.