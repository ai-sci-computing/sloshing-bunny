# Sloshing Bunny {#mainpage}

A real-time interactive fluid simulation in C++20 and OpenGL 4.1. Load any
closed OBJ mesh as a container, fill it with water, then drag and rotate to
watch the fluid slosh and splash.

## Architecture

- **Simulation**: DFSPH (Divergence-Free SPH, Bender & Koschier 2015) with
  SDF boundary handling and auto-computed rest density
- **Surface Reconstruction**: Zhu-Bridson particle level set evaluated on a
  voxel grid, extracted via Marching Cubes
- **Rendering**: Glass container with Fresnel refraction, Marching Cubes water
  surface, spray particles, light-space caustic mapping, and HDR environment
  lighting
- **Interaction**: Arcball rotation and panning with mouse; physics runs in
  container-local space so the SDF is computed only once
- **GUI**: Dear ImGui panel for fill level, solver parameters, rendering mode,
  and performance diagnostics

## Building

```bash
cmake -B build -DCMAKE_CXX_FLAGS="-O3 -march=native"
cmake --build build
./build/sloshing-bunny                  # default: Stanford bunny
./build/sloshing-bunny mycontainer.obj  # custom mesh
```

## Tests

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
| ImGui panel | Adjust parameters and rendering mode |
