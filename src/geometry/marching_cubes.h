/**
 * @file marching_cubes.h
 * @brief Marching Cubes isosurface extraction and mesh post-processing.
 *
 * Implements the classic Marching Cubes algorithm (Lorensen & Cline, 1987) to
 * extract a triangle mesh from a 3D scalar field (typically a Zhu-Bridson
 * particle level set from the SPH simulation). Also provides mesh
 * post-processing routines: Laplacian smoothing, Loop-style midpoint
 * subdivision, and CSG-like container boundary enforcement via SDF clipping.
 *
 * @par Reference
 * Lorensen & Cline, "Marching Cubes: A High Resolution 3D Surface
 * Construction Algorithm", SIGGRAPH 1987.
 */
#pragma once

#include <glm/glm.hpp>
#include <vector>
#include <cstdint>

namespace sloshing {

/**
 * @struct MCGrid
 * @brief Uniform 3D scalar field stored on a regular grid.
 *
 * Represents a volumetric scalar field sampled at the vertices of a uniform
 * axis-aligned grid. Used as input to the Marching Cubes algorithm. The field
 * is typically populated with a Zhu-Bridson signed distance estimate or a
 * smoothed density field from the SPH solver.
 *
 * Grid values are stored in a flat array linearised in [z][y][x] order
 * (x varies fastest). The grid covers a box from @c origin to
 * @c origin + (resolution - 1) * cell_size.
 */
struct MCGrid {
    /// Scalar values at grid vertices, linearised in [z][y][x] order. Size = res.x * res.y * res.z.
    std::vector<float> values;
    /// Number of vertices along each axis (x, y, z).
    glm::ivec3 resolution;
    /// World-space position of the grid vertex at index (0, 0, 0).
    glm::vec3 origin;
    /// Spacing between adjacent grid vertices along each axis.
    glm::vec3 cell_size;

    /**
     * @brief Compute the linear (flat) array index for a grid vertex.
     * @param ix X index in [0, resolution.x).
     * @param iy Y index in [0, resolution.y).
     * @param iz Z index in [0, resolution.z).
     * @return Linear index into the @c values array.
     */
    uint32_t index(int ix, int iy, int iz) const {
        return static_cast<uint32_t>((iz * resolution.y + iy) * resolution.x + ix);
    }

    /**
     * @brief Compute the world-space position of a grid vertex.
     * @param ix X index.
     * @param iy Y index.
     * @param iz Z index.
     * @return 3D position: origin + (ix, iy, iz) * cell_size.
     */
    glm::vec3 position(int ix, int iy, int iz) const {
        return origin + glm::vec3(ix, iy, iz) * cell_size;
    }

    /**
     * @brief Sample the scalar field at an arbitrary world-space position via trilinear interpolation.
     *
     * Locates the enclosing grid cell, clamps to the valid range, and blends
     * the eight corner values using trilinear weights. Positions outside the
     * grid are clamped to the nearest boundary cell.
     *
     * @param pos World-space query position.
     * @return Interpolated scalar value at @p pos.
     */
    float sample(const glm::vec3& pos) const {
        glm::vec3 local = (pos - origin) / cell_size;
        int ix = static_cast<int>(std::floor(local.x));
        int iy = static_cast<int>(std::floor(local.y));
        int iz = static_cast<int>(std::floor(local.z));
        ix = std::max(0, std::min(ix, resolution.x - 2));
        iy = std::max(0, std::min(iy, resolution.y - 2));
        iz = std::max(0, std::min(iz, resolution.z - 2));
        float fx = local.x - ix, fy = local.y - iy, fz = local.z - iz;
        fx = std::max(0.0f, std::min(fx, 1.0f));
        fy = std::max(0.0f, std::min(fy, 1.0f));
        fz = std::max(0.0f, std::min(fz, 1.0f));
        float c000 = values[index(ix,iy,iz)],     c100 = values[index(ix+1,iy,iz)];
        float c010 = values[index(ix,iy+1,iz)],   c110 = values[index(ix+1,iy+1,iz)];
        float c001 = values[index(ix,iy,iz+1)],   c101 = values[index(ix+1,iy,iz+1)];
        float c011 = values[index(ix,iy+1,iz+1)], c111 = values[index(ix+1,iy+1,iz+1)];
        float c00 = c000*(1-fx)+c100*fx, c10 = c010*(1-fx)+c110*fx;
        float c01 = c001*(1-fx)+c101*fx, c11 = c011*(1-fx)+c111*fx;
        float c0 = c00*(1-fy)+c10*fy, c1 = c01*(1-fy)+c11*fy;
        return c0*(1-fz)+c1*fz;
    }
};

/**
 * @struct MCMesh
 * @brief Triangle mesh produced by the Marching Cubes algorithm.
 *
 * Stores indexed triangle geometry with per-vertex normals. This is the
 * primary output of marching_cubes() and the input to all post-processing
 * routines (smoothing, subdivision, container clipping).
 */
struct MCMesh {
    /// Vertex positions in world space.
    std::vector<glm::vec3> vertices;
    /// Per-vertex normals (recomputed after smoothing/subdivision).
    std::vector<glm::vec3> normals;
    /// Triangle index array. Every 3 consecutive entries form one triangle.
    std::vector<uint32_t> indices;

    /** @brief Clear all vertex, normal, and index data. */
    void clear() {
        vertices.clear();
        normals.clear();
        indices.clear();
    }
};

/**
 * @brief Extract an isosurface from a scalar field using Marching Cubes.
 *
 * Iterates over every cell of @p grid, classifies its eight corner vertices
 * as inside or outside the surface (relative to @p iso_value), looks up the
 * corresponding edge intersection pattern from the classic 256-entry lookup
 * table, and emits interpolated vertices and triangles.
 *
 * @par Reference
 * Lorensen & Cline, "Marching Cubes: A High Resolution 3D Surface
 * Construction Algorithm", SIGGRAPH 1987.
 *
 * @param grid      The uniform scalar field to polygonise.
 * @param iso_value The isovalue defining the surface (values < iso_value are "inside").
 * @param out       Output mesh; cleared before new geometry is written.
 */
void marching_cubes(const MCGrid& grid, float iso_value, MCMesh& out);

/**
 * @brief Apply iterative Laplacian smoothing to a triangle mesh.
 *
 * Each vertex is moved toward the centroid of its one-ring neighbors by a
 * factor of @p lambda. This is repeated for @p iterations passes. Normals
 * are recomputed after smoothing. Useful for reducing Marching Cubes
 * staircase artifacts.
 *
 * @param mesh       Mesh to smooth (modified in place).
 * @param iterations Number of smoothing passes (default: 2).
 * @param lambda     Blending factor per iteration in [0, 1] (default: 0.5).
 */
void smooth_mesh(MCMesh& mesh, int iterations = 2, float lambda = 0.5f);

/**
 * @brief Laplacian smoothing that only moves free-surface vertices.
 *
 * Identical to smooth_mesh() except that vertices flagged as @c pinned are
 * held fixed. This is used after container clipping to smooth the fluid
 * surface without disturbing vertices that lie on the container wall.
 *
 * @param mesh       Mesh to smooth (modified in place).
 * @param pinned     Per-vertex flag: true = vertex is on the container wall and must not move.
 * @param iterations Number of smoothing passes (default: 2).
 * @param lambda     Blending factor per iteration in [0, 1] (default: 0.5).
 */
void smooth_mesh_free(MCMesh& mesh, const std::vector<bool>& pinned,
                      int iterations = 2, float lambda = 0.5f);

/**
 * @brief Fix the crease boundary between clamped (container-wall) and free-surface regions.
 *
 * Identifies free vertices that are adjacent to at least one pinned vertex,
 * moves them to the average position of their pinned neighbors (placing them
 * on the waterline), and then marks them as pinned. This creates a clean,
 * fixed boundary strip so that subsequent Laplacian smoothing does not
 * introduce a visible crease between the container wall and the fluid surface.
 *
 * @param mesh   Mesh to modify (vertex positions updated in place).
 * @param pinned Per-vertex pinned flags (updated in place: newly pinned vertices are set to true).
 */
void fix_crease_boundary(MCMesh& mesh, std::vector<bool>& pinned);

/**
 * @brief Midpoint subdivision: split each triangle into four sub-triangles.
 *
 * For every edge, a new midpoint vertex is inserted at the edge midpoint.
 * Shared edges share the same midpoint vertex (via an edge-to-vertex map).
 * Each original triangle is then replaced by four triangles connecting the
 * original corners to the new midpoints. Normals are recomputed afterwards.
 *
 * This is a simplified Loop-style subdivision that does not apply the Loop
 * weighting mask -- vertices remain at midpoints rather than being
 * repositioned for C1 continuity.
 *
 * If @p pinned is non-null, midpoints between two pinned vertices are also
 * marked as pinned in the output flags.
 *
 * @param mesh   Mesh to subdivide (modified in place).
 * @param pinned Optional per-vertex pinned flags; resized and updated for new vertices.
 */
void subdivide_mesh(MCMesh& mesh, std::vector<bool>* pinned = nullptr);

/**
 * @struct MeshAdjacency
 * @brief Compressed Sparse Row (CSR) vertex adjacency structure for a triangle mesh.
 *
 * Stores the one-ring neighborhood of every vertex in a flat, cache-friendly
 * layout. For vertex @c i, its neighbors are stored contiguously in
 * @c data[offsets[i] .. offsets[i+1]). This avoids per-vertex heap
 * allocations and is used by the smoothing routines for fast neighbor lookups.
 */
struct MeshAdjacency {
    /// Flat array of neighbor vertex indices for all vertices.
    std::vector<uint32_t> data;
    /// CSR offset array. offsets[i]..offsets[i+1] spans the neighbors of vertex i.
    std::vector<uint32_t> offsets;

    /**
     * @brief Build the adjacency structure from a triangle mesh.
     *
     * Iterates over all triangles and records each edge's endpoints as
     * mutual neighbors. Duplicate neighbors are not inserted.
     *
     * @param mesh The source triangle mesh.
     */
    void build(const MCMesh& mesh);

    /**
     * @brief Return the number of neighbors (valence) of vertex @p i.
     * @param i Vertex index.
     * @return Number of adjacent vertices.
     */
    uint32_t count(uint32_t i) const { return offsets[i + 1] - offsets[i]; }

    /**
     * @brief Return a pointer to the neighbor list of vertex @p i.
     * @param i Vertex index.
     * @return Pointer to the first neighbor index; valid for count(i) entries.
     */
    const uint32_t* neighbors(uint32_t i) const { return data.data() + offsets[i]; }
};

} // namespace sloshing

namespace sloshing { class SDF; }

namespace sloshing {

/**
 * @brief Smooth pinned (crease) vertices tangentially along the container surface.
 *
 * Performs Laplacian smoothing on pinned vertices only, but constrains each
 * displaced vertex to remain on the container surface by projecting it back
 * onto the SDF zero-level set after each iteration. This reduces jagged
 * waterline artifacts without letting vertices drift away from the wall.
 *
 * @param mesh       Mesh to smooth (vertex positions modified in place).
 * @param pinned     Per-vertex flags identifying crease/wall vertices to smooth.
 * @param sdf        Container signed distance field used for surface projection.
 * @param iterations Number of tangential smoothing passes.
 */
void smooth_crease_on_surface(MCMesh& mesh, const std::vector<bool>& pinned,
                               const SDF& sdf, int iterations);

/**
 * @brief Clamp mesh vertices to the interior of the container using its SDF.
 *
 * Vertices with positive SDF (outside the container) are projected inward by
 * @p margin along the SDF gradient to bring them onto or inside the container
 * wall. This is a soft enforcement that does not split triangles.
 *
 * @param mesh   Mesh to clamp (vertex positions modified in place).
 * @param sdf    Container signed distance field (negative inside, positive outside).
 * @param margin Distance inside the wall to target when projecting vertices.
 * @return Per-vertex pinned flag (true for vertices that were clamped onto the wall).
 */
std::vector<bool> clamp_mesh_to_container(MCMesh& mesh, const SDF& sdf, float margin);

/**
 * @brief Clip a mesh against the container SDF via CSG-like intersection.
 *
 * Performs an exact Boolean intersection of the mesh with the container
 * interior (SDF <= 0). Triangles fully outside are discarded. Triangles that
 * straddle the container wall (SDF = 0) are split at the exact zero-crossing
 * by linear interpolation along each crossing edge, and only the interior
 * portion is kept. New vertices created on the container wall are marked as
 * pinned so that subsequent smoothing does not move them off the wall.
 *
 * @param mesh Mesh to clip (modified in place; may gain/lose vertices and triangles).
 * @param sdf  Container signed distance field (negative inside, positive outside).
 * @return Per-vertex pinned flag (true for vertices lying on the container wall).
 */
std::vector<bool> clip_mesh_to_container(MCMesh& mesh, const SDF& sdf);

}
