/**
 * @file mesh.h
 * @brief Standard indexed triangle mesh with OBJ loading.
 *
 * Provides a simple triangle mesh representation used for container geometry
 * (e.g. the bunny mold) in the SPH simulation. Meshes are loaded from
 * Wavefront OBJ files via tinyobjloader and stored as indexed vertex arrays.
 */
#pragma once

#include "geometry/aabb.h"
#include <glm/glm.hpp>
#include <vector>
#include <string>

namespace sloshing {

/**
 * @class Mesh
 * @brief Indexed triangle mesh with per-vertex normals.
 *
 * Stores vertices, per-vertex normals, and a flat index array where every
 * three consecutive indices define one triangle. The bounding_box is updated
 * during load_obj(). If normals are absent in the OBJ file they are
 * recomputed from face geometry as area-weighted averages.
 */
class Mesh {
public:
    Mesh() = default;

    /**
     * @brief Load a mesh from a Wavefront OBJ file using tinyobjloader.
     *
     * Populates vertices, normals, indices, and bounding_box. Normals are
     * recomputed from face geometry if the OBJ file does not supply them.
     *
     * @param path Filesystem path to the .obj file.
     * @return True on success, false if the file could not be read or parsed.
     */
    bool load_obj(const std::string& path);

    /**
     * @brief Recompute per-vertex normals as area-weighted averages of incident face normals.
     *
     * Each face's normal contribution is weighted by the face area (via the
     * cross-product magnitude), giving smoother normals on irregular meshes.
     * The resulting normals are unit-length.
     */
    void compute_normals();

    /**
     * @brief Return the number of vertices in the mesh.
     * @return Vertex count.
     */
    size_t vertex_count() const { return vertices.size(); }

    /**
     * @brief Return the number of triangles in the mesh.
     * @return Triangle count (indices.size() / 3).
     */
    size_t triangle_count() const { return indices.size() / 3; }

    /// Vertex positions in world space.
    std::vector<glm::vec3> vertices;
    /// Per-vertex normals (unit-length, area-weighted from incident faces).
    std::vector<glm::vec3> normals;
    /// Triangle index array. Every 3 consecutive entries form one triangle.
    std::vector<uint32_t>  indices;
    /// Axis-aligned bounding box enclosing all vertices, updated by load_obj().
    AABB                   bounding_box;
};

} // namespace sloshing
