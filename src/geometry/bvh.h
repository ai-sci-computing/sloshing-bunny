/**
 * @file bvh.h
 * @brief Binary Bounding Volume Hierarchy (BVH) for fast triangle mesh queries.
 *
 * Accelerates closest-point and ray-intersection queries on triangle meshes
 * from O(N) to O(log N). Used primarily for building signed distance fields
 * (SDFs) of the simulation container, where thousands of query points must
 * each find their nearest surface point.
 *
 * The tree is built top-down with a median-split heuristic along the longest
 * axis of each node's bounding box (SAH-like). Leaf nodes store up to
 * MAX_LEAF_TRIS triangles.
 */
#pragma once

#include "geometry/aabb.h"
#include "geometry/mesh.h"
#include <glm/glm.hpp>
#include <vector>
#include <cstdint>

namespace sloshing {

/**
 * @class BVH
 * @brief Binary bounding volume hierarchy over an indexed triangle mesh.
 *
 * After construction via build(), provides two query types:
 * - closest_point(): nearest surface point to an arbitrary query location.
 * - ray_intersect_count(): number of ray-mesh hits (parity => inside/outside).
 *
 * Both queries run in O(log N) expected time by pruning subtrees whose
 * bounding boxes cannot improve the current best result.
 */
class BVH {
public:
    /**
     * @brief Build the BVH from a triangle mesh.
     *
     * Constructs the tree top-down using a median-split strategy: at each
     * internal node the triangle set is split along the longest axis of
     * the node's AABB. Recursion stops when a node contains at most
     * MAX_LEAF_TRIS triangles. The mesh pointer is stored internally and
     * must remain valid for the lifetime of the BVH.
     *
     * @param mesh The source triangle mesh. Must outlive this BVH instance.
     */
    void build(const Mesh& mesh);

    /**
     * @brief Find the closest point on the mesh surface to a query point.
     *
     * Traverses the BVH tree, pruning subtrees whose bounding boxes are
     * farther than the current best distance. At leaf nodes, the exact
     * closest point on each triangle is computed via barycentric projection.
     *
     * @param query        The 3D query point.
     * @param[out] closest Receives the nearest point on the mesh surface.
     * @return Squared Euclidean distance from @p query to @p closest.
     */
    float closest_point(const glm::vec3& query, glm::vec3& closest) const;

    /**
     * @brief Count the number of ray-mesh intersections (for inside/outside tests).
     *
     * Casts a ray from @p origin in @p direction and counts how many mesh
     * triangles it pierces. An odd count indicates the origin is inside the
     * mesh; an even count indicates outside (Jordan curve theorem in 3D).
     *
     * @param origin    Ray origin.
     * @param direction Ray direction (need not be unit-length).
     * @return Number of intersections. Odd => inside, even => outside.
     */
    int ray_intersect_count(const glm::vec3& origin, const glm::vec3& direction) const;

private:
    /**
     * @brief Internal BVH tree node.
     *
     * Interior nodes have left and right child indices; leaf nodes have
     * tri_count > 0 and store a contiguous range in tri_indices_.
     */
    struct Node {
        AABB bounds;             ///< Axis-aligned bounding box of all triangles in this subtree.
        uint32_t left = 0;       ///< Left child index in nodes_ (0 = leaf).
        uint32_t right = 0;      ///< Right child index in nodes_ (0 = leaf).
        uint32_t tri_start = 0;  ///< Start offset into tri_indices_ for leaf triangles.
        uint32_t tri_count = 0;  ///< Number of triangles in this leaf (0 for interior nodes).
    };

    /**
     * @brief Recursively build the BVH subtree rooted at @p node_idx.
     * @param node_idx Index of the current node in nodes_.
     * @param start    Start offset into tri_indices_ for this node's triangles.
     * @param count    Number of triangles assigned to this node.
     */
    void build_recursive(uint32_t node_idx, uint32_t start, uint32_t count);

    /**
     * @brief Recursive closest-point traversal.
     * @param node_idx   Current node index.
     * @param query      The query point.
     * @param best_dist2 Current best squared distance (updated in place).
     * @param closest    Current closest point (updated in place).
     */
    void closest_recursive(uint32_t node_idx, const glm::vec3& query,
                           float& best_dist2, glm::vec3& closest) const;

    /**
     * @brief Recursive ray intersection counting.
     * @param node_idx Current node index.
     * @param origin   Ray origin.
     * @param inv_dir  Component-wise reciprocal of the ray direction (for slab tests).
     * @param count    Running intersection count (incremented in place).
     */
    void ray_count_recursive(uint32_t node_idx, const glm::vec3& origin,
                             const glm::vec3& inv_dir, int& count) const;

    /**
     * @brief Compute the closest point on triangle (a,b,c) to point p.
     *
     * Projects p onto the triangle plane and clamps to the triangle region
     * using Voronoi region tests (vertex, edge, or face).
     *
     * @param p The query point.
     * @param a First triangle vertex.
     * @param b Second triangle vertex.
     * @param c Third triangle vertex.
     * @return The closest point on the triangle to @p p.
     */
    static glm::vec3 closest_point_on_triangle(const glm::vec3& p,
                                                const glm::vec3& a,
                                                const glm::vec3& b,
                                                const glm::vec3& c);

    /**
     * @brief Moller-Trumbore ray-triangle intersection test.
     * @param origin Ray origin.
     * @param dir    Ray direction.
     * @param a      First triangle vertex.
     * @param b      Second triangle vertex.
     * @param c      Third triangle vertex.
     * @param[out] t Parametric distance along the ray to the intersection point.
     * @return True if the ray hits the triangle (t >= 0).
     */
    static bool ray_triangle_intersect(const glm::vec3& origin, const glm::vec3& dir,
                                        const glm::vec3& a, const glm::vec3& b,
                                        const glm::vec3& c, float& t);

    /**
     * @brief Slab-based ray-AABB intersection test.
     * @param origin  Ray origin.
     * @param inv_dir Component-wise reciprocal of the ray direction.
     * @param box     The axis-aligned bounding box to test.
     * @param max_t   Maximum parametric distance to consider.
     * @return True if the ray intersects the box within [0, max_t].
     */
    static bool ray_aabb_intersect(const glm::vec3& origin, const glm::vec3& inv_dir,
                                    const AABB& box, float max_t);

    const Mesh* mesh_ = nullptr;             ///< Non-owning pointer to the source mesh.
    std::vector<Node> nodes_;                ///< Flat array of BVH tree nodes.
    std::vector<uint32_t> tri_indices_;      ///< Triangle indices, reordered during BVH build.
    static constexpr uint32_t MAX_LEAF_TRIS = 4; ///< Maximum triangles per leaf node before splitting.
};

} // namespace sloshing
