/**
 * @file aabb.h
 * @brief Axis-Aligned Bounding Box (AABB) utility for spatial queries.
 *
 * Provides a lightweight AABB primitive used throughout the simulation for
 * bounding volume hierarchies, broad-phase spatial queries, and grid bounds
 * computation. Default-constructed boxes are "empty" (inverted extents) so
 * that the first call to expand() initialises them correctly.
 */
#pragma once

#include <glm/glm.hpp>
#include <limits>

namespace sloshing {

/**
 * @struct AABB
 * @brief Axis-aligned bounding box defined by min and max corners.
 *
 * An empty (default-constructed) box has min = +FLT_MAX and max = -FLT_MAX,
 * so any call to expand() will correctly initialise both corners. This
 * convention avoids the need for a separate "valid" flag.
 */
struct AABB {
    /// Minimum corner of the bounding box. Initialised to +FLT_MAX (empty box).
    glm::vec3 min{std::numeric_limits<float>::max()};
    /// Maximum corner of the bounding box. Initialised to -FLT_MAX (empty box).
    glm::vec3 max{std::numeric_limits<float>::lowest()};

    /**
     * @brief Expand the bounding box to include a point.
     * @param p The point to include.
     */
    void expand(const glm::vec3& p) {
        min = glm::min(min, p);
        max = glm::max(max, p);
    }

    /**
     * @brief Expand the bounding box to enclose another AABB (union).
     * @param other The other bounding box to merge with.
     */
    void expand(const AABB& other) {
        min = glm::min(min, other.min);
        max = glm::max(max, other.max);
    }

    /**
     * @brief Test whether a point lies inside the box (inclusive on all faces).
     * @param p The query point.
     * @return True if @p p is within or on the boundary of the box.
     */
    bool contains(const glm::vec3& p) const {
        return p.x >= min.x && p.x <= max.x &&
               p.y >= min.y && p.y <= max.y &&
               p.z >= min.z && p.z <= max.z;
    }

    /**
     * @brief Compute the geometric center of the box.
     * @return Midpoint between min and max corners.
     */
    glm::vec3 center() const { return 0.5f * (min + max); }

    /**
     * @brief Compute the extent (width, height, depth) of the box.
     * @return Per-axis size vector (max - min).
     */
    glm::vec3 size() const { return max - min; }

    /**
     * @brief Compute the length of the space diagonal.
     * @return Euclidean distance between min and max corners.
     */
    float diagonal() const { return glm::length(size()); }

    /**
     * @brief Create a new AABB expanded by a uniform margin on all sides.
     * @param margin Distance to expand each face outward.
     * @return A new AABB with each axis extended by @p margin in both directions.
     */
    AABB padded(float margin) const {
        return {min - glm::vec3(margin), max + glm::vec3(margin)};
    }
};

} // namespace sloshing
