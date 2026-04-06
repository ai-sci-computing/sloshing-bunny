/**
 * @file mesh_utils.h
 * @brief Mesh utility functions: generalized winding number and closest-point queries.
 *
 * Provides geometric queries on triangle meshes that are used to build signed
 * distance fields (SDFs) for the simulation container. The generalized winding
 * number gives a robust inside/outside classification even for non-watertight
 * or "polygon soup" meshes, while closest_point_on_mesh provides the unsigned
 * distance component of the SDF.
 */
#pragma once

#include "geometry/mesh.h"
#include <glm/glm.hpp>

namespace sloshing {

/**
 * @brief Compute the generalized winding number of a point with respect to a mesh.
 *
 * Sums the signed solid angle subtended by every triangle of @p mesh as seen
 * from @p query, normalised by 4*pi. The result is approximately 1.0 for
 * points inside a closed mesh and approximately 0.0 for points outside.
 * Unlike ray-casting parity tests, this method degrades gracefully for
 * non-watertight or self-intersecting meshes, making it suitable for
 * artist-modelled container geometry.
 *
 * @par Reference
 * Jacobson, Kavan & Sorkine-Hornung, "Robust Inside-Outside Segmentation
 * using Generalized Winding Numbers", ACM TOG 32(4), 2013.
 * Barill et al., "Fast Winding Numbers for Soups and Clouds", ACM TOG 37(4), 2018.
 *
 * @param query The 3D point to classify.
 * @param mesh  The triangle mesh (need not be watertight).
 * @return Winding number: ~1.0 inside, ~0.0 outside, fractional near gaps.
 */
float generalized_winding_number(const glm::vec3& query, const Mesh& mesh);

/**
 * @brief Find the closest point on a triangle mesh surface to a query point.
 *
 * Iterates over all triangles in @p mesh and projects @p query onto each one,
 * keeping the globally nearest result. This is a brute-force O(N) scan; for
 * repeated queries the BVH class provides O(log N) performance.
 *
 * @param query        The 3D query point.
 * @param mesh         The triangle mesh to query against.
 * @param[out] closest Receives the nearest point on the mesh surface.
 * @return Squared Euclidean distance from @p query to @p closest.
 */
float closest_point_on_mesh(const glm::vec3& query, const Mesh& mesh, glm::vec3& closest);

} // namespace sloshing
