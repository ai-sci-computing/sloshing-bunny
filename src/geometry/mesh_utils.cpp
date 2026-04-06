/**
 * @file mesh_utils.cpp
 * @brief Implementation of mesh utility functions.
 */
#include "geometry/mesh_utils.h"
#include <glm/gtc/constants.hpp>
#include <cmath>
#include <algorithm>

namespace sloshing {

// ---------------------------------------------------------------------------
// Solid angle subtended by a triangle at a point (for winding number).
// ---------------------------------------------------------------------------
static float solid_angle(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
                         const glm::vec3& p) {
    glm::vec3 pa = a - p;
    glm::vec3 pb = b - p;
    glm::vec3 pc = c - p;

    float la = glm::length(pa);
    float lb = glm::length(pb);
    float lc = glm::length(pc);

    if (la < 1e-10f || lb < 1e-10f || lc < 1e-10f) return 0.0f;

    pa /= la;
    pb /= lb;
    pc /= lc;

    // Numerator = det([pa pb pc]) = pa . (pb x pc)
    float num = glm::dot(pa, glm::cross(pb, pc));
    // Denominator = 1 + dot(pa,pb) + dot(pb,pc) + dot(pa,pc)
    float den = 1.0f + glm::dot(pa, pb) + glm::dot(pb, pc) + glm::dot(pa, pc);

    return 2.0f * std::atan2(num, den);
}

float generalized_winding_number(const glm::vec3& query, const Mesh& mesh) {
    float winding = 0.0f;
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const glm::vec3& a = mesh.vertices[mesh.indices[i + 0]];
        const glm::vec3& b = mesh.vertices[mesh.indices[i + 1]];
        const glm::vec3& c = mesh.vertices[mesh.indices[i + 2]];
        winding += solid_angle(a, b, c, query);
    }
    return winding / (4.0f * glm::pi<float>());
}

// ---------------------------------------------------------------------------
// Closest point on a single triangle.
// ---------------------------------------------------------------------------
static glm::vec3 closest_point_on_triangle(const glm::vec3& p,
                                            const glm::vec3& a,
                                            const glm::vec3& b,
                                            const glm::vec3& c) {
    glm::vec3 ab = b - a, ac = c - a, ap = p - a;
    float d1 = glm::dot(ab, ap);
    float d2 = glm::dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) return a;

    glm::vec3 bp = p - b;
    float d3 = glm::dot(ab, bp);
    float d4 = glm::dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) return b;

    float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        float v = d1 / (d1 - d3);
        return a + v * ab;
    }

    glm::vec3 cp_ = p - c;
    float d5 = glm::dot(ab, cp_);
    float d6 = glm::dot(ac, cp_);
    if (d6 >= 0.0f && d5 <= d6) return c;

    float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        float w = d2 / (d2 - d6);
        return a + w * ac;
    }

    float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + w * (c - b);
    }

    float denom = 1.0f / (va + vb + vc);
    float v = vb * denom;
    float w = vc * denom;
    return a + ab * v + ac * w;
}

float closest_point_on_mesh(const glm::vec3& query, const Mesh& mesh, glm::vec3& closest) {
    float best_dist2 = std::numeric_limits<float>::max();
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const glm::vec3& a = mesh.vertices[mesh.indices[i + 0]];
        const glm::vec3& b = mesh.vertices[mesh.indices[i + 1]];
        const glm::vec3& c = mesh.vertices[mesh.indices[i + 2]];
        glm::vec3 cp = closest_point_on_triangle(query, a, b, c);
        float d2 = glm::dot(cp - query, cp - query);
        if (d2 < best_dist2) {
            best_dist2 = d2;
            closest = cp;
        }
    }
    return best_dist2;
}

} // namespace sloshing
