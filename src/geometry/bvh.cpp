/**
 * @file bvh.cpp
 * @brief BVH construction and queries.
 */
#include "geometry/bvh.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <limits>

namespace sloshing {

void BVH::build(const Mesh& mesh) {
    mesh_ = &mesh;
    uint32_t num_tris = static_cast<uint32_t>(mesh.indices.size() / 3);

    tri_indices_.resize(num_tris);
    std::iota(tri_indices_.begin(), tri_indices_.end(), 0u);

    nodes_.clear();
    nodes_.reserve(2 * num_tris);

    // Root node
    nodes_.push_back({});
    nodes_[0].tri_start = 0;
    nodes_[0].tri_count = num_tris;

    // Compute root AABB
    for (uint32_t i = 0; i < num_tris; ++i) {
        for (int v = 0; v < 3; ++v) {
            nodes_[0].bounds.expand(mesh.vertices[mesh.indices[i * 3 + v]]);
        }
    }

    build_recursive(0, 0, num_tris);
}

void BVH::build_recursive(uint32_t node_idx, uint32_t start, uint32_t count) {
    if (count <= MAX_LEAF_TRIS) {
        nodes_[node_idx].tri_start = start;
        nodes_[node_idx].tri_count = count;
        return;
    }

    // Find longest axis
    glm::vec3 size = nodes_[node_idx].bounds.size();
    int axis = 0;
    if (size.y > size.x) axis = 1;
    if (size.z > size[axis]) axis = 2;

    // Sort triangles by centroid along the axis
    auto& indices = tri_indices_;
    const auto& verts = mesh_->vertices;
    const auto& idx = mesh_->indices;

    std::sort(indices.begin() + start, indices.begin() + start + count,
              [&](uint32_t a, uint32_t b) {
        float ca = (verts[idx[a*3]][axis] + verts[idx[a*3+1]][axis] + verts[idx[a*3+2]][axis]) / 3.0f;
        float cb = (verts[idx[b*3]][axis] + verts[idx[b*3+1]][axis] + verts[idx[b*3+2]][axis]) / 3.0f;
        return ca < cb;
    });

    uint32_t mid = count / 2;

    // Create child nodes
    uint32_t left_idx = static_cast<uint32_t>(nodes_.size());
    nodes_.push_back({});
    uint32_t right_idx = static_cast<uint32_t>(nodes_.size());
    nodes_.push_back({});

    nodes_[node_idx].left = left_idx;
    nodes_[node_idx].right = right_idx;
    nodes_[node_idx].tri_count = 0; // not a leaf anymore

    // Compute child AABBs
    for (uint32_t i = start; i < start + mid; ++i) {
        uint32_t ti = tri_indices_[i];
        for (int v = 0; v < 3; ++v)
            nodes_[left_idx].bounds.expand(verts[idx[ti*3+v]]);
    }
    for (uint32_t i = start + mid; i < start + count; ++i) {
        uint32_t ti = tri_indices_[i];
        for (int v = 0; v < 3; ++v)
            nodes_[right_idx].bounds.expand(verts[idx[ti*3+v]]);
    }

    build_recursive(left_idx, start, mid);
    build_recursive(right_idx, start + mid, count - mid);
}

// ---------------------------------------------------------------------------
// Closest point query
// ---------------------------------------------------------------------------

glm::vec3 BVH::closest_point_on_triangle(const glm::vec3& p,
                                           const glm::vec3& a,
                                           const glm::vec3& b,
                                           const glm::vec3& c) {
    glm::vec3 ab = b - a, ac = c - a, ap = p - a;
    float d1 = glm::dot(ab, ap), d2 = glm::dot(ac, ap);
    if (d1 <= 0 && d2 <= 0) return a;

    glm::vec3 bp = p - b;
    float d3 = glm::dot(ab, bp), d4 = glm::dot(ac, bp);
    if (d3 >= 0 && d4 <= d3) return b;

    float vc = d1*d4 - d3*d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + (d1/(d1-d3)) * ab;

    glm::vec3 cp = p - c;
    float d5 = glm::dot(ab, cp), d6 = glm::dot(ac, cp);
    if (d6 >= 0 && d5 <= d6) return c;

    float vb = d5*d2 - d1*d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + (d2/(d2-d6)) * ac;

    float va = d3*d6 - d5*d4;
    if (va <= 0 && (d4-d3) >= 0 && (d5-d6) >= 0)
        return b + ((d4-d3)/((d4-d3)+(d5-d6))) * (c - b);

    float denom = 1.0f / (va + vb + vc);
    return a + ab * (vb*denom) + ac * (vc*denom);
}

float BVH::closest_point(const glm::vec3& query, glm::vec3& closest) const {
    float best_dist2 = std::numeric_limits<float>::max();
    closest_recursive(0, query, best_dist2, closest);
    return best_dist2;
}

void BVH::closest_recursive(uint32_t node_idx, const glm::vec3& query,
                              float& best_dist2, glm::vec3& closest) const {
    const Node& node = nodes_[node_idx];

    // AABB distance check for pruning
    glm::vec3 clamped = glm::clamp(query, node.bounds.min, node.bounds.max);
    float box_dist2 = glm::dot(clamped - query, clamped - query);
    if (box_dist2 >= best_dist2) return;

    if (node.tri_count > 0) {
        // Leaf node
        const auto& verts = mesh_->vertices;
        const auto& idx = mesh_->indices;
        for (uint32_t i = node.tri_start; i < node.tri_start + node.tri_count; ++i) {
            uint32_t ti = tri_indices_[i];
            glm::vec3 cp = closest_point_on_triangle(query,
                verts[idx[ti*3]], verts[idx[ti*3+1]], verts[idx[ti*3+2]]);
            float d2 = glm::dot(cp - query, cp - query);
            if (d2 < best_dist2) {
                best_dist2 = d2;
                closest = cp;
            }
        }
        return;
    }

    // Check which child is closer and traverse that first
    glm::vec3 left_c = glm::clamp(query, nodes_[node.left].bounds.min, nodes_[node.left].bounds.max);
    glm::vec3 right_c = glm::clamp(query, nodes_[node.right].bounds.min, nodes_[node.right].bounds.max);
    float dl2 = glm::dot(left_c - query, left_c - query);
    float dr2 = glm::dot(right_c - query, right_c - query);

    if (dl2 < dr2) {
        closest_recursive(node.left, query, best_dist2, closest);
        closest_recursive(node.right, query, best_dist2, closest);
    } else {
        closest_recursive(node.right, query, best_dist2, closest);
        closest_recursive(node.left, query, best_dist2, closest);
    }
}

// ---------------------------------------------------------------------------
// Ray intersection count
// ---------------------------------------------------------------------------

bool BVH::ray_triangle_intersect(const glm::vec3& origin, const glm::vec3& dir,
                                   const glm::vec3& a, const glm::vec3& b,
                                   const glm::vec3& c, float& t) {
    glm::vec3 e1 = b - a, e2 = c - a;
    glm::vec3 h = glm::cross(dir, e2);
    float det = glm::dot(e1, h);
    if (std::abs(det) < 1e-10f) return false;

    float inv = 1.0f / det;
    glm::vec3 s = origin - a;
    float u = inv * glm::dot(s, h);
    if (u < 0.0f || u > 1.0f) return false;

    glm::vec3 q = glm::cross(s, e1);
    float v = inv * glm::dot(dir, q);
    if (v < 0.0f || u + v > 1.0f) return false;

    t = inv * glm::dot(e2, q);
    return t > 1e-8f;
}

bool BVH::ray_aabb_intersect(const glm::vec3& origin, const glm::vec3& inv_dir,
                               const AABB& box, float /*max_t*/) {
    glm::vec3 t1 = (box.min - origin) * inv_dir;
    glm::vec3 t2 = (box.max - origin) * inv_dir;
    glm::vec3 tmin = glm::min(t1, t2);
    glm::vec3 tmax = glm::max(t1, t2);
    float enter = std::max({tmin.x, tmin.y, tmin.z});
    float exit = std::min({tmax.x, tmax.y, tmax.z});
    return enter <= exit && exit >= 0.0f;
}

int BVH::ray_intersect_count(const glm::vec3& origin, const glm::vec3& direction) const {
    glm::vec3 inv_dir(1.0f / direction.x, 1.0f / direction.y, 1.0f / direction.z);
    int count = 0;
    ray_count_recursive(0, origin, inv_dir, count);
    return count;
}

void BVH::ray_count_recursive(uint32_t node_idx, const glm::vec3& origin,
                                const glm::vec3& inv_dir, int& count) const {
    const Node& node = nodes_[node_idx];

    if (!ray_aabb_intersect(origin, inv_dir, node.bounds, std::numeric_limits<float>::max()))
        return;

    if (node.tri_count > 0) {
        const auto& verts = mesh_->vertices;
        const auto& idx = mesh_->indices;
        glm::vec3 dir(1.0f / inv_dir.x, 1.0f / inv_dir.y, 1.0f / inv_dir.z);
        for (uint32_t i = node.tri_start; i < node.tri_start + node.tri_count; ++i) {
            uint32_t ti = tri_indices_[i];
            float t;
            if (ray_triangle_intersect(origin, dir,
                    verts[idx[ti*3]], verts[idx[ti*3+1]], verts[idx[ti*3+2]], t)) {
                count++;
            }
        }
        return;
    }

    ray_count_recursive(node.left, origin, inv_dir, count);
    ray_count_recursive(node.right, origin, inv_dir, count);
}

} // namespace sloshing
