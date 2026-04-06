/**
 * @file mesh.cpp
 * @brief Mesh loading implementation using tinyobjloader.
 */
#define TINYOBJLOADER_IMPLEMENTATION
#include "geometry/mesh.h"
#include <tiny_obj_loader.h>
#include <iostream>
#include <unordered_map>

namespace sloshing {

bool Mesh::load_obj(const std::string& path) {
    tinyobj::attrib_t attrib;
    std::vector<tinyobj::shape_t> shapes;
    std::vector<tinyobj::material_t> materials;
    std::string warn, err;

    bool ok = tinyobj::LoadObj(&attrib, &shapes, &materials, &warn, &err, path.c_str());
    if (!warn.empty()) std::cerr << "OBJ warning: " << warn << "\n";
    if (!err.empty())  std::cerr << "OBJ error: " << err << "\n";
    if (!ok) return false;

    // Flatten all shapes into a single vertex/index buffer.
    // Use a map to de-duplicate vertices.
    struct VertexKey {
        int vi;  // position index
    };

    vertices.clear();
    indices.clear();
    bounding_box = AABB{};

    // Since these OBJ files only have positions (no tex/normals),
    // we can use position index directly.
    // First, copy all positions.
    vertices.resize(attrib.vertices.size() / 3);
    for (size_t i = 0; i < vertices.size(); ++i) {
        vertices[i] = glm::vec3(
            attrib.vertices[3 * i + 0],
            attrib.vertices[3 * i + 1],
            attrib.vertices[3 * i + 2]
        );
        bounding_box.expand(vertices[i]);
    }

    // Collect all face indices.
    for (const auto& shape : shapes) {
        for (const auto& idx : shape.mesh.indices) {
            indices.push_back(static_cast<uint32_t>(idx.vertex_index));
        }
    }

    compute_normals();
    return true;
}

void Mesh::compute_normals() {
    normals.assign(vertices.size(), glm::vec3(0.0f));

    for (size_t i = 0; i + 2 < indices.size(); i += 3) {
        uint32_t i0 = indices[i + 0];
        uint32_t i1 = indices[i + 1];
        uint32_t i2 = indices[i + 2];

        glm::vec3 e1 = vertices[i1] - vertices[i0];
        glm::vec3 e2 = vertices[i2] - vertices[i0];
        glm::vec3 fn = glm::cross(e1, e2); // area-weighted

        normals[i0] += fn;
        normals[i1] += fn;
        normals[i2] += fn;
    }

    for (auto& n : normals) {
        float len = glm::length(n);
        if (len > 1e-8f) n /= len;
    }
}

} // namespace sloshing
