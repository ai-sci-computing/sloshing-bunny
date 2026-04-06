/**
 * @file environment.cpp
 * @brief Environment cubemap — procedural or loaded from equirectangular HDR.
 */
#include "rendering/environment.h"

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

#include <vector>
#include <cmath>
#include <algorithm>
#include <iostream>

namespace sloshing {

Environment::~Environment() {
    if (cubemap_) glDeleteTextures(1, &cubemap_);
    if (sky_vao_) glDeleteVertexArrays(1, &sky_vao_);
    if (sky_program_) glDeleteProgram(sky_program_);
}

void Environment::init(int resolution) {
    glGenTextures(1, &cubemap_);
    glBindTexture(GL_TEXTURE_CUBE_MAP, cubemap_);

    std::vector<float> pixels(resolution * resolution * 3);

    for (int face = 0; face < 6; ++face) {
        for (int y = 0; y < resolution; ++y) {
            for (int x = 0; x < resolution; ++x) {
                float u = (x + 0.5f) / resolution * 2.0f - 1.0f;
                float v = (y + 0.5f) / resolution * 2.0f - 1.0f;

                float dx, dy, dz;
                switch (face) {
                    case 0: dx =  1; dy = -v; dz = -u; break;
                    case 1: dx = -1; dy = -v; dz =  u; break;
                    case 2: dx =  u; dy =  1; dz =  v; break;
                    case 3: dx =  u; dy = -1; dz = -v; break;
                    case 4: dx =  u; dy = -v; dz =  1; break;
                    case 5: dx = -u; dy = -v; dz = -1; break;
                }

                float len = std::sqrt(dx*dx + dy*dy + dz*dz);
                dx /= len; dy /= len; dz /= len;

                float elevation = dy;
                float azimuth = std::atan2(dz, dx);

                float r, g, b;

                if (elevation > 0.0f) {
                    // Sky: richer gradient from warm horizon to deep blue zenith
                    float t = elevation;
                    float t2 = t * t;
                    r = 0.7f * (1.0f - t2) + 0.08f * t2;
                    g = 0.78f * (1.0f - t2) + 0.15f * t2;
                    b = 0.95f * (1.0f - t2) + 0.45f * t2;

                    // Bright warm horizon band
                    float horizon = std::exp(-15.0f * elevation * elevation);
                    r += horizon * 0.8f;
                    g += horizon * 0.6f;
                    b += horizon * 0.35f;

                    // Primary sun (warm, bright)
                    float sun_az = 0.8f, sun_el = 0.3f;
                    float sun_dx = std::cos(sun_az) * std::cos(sun_el);
                    float sun_dy = std::sin(sun_el);
                    float sun_dz = std::sin(sun_az) * std::cos(sun_el);
                    float sun_dot = dx*sun_dx + dy*sun_dy + dz*sun_dz;
                    float sun_core = std::exp(-50.0f * (1.0f - std::max(sun_dot, 0.0f)));
                    float sun_glow = std::exp(-6.0f * (1.0f - std::max(sun_dot, 0.0f)));
                    r += sun_core * 3.0f + sun_glow * 1.2f;
                    g += sun_core * 2.8f + sun_glow * 1.0f;
                    b += sun_core * 2.2f + sun_glow * 0.6f;

                    // Secondary fill light (cool, opposite side)
                    float fill_dot = dx*(-sun_dx) + dy*sun_dy + dz*(-sun_dz);
                    float fill_glow = std::exp(-10.0f * (1.0f - std::max(fill_dot, 0.0f)));
                    r += fill_glow * 0.3f;
                    g += fill_glow * 0.4f;
                    b += fill_glow * 0.6f;

                    // Cloud-like brightness variations
                    float cloud = 0.5f + 0.5f * std::sin(azimuth * 3.0f + elevation * 5.0f)
                                * std::sin(azimuth * 7.0f - elevation * 3.0f);
                    cloud = cloud * cloud * 0.2f;
                    r += cloud;
                    g += cloud;
                    b += cloud * 0.8f;
                } else {
                    // Ground: warmer, brighter — gives refraction something to show
                    float t = -elevation;
                    r = 0.18f * (1.0f - t) + 0.08f * t;
                    g = 0.16f * (1.0f - t) + 0.06f * t;
                    b = 0.14f * (1.0f - t) + 0.05f * t;

                    // Ground reflection of horizon light (wider, brighter)
                    float gh = std::exp(-3.0f * t);
                    r += gh * 0.3f;
                    g += gh * 0.25f;
                    b += gh * 0.2f;

                    // Warm spot below sun
                    float sun_az = 0.8f;
                    float ground_dx = std::cos(sun_az);
                    float ground_dz = std::sin(sun_az);
                    float ground_dot = dx*ground_dx + dz*ground_dz;
                    float ground_glow = std::exp(-4.0f * (1.0f - std::max(ground_dot, 0.0f)));
                    r += ground_glow * 0.15f * gh;
                    g += ground_glow * 0.12f * gh;
                    b += ground_glow * 0.08f * gh;
                }

                int idx = (y * resolution + x) * 3;
                pixels[idx + 0] = r;
                pixels[idx + 1] = g;
                pixels[idx + 2] = b;
            }
        }

        glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + face, 0, GL_RGB16F,
                     resolution, resolution, 0, GL_RGB, GL_FLOAT, pixels.data());
    }

    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
}

bool Environment::loadHDR(const std::string& path, int face_resolution) {
    stbi_set_flip_vertically_on_load(true);
    int width, height, channels;
    float* data = stbi_loadf(path.c_str(), &width, &height, &channels, 3);
    if (!data) {
        std::cerr << "Failed to load HDR: " << path << "\n";
        return false;
    }
    std::cout << "Loaded HDR: " << path << " (" << width << "x" << height << ")\n";

    // Delete old cubemap if any
    if (cubemap_) {
        glDeleteTextures(1, &cubemap_);
        cubemap_ = 0;
    }

    glGenTextures(1, &cubemap_);
    glBindTexture(GL_TEXTURE_CUBE_MAP, cubemap_);

    const int res = face_resolution;
    std::vector<float> face(res * res * 3);

    // For each cubemap face, sample the equirectangular map
    for (int f = 0; f < 6; ++f) {
        for (int y = 0; y < res; ++y) {
            for (int x = 0; x < res; ++x) {
                float u = (x + 0.5f) / res * 2.0f - 1.0f;
                float v = (y + 0.5f) / res * 2.0f - 1.0f;

                // Cube face direction
                float dx, dy, dz;
                switch (f) {
                    case 0: dx =  1; dy = -v; dz = -u; break; // +X
                    case 1: dx = -1; dy = -v; dz =  u; break; // -X
                    case 2: dx =  u; dy =  1; dz =  v; break; // +Y
                    case 3: dx =  u; dy = -1; dz = -v; break; // -Y
                    case 4: dx =  u; dy = -v; dz =  1; break; // +Z
                    case 5: dx = -u; dy = -v; dz = -1; break; // -Z
                }

                float len = std::sqrt(dx*dx + dy*dy + dz*dz);
                dx /= len; dy /= len; dz /= len;

                // Convert direction to equirectangular UV
                float theta = std::atan2(dz, dx);          // [-pi, pi]
                float phi   = std::asin(std::clamp(dy, -1.0f, 1.0f)); // [-pi/2, pi/2]

                float eu = (theta / (2.0f * 3.14159265f)) + 0.5f; // [0,1]
                float ev = (phi   / 3.14159265f) + 0.5f;          // [0,1]

                // Bilinear sample from HDR image
                float sx = eu * width  - 0.5f;
                float sy = ev * height - 0.5f;
                int x0 = (int)std::floor(sx);
                int y0 = (int)std::floor(sy);
                float fx = sx - x0;
                float fy = sy - y0;

                auto sample = [&](int px, int py) -> const float* {
                    px = ((px % width) + width) % width;
                    py = std::clamp(py, 0, height - 1);
                    return &data[(py * width + px) * 3];
                };

                const float* s00 = sample(x0,     y0);
                const float* s10 = sample(x0 + 1, y0);
                const float* s01 = sample(x0,     y0 + 1);
                const float* s11 = sample(x0 + 1, y0 + 1);

                int idx = (y * res + x) * 3;
                for (int c = 0; c < 3; ++c) {
                    face[idx + c] = (1-fx)*(1-fy)*s00[c] + fx*(1-fy)*s10[c]
                                  + (1-fx)*fy*s01[c]     + fx*fy*s11[c];
                }
            }
        }

        glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f, 0, GL_RGB16F,
                     res, res, 0, GL_RGB, GL_FLOAT, face.data());
    }

    // Extract dominant light direction from HDR by finding the brightest region.
    // Scan at reduced resolution for speed.
    {
        const int step = std::max(1, width / 256);
        glm::vec3 weighted_dir(0.0f);
        for (int py = 0; py < height; py += step) {
            float phi = (static_cast<float>(py) + 0.5f) / height * 3.14159265f - 1.5707963f;
            float cos_phi = std::cos(phi);
            for (int px = 0; px < width; px += step) {
                float theta = (static_cast<float>(px) + 0.5f) / width * 6.2831853f - 3.14159265f;
                const float* p = &data[(py * width + px) * 3];
                float lum = 0.2126f * p[0] + 0.7152f * p[1] + 0.0722f * p[2];
                // Weight by solid angle (cos_phi) and square luminance to emphasize bright spots
                float w = lum * lum * cos_phi;
                glm::vec3 dir(std::cos(theta) * cos_phi, std::sin(phi), std::sin(theta) * cos_phi);
                weighted_dir += dir * w;
            }
        }
        float len = glm::length(weighted_dir);
        if (len > 1e-6f) {
            light_dir = glm::normalize(weighted_dir);
            // Ensure light comes from above (flip if pointing downward)
            if (light_dir.y < 0.0f) light_dir.y = -light_dir.y;
        }
        std::cout << "HDR dominant light: ("
                  << light_dir.x << ", " << light_dir.y << ", " << light_dir.z << ")\n";
    }

    stbi_image_free(data);

    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);

    return true;
}

void Environment::bind(int unit) const {
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_CUBE_MAP, cubemap_);
}

// --- Skybox rendering ---

static const char* sky_vs = R"(
#version 330 core
out vec3 dir;
uniform mat4 invVP;
void main() {
    // Fullscreen triangle
    vec2 pos = vec2((gl_VertexID & 1) * 4.0 - 1.0,
                    (gl_VertexID & 2) * 2.0 - 1.0);
    gl_Position = vec4(pos, 1.0, 1.0);  // z=1 → far plane
    // Unproject to world direction
    vec4 world = invVP * vec4(pos, 1.0, 1.0);
    dir = world.xyz / world.w;
}
)";

static const char* sky_fs = R"(
#version 330 core
in vec3 dir;
out vec4 fragColor;
uniform samplerCube envMap;
uniform vec3 camPos;
uniform float exposure;
void main() {
    vec3 color = texture(envMap, normalize(dir - camPos)).rgb;
    // Exposure-adjusted Reinhard tone mapping
    color *= exposure;
    color = color / (color + vec3(1.0));
    fragColor = vec4(color, 1.0);
}
)";

static GLuint compileShader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetShaderInfoLog(s, 512, nullptr, log);
        std::cerr << "Skybox shader error: " << log << "\n";
    }
    return s;
}

void Environment::initSkybox() {
    if (sky_program_) return;

    GLuint vs = compileShader(GL_VERTEX_SHADER, sky_vs);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, sky_fs);
    sky_program_ = glCreateProgram();
    glAttachShader(sky_program_, vs);
    glAttachShader(sky_program_, fs);
    glLinkProgram(sky_program_);
    glDeleteShader(vs);
    glDeleteShader(fs);

    glGenVertexArrays(1, &sky_vao_);
}

void Environment::drawSkybox(const glm::mat4& view, const glm::mat4& projection) {
    if (!cubemap_) return;
    initSkybox();

    // Strip translation from view so skybox stays centered on camera
    glm::mat4 viewNoTranslate = glm::mat4(glm::mat3(view));
    glm::mat4 invVP = glm::inverse(projection * viewNoTranslate);

    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);

    glUseProgram(sky_program_);
    glUniformMatrix4fv(glGetUniformLocation(sky_program_, "invVP"), 1, GL_FALSE, &invVP[0][0]);
    glUniform1f(glGetUniformLocation(sky_program_, "exposure"), exposure);

    glm::vec3 camPos(0.0f); // zero since we removed translation
    glUniform3fv(glGetUniformLocation(sky_program_, "camPos"), 1, &camPos[0]);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, cubemap_);
    glUniform1i(glGetUniformLocation(sky_program_, "envMap"), 0);

    glBindVertexArray(sky_vao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
}

} // namespace sloshing
