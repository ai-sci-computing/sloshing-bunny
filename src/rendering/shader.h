/**
 * @file shader.h
 * @brief OpenGL GLSL shader compilation, linking, and uniform management.
 *
 * Provides a wrapper around the OpenGL shader program pipeline. Supports
 * loading shaders from file paths or compiling from source strings, with
 * optional geometry shader support. Used by every renderer in the pipeline.
 */
#pragma once

#include <glad/glad.h>
#include <glm/glm.hpp>
#include <string>

namespace sloshing {

/**
 * @class Shader
 * @brief Compiles, links, and manages a GLSL shader program (vertex, fragment,
 *        and optionally geometry stages) for the OpenGL 4.1 rendering pipeline.
 *
 * This is a move-only resource type. It owns an OpenGL program object and
 * destroys it on cleanup. All sub-renderers hold a Shader instance for their
 * respective draw passes.
 */
class Shader {
public:
    /// Default-constructs a Shader with no program (program ID = 0).
    Shader() = default;

    /// Destroys the OpenGL program object if one was created.
    ~Shader();

    /// Deleted -- shader programs are not copyable (unique GPU resource).
    Shader(const Shader&) = delete;
    /// Deleted -- shader programs are not copyable (unique GPU resource).
    Shader& operator=(const Shader&) = delete;

    /// Move constructor. Transfers ownership of the OpenGL program object.
    Shader(Shader&& other) noexcept;
    /// Move assignment. Transfers ownership of the OpenGL program object.
    Shader& operator=(Shader&& other) noexcept;

    /**
     * @brief Load and compile a shader program from GLSL source files on disk.
     *
     * Reads the vertex and fragment shader source code from the given file
     * paths, optionally including a geometry shader, then compiles and links
     * them into a program.
     *
     * @param vert_path  Filesystem path to the vertex shader source file.
     * @param frag_path  Filesystem path to the fragment shader source file.
     * @param geom_path  Optional filesystem path to a geometry shader source
     *                   file. Pass an empty string (default) to skip.
     * @return true if compilation and linking succeeded, false on error.
     */
    bool load(const std::string& vert_path, const std::string& frag_path,
              const std::string& geom_path = "");

    /**
     * @brief Compile a shader program directly from GLSL source strings.
     *
     * Compiles and links vertex and fragment shader source code provided as
     * in-memory strings, optionally including a geometry shader stage.
     *
     * @param vert_src  GLSL source code for the vertex shader.
     * @param frag_src  GLSL source code for the fragment shader.
     * @param geom_src  Optional GLSL source for a geometry shader.
     *                  Pass an empty string (default) to skip.
     * @return true if compilation and linking succeeded, false on error.
     */
    bool compile(const std::string& vert_src, const std::string& frag_src,
                 const std::string& geom_src = "");

    /**
     * @brief Activate this shader program for subsequent draw calls.
     *
     * Calls glUseProgram with this program's ID. Must be called before
     * setting uniforms or issuing draw commands that rely on this shader.
     */
    void use() const;

    /**
     * @brief Get the raw OpenGL program object ID.
     * @return The GLuint handle for the linked shader program, or 0 if none.
     */
    GLuint id() const { return program_; }

    // ---- Uniform setters ----
    // Each locates the named uniform and uploads the value. Silently ignores
    // uniforms that are not active in the current program.

    /**
     * @brief Set an integer uniform (e.g. sampler binding).
     * @param name   Uniform name as declared in the GLSL source.
     * @param value  Integer value to upload.
     */
    void set_int(const std::string& name, int value) const;

    /**
     * @brief Set a float uniform.
     * @param name   Uniform name as declared in the GLSL source.
     * @param value  Float value to upload.
     */
    void set_float(const std::string& name, float value) const;

    /**
     * @brief Set a vec3 uniform (e.g. color, direction).
     * @param name  Uniform name as declared in the GLSL source.
     * @param v     3-component vector value.
     */
    void set_vec3(const std::string& name, const glm::vec3& v) const;

    /**
     * @brief Set a vec4 uniform (e.g. color with alpha).
     * @param name  Uniform name as declared in the GLSL source.
     * @param v     4-component vector value.
     */
    void set_vec4(const std::string& name, const glm::vec4& v) const;

    /**
     * @brief Set a mat4 uniform (e.g. MVP matrix).
     * @param name  Uniform name as declared in the GLSL source.
     * @param m     4x4 matrix value.
     */
    void set_mat4(const std::string& name, const glm::mat4& m) const;

private:
    GLuint program_ = 0; ///< OpenGL shader program handle (0 = uninitialized).

    /**
     * @brief Compile a single shader stage from source.
     * @param type    GL_VERTEX_SHADER, GL_FRAGMENT_SHADER, or GL_GEOMETRY_SHADER.
     * @param source  GLSL source code string.
     * @return The compiled shader object ID, or 0 on failure.
     */
    static GLuint compile_shader(GLenum type, const std::string& source);

    /**
     * @brief Read the entire contents of a text file into a string.
     * @param path  Filesystem path to read.
     * @return The file contents as a string.
     */
    static std::string read_file(const std::string& path);
};

} // namespace sloshing
