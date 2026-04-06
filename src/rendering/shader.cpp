/**
 * @file shader.cpp
 * @brief Shader compilation and linking implementation.
 */
#include "rendering/shader.h"
#include <glm/gtc/type_ptr.hpp>
#include <fstream>
#include <sstream>
#include <iostream>

namespace sloshing {

Shader::~Shader() {
    if (program_) glDeleteProgram(program_);
}

Shader::Shader(Shader&& other) noexcept : program_(other.program_) {
    other.program_ = 0;
}

Shader& Shader::operator=(Shader&& other) noexcept {
    if (this != &other) {
        if (program_) glDeleteProgram(program_);
        program_ = other.program_;
        other.program_ = 0;
    }
    return *this;
}

std::string Shader::read_file(const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) {
        std::cerr << "Failed to open shader file: " << path << "\n";
        return "";
    }
    std::stringstream ss;
    ss << file.rdbuf();
    return ss.str();
}

bool Shader::load(const std::string& vert_path, const std::string& frag_path,
                  const std::string& geom_path) {
    std::string vs = read_file(vert_path);
    std::string fs = read_file(frag_path);
    std::string gs = geom_path.empty() ? "" : read_file(geom_path);
    if (vs.empty() || fs.empty()) return false;
    return compile(vs, fs, gs);
}

bool Shader::compile(const std::string& vert_src, const std::string& frag_src,
                     const std::string& geom_src) {
    GLuint vs = compile_shader(GL_VERTEX_SHADER, vert_src);
    GLuint fs = compile_shader(GL_FRAGMENT_SHADER, frag_src);
    GLuint gs = 0;
    if (!geom_src.empty()) {
        gs = compile_shader(GL_GEOMETRY_SHADER, geom_src);
    }

    if (!vs || !fs || (!geom_src.empty() && !gs)) {
        if (vs) glDeleteShader(vs);
        if (fs) glDeleteShader(fs);
        if (gs) glDeleteShader(gs);
        return false;
    }

    program_ = glCreateProgram();
    glAttachShader(program_, vs);
    glAttachShader(program_, fs);
    if (gs) glAttachShader(program_, gs);
    glLinkProgram(program_);

    GLint success;
    glGetProgramiv(program_, GL_LINK_STATUS, &success);
    if (!success) {
        char log[1024];
        glGetProgramInfoLog(program_, sizeof(log), nullptr, log);
        std::cerr << "Shader link error:\n" << log << "\n";
        glDeleteProgram(program_);
        program_ = 0;
    }

    glDeleteShader(vs);
    glDeleteShader(fs);
    if (gs) glDeleteShader(gs);

    return program_ != 0;
}

GLuint Shader::compile_shader(GLenum type, const std::string& source) {
    GLuint shader = glCreateShader(type);
    const char* src = source.c_str();
    glShaderSource(shader, 1, &src, nullptr);
    glCompileShader(shader);

    GLint success;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        char log[1024];
        glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
        const char* type_str = type == GL_VERTEX_SHADER ? "VERTEX" :
                               type == GL_FRAGMENT_SHADER ? "FRAGMENT" : "GEOMETRY";
        std::cerr << type_str << " shader error:\n" << log << "\n";
        glDeleteShader(shader);
        return 0;
    }
    return shader;
}

void Shader::use() const { glUseProgram(program_); }

void Shader::set_int(const std::string& name, int value) const {
    glUniform1i(glGetUniformLocation(program_, name.c_str()), value);
}
void Shader::set_float(const std::string& name, float value) const {
    glUniform1f(glGetUniformLocation(program_, name.c_str()), value);
}
void Shader::set_vec3(const std::string& name, const glm::vec3& v) const {
    glUniform3fv(glGetUniformLocation(program_, name.c_str()), 1, glm::value_ptr(v));
}
void Shader::set_vec4(const std::string& name, const glm::vec4& v) const {
    glUniform4fv(glGetUniformLocation(program_, name.c_str()), 1, glm::value_ptr(v));
}
void Shader::set_mat4(const std::string& name, const glm::mat4& m) const {
    glUniformMatrix4fv(glGetUniformLocation(program_, name.c_str()), 1, GL_FALSE, glm::value_ptr(m));
}

} // namespace sloshing
