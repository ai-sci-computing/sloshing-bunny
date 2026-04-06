cmake_minimum_required(VERSION 3.20)
project(sloshing-bunny VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Options
option(BUILD_TESTS "Build unit tests" ON)
option(BUILD_DOCS "Build Doxygen documentation" OFF)

# ---------------------------------------------------------------------------
# Dependencies via FetchContent
# ---------------------------------------------------------------------------
include(FetchContent)

# GLFW
FetchContent_Declare(glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG        3.4
)
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)

# GLM
FetchContent_Declare(glm
    GIT_REPOSITORY https://github.com/g-truc/glm.git
    GIT_TAG        1.0.1
)

# Dear ImGui (populated manually — not a CMake project)
FetchContent_Declare(imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.91.8
)

# Google Test
FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.15.2
)

FetchContent_MakeAvailable(glfw glm googletest)

# ImGui needs manual population
FetchContent_GetProperties(imgui)
if(NOT imgui_POPULATED)
    FetchContent_Populate(imgui)
endif()

# ---------------------------------------------------------------------------
# GLAD (generated, checked into external/glad/)
# ---------------------------------------------------------------------------
add_library(glad STATIC external/glad/src/glad.c)
target_include_directories(glad PUBLIC external/glad/include)

# ---------------------------------------------------------------------------
# tinyobjloader (header-only, checked into external/)
# ---------------------------------------------------------------------------
add_library(tinyobjloader INTERFACE)
target_include_directories(tinyobjloader INTERFACE external/tinyobjloader)

# ---------------------------------------------------------------------------
# Dear ImGui library (built from FetchContent source)
# ---------------------------------------------------------------------------
add_library(imgui_lib STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(imgui_lib PUBLIC
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(imgui_lib PUBLIC glfw)

# ---------------------------------------------------------------------------
# Main library (all src/ except main.cpp, for testability)
# ---------------------------------------------------------------------------
file(GLOB_RECURSE LIB_SOURCES
    src/core/*.cpp
    src/simulation/*.cpp
    src/geometry/*.cpp
    src/rendering/*.cpp
    src/interaction/*.cpp
    src/gui/*.cpp
)

add_library(sloshing_lib STATIC ${LIB_SOURCES})
target_include_directories(sloshing_lib PUBLIC src/ external/stb)
target_link_libraries(sloshing_lib PUBLIC
    glad
    glfw
    glm::glm
    imgui_lib
    tinyobjloader
)

# macOS frameworks
if(APPLE)
    target_link_libraries(sloshing_lib PUBLIC
        "-framework OpenGL"
        "-framework Cocoa"
        "-framework IOKit"
    )
endif()

# ---------------------------------------------------------------------------
# Executable
# ---------------------------------------------------------------------------
add_executable(sloshing-bunny src/main.cpp)
target_link_libraries(sloshing-bunny PRIVATE sloshing_lib)

# Copy assets and shaders to build directory
add_custom_command(TARGET sloshing-bunny POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${CMAKE_SOURCE_DIR}/bunny.obj $<TARGET_FILE_DIR:sloshing-bunny>/bunny.obj
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        ${CMAKE_SOURCE_DIR}/shaders $<TARGET_FILE_DIR:sloshing-bunny>/shaders
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        ${CMAKE_SOURCE_DIR}/hdr $<TARGET_FILE_DIR:sloshing-bunny>/hdr
)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# ---------------------------------------------------------------------------
# Doxygen
# ---------------------------------------------------------------------------
if(BUILD_DOCS)
    find_package(Doxygen REQUIRED)
    doxygen_add_docs(docs src/ docs/mainpage.md)
endif()
