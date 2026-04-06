/**
 * @file main.cpp
 * @brief Entry point for the sloshing bunny application.
 *
 * Usage: sloshing-bunny [mesh.obj]
 *
 * If no mesh path is given, looks for bunny.obj next to the executable
 * or in the current working directory.
 */
#include "core/application.h"
#include <iostream>
#include <stdexcept>
#include <filesystem>
#include <string>

int main(int argc, char* argv[]) {
    std::string mesh_path;
    if (argc > 1) {
        mesh_path = argv[1];
    } else if (std::filesystem::exists("bunny.obj")) {
        mesh_path = "bunny.obj";
    } else {
        std::cerr << "Usage: sloshing-bunny [mesh.obj]\n";
        std::cerr << "No mesh file specified and no default bunny.obj found.\n";
        return 1;
    }

    try {
        sloshing::Application app(mesh_path, "Sloshing Bunny", 1280, 720);
        app.run();
    } catch (const std::exception& e) {
        std::cerr << "Fatal error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
