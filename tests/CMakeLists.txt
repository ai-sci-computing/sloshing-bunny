set(TEST_SOURCES
    test_kernels.cpp
    test_spatial_hash.cpp
    test_sdf.cpp
    test_mesh.cpp
    test_arcball.cpp
    test_particle_system.cpp
)

foreach(TEST_SRC ${TEST_SOURCES})
    get_filename_component(TEST_NAME ${TEST_SRC} NAME_WE)
    add_executable(${TEST_NAME} ${TEST_SRC})
    target_link_libraries(${TEST_NAME} PRIVATE sloshing_lib GTest::gtest_main)
    target_compile_definitions(${TEST_NAME} PRIVATE
        ASSET_DIR="${CMAKE_SOURCE_DIR}/assets"
    )
    add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
endforeach()
