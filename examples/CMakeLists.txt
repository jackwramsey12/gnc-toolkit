# Keep example binaries at the root of the build tree (./build/gnc_example).
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR})

add_executable(gnc_example basic_usage.cpp)
target_link_libraries(gnc_example PRIVATE gnc::toolkit)
