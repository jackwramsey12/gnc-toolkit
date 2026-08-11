cmake_minimum_required(VERSION 3.20)

project(
    gnc_toolkit
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(
    gnc
    src/clamp.cpp
)

target_include_directories(
    gnc
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_executable(
    gnc_example
    examples/basic_usage.cpp
)

target_link_libraries(
    gnc_example
    PRIVATE
        gnc
)

enable_testing()

add_executable(
    test_clamp
    tests/test_clamp.cpp
)

target_link_libraries(
    test_clamp
    PRIVATE
        gnc
)

add_test(
    NAME clamp_test
    COMMAND test_clamp
)