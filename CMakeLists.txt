cmake_minimum_required(VERSION 3.20)

project(
    gnc_toolkit
    VERSION 0.1.0
    LANGUAGES CXX
)

# PROJECT_IS_TOP_LEVEL needs CMake 3.21, so compare directories instead.
if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    set(GNC_IS_TOP_LEVEL ON)
else()
    set(GNC_IS_TOP_LEVEL OFF)
endif()

option(GNC_BUILD_TESTS "Build the gnc-toolkit tests" ${GNC_IS_TOP_LEVEL})
option(GNC_BUILD_EXAMPLES "Build the gnc-toolkit examples" ${GNC_IS_TOP_LEVEL})

# As a subproject, inherit the parent's language settings. The C++17 minimum is
# enforced by target_compile_features() on the gnc target below.
if(GNC_IS_TOP_LEVEL)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
endif()

include(cmake/GncEigen.cmake)

add_library(
    gnc
    src/clamp.cpp
    src/quaternion.cpp
    src/dcm.cpp
    src/quaternion_dcm.cpp
    src/euler_angles.cpp
    src/euler_conversions.cpp
    src/body_ned.cpp
    src/geodetic.cpp
    src/ned_ecef.cpp
    src/ecef_eci.cpp
    src/trajectory_target.cpp
    src/apogee_predictor.cpp
    src/apogee_guidance.cpp
    src/actuator_limit.cpp
    src/pid_controller.cpp
)

add_library(gnc::toolkit ALIAS gnc)

target_compile_features(gnc PUBLIC cxx_std_17)

target_include_directories(
    gnc
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
    gnc
    PUBLIC
        Eigen3::Eigen
)

if(GNC_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(GNC_BUILD_TESTS)
    # Called here rather than in tests/ so `ctest` works from the build root.
    enable_testing()
    add_subdirectory(tests)
endif()
