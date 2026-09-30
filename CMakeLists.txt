cmake_minimum_required(VERSION 3.20)

project(
    gnc_toolkit
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG 3.4.0
)

FetchContent_MakeAvailable(eigen)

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

add_executable(
    test_linalg
    tests/test_linalg.cpp
)

target_link_libraries(
    test_linalg
    PRIVATE
        gnc
)

add_test(
    NAME linalg_test
    COMMAND test_linalg
)

add_executable(
    test_safe_inverse
    tests/test_safe_inverse.cpp
)

target_link_libraries(
    test_safe_inverse
    PRIVATE
        gnc
)

add_test(
    NAME safe_inverse_test
    COMMAND test_safe_inverse
)

add_executable(
    test_kalman_filter
    tests/test_kalman_filter.cpp
)

target_link_libraries(
    test_kalman_filter
    PRIVATE
        gnc
)

add_test(
    NAME kalman_filter_test
    COMMAND test_kalman_filter
)

add_executable(
    test_extended_kalman_filter
    tests/test_extended_kalman_filter.cpp
)

target_link_libraries(
    test_extended_kalman_filter
    PRIVATE
        gnc
)

add_test(
    NAME extended_kalman_filter_test
    COMMAND test_extended_kalman_filter
)

add_executable(
    test_quaternion
    tests/test_quaternion.cpp
)

target_link_libraries(
    test_quaternion
    PRIVATE
        gnc
)

add_test(
    NAME quaternion_test
    COMMAND test_quaternion
)

add_executable(
    test_dcm
    tests/test_dcm.cpp
)

target_link_libraries(
    test_dcm
    PRIVATE
        gnc
)

add_test(
    NAME dcm_test
    COMMAND test_dcm
)

add_executable(
    test_quaternion_dcm
    tests/test_quaternion_dcm.cpp
)

target_link_libraries(
    test_quaternion_dcm
    PRIVATE
        gnc
)

add_test(
    NAME quaternion_dcm_test
    COMMAND test_quaternion_dcm
)

add_executable(
    test_euler_angles
    tests/test_euler_angles.cpp
)

target_link_libraries(
    test_euler_angles
    PRIVATE
        gnc
)

add_test(
    NAME euler_angles_test
    COMMAND test_euler_angles
)

add_executable(
    test_euler_conversions
    tests/test_euler_conversions.cpp
)

target_link_libraries(
    test_euler_conversions
    PRIVATE
        gnc
)

add_test(
    NAME euler_conversions_test
    COMMAND test_euler_conversions
)

add_executable(
    test_body_ned
    tests/test_body_ned.cpp
)

target_link_libraries(
    test_body_ned
    PRIVATE
        gnc
)

add_test(
    NAME body_ned_test
    COMMAND test_body_ned
)

add_executable(
    test_geodetic
    tests/test_geodetic.cpp
)

target_link_libraries(
    test_geodetic
    PRIVATE
        gnc
)

add_test(
    NAME geodetic_test
    COMMAND test_geodetic
)

add_executable(
    test_ned_ecef
    tests/test_ned_ecef.cpp
)

target_link_libraries(
    test_ned_ecef
    PRIVATE
        gnc
)

add_test(
    NAME ned_ecef_test
    COMMAND test_ned_ecef
)

add_executable(
    test_ecef_eci
    tests/test_ecef_eci.cpp
)

target_link_libraries(
    test_ecef_eci
    PRIVATE
        gnc
)

add_test(
    NAME ecef_eci_test
    COMMAND test_ecef_eci
)

add_executable(
    test_trajectory_target
    tests/test_trajectory_target.cpp
)

target_link_libraries(
    test_trajectory_target
    PRIVATE
        gnc
)

add_test(
    NAME trajectory_target_test
    COMMAND test_trajectory_target
)

add_executable(
    test_apogee_predictor
    tests/test_apogee_predictor.cpp
)

target_link_libraries(
    test_apogee_predictor
    PRIVATE
        gnc
)

add_test(
    NAME apogee_predictor_test
    COMMAND test_apogee_predictor
)

add_executable(
    test_apogee_guidance
    tests/test_apogee_guidance.cpp
)

target_link_libraries(
    test_apogee_guidance
    PRIVATE
        gnc
)

add_test(
    NAME apogee_guidance_test
    COMMAND test_apogee_guidance
)

add_executable(
    test_actuator_limit
    tests/test_actuator_limit.cpp
)

target_link_libraries(
    test_actuator_limit
    PRIVATE
        gnc
)

add_test(
    NAME actuator_limit_test
    COMMAND test_actuator_limit
)

add_executable(
    test_pid_controller
    tests/test_pid_controller.cpp
)

target_link_libraries(
    test_pid_controller
    PRIVATE
        gnc
)

add_test(
    NAME pid_controller_test
    COMMAND test_pid_controller
)

add_executable(
    test_state_space_controller
    tests/test_state_space_controller.cpp
)

target_link_libraries(
    test_state_space_controller
    PRIVATE
        gnc
)

add_test(
    NAME state_space_controller_test
    COMMAND test_state_space_controller
)
