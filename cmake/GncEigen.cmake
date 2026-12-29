# Provides the Eigen3::Eigen target, in order of preference:
#   1. a target the parent project has already defined
#   2. an installed Eigen3 (3.4 or a later 3.x)
#   3. Eigen 3.4.0 headers downloaded with FetchContent

if(TARGET Eigen3::Eigen)
    return()
endif()

# Eigen registers every build tree it is configured in with the user package
# registry (~/.cmake/packages). Skip the registry so that only real
# installations are found, not leftovers in some other project's build tree.
find_package(Eigen3 3.4 CONFIG QUIET NO_CMAKE_PACKAGE_REGISTRY)

if(TARGET Eigen3::Eigen)
    message(STATUS "gnc-toolkit: using installed Eigen ${Eigen3_VERSION} (${Eigen3_DIR})")
    return()
endif()

message(STATUS "gnc-toolkit: no installed Eigen 3.4+ found, using FetchContent")

include(FetchContent)

# Eigen is header-only, so only its sources are needed. SOURCE_SUBDIR points at
# a directory without a CMakeLists.txt, which makes FetchContent_MakeAvailable()
# download Eigen without running its build scripts. Those would add many targets
# and cache variables, and build Eigen's tests unless BUILD_TESTING, which
# belongs to the parent project, were forced OFF.
FetchContent_Declare(
    eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG 3.4.0
    SOURCE_SUBDIR cmake
)

FetchContent_MakeAvailable(eigen)

# If the parent declared "eigen" first, its declaration wins and may already
# have created the target.
if(NOT TARGET Eigen3::Eigen)
    add_library(gnc_eigen INTERFACE)
    target_include_directories(gnc_eigen SYSTEM INTERFACE ${eigen_SOURCE_DIR})
    add_library(Eigen3::Eigen ALIAS gnc_eigen)
endif()
