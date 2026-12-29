# gnc-toolkit

`gnc-toolkit` is a reusable C++ library for guidance, navigation, and control (GNC) algorithms intended for collegiate rocketry, simulation work, and flight-software prototyping. The project is designed to provide a modular and extensible foundation for building practical GNC functionality while remaining approachable for students, researchers, and hobbyist teams.

## Purpose

This library aims to:

- provide reusable building blocks for GNC systems
- support rapid prototyping for simulations and embedded-style software development
- encourage a clean, namespace-based API for mathematical and control-oriented components
- grow into a practical toolkit for real-world aerospace and rocketry applications

## Current Status

All five initial epics (`docs/epics/`) are implemented, with every spec reviewed and covered by a CTest target. The toolkit currently provides:

| Namespace | Headers | Capabilities |
|---|---|---|
| `gnc::math` | `clamp.hpp`, `linalg.hpp`, `safe_inverse.hpp` | `clamp`; Eigen-backed fixed-size `Vector<N>` / `Matrix<Rows, Cols>` aliases; `safe_inverse` (checked inverse returning `std::optional`) |
| `gnc::frames` | `quaternion.hpp`, `dcm.hpp`, `quaternion_dcm.hpp`, `euler_angles.hpp`, `euler_conversions.hpp`, `body_ned.hpp`, `geodetic.hpp`, `ned_ecef.hpp`, `ecef_eci.hpp` | `Quaternion` and `DCM` attitude representations and conversions; 3-2-1 `EulerAngles` ↔ quaternion/DCM (gimbal lock signaled via `std::nullopt`); `BodyNedAttitude`; WGS84 `GeodeticPosition` ↔ ECEF; `NedEcefFrame`; simplified Earth-rotation `EcefEciFrame` |
| `gnc::navigation` | `kalman_filter.hpp`, `extended_kalman_filter.hpp` | Generic fixed-size linear `KalmanFilter<StateDim, MeasDim>` and `ExtendedKalmanFilter<StateDim, MeasDim>` with `std::function`-injected models |
| `gnc::guidance` | `trajectory_target.hpp`, `apogee_predictor.hpp`, `apogee_guidance.hpp` | `TrajectoryTarget`; ballistic `predict_apogee` with a pluggable deceleration model; `decide_apogee_guidance` deploy/hold decision with signed altitude margin |
| `gnc::control` | `actuator_limit.hpp`, `pid_controller.hpp`, `state_space_controller.hpp` | `limit_actuator` saturation with constraint direction; `PidController` with saturation-aware anti-windup; `control_law` state feedback (`u = -Kx`) |

Fallible operations across all subsystems return `std::optional<T>` rather than asserting or throwing. Eigen 3.4 is the only external dependency; CMake uses an installed copy if there is one and downloads it otherwise.

Design rationale lives alongside the code:

- `docs/epics/` — one overview per subsystem (see `docs/epics/README.md` for the index)
- `docs/specs/` — per-unit technical specifications
- `docs/decisions/` — implementation decision logs
- `docs/reviews/` — scored reviews of each implementation against its spec
- `docs/references.md` — math sources backing the epics

## Project Structure

```text
gnc-toolkit
├── gnc::math
│   ├── clamp
│   ├── fixed-size Vector / Matrix (Eigen)
│   └── safe_inverse
├── gnc::frames
│   ├── Quaternion, DCM, Euler angles (3-2-1) and conversions
│   ├── Body ↔ NED attitude
│   ├── NED ↔ ECEF (WGS84 geodetic)
│   └── ECEF ↔ ECI (Earth rotation)
├── gnc::navigation
│   ├── linear Kalman filter
│   └── extended Kalman filter
├── gnc::guidance
│   ├── trajectory targets
│   ├── ballistic apogee prediction
│   └── apogee guidance decision
└── gnc::control
    ├── actuator limiting
    ├── PID
    └── state-space control law
```

## Building and Running

The project uses CMake and requires a C++17 compiler. An installed Eigen (3.4 or a later 3.x) is used if CMake can find it; otherwise the first configure downloads Eigen 3.4.0 via `FetchContent`.

```sh
cmake -S . -B build
cmake --build build
```

Example executable:

```sh
./build/gnc_example
```

Tests:

```sh
ctest --test-dir build
```

## Using in Another CMake Project

Link against `gnc::toolkit`; include directories, Eigen, and the C++17 requirement come with it.

With a local copy or git submodule:

```cmake
add_subdirectory(external/gnc-toolkit)
target_link_libraries(my_application PRIVATE gnc::toolkit)
```

With `FetchContent`:

```cmake
include(FetchContent)
FetchContent_Declare(
    gnc_toolkit
    GIT_REPOSITORY <repository-url>
    GIT_TAG <tag-or-commit>
)
FetchContent_MakeAvailable(gnc_toolkit)
target_link_libraries(my_application PRIVATE gnc::toolkit)
```

| Option | Standalone default | Subproject default |
|---|---|---|
| `GNC_BUILD_TESTS` | `ON` | `OFF` |
| `GNC_BUILD_EXAMPLES` | `ON` | `OFF` |

## Example Usage

```cpp
#include "gnc/control/actuator_limit.hpp"
#include "gnc/control/state_space_controller.hpp"
#include "gnc/math/linalg.hpp"

gnc::math::Matrix<1, 2> K;
K << 2.0, 0.5;

gnc::math::Vector<2> x;
x << 0.3, -0.1;

// u = -Kx; std::nullopt if K or x contains a non-finite value
if (auto u = gnc::control::control_law(K, x)) {
    // Saturate the command to actuator bounds and see which bound (if any) was hit
    if (auto limited = gnc::control::limit_actuator((*u)(0), -1.0, 1.0)) {
        double command = limited->output;
    }
}
```

## Roadmap

With the initial epics complete, likely next areas of development include:

- drag-inclusive apogee prediction (plugging into `predict_apogee`'s deceleration-model callback)
- attitude estimation and sensor fusion built on the Kalman filter cores and `gnc::frames`
- gain design for the state-space controller (e.g. LQR)
- additional examples beyond `examples/basic_usage.cpp`
- longer-term, possible extension toward orbital-mechanics-grade guidance and frames (e.g. non-constant gravity, high-precision ECI, burn/ascent guidance) — not currently in scope; see `docs/epics/epic-02-guidance-apogee-targeting.md`'s Risks & Open Questions for what that would take

This repository is a work in progress, and the API and module layout may evolve as the toolkit matures.

## Agentic Coding Practice

This project is also intended to serve as a practical workspace for developing experience with agentic coding workflows. In particular, it will be used to explore how AI-assisted development can help with:

- iterating on a real C++ library structure
- breaking down complex GNC features into manageable implementation steps
- testing and refining code changes in a small but meaningful project
- learning how to collaborate with coding agents while keeping the codebase organized and maintainable

The goal is not only to build a GNC toolkit, but also to use the project as a hands-on environment for improving software development practices through AI-assisted iteration.
