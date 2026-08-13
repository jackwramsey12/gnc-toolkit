# gnc-toolkit

`gnc-toolkit` is a reusable C++ library for guidance, navigation, and control (GNC) algorithms intended for collegiate rocketry, simulation work, and flight-software prototyping. The project is designed to provide a modular and extensible foundation for building practical GNC functionality while remaining approachable for students, researchers, and hobbyist teams.

## Purpose

This library aims to:

- provide reusable building blocks for GNC systems
- support rapid prototyping for simulations and embedded-style software development
- encourage a clean, namespace-based API for mathematical and control-oriented components
- grow into a practical toolkit for real-world aerospace and rocketry applications

## Current Status

The repository currently includes an initial CMake-based project structure with a small math utility implementation:

- `gnc::math::clamp` for bounding values to a specified range
- example usage and test scaffolding

The project is still in its early stages and is intended to expand over time.

## Intended Project Structure

The long-term organization is expected to follow a modular layout similar to:

```text
gnc-toolkit
├── gnc::math
│   └── GNC-specific mathematical utilities
├── gnc::frames
│   ├── reference frames
│   ├── coordinate transformations
│   └── rotations
├── gnc::navigation
│   ├── filters
│   ├── state estimation
│   ├── attitude estimation
│   └── sensor fusion
├── gnc::guidance
│   ├── trajectory targets
│   ├── apogee guidance
│   └── future trajectory algorithms
└── gnc::control
    ├── PID
    ├── state-space controllers
    ├── actuator limiting
    └── future LQR
```

## Building and Running

The project uses CMake.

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

## Example Usage

```cpp
#include "gnc/math/clamp.hpp"

double limited = gnc::math::clamp(1.5, -1.0, 1.0);
```

## Roadmap

Planned areas of development include:

- mathematical utilities for common GNC operations
- coordinate frames and rotation helpers
- navigation and state estimation algorithms
- guidance and trajectory generation
- control methods such as PID and state-space approaches
- additional examples and tests
- longer-term, possible extension toward orbital-mechanics-grade guidance and frames (e.g. non-constant gravity, high-precision ECI, burn/ascent guidance) — not currently in scope; see `docs/epics/epic-02-guidance-apogee-targeting.md`'s Risks & Open Questions for what that would take

This repository is a work in progress, and the API and module layout may evolve as the toolkit matures.

## Agentic Coding Practice

This project is also intended to serve as a practical workspace for developing experience with agentic coding workflows. In particular, it will be used to explore how AI-assisted development can help with:

- iterating on a real C++ library structure
- breaking down complex GNC features into manageable implementation steps
- testing and refining code changes in a small but meaningful project
- learning how to collaborate with coding agents while keeping the codebase organized and maintainable

The goal is not only to build a GNC toolkit, but also to use the project as a hands-on environment for improving software development practices through AI-assisted iteration.
