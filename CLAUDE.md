# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

gnc-toolkit is a C++17 library for guidance, navigation, and control (GNC) math utilities, built with CMake. It spans five subsystems — `gnc::math`, `gnc::frames`, `gnc::navigation`, `gnc::guidance`, and `gnc::control` — each delivered by an epic under `docs/epics/`. All specs in epics 01–05 are implemented; see `docs/epics/README.md` for the index.

## Build, test, and run

```sh
# Configure and build
cmake -S . -B build
cmake --build build

# Run the full test suite via CTest
cd build && ctest

# Run a single test target directly
./build/test_clamp

# Run the example executable
./build/gnc_example
```

There is no separate lint/format step configured in this repo.

`gnc::math`'s fixed-size vector/matrix types (`Vector<N>`, `Matrix<Rows, Cols>`,
in `include/gnc/math/linalg.hpp`) are aliases over Eigen 3.4.0 (see
`docs/epics/epic-04-math-fixed-size-vector-matrix.md`) — the toolkit's only
external dependency. `cmake/GncEigen.cmake` uses an installed Eigen 3.4+ (3.x)
if found and otherwise downloads the 3.4.0 headers via `FetchContent`; a
download on the first `cmake -S . -B build` is expected and not a sign of a
broken build.

The toolkit is also consumed as a subproject (`add_subdirectory()` or
`FetchContent`) through the `gnc::toolkit` alias. Do not set global CMake cache
variables such as `BUILD_TESTING`, and attach usage requirements to the `gnc`
target. `GNC_BUILD_TESTS` and `GNC_BUILD_EXAMPLES` default to ON only when this
is the top-level project.

## Architecture

- `include/gnc/` — public headers, organized by subsystem (`math/`, `frames/`, `navigation/`, `guidance/`, `control/`). Consumers include headers as `gnc/math/<name>.hpp`.
- `src/` — implementation files, one per header, compiled into the static library target `gnc`.
- `examples/` — standalone executables demonstrating library usage; each is added as its own CMake executable target in `examples/CMakeLists.txt`, linked against `gnc::toolkit`.
- `tests/` — one test executable per unit under test, using plain `assert()` (no test framework dependency). Each test file is registered as both a CMake executable target and a CTest test by a `gnc_add_test(<name>)` call in `tests/CMakeLists.txt`.

When adding a new unit (e.g. a new math function):
1. Add the header under `include/gnc/<subsystem>/`.
2. Add the implementation under `src/`, and register it in the `add_library(gnc ...)` sources list in `CMakeLists.txt`.
3. Add a corresponding `tests/test_<name>.cpp` using `assert()`, then add `gnc_add_test(<name>)` to `tests/CMakeLists.txt`, which creates the `test_<name>` executable and the `<name>_test` CTest entry.

**Exception — compile-time-dimensioned templates:** types templated on a
compile-time dimension (e.g. `gnc::math::Vector<N>`, `Matrix<Rows, Cols>`)
have no fixed set of symbols a `.cpp` file could define, so they are
header-only under `include/gnc/<subsystem>/` and skip step 2 entirely — there
is no corresponding `src/*.cpp` file or `add_library` registration. They
still get a `tests/test_<name>.cpp` and a `gnc_add_test(<name>)` entry per
step 3.

All code lives in the `gnc::<subsystem>` namespace (e.g. `gnc::math`).

## Documentation conventions

- `docs/epics/epic-NN-<name>.md` — one file per epic.
- `docs/specs/epic-NN-<name>/NN-<name>.md` — one file per spec, in a directory scoped to its epic, numbered within that epic (no epic prefix needed on the filename itself since the directory already scopes it).
- `docs/decisions/epic-NN-spec-NN-<name>-decisions.md` — one per spec.
- `docs/reviews/epic-NN-spec-NN-<name>-review.md` — one per spec review.

`docs/decisions/` and `docs/reviews/` are both flat across all epics (unlike `docs/specs/`, which is subdivided into per-epic directories), so filenames in these two **must** be prefixed with both the epic and spec number (`epic-NN-spec-NN-...`) to avoid collisions — e.g. `epic-05-spec-07-ecef-eci-transform-review.md`. Do not drop the epic prefix even for a spec's first decisions log or review.
