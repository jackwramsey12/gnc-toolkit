# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

gnc-toolkit is a C++17 library for guidance, navigation, and control (GNC) math utilities, built with CMake. It is currently a minimal skeleton (a single `clamp` function) — expect the API surface to grow under `include/gnc/`.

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

`gnc::math`'s fixed-size vector/matrix types (`Vector<N>`, `Matrix<Rows, Cols>`)
are planned to be built on Eigen (see `docs/epics/epic-04-math-fixed-size-vector-matrix.md`),
vendored via CMake `FetchContent` — the toolkit's first external dependency.
Once that lands, the first `cmake -S . -B build` invocation will download
Eigen; this is expected and not a sign of a broken build.

## Architecture

- `include/gnc/` — public headers, organized by subsystem (currently just `math/`). Consumers include headers as `gnc/math/<name>.hpp`.
- `src/` — implementation files, one per header, compiled into the static library target `gnc`.
- `examples/` — standalone executables demonstrating library usage; each is added as its own CMake executable target linked against `gnc`.
- `tests/` — one test executable per unit under test, using plain `assert()` (no test framework dependency). Each test file is registered as both a CMake executable target and a CTest test (`add_test`) in `CMakeLists.txt`.

When adding a new unit (e.g. a new math function):
1. Add the header under `include/gnc/<subsystem>/`.
2. Add the implementation under `src/`, and register it in the `add_library(gnc ...)` sources list in `CMakeLists.txt`.
3. Add a corresponding `tests/test_<name>.cpp` using `assert()`, then register it as both an executable and a CTest `add_test` entry in `CMakeLists.txt`, mirroring the existing `test_clamp` pattern.

**Exception — compile-time-dimensioned templates:** types templated on a
compile-time dimension (e.g. `gnc::math::Vector<N>`, `Matrix<Rows, Cols>`)
have no fixed set of symbols a `.cpp` file could define, so they are
header-only under `include/gnc/<subsystem>/` and skip step 2 entirely — there
is no corresponding `src/*.cpp` file or `add_library` registration. They
still get a `tests/test_<name>.cpp`, a CMake test executable, and an
`add_test` entry per step 3.

All code lives in the `gnc::<subsystem>` namespace (e.g. `gnc::math`).
