# Decisions: Eigen Integration & Fixed-Size Type Aliases

Spec: docs/specs/epic-04-math-fixed-size-vector-matrix/01-eigen-integration-and-fixed-size-type-aliases.md
Started: 2026-08-13T18:16:27Z

## AMEND-1: `EIGEN_BUILD_TESTING` is not a real Eigen CMake variable — use `BUILD_TESTING`

**When:** 2026-08-13T18:30:00Z
**Type:** SPEC AMENDMENT
**Spec section amended:** Technical Approach → `CMakeLists.txt` edits, step 1

**Question:** The spec's CMake snippet sets `EIGEN_BUILD_TESTING OFF CACHE BOOL "" FORCE`
before `FetchContent_MakeAvailable(eigen)`, intending to suppress Eigen's own internal
test suite from being registered with CTest. Running the build confirmed this does
nothing: Eigen 3.4.0's `CMakeLists.txt` never references `EIGEN_BUILD_TESTING` at all
(verified via `grep -n "EIGEN_BUILD_TESTING" _deps/eigen-src/CMakeLists.txt`, empty
match). It gates its ~900-test suite behind the standard CMake `option(BUILD_TESTING
"Enable creation of Eigen tests." ON)` (line 485). With the spec's snippet as written,
`ctest` in the toolkit's own build pulled in all of Eigen's internal tests alongside
`clamp_test`/`linalg_test`, most of which don't build standalone in this configuration
(`Could not find executable <name>`), which is not a clean `ctest` run.
**Resolution:** Set `BUILD_TESTING OFF CACHE BOOL "" FORCE` instead of
`EIGEN_BUILD_TESTING OFF`. This is a one-variable-name correction to a typo/nonexistent
flag in the spec's given snippet — same intent (suppress Eigen's own tests), same
FORCE-cache mechanism the spec already uses for `EIGEN_BUILD_DOC`/`EIGEN_BUILD_PKGCONFIG`.
Does not affect `BUILD_TESTING`'s use elsewhere: the toolkit's own tests are registered
via `enable_testing()` + `add_test()` directly, not gated by `BUILD_TESTING` (that
variable is only meaningful to projects that `include(CTest)`, which this repo does not).
Decided by inference (obviously-compatible reading — the flag name was clearly meant to
disable Eigen's test build, not to change the toolkit's own test registration) and applied
before writing further code against it.
**Files affected:** CMakeLists.txt
