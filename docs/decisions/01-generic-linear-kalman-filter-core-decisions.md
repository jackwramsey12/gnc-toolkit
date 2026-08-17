# Decisions: Generic Linear Kalman Filter Core

Spec: docs/specs/epic-01-navigation-kalman-filter-core/01-generic-linear-kalman-filter-core.md
Started: 2026-08-17T00:00:00Z

## D-1: What dimension pair should the singular-update test (test 4) use?

**When:** 2026-08-17T00:10:00Z
**Relates to:** Testing Requirements #4 and #6, Acceptance Criteria (dimension-independence bullet)

**Question:** Testing Requirement #4 literally describes reusing test 3's
`<2,1>` setup with `H = [0, 0]`, `R = [[0.0]]`. But Testing Requirement #6
and the Acceptance Criteria both require two *different* `<StateDim,
MeasDim>` pairs across the suite, and explicitly anticipate adjusting one
test's dimensions to satisfy that (its own example: "add a `<3,1>` variant
of test 5"). Literally following #4 would leave every test in the file at
`<2,1>`.

**Options considered:**
- Add a second, `<3,1>` position/velocity/acceleration convergence
  scenario alongside test 5 (the spec's own suggested example): satisfies
  the requirement but adds a whole second non-trivial convergence
  simulation for no behavioral coverage beyond dimension variety.
- Instantiate test 4 at `KalmanFilter<1,1>` instead of `<2,1>`, keeping the
  same singular-`S` mechanism (zero `H`, zero `R`) scaled to 1 dimension:
  satisfies the requirement with a small, contained change to an already
  degenerate/edge-case test, since the requirement's own text calls a
  "smaller/degenerate shape for the singular-update test" an acceptable
  choice (Acceptance Criteria bullet).

**Chosen:** `KalmanFilter<1,1>` for test 4.
**Reason:** The Acceptance Criteria bullet explicitly names "a
smaller/degenerate shape for the singular-update test" as the intended
example pairing with `<2,1>` for the convergence test — this is the
lower-effort path already sanctioned by the spec's own wording, and avoids
introducing an unrequired second convergence scenario.
**Files affected:** tests/test_kalman_filter.cpp

## Build complete

Header, test file, and `CMakeLists.txt` registration were otherwise taken
verbatim from the spec's Technical Approach (signature, predict/update
pseudocode, CMake block). Test 5's per-step measurement-noise offsets are a
small hand-picked deterministic sequence (10 values, cycled) — the spec
requires such a sequence exist and be reproducible but doesn't specify its
values, so this is routine tactical fill-in, not logged as a separate
decision. `cmake --build build` and `ctest` both passed on the first
attempt with no rework needed.
