# Eigen Integration & Fixed-Size Type Aliases

Status: Approved

## Problem

`gnc-toolkit` currently has no linear-algebra primitives — only a scalar
`gnc::math::clamp`. Every other epic (`epic-01` navigation, `epic-02`
guidance, `epic-03` control's state-space spec, `epic-05` frames) names
`gnc::math::Vector<N>` and `gnc::math::Matrix<Rows, Cols>` as a dependency
and is blocked until those types exist. This is spec 1 of
[epic-04](../../epics/epic-04-math-fixed-size-vector-matrix.md), which
decided (EDD-1) to build these as aliases over Eigen's fixed-size types
rather than hand-rolling a vector/matrix implementation. This spec vendors
Eigen into the build and defines those aliases, with tests exercising every
operation the other epics depend on: construction, `add`, `subtract`,
`scale`, `dot`, `magnitude`/`normalize` on `Vector<N>`, and matrix-matrix
multiply, matrix-vector multiply, and `transpose` on `Matrix<Rows, Cols>`.
`safe_inverse()` is out of scope here — it is epic-04 spec 2, which depends
on this spec.

## Design Decisions

### DD-1: Follow epic-04's EDD-1 through EDD-5 as given, not re-decided here
**Choice:** This spec implements, without modification: EDD-1 (Eigen instead
of a hand-rolled type), EDD-2 (`double` scalar, fixed compile-time
dimensions — never Eigen's dynamically-sized types), EDD-3 (`Vector<N>` /
`Matrix<Rows, Cols>` are plain `using` aliases directly over
`Eigen::Matrix<double, N, 1>` / `Eigen::Matrix<double, Rows, Cols>`, not
wrapper classes — header-only, no `src/*.cpp`, no `add_library`
registration), EDD-4 (one generic `Vector<N>` alias, reused for both 3D and
N-dimensional use — no separate 3D-specific type), and EDD-5 (`Matrix<Rows,
Cols>` supports rectangular shapes for every operation in this spec's
scope; the square-only restriction belongs to `safe_inverse()` in spec 2,
not here).
**Why:** These are epic-level shared decisions that every spec under
epic-04 must follow identically so the aliases other epics reference don't
drift spec-to-spec. Re-deciding any of them locally would risk a mismatch
with spec 2 or with what epic-01/02/03/05 were promised.
**Alternatives rejected:** N/A — these are inherited, not open questions for
this spec.

### DD-2: Both aliases live in a single header, `include/gnc/math/linalg.hpp`
**Choice:** `Vector<N>` and `Matrix<Rows, Cols>` are both declared in one
file, `include/gnc/math/linalg.hpp`, rather than split across
`vector.hpp`/`matrix.hpp`.
**Why:** The two aliases are tightly coupled — matrix-vector multiply
(explicitly in this spec's scope) requires both to be visible together, and
since both are one-line `using` aliases with no independent logic, a split
would only add an `#include` between two near-empty headers for no
separation-of-concerns benefit. This is a deliberate, narrow exception to
CLAUDE.md's "one header per unit" framing, justified by EDD-3's alias-only
design (there's no per-type logic to separate).
**Alternatives rejected:** Separate `vector.hpp` and `matrix.hpp` — rejected
as unnecessary indirection for two one-line aliases with no independent
behavior.

### DD-3: Eigen is vendored at tag `3.4.0` from its GitLab mirror
**Choice:** `FetchContent_Declare` pins `GIT_REPOSITORY
https://gitlab.com/libeigen/eigen.git` at `GIT_TAG 3.4.0`.
**Why:** 3.4.0 is Eigen's current long-lived stable release — well past its
own post-release bug-fix churn, and the version most consuming projects
pin. GitLab is Eigen's canonical upstream repository (the project migrated
off Bitbucket). Pinning an exact tag (not a branch) keeps the build
reproducible, matching this epic's "first `cmake -S . -B build` invocation
downloads Eigen; this is expected" note in `CLAUDE.md`.
**Alternatives rejected:** Tracking a branch (e.g. `master`) — rejected,
non-reproducible across machines/time. A newer point release — rejected for
now; no toolkit requirement needs anything past 3.4.0's feature set.

### DD-4: Test assertions on floating-point results use a `1e-9` absolute tolerance helper
**Choice:** `tests/test_linalg.cpp` defines a small local helper (e.g.
`nearly_equal(double a, double b, double tol = 1e-9)`) used for every
assertion that compares an Eigen-computed result (dot products, norms,
multiply/transpose results) against a hand-computed expected value, instead
of `==` on `double`.
**Why:** `clamp`'s existing test uses exact `==` because its expected values
pass through unmodified from input to output with no arithmetic. Every
assertion in this spec's tests is the result of floating-point arithmetic
(sums, products, square roots for norms), where exact equality is not a
safe assumption even for hand-picked "nice" inputs. `1e-9` is tight enough
to catch a real correctness bug while comfortably clearing
double-precision rounding noise on the small (≤3×3) inputs this spec's
tests use.
**Alternatives rejected:** Exact `==` — rejected, not safe for
floating-point arithmetic results. A looser tolerance (e.g. `1e-6`) —
rejected as unnecessarily loose for double-precision arithmetic on inputs
this small.

## Technical Approach

### Files to create

- `include/gnc/math/linalg.hpp` — header-only, per DD-2 and EDD-3. No
  corresponding `src/*.cpp` file (per CLAUDE.md's compile-time-dimensioned
  template exception, and EDD-3).
- `tests/test_linalg.cpp` — new test executable.

### `include/gnc/math/linalg.hpp`

```cpp
#pragma once

#include <Eigen/Dense>

namespace gnc::math {

template <int N>
using Vector = Eigen::Matrix<double, N, 1>;

template <int Rows, int Cols>
using Matrix = Eigen::Matrix<double, Rows, Cols>;

}
```

No other code is added. Per EDD-3, every operation this spec covers (`+`,
`-`, `*` for scale and both multiply forms, `.dot()`, `.norm()`,
`.normalize()`/`.normalized()`, `.transpose()`) is used directly through
these aliases via Eigen's own operators/methods — there is no forwarding
function to write or test as toolkit code; the tests exercise Eigen's
behavior *through* the alias to confirm the alias resolves to a usable
type with the expected semantics.

### `CMakeLists.txt` edits

1. Add, before `add_library(gnc ...)`:

```cmake
include(FetchContent)

set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG 3.4.0
)

FetchContent_MakeAvailable(eigen)
```

2. Link the `gnc` target against Eigen's exported target, `PUBLIC` so
   consumers (`gnc_example`, test executables) inherit Eigen's include
   directories transitively:

```cmake
target_link_libraries(
    gnc
    PUBLIC
        Eigen3::Eigen
)
```

   `gnc` currently has no `target_link_libraries` call — add this block
   after the existing `add_library(gnc ...)` / `target_include_directories`
   block.

3. Add the new test executable and `add_test` entry, mirroring the existing
   `test_clamp` block:

```cmake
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
```

`linalg.hpp` is header-only (EDD-3), so it is **not** added to
`add_library(gnc ...)`'s sources list — only the `Eigen3::Eigen` link and
the new test target are new `CMakeLists.txt` entries.

### Connection to existing code

Nothing in this spec modifies `clamp.hpp`/`clamp.cpp` or
`examples/basic_usage.cpp`. `linalg.hpp` is a new, independent header;
other epics will `#include "gnc/math/linalg.hpp"` once this spec lands.

## Constraints

- Must live in the `gnc::math` namespace per `CLAUDE.md`.
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-04](../../epics/epic-04-math-fixed-size-vector-matrix.md). In
  particular: no `safe_inverse()` or any inverse-related code (spec 2), no
  rotation/frame types, no `float` scalar support, no Eigen features beyond
  the named operations (eigenvalues, SVD, QR/Cholesky, sparse, dynamic-size
  matrices).
- All floating-point test assertions use the `1e-9` absolute tolerance
  helper from DD-4, not exact `==`, except where a value is an exact
  integer-valued literal round-trip (e.g. confirming a constructed vector's
  element equals the exact literal passed in).

## Acceptance Criteria

- `cmake -S . -B build && cmake --build build` succeeds with no manual
  Eigen install step, downloading Eigen via `FetchContent` on first
  configure.
- `gnc::math::Vector<3> v(1.0, 2.0, 3.0)` yields `v(0) == 1.0`,
  `v(1) == 2.0`, `v(2) == 3.0`.
- `gnc::math::Vector<3>(1.0, 2.0, 3.0) + gnc::math::Vector<3>(4.0, 5.0, 6.0)`
  equals `gnc::math::Vector<3>(5.0, 7.0, 9.0)` within `1e-9` per element.
- `gnc::math::Vector<3>(4.0, 5.0, 6.0) - gnc::math::Vector<3>(1.0, 2.0, 3.0)`
  equals `gnc::math::Vector<3>(3.0, 3.0, 3.0)` within `1e-9` per element.
- `gnc::math::Vector<3>(1.0, 2.0, 3.0) * 2.0` equals
  `gnc::math::Vector<3>(2.0, 4.0, 6.0)` within `1e-9` per element.
- `gnc::math::Vector<3>(1.0, 0.0, 0.0).dot(gnc::math::Vector<3>(0.0, 1.0, 0.0))`
  equals `0.0` within `1e-9`.
- `gnc::math::Vector<3>(3.0, 4.0, 0.0).norm()` equals `5.0` within `1e-9`.
- `gnc::math::Vector<3>(3.0, 4.0, 0.0).normalized().norm()` equals `1.0`
  within `1e-9`.
- A `gnc::math::Matrix<2, 3>` multiplied by a `gnc::math::Vector<3>`
  matches a hand-computed `gnc::math::Vector<2>` within `1e-9` per element.
- A `gnc::math::Matrix<2, 3>` multiplied by a `gnc::math::Matrix<3, 2>`
  matches a hand-computed `gnc::math::Matrix<2, 2>` within `1e-9` per
  element, exercising EDD-5's rectangular-shape support.
- `gnc::math::Matrix<2, 3>(...).transpose()` matches the hand-computed
  `gnc::math::Matrix<3, 2>` within `1e-9` per element.

## Testing Requirements

All in `tests/test_linalg.cpp`, using `assert()` plus a local
`nearly_equal(double, double, double tol = 1e-9)` helper (DD-4). No test
framework dependency, matching `test_clamp.cpp`'s convention.

1. **Vector construction & element access:** `Vector<3> v(1.0, 2.0, 3.0)`;
   assert `v(0) == 1.0`, `v(1) == 2.0`, `v(2) == 3.0`.
2. **Vector add:** `Vector<3>(1.0, 2.0, 3.0) + Vector<3>(4.0, 5.0, 6.0)`;
   assert result equals `Vector<3>(5.0, 7.0, 9.0)` element-wise via
   `nearly_equal`.
3. **Vector subtract:** `Vector<3>(4.0, 5.0, 6.0) - Vector<3>(1.0, 2.0,
   3.0)`; assert result equals `Vector<3>(3.0, 3.0, 3.0)` element-wise.
4. **Vector scale:** both `Vector<3>(1.0, 2.0, 3.0) * 2.0` and
   `2.0 * Vector<3>(1.0, 2.0, 3.0)`; assert both equal `Vector<3>(2.0, 4.0,
   6.0)` element-wise.
5. **Vector dot — orthogonal case:** `Vector<3>(1.0, 0.0, 0.0).dot(Vector<3>(0.0,
   1.0, 0.0))`; assert `nearly_equal(result, 0.0)`.
6. **Vector dot — general case:** `Vector<3>(1.0, 2.0, 3.0).dot(Vector<3>(4.0,
   5.0, 6.0))`; assert `nearly_equal(result, 32.0)`.
7. **Vector magnitude:** `Vector<3>(3.0, 4.0, 0.0).norm()`; assert
   `nearly_equal(result, 5.0)`.
8. **Vector normalize (non-mutating):** `Vector<3>(3.0, 4.0,
   0.0).normalized()`; assert `nearly_equal(result.norm(), 1.0)` and the
   original vector is unchanged (`nearly_equal(original.norm(), 5.0)`).
9. **Vector normalize (mutating):** copy a `Vector<3>(3.0, 4.0, 0.0)`, call
   `.normalize()` in place; assert `nearly_equal(v.norm(), 1.0)`.
10. **Matrix construction & element access:** build a `Matrix<2, 3>` with
    known values row-by-row; assert each `M(row, col)` matches the literal
    used to construct it.
11. **Matrix-vector multiply:** a known `Matrix<2, 3>` times a known
    `Vector<3>`; assert the resulting `Vector<2>` matches a hand-computed
    expected value element-wise.
12. **Matrix-matrix multiply (rectangular):** a known `Matrix<2, 3>` times a
    known `Matrix<3, 2>`; assert the resulting `Matrix<2, 2>` matches a
    hand-computed expected value element-wise.
13. **Matrix transpose:** transpose the same `Matrix<2, 3>` from test 10;
    assert the resulting `Matrix<3, 2>` matches the hand-computed transpose
    element-wise.
14. **Matrix add/subtract/scale:** two known `Matrix<2, 2>` values; assert
    `+`, `-`, and `* scalar` each match hand-computed results element-wise
    (mirrors the `Vector` cases above, confirming the same operations work
    identically for `Matrix`).

## Out of Scope

- `safe_inverse()` and anything inverse-related — epic-04 spec 2, which
  depends on this spec.
- Square-only restrictions on `Matrix<Rows, Cols>` — per EDD-5, only
  `safe_inverse()` (spec 2) is square-restricted; this spec's `Matrix`
  supports rectangular shapes throughout.
- Rotation representations (quaternion, DCM, Euler angles) and
  frame-transformation math — belongs to `gnc::frames` (epic-05).
- `float` or other scalar-type support — `double` only, per EDD-2.
- Eigen features with no named consumer in this epic's scope
  (eigenvalues/eigenvectors, SVD, QR/Cholesky decomposition, sparse
  matrices, dynamically-sized matrices).
- Performance work (SIMD tuning, cache-blocking, expression-template
  profiling) — no consumer spec exists yet to profile against.
