# Safe Inverse

Status: Approved

## Problem

Eigen's `Matrix::inverse()` is deliberately unchecked — on a singular or
numerically ill-conditioned input it silently returns garbage, `Inf`, or
`NaN` rather than signaling failure. `gnc-toolkit`'s error-handling
convention (epic-04's EDD-6) requires a checkable failure signal instead,
and epic-01's Kalman filter `update()` step specifically depends on being
able to detect a non-invertible innovation covariance rather than
propagating garbage into the state estimate. This is spec 2 of
[epic-04](../../epics/epic-04-math-fixed-size-vector-matrix.md), which
depends on spec 1
([01-eigen-integration-and-fixed-size-type-aliases.md](01-eigen-integration-and-fixed-size-type-aliases.md),
Status: Approved) for the `gnc::math::Matrix<Rows, Cols>` alias this spec
builds on. This spec adds `gnc::math::safe_inverse()`: a free function that
checks invertibility before computing, returning `std::nullopt` on failure
instead of calling Eigen's raw `.inverse()` unchecked.

## Design Decisions

### DD-1: Follow epic-04's EDD-1 through EDD-6 as given, not re-decided here
**Choice:** This spec implements, without modification: EDD-2 (`double`
scalar, fixed compile-time dimensions), EDD-3 (header-only, no `src/*.cpp`,
no `add_library` registration — compile-time-dimensioned templates per
CLAUDE.md's exception), EDD-5 (`safe_inverse()` alone is restricted to
`Matrix<N, N>`, square shapes only, enforced at compile time), and EDD-6
(`safe_inverse(const Matrix<N, N>&)` is a free function returning
`std::optional<Matrix<N, N>>`, never asserts, throws, or silently returns
garbage; invertibility is checked via `Eigen::FullPivLU::isInvertible()`
before computing).
**Why:** These are epic-level shared decisions every spec under epic-04
must follow identically, per epic-04's own "Important Rules" — re-deciding
any of them locally would risk drift from what epic-01's EDD-3, epic-02's
EDD-3, epic-03's EDD-2, and epic-05's EDD-5 were promised.
**Alternatives rejected:** N/A — these are inherited, not open questions
for this spec.

### DD-2: `safe_inverse()` lives in its own header, `include/gnc/math/safe_inverse.hpp`
**Choice:** `safe_inverse()` is declared in a new header,
`include/gnc/math/safe_inverse.hpp`, which includes
`gnc/math/linalg.hpp` for the `Matrix<Rows, Cols>` alias — it is not added
into `linalg.hpp` itself.
**Why:** `linalg.hpp` (spec 1, DD-2) is deliberately kept to two one-line
`using` aliases with no independent logic. `safe_inverse()` has real
behavior (an invertibility check, a doc comment explaining the failure
policy) that doesn't fit that "alias-only" framing — giving it its own
file keeps `linalg.hpp` a pure alias header and makes `safe_inverse()`
independently discoverable, matching `clamp.hpp`'s one-header-per-unit
precedent.
**Alternatives rejected:** Adding `safe_inverse()` into `linalg.hpp` —
rejected; would mix zero-logic aliases with a function that has an actual
failure policy worth documenting on its own.

### DD-3: Use `Eigen::FullPivLU`'s default threshold for the invertibility check
**Choice:** `safe_inverse()` constructs an `Eigen::FullPivLU<Matrix<N, N>>`
over the input and calls its `isInvertible()` with Eigen's own default
threshold (`FullPivLU::threshold()`, which scales with matrix size and
machine epsilon relative to the largest pivot) — no call to
`setThreshold()` with a toolkit-chosen value.
**Why:** EDD-6 requires the check to run "against a documented numerical
threshold" but leaves the concrete choice to this spec (see epic-04's
"Risks & Open Questions"). Eigen's default threshold is itself a
documented, well-tested formula (`size * NumTraits<Scalar>::epsilon()`,
applied relative to the largest pivot in the LU decomposition) rather than
an arbitrary constant — reusing it avoids inventing and separately
justifying a toolkit-specific magic number, and matches EDD-1's overall
rationale of relying on Eigen's own tested behavior wherever it already
solves the problem.
**Alternatives rejected:** An explicit custom threshold via
`setThreshold()` — rejected; would require picking and defending a
specific numerical value with no toolkit-specific reason yet to deviate
from Eigen's own default.

### DD-4: Square-only restriction is enforced by the function signature itself, not a `static_assert`
**Choice:** `safe_inverse()`'s signature is
`template <int N> std::optional<Matrix<N, N>> safe_inverse(const Matrix<N, N>& m)`
— a single template parameter `N` used for both the row and column
dimension of the parameter type. Passing a `Matrix<Rows, Cols>` with
`Rows != Cols` fails template argument deduction (there is no single `N`
that satisfies both), so the square restriction is a natural consequence
of the signature, not a separately written `static_assert`.
**Why:** EDD-5 notes Eigen's own `.inverse()` already only compiles for a
square compile-time shape, and that `safe_inverse()` should inherit that
restriction "directly rather than re-implementing it." Writing the
signature with one shared `N` achieves that with zero extra code — the
same effect a `static_assert(Rows == Cols)` would have, without adding a
check that can drift out of sync with the signature it's guarding.
**Alternatives rejected:** `template <int Rows, int Cols> ... safe_inverse(const Matrix<Rows, Cols>& m)`
with an internal `static_assert(Rows == Cols, ...)` — rejected as
redundant; the single-`N` signature makes the non-square case a compile
error for free.

## Technical Approach

### Files to create

- `include/gnc/math/safe_inverse.hpp` — header-only (per DD-1/EDD-3). No
  corresponding `src/*.cpp` file and no `add_library` registration.
- `tests/test_safe_inverse.cpp` — new test executable.

### `include/gnc/math/safe_inverse.hpp`

```cpp
#pragma once

#include <optional>

#include "gnc/math/linalg.hpp"

namespace gnc::math {

// Returns the inverse of `m`, or std::nullopt if `m` is singular or
// numerically ill-conditioned (per Eigen::FullPivLU's default
// invertibility threshold). Never asserts, throws, or returns an
// unchecked result the way Eigen's own Matrix::inverse() does.
template <int N>
std::optional<Matrix<N, N>> safe_inverse(const Matrix<N, N>& m)
{
    Eigen::FullPivLU<Matrix<N, N>> lu(m);

    if (!lu.isInvertible()) {
        return std::nullopt;
    }

    return lu.inverse();
}

}
```

No other code is added. `Eigen::FullPivLU` is available transitively via
`linalg.hpp`'s `#include <Eigen/Dense>`.

### `CMakeLists.txt` edits

Add the new test executable and `add_test` entry, mirroring the
`test_linalg` block spec 1 adds:

```cmake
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
```

`safe_inverse.hpp` is header-only (per DD-1/EDD-3), so it is **not** added
to `add_library(gnc ...)`'s sources list, and no additional
`target_link_libraries` change is needed beyond what spec 1 already adds
(the `gnc` target already links `Eigen3::Eigen` `PUBLIC`, so
`test_safe_inverse` inherits Eigen's include directories transitively
through `gnc`).

### Connection to existing code

`safe_inverse.hpp` includes `gnc/math/linalg.hpp` (spec 1) for the
`Matrix<Rows, Cols>` alias. Nothing in this spec modifies `linalg.hpp`,
`clamp.hpp`/`clamp.cpp`, or `examples/basic_usage.cpp`.

## Constraints

- Must live in the `gnc::math` namespace per `CLAUDE.md`.
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-04](../../epics/epic-04-math-fixed-size-vector-matrix.md). In
  particular: no changes to `linalg.hpp`'s `Vector<N>`/`Matrix<Rows, Cols>`
  aliases, no rotation/frame types, no `float` scalar support, no Eigen
  decomposition features beyond `FullPivLU` as used internally by this
  spec.
- `safe_inverse()` must never call `assert()`, throw, or return a value
  computed from an unchecked `.inverse()` call on a matrix that failed the
  `isInvertible()` check — `std::nullopt` is the only failure signal, per
  EDD-6.
- All floating-point test assertions comparing computed results against
  hand-computed expected values use a `1e-9` absolute tolerance helper
  (mirroring spec 1's DD-4), not exact `==`.

## Acceptance Criteria

- `cmake -S . -B build && cmake --build build` succeeds with `test_safe_inverse`
  built alongside the existing targets.
- `safe_inverse(Matrix<2, 2>{{2.0, 0.0}, {0.0, 4.0}})` returns a value
  matching the hand-computed inverse `{{0.5, 0.0}, {0.0, 0.25}}` within
  `1e-9` per element.
- `safe_inverse(Matrix<3, 3>{{1.0, 2.0, 3.0}, {4.0, 5.0, 6.0}, {7.0, 8.0, 9.0}})`
  (a classically singular matrix: row 3 = 2 × row 2 − row 1) returns
  `std::nullopt`.
- `safe_inverse()` on a well-conditioned diagonal `Matrix<6, 6>` returns a
  value matching the hand-computed diagonal inverse within `1e-9` per
  element.
- `safe_inverse()` on a `Matrix<6, 6>` with two identical rows (exactly
  singular) returns `std::nullopt`.
- `safe_inverse()` on a near-singular (numerically ill-conditioned but
  mathematically nonzero-determinant) `Matrix<2, 2>` returns
  `std::nullopt`, confirming the check catches ill-conditioning and not
  only exact singularity.
- Calling `safe_inverse()` with a non-square `Matrix<Rows, Cols>`
  (`Rows != Cols`) fails to compile, verified by DD-4's signature design
  rather than a runtime test.

## Testing Requirements

All in `tests/test_safe_inverse.cpp`, using `assert()` plus a local
`nearly_equal(double, double, double tol = 1e-9)` helper (mirroring spec
1's DD-4; each test file defines its own copy, matching the existing
no-shared-test-utilities convention).

1. **2×2 invertible — diagonal:** `safe_inverse(Matrix<2, 2>{{2.0, 0.0}, {0.0, 4.0}})`;
   assert the result has a value and matches `{{0.5, 0.0}, {0.0, 0.25}}`
   element-wise via `nearly_equal`.
2. **2×2 exactly singular:** `safe_inverse(Matrix<2, 2>{{1.0, 2.0}, {2.0, 4.0}})`
   (row 2 = 2 × row 1); assert the result is `std::nullopt`.
3. **2×2 near-singular (ill-conditioned):** `safe_inverse(Matrix<2, 2>{{1.0, 0.0}, {0.0, 1e-20}})`
   — mathematically invertible (determinant `1e-20`) but far below
   `FullPivLU`'s default threshold relative to the largest pivot; assert
   the result is `std::nullopt`.
4. **3×3 invertible — diagonal:** `safe_inverse(Matrix<3, 3>{{2.0,0,0},{0,4.0,0},{0,0,5.0}})`;
   assert the result matches the hand-computed diagonal inverse
   `{{0.5,0,0},{0,0.25,0},{0,0,0.2}}` element-wise.
5. **3×3 exactly singular:** `safe_inverse(Matrix<3, 3>{{1.0,2.0,3.0},{4.0,5.0,6.0},{7.0,8.0,9.0}})`;
   assert the result is `std::nullopt`.
6. **6×6 invertible — diagonal:** `safe_inverse()` on
   `Matrix<6, 6>::Identity() * diag(1,2,3,4,5,6)`-equivalent (constructed
   with distinct nonzero diagonal entries `1.0` through `6.0`, zero
   elsewhere); assert the result matches the hand-computed diagonal
   inverse (`1.0, 0.5, 1.0/3.0, 0.25, 0.2, 1.0/6.0` on the diagonal)
   element-wise via `nearly_equal`.
7. **6×6 exactly singular:** start from the invertible `Matrix<6, 6>` in
   test 6, overwrite one row with a copy of another row (e.g. row 5 = row
   0), making it exactly singular; assert the result is `std::nullopt`.
8. **Returned value is usable:** for the test 1 result, assert
   `result.has_value()` before dereferencing, and assert
   `(*result)(0, 0)` and `(*result)(1, 1)` individually via `nearly_equal`
   — confirms the `std::optional` is used correctly, not just constructed.

## Out of Scope

- Any change to `gnc::math::Vector<N>` or `gnc::math::Matrix<Rows, Cols>`
  themselves — those are spec 1, already landed.
- Rotation representations (quaternion, DCM, Euler angles) and
  frame-transformation math — belongs to `gnc::frames` (epic-05).
- `float` or other scalar-type support — `double` only, per EDD-2.
- A configurable/custom singularity threshold parameter on
  `safe_inverse()` — per DD-3, this spec uses Eigen's default threshold
  only; a caller-supplied threshold is not part of this spec's signature.
- Eigen decomposition features beyond `FullPivLU` (eigenvalues/eigenvectors,
  SVD, QR/Cholesky) — no named consumer in this epic's scope.
- Performance work (SIMD tuning, profiling `FullPivLU` against cheaper
  decompositions for specific matrix sizes) — no consumer spec exists yet
  to profile against.
