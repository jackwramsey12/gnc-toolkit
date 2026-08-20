# DCM (rotation matrix, attitude representation)

Status: Approved

**Amendment (2026-08-18):** Reopened during epic-05 spec 5 (Body↔NED
attitude transform) planning to add `DCM::inverse()` (DD-6), needed by
`BodyNedAttitude::to_body()` for the NED→Body reverse rotation. Previously
`Status: Approved` with DD-1 through DD-5 unchanged; DD-6 and the
corresponding signature/implementation/acceptance-criteria/test additions
below are new. Re-approve before implementing.

## Problem

`gnc::frames` needs a direction-cosine-matrix (DCM) attitude representation
alongside `Quaternion` (spec 1) before any of this epic's later specs
(Quaternion↔DCM conversion, Euler conversion, Body↔NED, NED↔ECEF, ECEF↔ECI)
can be built — EDD-2 names DCM as the canonical representation this epic
uses to compose chained frame-to-frame transforms via matrix
multiplication. This is spec 2 of
[epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md),
which depends only on epic-04's `gnc::math::Vector<3>`/`Matrix<3,3>`
(already landed), not on spec 1. It delivers `gnc::frames::DCM`:
construction (identity, axis-angle), compose, rotate a `Vector<3>`, and an
orthonormality check — exactly the operations epic-05's scope boundary
lists for this spec, no more.

Drift check: scope aligns with parent epic. No drift detected.

## Design Decisions

### DD-1: `from_matrix()` is a validated factory returning `std::optional<DCM>`; `is_orthonormal()` is a separate public query

**Choice:** `static std::optional<DCM> from_matrix(const gnc::math::Matrix<3,
3>& m)` checks `m` against `is_orthonormal(1e-9)` (DD-5's algorithm) before
constructing, returning `std::nullopt` if the check fails. `identity()` and
`from_axis_angle()` are exempt from this check at construction time — both
are orthonormal by construction — but `bool is_orthonormal(double tol =
1e-9) const` remains a separate public method any `DCM` (however
constructed) can be queried with, per the epic's explicit "orthonormality
check" scope item.

**Why:** Resolves the open question epic-05's Risks & Open Questions left
to this spec ("Whether DCM wraps `Matrix<3,3>` directly or is a distinct
type enforcing its own orthonormality invariant"), per the user's explicit
choice during spec planning. This makes a non-orthonormal `DCM` built from
an arbitrary matrix unrepresentable: unlike `Quaternion`'s raw constructor
(spec 1 DD-1, "stores as-is, does NOT normalize"), there is no way to
obtain a `DCM` wrapping a matrix that failed the check. This directly
follows EDD-5, which names "DCM input that fails an orthonormality check"
as one of its own worked examples of a degenerate case requiring
`std::optional`.

**Alternatives rejected:** A raw, unchecked constructor/`from_matrix()`
mirroring `Quaternion`'s "trust the caller" approach, with `is_orthonormal()`
as an opt-in check the caller might never call — rejected by explicit user
choice; it would let a garbage/non-rotation matrix silently propagate
through `compose()`/`rotate()` with no signal, which is exactly the
open-ended risk EDD-5 exists to close off.

### DD-2: `from_axis_angle()` normalizes internally, fails on a near-zero axis, and produces the passive-convention DCM (transpose of the active rotation matrix)

**Choice:** `static std::optional<DCM> from_axis_angle(const
gnc::math::Vector<3>& axis, double angle_rad)` normalizes `axis` internally
(callers do not need to pre-normalize) and returns `std::nullopt` if
`axis.norm() < 1e-9`. The resulting `DCM` stores the **transpose** of
Eigen's `AngleAxisd(angle_rad, unit_axis).toRotationMatrix()` — i.e. the
active-rotation matrix's inverse — so that `rotate()` implements EDD-3's
passive frame-transform convention rather than an active vector rotation.

**Why:** `Eigen::AngleAxisd::toRotationMatrix()` produces the *active*
rotation matrix (rotates a vector within a fixed frame); EDD-3 requires the
*passive* convention (`v_new = R * v_old` maps a vector's coordinates from
the old frame into the new frame), and for a rotation matrix these are each
other's transpose/inverse. Concretely: a 90° rotation about Z must satisfy
`from_axis_angle({0,0,1}, pi/2).rotate({1,0,0})` ≈ `{0,-1,0}`, the same
worked result `Quaternion`'s DD-5 pins down for the equivalent quaternion
rotation — this cross-check matters because spec 3 (Quaternion↔DCM
conversion) will depend on `Quaternion::rotate()` and `DCM::rotate()`
agreeing on any given physical rotation. Taking the transpose of Eigen's
active-rotation output is what makes that hold.

**Alternatives rejected:** Storing Eigen's active rotation matrix directly
(no transpose) — rejected because it implements the active convention, not
EDD-3's passive one; it would make `from_axis_angle({0,0,1},
pi/2).rotate({1,0,0})` return `{0,1,0}` instead, disagreeing with
`Quaternion`'s equivalent-rotation result by a transpose once spec 3
cross-checks the two representations.

### DD-3: `compose()` and `rotate()` are named methods, matching `Quaternion` DD-4; `compose()` order follows EDD-2 (`other.matrix() * this->matrix()`)

**Choice:** `DCM compose(const DCM& other) const` and `gnc::math::Vector<3>
rotate(const gnc::math::Vector<3>& v) const` — no `operator*` overloads. If
`*this` represents the passive transform from frame A to frame B, and
`other` represents the passive transform from frame B to frame C,
`this->compose(other)` returns the transform from frame A to frame C,
computed internally as `other.matrix() * this->matrix()` (implementing
EDD-2's stated `R_ac = R_bc * R_ab`). `rotate(v)` computes `m_ * v`
directly.

**Why:** Named methods keep DCM's call-site style consistent with
`Quaternion`'s (spec 1 DD-4), per the user's explicit choice, even though
DCM's underlying `operator*` overloads (matrix-multiply, matrix-vector-
multiply) are individually unambiguous — consistency across the epic's two
attitude types was weighted over that minor per-type ambiguity argument.
The internal multiply order (`other.matrix() * this->matrix()`, not
`this->matrix() * other.matrix()`) is chosen so that `a.compose(b)` reads
the same "chain A→B then B→C" way at the call site as `Quaternion::compose`
(spec 1 DD-6) does, even though the underlying matrix-multiply order is the
reverse of the two operands' left-to-right call order — this is the direct
consequence of EDD-2's right-to-left composition rule and must be stated
explicitly since getting it backwards silently produces `R_ca` instead of
`R_ac`. Equivalently and more robustly: for any `a`, `b`, and vector `v`,
`b.rotate(a.rotate(v))` must equal `a.compose(b).rotate(v)` — this identity
is used directly as a testable Acceptance Criterion below rather than
relying on a hand-verified matrix literal.

**Alternatives rejected:** `operator*` overloads — rejected by explicit
user choice, for cross-epic consistency with `Quaternion`. Literal
`this->matrix() * other.matrix()` order inside `compose()` — rejected
because it does not satisfy EDD-2's `R_ac = R_bc * R_ab` rule under the "a
then b" call-site mnemonic; it would instead compute `R_ab * R_bc`, which
is not a valid A→C transform.

### DD-4: `matrix()` accessor exposes the underlying `gnc::math::Matrix<3,3>`

**Choice:** `gnc::math::Matrix<3, 3> matrix() const` returns the
underlying rotation matrix by value.

**Why:** EDD-2 names DCM as the canonical representation for composing
frame-to-frame transforms, and later specs (3, 5, 6, 7) need to build a
`DCM` directly from a `Matrix<3,3>` they've computed elsewhere (e.g. a
Quaternion-to-DCM conversion in spec 3, or a WGS84 geodetic rotation matrix
in spec 6) and to read a `DCM`'s matrix back out for further composition.
Unlike `Quaternion` (spec 1 DD-1), which deliberately hides its internal
`Eigen::Quaterniond` because that type is an implementation-detail wrapper
around the toolkit's own public component order, `gnc::math::Matrix<3,3>`
*is* the toolkit's own public epic-04 primitive (EDD-1) — returning it is
not exposing an Eigen-specific type, it is exposing the toolkit's own
established storage type.

**Alternatives rejected:** No accessor, fully opaque like `Quaternion` —
rejected because it would force every later spec that needs to build or
inspect a `DCM`'s matrix (spec 3's conversion, specs 5-7's frame-transform
construction) to go through a dedicated factory function for every new use
case, with no general escape hatch, unlike `Quaternion` which has no such
downstream consumers needing its raw components exposed.

### DD-5: Orthonormality check — `||RᵀR − I||_F ≤ tol` and `|det(R) − 1| ≤ tol`, default `tol = 1e-9`

**Choice:** `is_orthonormal(double tol = 1e-9) const` returns true iff
both `(m_.transpose() * m_ - Matrix<3,3>::Identity()).norm() <= tol`
(Frobenius norm) and `std::fabs(m_.determinant() - 1.0) <= tol`. The same
default tolerance is used internally by `from_matrix()` (DD-1).

**Why:** The default `tol = 1e-9` matches `Quaternion`'s zero-magnitude
threshold (spec 1 DD-3) and `safe_inverse`'s general toolkit precision
level, tight enough to catch a genuinely malformed input while tolerant of
normal `double` round-off. Checking `RᵀR ≈ I` alone accepts both proper
rotations (`det = +1`) and reflections (`det = -1`); the determinant check
is needed to reject the latter, since a reflection is orthogonal but not a
valid rotation.

**Alternatives rejected:** A looser `tol = 1e-6` — considered for
tolerance to drift after many chained compositions (relevant once specs
5-7 chain several DCMs), but rejected in favor of `1e-9` per the user's
explicit choice, keeping this spec's threshold consistent with the rest of
the toolkit; a looser tolerance can be revisited later if chained-
composition drift proves to be a real problem once specs 5-7 exist.

### DD-6: `inverse()` returns the reverse-direction `DCM`, computed as the transpose

**Choice:** `DCM inverse() const` returns `DCM(m_.transpose())` via the
existing private raw constructor. If `*this` is the passive transform from
frame A to frame B, `inverse()` returns the passive transform from B to A.
No validation is performed and the method cannot fail: the transpose of an
orthonormal matrix is itself orthonormal (`(Rᵀ)ᵀ(Rᵀ) = R Rᵀ = I` whenever
`RᵀR = I`, and `det(Rᵀ) = det(R)`), so the result is guaranteed to satisfy
`is_orthonormal()` without re-checking it.

**Why:** Added retroactively per explicit user direction during epic-05
spec 5 (Body↔NED attitude transform) planning: spec 5's
`BodyNedAttitude::to_body()` needs the reverse-direction rotation of the
Body→NED `DCM` it wraps, and the user chose to add this as a real `DCM`
method rather than have spec 5 reach into `matrix()` and transpose it
inline. This is a minimal, provably-safe addition — the "no re-validation
needed because the result is safe by construction" reasoning mirrors this
spec's own `compose()` (DD-3) and spec 4's `.value()`-is-provably-safe
reasoning (DD-2) — and does not touch or weaken DD-1's "every constructible
DCM is orthonormal" invariant, since `inverse()` only ever operates on an
already-valid `m_`. This expands this spec's original scope line beyond
"construction, compose, rotate, orthonormality check"; per the drift-check
"pull it into scope" resolution, epic-05's scope boundary line for DCM has
been updated to include "inverse" to match.

**Alternatives rejected:** Leaving `DCM` as-is and having spec 5 transpose
`matrix()` inline in its own `.cpp` file — rejected by explicit user choice;
keeping the inverse-rotation logic as a method on `DCM` itself keeps
`DCM`'s "named methods, not raw matrix algebra at call sites" style (DD-3)
consistent for any future spec that also needs a reverse-direction rotation,
not just spec 5.

## Technical Approach

### Files

- `include/gnc/frames/dcm.hpp` — new header, `gnc::frames` namespace.
- `src/dcm.cpp` — new implementation file (concrete, non-templated class;
  the CLAUDE.md compile-time-dimensioned-template exception does not
  apply).
- `tests/test_dcm.cpp` — new test executable.

### Signature

```cpp
// include/gnc/frames/dcm.hpp
#pragma once

#include <optional>

#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Direction-cosine-matrix attitude representation over
// gnc::math::Matrix<3,3>. Represents a passive (frame-to-frame coordinate)
// rotation per epic-05 EDD-3: for a DCM describing the transform from
// frame A to frame B, rotate() maps a vector's coordinates from A into B.
// Every DCM that exists is orthonormal by construction -- see DD-1.
class DCM
{
public:
    // Identity: 3x3 identity matrix.
    DCM();

    static DCM identity();

    // Validates m via is_orthonormal(1e-9) before constructing; returns
    // std::nullopt if m fails the check (DD-1).
    static std::optional<DCM> from_matrix(const gnc::math::Matrix<3, 3>& m);

    // Normalizes axis internally. Returns std::nullopt if
    // axis.norm() < 1e-9. Produces the passive-convention DCM for a
    // right-hand-rule rotation of angle_rad about axis (DD-2).
    static std::optional<DCM> from_axis_angle(
        const gnc::math::Vector<3>& axis,
        double angle_rad);

    // True iff ||m^T m - I||_F <= tol and |det(m) - 1| <= tol (DD-5).
    bool is_orthonormal(double tol = 1e-9) const;

    // If *this is the transform A->B and other is B->C, returns A->C,
    // computed as other.matrix() * this->matrix() (EDD-2's R_ac = R_bc *
    // R_ab). See DD-3.
    DCM compose(const DCM& other) const;

    // Passive rotation: v_new = matrix() * v. See DD-3.
    gnc::math::Vector<3> rotate(const gnc::math::Vector<3>& v) const;

    // If *this is the transform A->B, returns the transform B->A, computed
    // as the transpose. Cannot fail -- see DD-6.
    DCM inverse() const;

    // Returns the underlying rotation matrix (DD-4).
    gnc::math::Matrix<3, 3> matrix() const;

private:
    explicit DCM(const gnc::math::Matrix<3, 3>& m);

    gnc::math::Matrix<3, 3> m_;
};

}  // namespace gnc::frames
```

### Implementation notes (`src/dcm.cpp`)

```
DCM()                              : m_(Matrix<3,3>::Identity())
DCM(const Matrix<3,3>& m) (private): m_(m)

identity() -> DCM()

from_matrix(m):
    DCM candidate(m);                 // private raw ctor
    if (!candidate.is_orthonormal(1e-9)) return std::nullopt;
    return candidate;

from_axis_angle(axis, angle_rad):
    if (axis.norm() < 1e-9) return std::nullopt;
    Vector<3> unit_axis = axis.normalized();
    Eigen::AngleAxisd aa(angle_rad, unit_axis);
    return DCM(aa.toRotationMatrix().transpose());   // passive convention, DD-2

is_orthonormal(tol) const:
    auto residual = m_.transpose() * m_ - Matrix<3,3>::Identity();
    return residual.norm() <= tol
        && std::fabs(m_.determinant() - 1.0) <= tol;

compose(other) const:
    return DCM(other.m_ * m_);        // EDD-2 order, see DD-3

rotate(v) const:
    return m_ * v;

inverse() const:
    return DCM(m_.transpose());       // DD-6, no re-validation needed

matrix() const:
    return m_;
```

### CMakeLists.txt edits

Add `src/dcm.cpp` to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    src/quaternion.cpp
    src/dcm.cpp
)
```

Add a new test executable and CTest entry, mirroring the existing
`test_quaternion` pattern:

```cmake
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
```

### Connection to existing code

Includes `gnc/math/linalg.hpp` (for `Vector<3>`/`Matrix<3,3>`, epic-04
spec 1) for all storage, parameter, and return types, and `<Eigen/Geometry>`
(transitively, for `Eigen::AngleAxisd` inside `dcm.cpp`) for
`from_axis_angle()`'s implementation only — not part of the public header.
Does not include or depend on `gnc/frames/quaternion.hpp` (spec 1);
Quaternion↔DCM conversion is spec 3's job, not this spec's.

## Constraints

- Must live in the `gnc::frames` namespace per `CLAUDE.md` and epic-05's
  metadata (`Namespace path: include/gnc/frames/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md).
  Quaternion↔DCM conversion (spec 3), Euler conversion (spec 4), and
  Body/NED/ECEF/ECI transforms (specs 5-7) are not in scope for this spec.
- `double` scalar precision throughout, per epic-04 EDD-2.
- Storage must use `gnc::math::Matrix<3,3>` directly, per epic-05 EDD-1 —
  no ad hoc 3x3 storage.
- `rotate()` and `from_axis_angle()` must implement the passive (not
  active) rotation convention per EDD-3, exactly as specified in DD-2/DD-3.
- `compose()` must implement EDD-2's `R_ac = R_bc * R_ab` composition rule
  exactly as specified in DD-3.
- `from_matrix()` and `from_axis_angle()` must never `assert()`, throw, or
  return an unchecked degenerate result — both return `std::optional`, per
  EDD-5 and DD-1/DD-2.
- `inverse()` cannot fail by construction (DD-6) and must return a plain
  `DCM`, not `std::optional`.

## Acceptance Criteria

- `DCM()` and `DCM::identity()` both have `matrix()` equal to
  `gnc::math::Matrix<3,3>::Identity()` (within 1e-9 per element).
- `DCM::identity().rotate(v)` returns a value equal to `v` (within 1e-9)
  for at least one non-trivial `v` (e.g. `{1.0, 2.0, 3.0}`).
- `DCM::from_matrix(m)` for an orthonormal `m` (e.g. `Matrix<3,3>::Identity()`
  or a hand-written 90°-about-Z rotation matrix) returns a value whose
  `matrix()` equals `m` (within 1e-9 per element).
- `DCM::from_matrix(m)` for a non-orthonormal `m` (e.g. a matrix with one
  row scaled by 2.0) returns `std::nullopt`.
- `DCM::from_axis_angle({0.0, 0.0, 1.0}, M_PI / 2.0).rotate({1.0, 0.0, 0.0})`
  returns a `Vector<3>` within 1e-9 of `{0.0, -1.0, 0.0}` (the passive-
  convention result per DD-2, matching `Quaternion` DD-5's equivalent
  worked example).
- `DCM::from_axis_angle({0.0, 0.0, 0.0}, M_PI / 2.0)` returns
  `std::nullopt`.
- `DCM::from_axis_angle({2.0, 0.0, 0.0}, M_PI / 2.0)` (non-unit axis)
  returns a value whose `rotate()` behavior matches
  `from_axis_angle({1.0, 0.0, 0.0}, M_PI / 2.0)` exactly (within 1e-9) —
  demonstrating internal normalization.
- For `a = DCM::from_axis_angle({0,0,1}, M_PI/2).value()` and
  `b = DCM::from_axis_angle({1,0,0}, M_PI/2).value()`, and any test vector
  `v` (e.g. `{1.0, 0.0, 0.0}`), `a.compose(b).rotate(v)` equals
  `b.rotate(a.rotate(v))` within 1e-9 — the compose-order identity from
  DD-3, verified without a hand-derived matrix literal.
- `is_orthonormal()` returns `true` for `DCM::identity()` and for any
  `DCM` returned by `from_axis_angle()`. (There is no public way to
  observe `is_orthonormal()` returning `false`: DD-1 makes every
  constructible `DCM` orthonormal by construction, so the "rejects bad
  input" behavior is covered by the `from_matrix()` failure criteria
  above, not by calling `is_orthonormal()` on an already-bad `DCM`.)
- `DCM::identity().inverse().rotate(v)` equals `v` within 1e-9 for a
  non-trivial test `v` (the inverse of identity is identity).
- For `d = DCM::from_axis_angle({0.0, 1.0, 0.0}, 1.234).value()` and a
  non-trivial test `v`, `d.inverse().rotate(d.rotate(v))` equals `v` within
  1e-9 (DD-6's round-trip identity).

## Testing Requirements

All in `tests/test_dcm.cpp`, using plain `assert()` and a
`nearly_equal(double, double, double tol = 1e-9)` helper mirroring
`test_quaternion.cpp`'s, plus a small `matrices_nearly_equal`/
`vectors_nearly_equal` helper comparing element-wise with the same
tolerance.

1. **Identity construction:** assert `DCM()` and `DCM::identity()` both
   yield `matrix()` equal to `Matrix<3,3>::Identity()`.
2. **Identity rotate is a no-op:** `DCM::identity().rotate({1.0, 2.0,
   3.0})`; assert the result equals `{1.0, 2.0, 3.0}`.
3. **`from_matrix()` success:** build a hand-written 90°-about-Z rotation
   matrix (`[[0,1,0],[-1,0,0],[0,0,1]]` or its known-correct equivalent);
   assert `from_matrix(m)` `has_value()` and its `matrix()` equals `m`.
4. **`from_matrix()` failure — non-orthonormal:** scale one row of an
   otherwise-valid rotation matrix by 2.0; assert `from_matrix(m)` is
   `!has_value()`.
5. **`from_matrix()` failure — reflection (`det = -1`):** negate one row
   of `Matrix<3,3>::Identity()`; assert `from_matrix(m)` is `!has_value()`
   (orthogonal but not a proper rotation).
6. **`from_axis_angle()` worked 90°-about-Z example:**
   `from_axis_angle({0.0, 0.0, 1.0}, M_PI / 2.0)`; assert `has_value()`
   and `.rotate({1.0, 0.0, 0.0})` is within tolerance of `{0.0, -1.0,
   0.0}`.
7. **`from_axis_angle()` zero-axis failure:** `from_axis_angle({0.0, 0.0,
   0.0}, M_PI / 2.0)`; assert `!has_value()`.
8. **`from_axis_angle()` internal normalization:** assert
   `from_axis_angle({2.0, 0.0, 0.0}, M_PI / 2.0).value().rotate(v)` equals
   `from_axis_angle({1.0, 0.0, 0.0}, M_PI / 2.0).value().rotate(v)` for a
   test `v`.
9. **`compose()` order identity:** with `a = from_axis_angle({0,0,1},
   M_PI/2).value()` and `b = from_axis_angle({1,0,0}, M_PI/2).value()`,
   assert `a.compose(b).rotate(v)` equals `b.rotate(a.rotate(v))` for a
   test `v` (e.g. `{1.0, 0.0, 0.0}`), within tolerance.
10. **`is_orthonormal()` true cases:** assert `true` for
    `DCM::identity()` and for `from_axis_angle({0,1,0},
    1.234).value()`.
11. **`inverse()` of identity is identity:** `DCM::identity().inverse().rotate({1.0,
    2.0, 3.0})`; assert the result equals `{1.0, 2.0, 3.0}`.
12. **`inverse()` round-trip:** for `d = from_axis_angle({0,1,0},
    1.234).value()` and a test `v` (e.g. `{1.0, 2.0, 3.0}`), assert
    `d.inverse().rotate(d.rotate(v))` equals `v` within tolerance.

## Out of Scope

- Quaternion↔DCM conversion, Euler angle conversion, and Body/NED/ECEF/ECI
  frame transforms — specs 3 through 7 of this epic.
- `operator*` (or any other operator) overloads for composition or
  rotation — DD-3; `compose()`/`rotate()` are the only entry points.
- A raw/unchecked constructor or `from_matrix()` path that bypasses the
  orthonormality check — DD-1; every publicly constructible `DCM` is
  orthonormal.
- Re-orthonormalization / "nearest rotation matrix" repair of a
  non-orthonormal input — `from_matrix()` only detects and rejects via
  `std::nullopt`, per EDD-5; it does not attempt to correct the input.
- Any `assert()`- or exception-based error signaling — EDD-5 requires
  `std::optional` exclusively for this spec's fallible operations
  (`from_matrix()`, `from_axis_angle()`).
- Exposing any Eigen-specific type (e.g. `Eigen::AngleAxisd`) through
  `DCM`'s public interface — only `gnc::math::Matrix<3,3>`/`Vector<3>`
  (the toolkit's own epic-04 primitives) appear in the public API, per
  DD-4.
