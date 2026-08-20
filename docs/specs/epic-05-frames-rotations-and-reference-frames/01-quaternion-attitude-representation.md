# Quaternion (attitude representation)

Status: Approved

## Problem

`gnc::frames` needs a unit-quaternion attitude representation before any of
this epic's later specs (DCM, Euler conversion, Body↔NED, NED↔ECEF,
ECEF↔ECI) can be built, since Spec 3 converts between Quaternion and DCM and
several later specs accept either representation. This is spec 1 of
[epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md),
which has no dependency on any other spec in this epic (only on epic-04's
`gnc::math::Vector<3>`, already landed). It delivers `gnc::frames::Quaternion`:
construction, normalize, conjugate, compose (Hamilton product), and rotating
a `Vector<3>` — exactly the operations epic-05's scope boundary lists for
this spec, no more.

## Design Decisions

### DD-1: Wrap `Eigen::Quaterniond` internally rather than hand-rolling Hamilton-product math

**Choice:** `gnc::frames::Quaternion` stores a private `Eigen::Quaterniond`
member and implements construction, `conjugate()`, `compose()`,
`normalized()`, and `rotate()` in terms of Eigen's own quaternion operations
(Hamilton-product `operator*`, `.conjugate()`, `.norm()`, and the
active-rotation vector-transform `operator*(Vector3d)`). The public API is a
distinct toolkit type — `Eigen::Quaterniond` is never exposed through
`Quaternion`'s public interface (no accessor or constructor takes or
returns one).

**Why:** Extends epic-04 EDD-1's "don't reimplement what Eigen already
provides" philosophy to this epic's own attitude type, per the user's
explicit choice during spec planning. `Eigen::Quaterniond`'s constructor
argument order (`w, x, y, z`) already matches DD-2's chosen public order,
and its `operator*(Vector3d)` active-rotation primitive is exactly the
building block DD-5's passive `rotate()` formula needs (via the conjugate),
so no hand-rolled cross-product/quaternion-multiply code has to be written
or independently verified. This does not conflict with epic-05 EDD-1 (which
restricts *storage* to `Vector<3>`/`Matrix<3,3>`): EDD-1 is about not
hand-rolling a parallel 3-vector/3×3-matrix type, and says nothing about a
quaternion's own 4-component storage, which was never going to fit
`Vector<3>` regardless.

**Alternatives rejected:** Storing four raw `double` members (`w_, x_, y_,
z_`) and hand-implementing the Hamilton product, conjugate, normalize, and
vector-rotation formulas directly — rejected by explicit user choice; more
code to write and independently verify by hand for no behavioral gain over
Eigen's already-tested implementation.

### DD-2: Scalar-first `[w, x, y, z]` public component order

**Choice:** The constructor `Quaternion(double w, double x, double y,
double z)` and accessors `w()`, `x()`, `y()`, `z()` use scalar-first order.

**Why:** Matches the aerospace/GNC textbook convention (Titterton & Weston
style), per the user's explicit choice, and resolves the open question
epic-05's Risks & Open Questions flagged for this spec. It also happens to
match `Eigen::Quaterniond`'s own constructor argument order exactly, so
DD-1's internal wrapping needs no reordering at the constructor boundary —
Eigen's internal `.coeffs()` storage order (`x, y, z, w`) is an
implementation detail that is never exposed publicly.

**Alternatives rejected:** Scalar-last `[x, y, z, w]` — rejected by
explicit user choice.

### DD-3: `normalized()` returns `std::optional<Quaternion>`, non-mutating; zero-magnitude threshold is `norm() < 1e-9`

**Choice:** `normalized() const -> std::optional<Quaternion>` does not
mutate `*this`. It returns a new unit-norm `Quaternion` on success, or
`std::nullopt` if `q_.norm() < 1e-9` (this spec's concrete numerical
threshold for "zero-magnitude" per EDD-5) rather than dividing by a
near-zero norm and returning `NaN`-poisoned components.

**Why:** Matches EDD-5 (degenerate cases signal via `std::optional`, never
`assert()`/throw). Keeps `Quaternion` behaving as a value type — consistent
with how it will be used as an expression/composition operand (`compose()`)
rather than as a long-lived mutated estimator state like
`KalmanFilter::predict()`/`update()`'s `x_`/`P_`. Return-new also means a
caller cannot obtain a `Quaternion` at all from a failed call, unlike an
in-place `normalize() -> std::optional<bool>` where a caller who ignores
the returned `bool` silently keeps using a still-zero-magnitude object with
no type-level signal anything is wrong. Confirmed with the user after
weighing this explicitly against the in-place `KalmanFilter` precedent.

**Alternatives rejected:** In-place `normalize() -> std::optional<bool>`
mirroring `KalmanFilter::predict()`/`update()` — rejected per the reasoning
above; `Quaternion` is a value type, not a stepped estimator.

### DD-4: `compose()` and `rotate()` are named methods, not operator overloads

**Choice:** `Quaternion compose(const Quaternion& other) const` and
`gnc::math::Vector<3> rotate(const gnc::math::Vector<3>& v) const` — no
`operator*` overloads.

**Why:** Per the user's explicit choice: an `operator*` overload used for
both quaternion-quaternion composition and quaternion-vector rotation
overloads one symbol for two different meanings, which named methods avoid
entirely, at the cost of slightly more verbose call sites than
`q1 * q2` / `q * v`.

**Alternatives rejected:** `operator*` overloads — rejected by explicit
user choice.

### DD-5: `rotate()` implements EDD-3's passive frame-transform convention via a conjugate-first Hamilton sandwich

**Choice:** `rotate(v)` computes `v_new = conjugate(q) ⊗ [0, v] ⊗ q` using
the Hamilton product (conjugate applied first), and returns the vector part
of the result. Implemented as `q_.conjugate() * v` using
`Eigen::Quaterniond`'s own vector-transform `operator*`, which computes an
active `q' · v · q'⁻¹` rotation for whichever quaternion instance `q'` it is
called on — calling it on `q_.conjugate()` yields `conjugate(q) · v ·
conjugate(q)⁻¹ = conjugate(q) · v · q` (unit-quaternion case), exactly the
formula above.

**Why:** EDD-3 requires `v_new = R * v_old` passive convention, consistent
across Quaternion/DCM/Euler: a `Quaternion` describing the transform from
frame A to frame B must map an A-frame vector's coordinates into B-frame
coordinates. The conjugate-first sandwich is the standard Hamilton-
convention formula for a passive coordinate transform; the "plain"
`q · v · q⁻¹` sandwich (no conjugate) is instead the *active*-rotation
convention (rotating a vector within one fixed frame), which is not what
EDD-3 asks for. A worked numeric example is pinned down in Acceptance
Criteria and Testing Requirements below so this sign/order convention isn't
left to interpretation, since spec 3 (Quaternion↔DCM) will depend on it
matching DCM's own rotate() exactly.

**Alternatives rejected:** Active-rotation sandwich (`v_new = q · v ·
q⁻¹`, no conjugate) — rejected because it implements active rotation, not
EDD-3's passive frame transform; using it here would make this
`Quaternion`'s `rotate()` disagree with spec 2's DCM `rotate()` by a
transpose/inverse once spec 3 tests round-tripping between the two
representations.

### DD-6: `compose()` order — `a.compose(b)` means "transform A→B, then B→C", opposite of DCM's matrix-multiply order

**Choice:** If `a` represents the passive transform from frame A to frame
B, and `b` represents the passive transform from frame B to frame C, then
`a.compose(b)` returns the transform from frame A to frame C, computed as
the Hamilton product `q_a ⊗ q_b` (`a`'s underlying quaternion times `b`'s,
in that left-to-right order — implemented directly as `Quaternion(q_ *
other.q_)`).

**Why:** Follows algebraically from DD-5's `v_new = conjugate(q) · v · q`
passive formula: chaining `v_B = conjugate(q_ab) · v_A · q_ab` then
`v_C = conjugate(q_bc) · v_B · q_bc` substitutes to `v_C =
conjugate(q_bc)·conjugate(q_ab) · v_A · q_ab·q_bc = conjugate(q_ab ⊗
q_bc) · v_A · (q_ab ⊗ q_bc)`, i.e. `q_ac = q_ab ⊗ q_bc` — the *same*
left-to-right order as the two transforms are chained, which is the
opposite of EDD-2's DCM matrix-multiply composition order (`R_ac = R_bc *
R_ab`, right-to-left). This must be stated explicitly and locked down with
a worked test case (Acceptance Criteria) since getting Quaternion
composition order backwards relative to DCM's is a classic, easy-to-miss
convention bug once spec 3 cross-checks the two representations against
each other.

**Alternatives rejected:** Reversed order (`a.compose(b)` = `q_b ⊗ q_a`,
matching DCM's right-to-left convention literally) — rejected because it
does not algebraically follow from DD-5's chosen passive `rotate()`
formula; forcing it to match DCM's literal multiply order would make
`compose()` silently wrong for the passive convention this spec commits to.

## Technical Approach

### Files

- `include/gnc/frames/quaternion.hpp` — new header, `gnc::frames` namespace.
- `src/quaternion.cpp` — new implementation file (per DD-1, `Quaternion` is
  a concrete, non-templated class — the CLAUDE.md compile-time-dimensioned-
  template exception does not apply here, unlike `KalmanFilter`).
- `tests/test_quaternion.cpp` — new test executable.

### Signature

```cpp
// include/gnc/frames/quaternion.hpp
#pragma once

#include <optional>

#include <Eigen/Geometry>

#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Unit-quaternion attitude representation using scalar-first [w, x, y, z]
// component order and Hamilton multiplication. Represents a passive
// (frame-to-frame coordinate) rotation per epic-05 EDD-3: for a Quaternion
// describing the transform from frame A to frame B, rotate() maps a
// vector's coordinates from A into B. See DD-5/DD-6 for the exact
// rotate()/compose() formulas and ordering convention.
class Quaternion
{
public:
    // Identity: w=1, x=0, y=0, z=0.
    Quaternion();

    // Stores the given components as-is -- does NOT normalize.
    Quaternion(double w, double x, double y, double z);

    static Quaternion identity();

    double w() const;
    double x() const;
    double y() const;
    double z() const;

    // Returns a new unit-norm Quaternion with the same orientation, or
    // std::nullopt if this quaternion's magnitude is below 1e-9 (DD-3).
    // Does not mutate *this.
    std::optional<Quaternion> normalized() const;

    // Returns (w, -x, -y, -z). Always succeeds.
    Quaternion conjugate() const;

    // Hamilton product q_this (x) q_other, in that left-to-right order.
    // If *this is the transform A->B and other is B->C, returns A->C.
    // See DD-6 -- this is the opposite order from DCM's matrix-multiply
    // composition (EDD-2).
    Quaternion compose(const Quaternion& other) const;

    // Passive rotation: maps v's coordinates from the old frame into the
    // new frame this Quaternion represents the transform to. Computed as
    // v_new = conjugate(q) (x) [0, v] (x) q via the Hamilton product,
    // discarding the (zero) scalar part of the result. See DD-5.
    gnc::math::Vector<3> rotate(const gnc::math::Vector<3>& v) const;

private:
    explicit Quaternion(const Eigen::Quaterniond& q);

    Eigen::Quaterniond q_;
};

}  // namespace gnc::frames
```

### Implementation notes (`src/quaternion.cpp`)

```
Quaternion()                         : q_(1.0, 0.0, 0.0, 0.0)
Quaternion(w, x, y, z)                : q_(w, x, y, z)
Quaternion(const Eigen::Quaterniond&) : q_(q)   // private, for internal use

identity()  -> Quaternion()

w()/x()/y()/z()  -> q_.w() / q_.x() / q_.y() / q_.z()

normalized() const:
    if (q_.norm() < 1e-9) return std::nullopt
    return Quaternion(q_.normalized())   // Eigen::Quaterniond::normalized()

conjugate() const:
    return Quaternion(q_.conjugate())

compose(other) const:
    return Quaternion(q_ * other.q_)     // Eigen Hamilton product

rotate(v) const:
    return q_.conjugate() * v            // Eigen active-rotation operator*,
                                          // called on the conjugate -- see DD-5
```

### CMakeLists.txt edits

Add `src/quaternion.cpp` to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    src/quaternion.cpp
)
```

Add a new test executable and CTest entry, mirroring the existing
`test_safe_inverse` pattern:

```cmake
add_executable(
    test_quaternion
    tests/test_quaternion.cpp
)

target_link_libraries(
    test_quaternion
    PRIVATE
        gnc
)

add_test(
    NAME quaternion_test
    COMMAND test_quaternion
)
```

### Connection to existing code

Includes `gnc/math/linalg.hpp` (for `Vector<3>`, epic-04 spec 1) for
`rotate()`'s parameter/return type, and `<Eigen/Geometry>` for
`Eigen::Quaterniond` (DD-1). Introduces no new `gnc::math` primitives.

## Constraints

- Must live in the `gnc::frames` namespace per `CLAUDE.md` and epic-05's
  metadata (`Namespace path: include/gnc/frames/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md).
  DCM, Euler conversion, and Body/NED/ECEF/ECI transforms are not in scope
  for this spec.
- `double` scalar precision throughout, per epic-04 EDD-2.
- `normalized()` must never `assert()`, throw, or return an unchecked
  `NaN`-poisoned result on a zero-magnitude input, per EDD-5 — it must
  return `std::nullopt`.
- `rotate()` must implement the passive (not active) rotation convention
  per EDD-3, exactly as specified in DD-5.

## Acceptance Criteria

- `Quaternion()` and `Quaternion::identity()` both have `w() == 1.0` and
  `x() == y() == z() == 0.0` (within 1e-9).
- `Quaternion(2.0, 0.0, 0.0, 0.0)` has `w() == 2.0` (within 1e-9) —
  construction does not auto-normalize.
- `Quaternion(2.0, 0.0, 0.0, 0.0).normalized()` returns a value equal to
  `Quaternion(1.0, 0.0, 0.0, 0.0)` (within 1e-9 on each component).
- `Quaternion(0.0, 0.0, 0.0, 0.0).normalized()` returns `std::nullopt`.
- `Quaternion(0.5, 0.5, 0.5, 0.5).conjugate()` returns a value equal to
  `Quaternion(0.5, -0.5, -0.5, -0.5)` (within 1e-9 on each component).
- With `q_ab = Quaternion(√2/2, 0, 0, √2/2)` (a 90° rotation about Z) and
  `q_bc = Quaternion(√2/2, √2/2, 0, 0)` (a 90° rotation about X),
  `q_ab.compose(q_bc)` returns a value within 1e-9 of
  `Quaternion(0.5, 0.5, 0.5, 0.5)`, and `q_bc.compose(q_ab)` returns a
  value within 1e-9 of `Quaternion(0.5, 0.5, -0.5, 0.5)` — demonstrating
  `compose()` is order-sensitive and matches DD-6's convention exactly.
- `Quaternion(√2/2, 0, 0, √2/2).rotate(Vector<3>{1.0, 0.0, 0.0})` returns a
  `Vector<3>` within 1e-9 of `{0.0, -1.0, 0.0}` (the passive-convention
  result per DD-5's worked derivation).
- `Quaternion::identity().rotate(v)` returns a value equal to `v` (within
  1e-9) for at least one non-trivial `v` (e.g. `{1.0, 2.0, 3.0}`).

## Testing Requirements

All in `tests/test_quaternion.cpp`, using plain `assert()` and a
`nearly_equal(double, double, double tol = 1e-9)` helper mirroring
`test_safe_inverse.cpp`'s:

1. **Identity construction:** assert `Quaternion()` and
   `Quaternion::identity()` both yield `w()==1, x()==0, y()==0, z()==0`.
2. **No auto-normalize on construction:** `Quaternion(2.0, 0.0, 0.0, 0.0)`;
   assert `w() == 2.0`.
3. **`normalized()` success:** `Quaternion(2.0, 0.0, 0.0, 0.0).normalized()`;
   assert `has_value()` and result equals `Quaternion(1.0, 0.0, 0.0, 0.0)`
   within tolerance.
4. **`normalized()` zero-magnitude failure:**
   `Quaternion(0.0, 0.0, 0.0, 0.0).normalized()`; assert `!has_value()`.
5. **`conjugate()`:** `Quaternion(0.5, 0.5, 0.5, 0.5).conjugate()`; assert
   result equals `Quaternion(0.5, -0.5, -0.5, -0.5)` within tolerance.
6. **`compose()` order sensitivity:** using
   `q_ab = Quaternion(std::sqrt(2)/2, 0, 0, std::sqrt(2)/2)` and
   `q_bc = Quaternion(std::sqrt(2)/2, std::sqrt(2)/2, 0, 0)`, assert
   `q_ab.compose(q_bc)` equals `Quaternion(0.5, 0.5, 0.5, 0.5)` within
   tolerance, and separately assert `q_bc.compose(q_ab)` equals
   `Quaternion(0.5, 0.5, -0.5, 0.5)` within tolerance.
7. **`rotate()` passive convention:**
   `Quaternion(std::sqrt(2)/2, 0, 0, std::sqrt(2)/2).rotate({1.0, 0.0,
   0.0})`; assert the result is within tolerance of `{0.0, -1.0, 0.0}`.
8. **`rotate()` identity is a no-op:** `Quaternion::identity().rotate({1.0,
   2.0, 3.0})`; assert the result equals `{1.0, 2.0, 3.0}` within
   tolerance.

## Out of Scope

- DCM, Euler angle conversion, and Body/NED/ECEF/ECI frame transforms —
  specs 2 through 7 of this epic.
- `operator*` (or any other operator) overloads for composition or
  rotation — DD-4; `compose()`/`rotate()` are the only entry points.
- Axis-angle (or any other convenience) constructor for `Quaternion` — the
  epic's scope list for this spec covers only "construction, normalize,
  conjugate, compose, rotate"; DCM (spec 2) explicitly includes axis-angle
  construction, and Euler↔Quaternion conversion (spec 4) provides another
  path to build a `Quaternion` from a more convenient parameterization.
- SLERP or any other quaternion interpolation — not named as a dependency
  by any consumer in this epic or prior epics.
- Any `assert()`- or exception-based error signaling — EDD-5 requires
  `std::optional` exclusively for this spec's one fallible operation
  (`normalized()`).
- Exposing `Eigen::Quaterniond` (or any Eigen type) through `Quaternion`'s
  public interface — DD-1; the wrapping is an internal implementation
  detail only.
