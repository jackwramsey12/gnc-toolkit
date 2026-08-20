# Quaternion ↔ DCM conversion

Status: Approved

## Problem

`gnc::frames` has two independent attitude representations —
`Quaternion` (spec 1) and `DCM` (spec 2) — but no way to move between them.
Later specs in this epic need this: spec 4 (Euler conversion) is defined
relative to both representations, and EDD-2 requires that a consumer who
composes a chain of DCMs (the epic's canonical composition mechanism) be
able to get a `Quaternion` result "by converting once via Spec 3 at the
end." This is spec 3 of
[epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md),
depending on spec 1 and spec 2 (both `Status: Approved`, not yet
implemented in code as of this writing — this spec's implementation is
blocked on theirs landing first, the same coordination stance the epic
itself already takes on epic-04). It delivers two free functions,
`quaternion_to_dcm()` and `dcm_to_quaternion()` — exactly the conversion
pair epic-05's scope boundary lists for this spec, no more.

Drift check: scope aligns with parent epic. No drift detected.

## Design Decisions

### DD-1: Free functions in a new unit, not static factory methods on `Quaternion`/`DCM`

**Choice:** The conversions are free functions `quaternion_to_dcm()` and
`dcm_to_quaternion()` living in a new header/impl/test unit
(`include/gnc/frames/quaternion_dcm.hpp`, `src/quaternion_dcm.cpp`,
`tests/test_quaternion_dcm.cpp`), not `DCM::from_quaternion()` /
`Quaternion::from_dcm()` static methods added onto the existing classes.

**Why:** Spec 2 explicitly established that `dcm.hpp` "does not include or
depend on `gnc/frames/quaternion.hpp`... Quaternion↔DCM conversion is spec
3's job, not this spec's" — i.e. a circular include between `dcm.hpp` and
`quaternion.hpp` was already anticipated and deliberately avoided. Adding
static factory methods to either class would require editing that class's
already-`Approved` header (spec 1's or spec 2's) and introducing forward
declarations to break the cycle. A standalone unit needs no changes to
either approved file — it simply includes both — confirmed as the
preferred approach with the user during spec planning.

**Alternatives rejected:** `DCM::from_quaternion()` / `Quaternion::from_dcm()`
static factories — rejected by explicit user choice; would touch two
already-approved spec files and reintroduce the circular-include problem
spec 2 deliberately sidestepped.

### DD-2: Function names — `quaternion_to_dcm()` / `dcm_to_quaternion()`

**Choice:** `std::optional<DCM> quaternion_to_dcm(const Quaternion& q)` and
`Quaternion dcm_to_quaternion(const DCM& dcm)`.

**Why:** Explicit, direction-named functions matching the new unit's own
file name (`quaternion_dcm.hpp`), per the user's explicit choice during
spec planning, over a shorter but less self-describing `to_dcm()`/
`to_quaternion()` pair.

**Alternatives rejected:** `to_dcm(quat)` / `to_quaternion(dcm)` — rejected
by explicit user choice in favor of the fully-explicit names.

### DD-3: `quaternion_to_dcm()` returns `std::optional<DCM>`, built from `Quaternion::normalized()` + `DCM::from_matrix()` — no new fallible case invented

**Choice:** `quaternion_to_dcm(q)` calls `q.normalized()` (spec 1 DD-3)
first. If that returns `std::nullopt` (zero-magnitude input, spec 1's
existing `< 1e-9` threshold), `quaternion_to_dcm()` returns `std::nullopt`
too — it invents no separate threshold or check of its own. Otherwise it
builds the equivalent passive rotation matrix from the normalized
quaternion (see Technical Approach) and returns
`DCM::from_matrix(that_matrix)` (spec 2 DD-1), passing that call's result
straight through.

**Why:** Matches EDD-5 (degenerate cases signal via `std::optional`, never
`assert()`/throw) without inventing a second zero-magnitude check that
could drift from spec 1's own threshold. Reusing `DCM::from_matrix()`
rather than a private/friend unchecked constructor means this spec needs no
special access into `DCM` — the matrix built from any normalized (unit-norm)
quaternion is orthonormal to within floating-point round-off (~1e-15),
far inside `from_matrix()`'s `1e-9` tolerance, so in practice
`from_matrix()` always succeeds here; propagating its `std::optional`
result directly (rather than asserting it succeeded) costs nothing and
avoids a hidden invariant-that-must-hold.

**Alternatives rejected:** A private/friend raw-matrix constructor path
into `DCM` bypassing `from_matrix()`'s check — rejected because it would
require modifying spec 2's already-approved `dcm.hpp` to grant this new
unit special access, for a validation that already reliably passes through
the public API.

### DD-4: `dcm_to_quaternion()` returns a plain `Quaternion`, never `std::optional` — no fallible case exists

**Choice:** `dcm_to_quaternion(dcm) -> Quaternion` (not
`std::optional<Quaternion>`). It is implemented by transposing `dcm`'s
matrix back to the active-rotation convention and constructing an
`Eigen::Quaterniond` from it directly (`Eigen::Quaterniond`'s
matrix-constructor, which robustly extracts a unit quaternion from any
proper rotation matrix), then reading its `w()/x()/y()/z()` into a
`Quaternion` via the public constructor.

**Why:** Every `DCM` that can exist is already orthonormal by construction
(spec 2 DD-1 — there is no way to obtain a non-orthonormal `DCM`), so
there is no degenerate input this conversion direction could ever be asked
to reject. EDD-5 requires `std::optional` for operations that *have* a
degenerate case (spec 2 DD-1 cites exactly this construction-time check as
its own example) — it does not require inventing an optional return for an
operation that provably cannot fail. This mirrors spec 2's own reasoning
for why `identity()`/`from_axis_angle()` don't return `std::optional`
either, despite building a `DCM` internally.

**Alternatives rejected:** `std::optional<Quaternion>` for API symmetry
with `quaternion_to_dcm()` — rejected by explicit user choice; a
guaranteed-successful operation returning `std::optional` would force every
caller to unwrap a value that can never be absent, with no corresponding
safety benefit.

### DD-5: `dcm_to_quaternion()` output uses the canonical `w >= 0` sign convention to resolve the quaternion double-cover

**Choice:** A rotation matrix maps to two antipodal unit quaternions ( `q`
and `-q` represent the identical rotation/DCM). After constructing the
quaternion from the matrix, `dcm_to_quaternion()` negates all four
components if the resulting `w() < 0`, so its output always has `w() >=
0`.

**Why:** Without a fixed sign convention, `dcm_to_quaternion()`'s output
would depend on Eigen's internal matrix-to-quaternion algorithm's
unspecified tie-breaking, making round-trip test assertions
non-deterministic. Canonicalizing to `w >= 0` gives a single well-defined
answer per `DCM`, per the user's explicit choice during spec planning. This
is a property of this conversion's output only — it does not change
`Quaternion`'s own equality semantics or constrain what components a
`Quaternion` built directly via its constructor (spec 1) may hold.

**Alternatives rejected:** No canonicalization (return whatever Eigen's
matrix constructor produces) — rejected by explicit user choice; would
force every round-trip test to check ± equivalence instead of direct
equality, and would make this spec's own acceptance criteria
non-deterministic against a specific Eigen version's internal tie-breaking.

## Technical Approach

### Files

- `include/gnc/frames/quaternion_dcm.hpp` — new header, `gnc::frames`
  namespace.
- `src/quaternion_dcm.cpp` — new implementation file.
- `tests/test_quaternion_dcm.cpp` — new test executable.

### Signature

```cpp
// include/gnc/frames/quaternion_dcm.hpp
#pragma once

#include <optional>

#include "gnc/frames/dcm.hpp"
#include "gnc/frames/quaternion.hpp"

namespace gnc::frames {

// Converts a Quaternion to the equivalent DCM, both representing the same
// passive frame-to-frame rotation (EDD-3). Normalizes q internally (spec 1
// Quaternion::normalized()); returns std::nullopt if q's magnitude is below
// 1e-9, the same threshold and failure case as Quaternion::normalized()
// itself. See DD-3.
std::optional<DCM> quaternion_to_dcm(const Quaternion& q);

// Converts a DCM to the equivalent Quaternion, both representing the same
// passive frame-to-frame rotation (EDD-3). Always succeeds -- every DCM is
// orthonormal by construction (spec 2 DD-1), so there is no degenerate
// input case (DD-4). Resolves the quaternion double-cover ambiguity by
// returning the representative with w() >= 0 (DD-5).
Quaternion dcm_to_quaternion(const DCM& dcm);

}  // namespace gnc::frames
```

### Implementation notes (`src/quaternion_dcm.cpp`)

```
#include "gnc/frames/quaternion_dcm.hpp"

#include <Eigen/Geometry>

quaternion_to_dcm(q):
    auto qn = q.normalized();                     // spec 1 DD-3
    if (!qn.has_value()) return std::nullopt;      // DD-3

    Eigen::Quaterniond eq(qn->w(), qn->x(), qn->y(), qn->z());
    // eq.toRotationMatrix() is the ACTIVE rotation matrix for qn; DCM's
    // convention is passive (EDD-3), i.e. the transpose -- exactly mirrors
    // spec 2 DD-2's from_axis_angle() transpose step.
    gnc::math::Matrix<3, 3> passive = eq.toRotationMatrix().transpose();

    return DCM::from_matrix(passive);              // DD-3, propagated as-is

dcm_to_quaternion(dcm):
    // dcm.matrix() is the PASSIVE matrix; transpose back to the active
    // convention Eigen's matrix-to-quaternion constructor expects (inverse
    // of the transpose step above).
    gnc::math::Matrix<3, 3> active = dcm.matrix().transpose();

    Eigen::Quaterniond eq(active);   // Eigen's robust matrix->quaternion ctor
    eq.normalize();                  // defensive; active is already unit-norm
                                      // to within float round-off

    if (eq.w() < 0.0) {
        eq.coeffs() *= -1.0;         // canonical w >= 0 (DD-5); negates all
                                      // four components since q and -q are
                                      // the same rotation
    }

    return Quaternion(eq.w(), eq.x(), eq.y(), eq.z());
```

### CMakeLists.txt edits

By the time this spec is implemented, spec 1 and spec 2 must already be
implemented and registered (`src/quaternion.cpp`, `src/dcm.cpp`,
`test_quaternion`, `test_dcm`). This spec adds `src/quaternion_dcm.cpp` to
`add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    src/quaternion.cpp
    src/dcm.cpp
    src/quaternion_dcm.cpp
)
```

Add a new test executable and CTest entry, mirroring the existing
`test_dcm` pattern:

```cmake
add_executable(
    test_quaternion_dcm
    tests/test_quaternion_dcm.cpp
)

target_link_libraries(
    test_quaternion_dcm
    PRIVATE
        gnc
)

add_test(
    NAME quaternion_dcm_test
    COMMAND test_quaternion_dcm
)
```

### Connection to existing code

Includes both `gnc/frames/quaternion.hpp` (spec 1) and `gnc/frames/dcm.hpp`
(spec 2) — this is the first unit in the epic to include both. Uses
`Quaternion::normalized()`, `Quaternion`'s public constructor/accessors,
`DCM::from_matrix()`, and `DCM::matrix()` exactly as spec 1/spec 2 define
them; does not modify either header. Uses `<Eigen/Geometry>` internally
(`src/quaternion_dcm.cpp` only) for the matrix↔quaternion algorithm, not
exposed in the public header.

## Constraints

- Must live in the `gnc::frames` namespace per `CLAUDE.md` and epic-05's
  metadata (`Namespace path: include/gnc/frames/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md).
  Euler angle conversion (spec 4) and Body/NED/ECEF/ECI transforms (specs
  5-7) are not in scope for this spec.
- Must not modify `include/gnc/frames/quaternion.hpp` or
  `include/gnc/frames/dcm.hpp` (DD-1) — both are already `Approved`.
- `double` scalar precision throughout, per epic-04 EDD-2.
- Must not expose any Eigen type through `quaternion_dcm.hpp`'s public
  interface — only `Quaternion`, `DCM`, and `std::optional` appear in the
  public API, consistent with spec 1/spec 2's own constraint.
- `quaternion_to_dcm()` must never `assert()`, throw, or return an
  unchecked degenerate result — it returns `std::nullopt` exactly when
  `Quaternion::normalized()` would, per EDD-5 and DD-3.
- `dcm_to_quaternion()` must implement the `w() >= 0` canonical sign
  convention exactly as specified in DD-5.
- Both conversions must preserve the passive (EDD-3) rotation convention:
  for a given physical rotation, `quaternion_to_dcm(q)->rotate(v)` and
  `q.rotate(v)` must agree, and likewise for `dcm_to_quaternion(dcm)`
  applied back through `Quaternion::rotate()`.

## Acceptance Criteria

- `quaternion_to_dcm(Quaternion::identity())` returns a value whose
  `matrix()` equals `gnc::math::Matrix<3,3>::Identity()` (within 1e-9 per
  element).
- `dcm_to_quaternion(DCM::identity())` returns a value equal to
  `Quaternion::identity()` (within 1e-9 on each component).
- `quaternion_to_dcm(Quaternion(0.0, 0.0, 0.0, 0.0))` returns
  `std::nullopt`.
- `quaternion_to_dcm(Quaternion(std::sqrt(2)/2, 0, 0, std::sqrt(2)/2))` (a
  90° rotation about Z) returns a value whose `matrix()` equals
  `DCM::from_axis_angle({0,0,1}, M_PI/2).value().matrix()` within 1e-9 per
  element — cross-validating spec 1's and spec 2's independently worked
  90°-about-Z examples against each other through this conversion.
- `dcm_to_quaternion(DCM::from_axis_angle({0,0,1}, M_PI/2).value())`
  returns a value within 1e-9 of `Quaternion(std::sqrt(2)/2, 0, 0,
  std::sqrt(2)/2)` on each component (both already satisfy `w() >= 0`, so
  DD-5's canonicalization is a no-op for this case).
- For `q = Quaternion(std::sqrt(2)/2, 0, 0, std::sqrt(2)/2)` and
  `neg_q = Quaternion(-std::sqrt(2)/2, 0, 0, -std::sqrt(2)/2)` (the same
  rotation via double cover), `quaternion_to_dcm(q)->matrix()` equals
  `quaternion_to_dcm(neg_q)->matrix()` within 1e-9 per element.
- Round-trip DCM→Quaternion→DCM: for at least two distinct `DCM`s built via
  `from_axis_angle()` with different axes/angles, `quaternion_to_dcm(
  dcm_to_quaternion(dcm))->matrix()` equals `dcm.matrix()` within 1e-9 per
  element.
- Round-trip Quaternion→DCM→Quaternion for a `w() >= 0` input: for `q =
  Quaternion(std::sqrt(2)/2, std::sqrt(2)/2, 0, 0).normalized().value()`,
  `dcm_to_quaternion(quaternion_to_dcm(q).value())` equals `q` within 1e-9
  on each component.
- Cross-representation `rotate()` agreement: for the 90°-about-Z example
  above and `v = Vector<3>{1.0, 0.0, 0.0}`,
  `quaternion_to_dcm(q).value().rotate(v)` equals `q.rotate(v)` within
  1e-9, and `dcm_to_quaternion(dcm).rotate(v)` equals `dcm.rotate(v)`
  within 1e-9, for `dcm = DCM::from_axis_angle({0,0,1}, M_PI/2).value()`.

## Testing Requirements

All in `tests/test_quaternion_dcm.cpp`, using plain `assert()` and a
`nearly_equal(double, double, double tol = 1e-9)` helper plus
`matrices_nearly_equal`/`vectors_nearly_equal`/`quaternions_nearly_equal`
element/component-wise helpers, mirroring `test_quaternion.cpp`/
`test_dcm.cpp`'s conventions.

1. **Identity round trip both directions:** assert
   `quaternion_to_dcm(Quaternion::identity())->matrix()` equals
   `Matrix<3,3>::Identity()`; assert `dcm_to_quaternion(DCM::identity())`
   equals `Quaternion::identity()`.
2. **`quaternion_to_dcm()` zero-magnitude failure:**
   `quaternion_to_dcm(Quaternion(0.0, 0.0, 0.0, 0.0))`; assert
   `!has_value()`.
3. **Quaternion→DCM worked 90°-about-Z example, cross-checked against
   spec 2:** `quaternion_to_dcm(Quaternion(std::sqrt(2)/2, 0, 0,
   std::sqrt(2)/2))`; assert `has_value()` and its `matrix()` equals
   `DCM::from_axis_angle({0,0,1}, M_PI/2).value().matrix()`.
4. **DCM→Quaternion worked 90°-about-Z example, cross-checked against
   spec 1:** `dcm_to_quaternion(DCM::from_axis_angle({0,0,1},
   M_PI/2).value())`; assert the result equals `Quaternion(std::sqrt(2)/2,
   0, 0, std::sqrt(2)/2)`.
5. **Double-cover — `q` and `-q` map to the same DCM:** build `q` and
   `neg_q` as above; assert `quaternion_to_dcm(q)->matrix()` equals
   `quaternion_to_dcm(neg_q)->matrix()`.
6. **Round-trip DCM→Quaternion→DCM, at least two cases:** for
   `DCM::from_axis_angle({0,0,1}, M_PI/2).value()` and
   `DCM::from_axis_angle({1,1,1}, 0.7).value()` (a non-axis-aligned
   example), assert `quaternion_to_dcm(dcm_to_quaternion(dcm))->matrix()`
   equals `dcm.matrix()` in each case.
7. **Round-trip Quaternion→DCM→Quaternion for a `w() >= 0` input:** using
   `q = Quaternion(std::sqrt(2)/2, std::sqrt(2)/2, 0, 0).normalized().value()`,
   assert `dcm_to_quaternion(quaternion_to_dcm(q).value())` equals `q`.
8. **`dcm_to_quaternion()` canonicalizes a `w() < 0` case:** construct a
   `DCM` from a quaternion with negative `w()` conceptually equivalent to a
   known rotation (e.g. via `from_axis_angle()` for an angle/axis whose
   half-angle sine/cosine would naturally produce `w() < 0` if
   uncanonicalized, such as an axis-angle rotation near `angle = 2*M_PI -
   0.1`); assert the returned `Quaternion`'s `w() >= 0`.
9. **`rotate()` agreement across representations:** for the 90°-about-Z
   `q`/`dcm` pair and `v = {1.0, 0.0, 0.0}`, assert
   `quaternion_to_dcm(q).value().rotate(v)` equals `q.rotate(v)`, and
   assert `dcm_to_quaternion(dcm).rotate(v)` equals `dcm.rotate(v)`.

## Out of Scope

- Euler angle (3-2-1) ↔ Quaternion/DCM conversion — spec 4.
- Body/NED/ECEF/ECI frame transforms — specs 5 through 7.
- Adding `from_quaternion()`/`from_dcm()` static factory methods to
  `Quaternion` or `DCM` themselves, or any other modification to
  `quaternion.hpp`/`dcm.hpp` — DD-1; conversions live in a separate unit.
- Batch/array conversion of multiple quaternions or DCMs at once — not
  named as a requirement by any consumer in this epic.
- SLERP or any other quaternion interpolation — out of scope for spec 1
  and not reintroduced here.
- Any `assert()`- or exception-based error signaling — EDD-5; the one
  fallible path (`quaternion_to_dcm()`) uses `std::optional` exclusively.
- A configurable or alternate sign convention for `dcm_to_quaternion()`'s
  output — DD-5 fixes `w() >= 0` as the sole convention; no parameter to
  select a different one.
