# ECEF ↔ ECI (Earth-rotation) transform

Status: Approved

## Problem

`gnc::frames` has `DCM` (spec 2) and `NedEcefFrame` (spec 6), but no way to
relate Earth-Centered-Earth-Fixed (ECEF) coordinates to a simplified
Earth-Centered-Inertial (ECI) frame. This is spec 7 of
[epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md),
the last spec in the epic's table, listed there as depending on spec 6.
It delivers exactly what epic-05's scope boundary lists for this spec:
"ECEF ↔ ECI transform using the simplified Earth-rotation-only model
(EDD-7)."

EDD-7 defines this epic's ECI as a frame aligned with ECEF at a reference
epoch (`elapsed_s == 0`) and related to it purely by Earth's mean rotation
rate about the Z-axis over elapsed time since that epoch — no precession,
nutation, polar motion, or UT1-UTC correction. Unlike Body↔NED (spec 5) or
NED↔ECEF (spec 6), ECEF and ECI share the same origin (Earth's center) in
this simplified model, so this spec is pure rotation with no translation
component at all.

Although the epic table lists this spec as depending on spec 6, its actual
technical content depends only on `DCM` (spec 2): the ECEF↔ECI relationship
is a function of elapsed time alone, with no geodetic position, reference
point, or `NedEcefFrame`/`GeodeticPosition` type involved. Spec 6 is listed
as the dependency because it is the frame immediately preceding ECI in the
epic's intended composition chain (Body → NED → ECEF → ECI), not because
this spec's implementation requires any spec 6 type directly — the same
"depends on the table order, not necessarily the code" situation spec 5
already navigated with its own listed dependency on spec 2 alone.

Drift check: scope aligns with parent epic. No drift detected.

## Design Decisions

### DD-1: `EcefEciFrame` is a dedicated wrapper type, storing the passive ECEF→ECI `DCM`, built directly from the closed-form Z-axis rotation matrix

**Choice:** `EcefEciFrame(double elapsed_s)` wraps a `DCM` representing the
passive transform *from* ECEF *to* ECI — i.e. `dcm().rotate(v_ecef)` yields
`v_ecef` expressed in ECI coordinates. The `DCM` is built directly (not via
`DCM::from_axis_angle()`) from the closed-form matrix:

```
theta = kEarthRotationRateRadPerSec * elapsed_s

R_ecef_to_eci = [ cos(theta)   -sin(theta)   0 ]
                [ sin(theta)    cos(theta)   0 ]
                [ 0             0            1 ]
```

constructed via `DCM::from_matrix(m).value()`.

**Why:** Mirrors `NedEcefFrame`'s DD-4/DD-5 (spec 6): a dedicated wrapper
type makes ECEF↔ECI direction self-documenting in the type system rather
than relying on a bare `DCM` plus a doc comment, and storing the ECEF→ECI
(not ECI→ECEF) direction keeps this spec's `DCM` directly composable, in
the same left-to-right chain order, with `NedEcefFrame`'s NED→ECEF `DCM`
via `DCM::compose()` per EDD-2 — completing the Body → NED → ECEF → ECI
chain without an extra `inverse()` at the call site.

Building the matrix directly (rather than via `DCM::from_axis_angle({0, 0,
1}, theta)`) avoids a sign trap: `DCM::from_axis_angle()` (spec 2 DD-2)
deliberately stores the *transpose* of the active rotation matrix, so
`from_axis_angle({0,0,1}, theta).rotate(v)` computes a rotation by
`-theta`, not `+theta`. Building `R_ecef_to_eci` above directly, the same
way spec 6 DD-5 built its NED→ECEF matrix directly rather than composing
`from_axis_angle()` calls, keeps the sign unambiguous and matches DD-5's
worked example below. The matrix is orthonormal by construction for any
`theta` — it is a standard rotation matrix (each row/column is a unit
vector, rows/columns pairwise orthogonal, `det = +1` by direct
trigonometric identity) — so `DCM::from_matrix(m).value()` can never
trigger the `std::nullopt` path, the same "provably safe by construction"
reasoning spec 6 DD-5 and spec 4 DD-2 already use for their own
guaranteed-valid internal `DCM` constructions.

**Alternatives rejected:** A stateless free function `DCM
ecef_to_eci_dcm(double elapsed_s)` with no wrapper type, per the user's
explicit choice during spec planning — rejected in favor of a dedicated
type for consistency with `BodyNedAttitude` (spec 5) and `NedEcefFrame`
(spec 6)'s wrapper-type convention across the epic. Building the `DCM` via
`DCM::from_axis_angle({0,0,1}, theta)` — rejected; requires either negating
`theta` or documenting the resulting sign flip, an unnecessary trap when
the direct closed-form matrix is no harder to write and has no such
ambiguity.

### DD-2: No position/free-vector method split — pure rotation only, since ECEF and ECI share the same origin

**Choice:** `EcefEciFrame` provides exactly one rotation pair —
`rotate_to_eci(v_ecef)` / `rotate_to_ecef(v_eci)` — with no
`position_to_*` counterpart. Both methods apply the same pure rotation
(via `dcm()`/`dcm().inverse()`) to any `Vector<3>`, whether it represents a
free vector (velocity, acceleration) or an absolute position.

**Why:** `NedEcefFrame` (spec 6 DD-4) needed a free-vector/position split
specifically because NED and ECEF have *different* origins (a chosen
surface point vs. Earth's center) — folding in a translation for a
free-vector input would silently corrupt the result. ECEF and ECI, under
EDD-7's simplified model, share the same origin (Earth's center) at all
times: there is no translation component to conditionally apply, so the
footgun DD-4 exists to prevent in spec 6 does not exist here. A single
rotation pair is therefore both sufficient and correct — adding a
`position_to_*` pair that behaves identically to `rotate_to_*` would be
redundant API surface with no behavioral difference to justify it.

**Alternatives rejected:** Mirroring spec 6's four-method split
(`rotate_to_eci`/`rotate_to_ecef`/`position_to_eci`/`position_to_ecef`) for
API consistency across both frame-pair types — rejected; the split exists
in spec 6 to prevent a real bug (dropping/adding a translation
incorrectly), and copying it here where no translation exists at all would
only add two methods that are byte-for-byte identical to their
`rotate_to_*` counterparts, misleadingly implying a distinction that is not
real.

### DD-3: `kEarthRotationRateRadPerSec` is a public named constant in the header

**Choice:** `inline constexpr double kEarthRotationRateRadPerSec =
7.2921150e-5;` (radians/second, Earth's mean rotation rate per EDD-7) is
declared in `gnc::frames` in `ecef_eci.hpp`, not hidden as a private
implementation detail.

**Why:** Per the user's explicit choice during spec planning. Unlike
`NedEcefFrame`'s WGS84 constants (spec 6, kept private since geodetic
conversion is meant to be used only through `GeodeticPosition`/
`geodetic_to_ecef()`), the rotation rate here is the one piece of physical
data this entire spec's behavior is defined by — exposing it lets a
consumer/test independently compute `theta` for a given `elapsed_s` (e.g.
to derive the exact quarter-rotation `elapsed_s` used in this spec's own
Acceptance Criteria) without duplicating the literal `7.2921150e-5` value
in their own code.

**Alternatives rejected:** A private, `.cpp`-file-only constant mirroring
spec 6's WGS84 constants — rejected by explicit user choice; loses the
ability for a caller to compute `theta` independently.

### DD-4: No default/identity constructor conflict — `elapsed_s == 0.0` is a genuine, principled identity, unlike `NedEcefFrame`

**Choice:** `EcefEciFrame()` (default constructor) and
`EcefEciFrame::identity()` (static factory) both construct the frame at
`elapsed_s = 0.0`, i.e. `dcm()` equal to `DCM::identity()`. This is
distinct from `NedEcefFrame`'s DD-6 (spec 6), which has *no* default
constructor because no geodetic reference point is more "default" than any
other.

**Why:** EDD-7 explicitly defines ECI as aligned with ECEF *at* the
reference epoch — `elapsed_s = 0.0` is not an arbitrary choice among many
equally valid candidates (unlike `NedEcefFrame`'s reference-point problem);
it is the one point this epic's own simplified-ECI definition names as the
frames' alignment instant. This makes `elapsed_s = 0.0` a true identity
case in the same sense `DCM::identity()` and `BodyNedAttitude::identity()`
are, so the epic's usual "identity/default constructor" pattern (noted as
absent from `NedEcefFrame` specifically because it doesn't apply there)
applies here without modification.

**Alternatives rejected:** Following `NedEcefFrame`'s no-default-constructor
precedent uniformly across all of specs 5-7 for stylistic consistency —
rejected; `NedEcefFrame`'s omission is a direct consequence of geodetic
reference points having no canonical default, a constraint that does not
hold for `EcefEciFrame`'s `elapsed_s`.

## Technical Approach

### Files

- `include/gnc/frames/ecef_eci.hpp` — new header, `gnc::frames` namespace.
- `src/ecef_eci.cpp` — new implementation file.
- `tests/test_ecef_eci.cpp` — new test executable.

### Signature

```cpp
// include/gnc/frames/ecef_eci.hpp
#pragma once

#include "gnc/frames/dcm.hpp"
#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Earth's mean rotation rate, radians/second, per epic-05 EDD-7. See DD-3.
inline constexpr double kEarthRotationRateRadPerSec = 7.2921150e-5;

// Relates ECEF to a simplified Earth-Centered-Inertial (ECI) frame, aligned
// with ECEF at elapsed_s == 0 and related to it purely by Earth's mean
// rotation rate about the Z-axis (EDD-7) -- no precession, nutation, polar
// motion, or UT1-UTC correction. Wraps the passive ECEF->ECI DCM (DD-1).
// ECEF and ECI share the same origin in this model, so this type is pure
// rotation only -- no position/free-vector split (DD-2).
class EcefEciFrame
{
public:
    // elapsed_s == 0: ECI aligned with ECEF (identity rotation). See DD-4.
    EcefEciFrame();

    static EcefEciFrame identity();

    // elapsed_s: seconds elapsed since the reference epoch (elapsed_s == 0,
    // where ECI is defined to align with ECEF, per EDD-7). May be negative
    // (time before the epoch) or any magnitude; always succeeds (DD-1).
    explicit EcefEciFrame(double elapsed_s);

    // ECEF-frame vector -> ECI-frame vector. See DD-1, DD-2.
    gnc::math::Vector<3> rotate_to_eci(
        const gnc::math::Vector<3>& v_ecef) const;

    // ECI-frame vector -> ECEF-frame vector, via dcm().inverse(). See DD-2.
    gnc::math::Vector<3> rotate_to_ecef(
        const gnc::math::Vector<3>& v_eci) const;

    // Underlying ECEF->ECI DCM, for composing with NedEcefFrame::dcm()
    // (spec 6) per EDD-2.
    DCM dcm() const;

    // elapsed_s as given to the constructor.
    double elapsed_seconds() const;

private:
    double elapsed_s_;
    DCM ecef_to_eci_;
};

}  // namespace gnc::frames
```

### Implementation notes (`src/ecef_eci.cpp`)

```
EcefEciFrame()                    : elapsed_s_(0.0), ecef_to_eci_(DCM::identity())

identity() -> EcefEciFrame()

EcefEciFrame(elapsed_s):                                           // DD-1
    elapsed_s_ = elapsed_s;
    theta = kEarthRotationRateRadPerSec * elapsed_s;
    c = cos(theta); s = sin(theta);
    Matrix<3,3> m;
    m(0,0) = c;    m(0,1) = -s;   m(0,2) = 0.0;
    m(1,0) = s;    m(1,1) =  c;   m(1,2) = 0.0;
    m(2,0) = 0.0;  m(2,1) = 0.0;  m(2,2) = 1.0;
    ecef_to_eci_ = DCM::from_matrix(m).value();   // provably orthonormal, DD-1

rotate_to_eci(v_ecef) const:
    return ecef_to_eci_.rotate(v_ecef);                             // DD-1, DD-2

rotate_to_ecef(v_eci) const:
    return ecef_to_eci_.inverse().rotate(v_eci);                    // DD-2

dcm() const:
    return ecef_to_eci_;

elapsed_seconds() const:
    return elapsed_s_;
```

### CMakeLists.txt edits

By the time this spec is implemented, spec 2 must already be landed
(`src/dcm.cpp`, `test_dcm`). Add `src/ecef_eci.cpp` to
`add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    src/dcm.cpp
    src/ecef_eci.cpp
)
```

(Sources for any of specs 1, 3, 4, 5, 6 that have also landed by then are
omitted above since this spec's code does not depend on them; the actual
list at implementation time includes whatever has already landed per the
epic's table order.)

Add a new test executable and CTest entry, mirroring the existing
`test_dcm` pattern:

```cmake
add_executable(
    test_ecef_eci
    tests/test_ecef_eci.cpp
)

target_link_libraries(
    test_ecef_eci
    PRIVATE
        gnc
)

add_test(
    NAME ecef_eci_test
    COMMAND test_ecef_eci
)
```

### Connection to existing code

`ecef_eci.hpp`/`ecef_eci.cpp` include `gnc/frames/dcm.hpp` (spec 2, for
`DCM`, `DCM::identity()`, `DCM::from_matrix()`, `DCM::rotate()`,
`DCM::inverse()`) and `gnc/math/linalg.hpp` (epic-04 spec 1, for
`Vector<3>`/`Matrix<3,3>`). Per the Problem section, this spec does not
include or depend on `gnc/frames/geodetic.hpp` or `gnc/frames/ned_ecef.hpp`
(spec 6), `gnc/frames/quaternion.hpp` (spec 1), `quaternion_dcm.hpp` (spec
3), `euler_angles.hpp` (spec 4), or `body_ned.hpp` (spec 5) — this spec's
implementation depends only on spec 2.

## Constraints

- Must live in the `gnc::frames` namespace per `CLAUDE.md` and epic-05's
  metadata (`Namespace path: include/gnc/frames/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md).
  Full IAU-precision ECI (precession, nutation, polar motion, UT1-UTC),
  alternate ellipsoids/datums, and dedicated multi-hop convenience
  functions (e.g. a single `body_to_eci()`) are not in scope for this spec.
- `double` scalar precision, radians, and seconds throughout, per epic-04
  EDD-2 and this epic's existing radians convention.
- Must implement EDD-7's simplified Earth-rotation-only model exactly: no
  precession, nutation, polar motion, or UT1-UTC correction.
- `rotate_to_eci()`/`rotate_to_ecef()` must implement EDD-3's passive
  convention, exactly as specified in DD-1.
- Every operation in this spec is total — `EcefEciFrame`'s constructor and
  all methods return plain values, never `std::optional`, for any finite
  `elapsed_s` (including negative or very large values), per DD-1's
  provably-orthonormal-by-construction reasoning.
- Storage must use `gnc::math::Vector<3>`/`gnc::math::Matrix<3,3>` and
  `DCM` directly where applicable, per epic-05 EDD-1/EDD-2.
- Must not modify `include/gnc/frames/dcm.hpp` or any other already-approved
  spec-05 header.

## Acceptance Criteria

- `EcefEciFrame()` and `EcefEciFrame::identity()` both have `dcm().matrix()`
  equal to `gnc::math::Matrix<3,3>::Identity()` (within 1e-9 per element),
  and `elapsed_seconds() == 0.0`.
- `EcefEciFrame::identity().rotate_to_eci(v)` and `.rotate_to_ecef(v)` both
  return a value equal to `v` (within 1e-9) for at least one non-trivial
  `v` (e.g. `{1.0, 2.0, 3.0}`).
- For `elapsed_s = (M_PI / 2.0) / kEarthRotationRateRadPerSec` (a
  quarter-Earth-rotation), `EcefEciFrame(elapsed_s).rotate_to_eci({1.0, 0.0,
  0.0})` returns a `Vector<3>` within 1e-6 of `{0.0, 1.0, 0.0}` — a 90°
  rotation about Z, matching the epic's own worked acceptance criterion
  ("a quarter-Earth-rotation elapsed time matches a 90° rotation about
  Z").
- For the same `elapsed_s`, `EcefEciFrame(elapsed_s).rotate_to_ecef({0.0,
  1.0, 0.0})` returns a `Vector<3>` within 1e-6 of `{1.0, 0.0, 0.0}` (the
  reverse of the previous criterion).
- `EcefEciFrame(elapsed_s).dcm().is_orthonormal()` is `true` for at least
  three distinct `elapsed_s` values (e.g. `0.0`, a quarter-rotation, and a
  large arbitrary value such as `1.0e7`) — confirms DD-1's
  provably-orthonormal-by-construction claim holds in practice.
- For a non-trivial `elapsed_s` (e.g. `1234.5`) and test vector `v = {2.0,
  -1.0, 0.5}`, `frame.rotate_to_ecef(frame.rotate_to_eci(v))` equals `v`
  within 1e-9 (round trip).
- For `elapsed_s = -1234.5` (time before the epoch) and the same `v`,
  `EcefEciFrame(elapsed_s).rotate_to_eci(v)` is well-defined (no crash, no
  NaN component) and `rotate_to_ecef(rotate_to_eci(v))` equals `v` within
  1e-9 — demonstrates negative `elapsed_s` is handled uniformly, per DD-1.
- `EcefEciFrame(elapsed_s).elapsed_seconds()` equals `elapsed_s` exactly,
  for `elapsed_s = 42.0`.

## Testing Requirements

`tests/test_ecef_eci.cpp`, using plain `assert()` and a `nearly_equal
(double, double, double tol)` helper plus a `vectors_nearly_equal` helper,
mirroring `test_dcm.cpp`'s/`test_ned_ecef.cpp`'s. Two named tolerances:
`kAngleTol = 1e-9` (radians, unitless direction components, dimensionless
round-trip checks) and `kRotationTol = 1e-6` (looser tolerance for the
worked quarter-rotation checks, since `elapsed_s` for those is itself
computed from `M_PI` and `kEarthRotationRateRadPerSec`, compounding
floating-point error beyond the tighter `1e-9`).

1. **Default/identity construction:** assert `EcefEciFrame()` and
   `EcefEciFrame::identity()` both yield `dcm().matrix()` equal to
   `Matrix<3,3>::Identity()` and `elapsed_seconds() == 0.0`.
2. **Identity `rotate_to_eci()`/`rotate_to_ecef()` are no-ops:**
   `EcefEciFrame::identity().rotate_to_eci({1.0, 2.0, 3.0})` and
   `.rotate_to_ecef({1.0, 2.0, 3.0})`; assert both equal `{1.0, 2.0, 3.0}`.
3. **Quarter-rotation worked example, ECEF→ECI:** for `elapsed_s = (M_PI /
   2.0) / kEarthRotationRateRadPerSec`, assert
   `EcefEciFrame(elapsed_s).rotate_to_eci({1.0, 0.0, 0.0})` is within
   `kRotationTol` of `{0.0, 1.0, 0.0}`.
4. **Quarter-rotation worked example, ECI→ECEF:** for the same
   `elapsed_s`, assert `EcefEciFrame(elapsed_s).rotate_to_ecef({0.0, 1.0,
   0.0})` is within `kRotationTol` of `{1.0, 0.0, 0.0}`.
5. **Orthonormality holds across `elapsed_s` values:** for `elapsed_s` in
   `{0.0, (M_PI / 2.0) / kEarthRotationRateRadPerSec, 1.0e7}`, assert
   `EcefEciFrame(elapsed_s).dcm().is_orthonormal()` is `true`.
6. **Round trip, positive `elapsed_s`:** for `elapsed_s = 1234.5` and `v =
   {2.0, -1.0, 0.5}`, assert `frame.rotate_to_ecef(frame.rotate_to_eci(v))`
   equals `v` within `kAngleTol`.
7. **Round trip, negative `elapsed_s`:** repeat test 6 with `elapsed_s =
   -1234.5`, asserting no NaN component appears in the intermediate
   `rotate_to_eci(v)` result and the round trip equals `v` within
   `kAngleTol`.
8. **`elapsed_seconds()` accessor:** assert `EcefEciFrame(42.0)
   .elapsed_seconds() == 42.0` exactly.
9. **`dcm()` accessor matches direct construction:** for `elapsed_s =
   1234.5`, assert `frame.rotate_to_eci(v)` equals `frame.dcm().rotate(v)`
   directly, for a test `v` — confirms `rotate_to_eci()` is exactly the
   composition it claims to be (DD-1), not an independently reimplemented
   formula.

## Out of Scope

- Full IAU-precision ECI (precession, nutation, polar motion, UT1-UTC
  corrections) — epic-05's explicit out-of-scope list; EDD-7 governs this
  spec's simplified model instead.
- A true astronomical reference epoch (e.g. J2000) or any calendar/date
  type — per the user's explicit choice, `elapsed_s` is a plain `double` in
  seconds since an arbitrary sim-start epoch; no epoch/date representation
  is introduced.
- `position_to_eci()`/`position_to_ecef()` or any translation-aware method
  pair — DD-2; ECEF and ECI share the same origin under EDD-7, so no such
  distinction exists for this spec to expose.
- Dedicated multi-hop convenience functions (e.g. a single `body_to_eci()`
  composing specs 5, 6, and this spec) — epic-05's scope boundary
  explicitly defers these; achievable by composing `BodyNedAttitude::dcm()`,
  `NedEcefFrame::dcm()`, and `EcefEciFrame::dcm()` via `DCM::compose()`,
  per EDD-2.
- `operator+`, `operator-`, or any other operator overload on
  `EcefEciFrame` — matches this epic's existing types' "named methods only"
  style.
- Any `assert()`- or exception-based error signaling, or `std::optional`
  return anywhere in this type — every operation here is total, per DD-1.
- Any dependency on `GeodeticPosition` or `NedEcefFrame` (spec 6) — per the
  Problem section, this spec's implementation depends only on spec 2
  (`DCM`).
