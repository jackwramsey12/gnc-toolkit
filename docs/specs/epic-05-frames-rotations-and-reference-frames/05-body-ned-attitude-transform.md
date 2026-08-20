# Body ↔ NED local-tangent-plane attitude transform

Status: Approved

## Problem

`gnc::frames` has `DCM` (spec 2), a passive rotation-matrix attitude
representation, but no dedicated way to express and use the specific
Body↔NED local-tangent-plane attitude transform this epic's scope names as
a distinct deliverable, separate from `DCM`'s general-purpose
construction/compose/rotate operations. This is spec 5 of
[epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md),
which depends only on spec 2 (`Status: Draft`, reopened for `DCM::inverse()`
per spec 2 DD-6 — this spec's implementation is blocked on spec 2's
re-approval and landing first, the same coordination stance spec 4 already
took on specs 1-3). It delivers `gnc::frames::BodyNedAttitude`: a small type
wrapping a `DCM` that represents the passive Body→NED transform, with named
methods to rotate a vector between the two frames and an accessor exposing
the underlying `DCM` for further composition — exactly what epic-05's scope
boundary lists for this spec ("Body ↔ NED local-tangent-plane attitude
transform"), no more.

Drift check: scope aligns with parent epic. `BodyNedAttitude` is a new type,
not explicitly named as such in the epic's scope line ("Body ↔ NED
local-tangent-plane attitude transform" reads naturally as either a function
pair or a type) — this was resolved as the user's explicit choice during
spec planning (Q3), not silent scope expansion, and stays within the single
bullet's intent: attitude-transform support between exactly these two
frames, nothing more. `DCM::inverse()` (spec 2 DD-6) is a retroactive
amendment to spec 2, not new work by this spec; see that spec's amendment
note.

## Design Decisions

### DD-1: `BodyNedAttitude` wraps a `DCM` representing the passive Body→NED transform

**Choice:** `BodyNedAttitude(const DCM& body_to_ned)` takes a `DCM` that
represents the passive transform *from* the vehicle body frame *to* the
local NED frame — i.e. `body_to_ned.rotate(v_body)` already yields `v_body`
expressed in NED coordinates. `to_ned()` is therefore the direct `rotate()`
call on the wrapped `DCM`; `to_body()` is the reverse direction (DD-3).

**Why:** Per the user's explicit choice during spec planning (Q1). This
matches the conventional GNC usage of "attitude" as the vehicle's
orientation relative to the local navigation frame (Titterton & Weston
style, already cited by EDD-3), and keeps `to_ned()` — the more commonly
used direction in practice (e.g. rotating a measured body-frame vector into
NED for navigation/guidance consumption) — a single direct method call with
no extra inversion step.

**Alternatives rejected:** Wrapping the NED→Body transform instead (making
`to_body()` the direct call) — rejected by explicit user choice.

### DD-2: A dedicated wrapper type, not free functions over a raw `DCM`

**Choice:** `BodyNedAttitude` is a distinct class with private `DCM`
storage and named methods (`to_ned()`, `to_body()`, `dcm()`), not a pair of
free functions (`body_to_ned(const DCM&, const Vector<3>&)` /
`ned_to_body(...)`) taking a raw `DCM` parameter.

**Why:** Per the user's explicit choice during spec planning (Q3). A raw
`DCM` carries no information about which direction it represents (DD-1's
Body→NED convention is otherwise enforced only by parameter-naming
discipline and doc comments) — wrapping it in a dedicated type makes a
caller's intent self-documenting in the type system and closes off the
class of bug where a NED→Body `DCM` is accidentally passed to a
"Body→NED" function and silently produces a wrong-direction result. This
extends the same "make an invalid/ambiguous state unrepresentable"
philosophy `DCM` itself already applies to non-orthonormal matrices (spec 2
DD-1), applied here to direction-ambiguity instead of
orthonormality-invalidity.

**Alternatives rejected:** Free functions taking a raw `DCM` — rejected by
explicit user choice; considered for consistency with spec 4's
`euler_conversions.hpp` free-function pattern, but that pattern converts
between already-fully-defined, self-describing types (`Quaternion`, `DCM`,
`EulerAngles`), not disambiguating a direction convention on a single
type, which is the actual problem here.

### DD-3: `to_body()` uses `dcm().inverse()`, reusing spec 2 DD-6 rather than transposing `matrix()` inline

**Choice:** `gnc::math::Vector<3> to_body(const gnc::math::Vector<3>& v_ned) const`
is implemented as `body_to_ned_.inverse().rotate(v_ned)`, using the
`DCM::inverse()` method added to spec 2 by DD-6 specifically to support this
spec.

**Why:** Per the user's explicit choice during spec planning (Q2, resolved
by amending spec 2 rather than choosing the alternative "transpose
`matrix()` inline in this spec's own `.cpp` file"). Keeps this spec's
implementation entirely in terms of `DCM`'s own named-method API
(`rotate()`, `inverse()`) rather than reaching past it into raw
`Matrix<3,3>` transpose algebra, consistent with spec 2 DD-3's
"named methods, not raw matrix algebra at call sites" style. This spec is
therefore blocked on spec 2's `DD-6` amendment being re-approved and
implemented, in addition to spec 2's original DD-1 through DD-5.

**Alternatives rejected:** `return body_to_ned_.matrix().transpose() * v_ned;`
computed directly in `body_ned.cpp` — rejected by explicit user choice; this
was the original proposal before the user chose to add `DCM::inverse()` to
spec 2 instead (see spec 2's amendment note and DD-6).

### DD-4: No validation at construction; constructor and all methods are total (no `std::optional`)

**Choice:** `BodyNedAttitude(const DCM& body_to_ned)` stores the given
`DCM` as-is, with no additional check. `to_ned()`, `to_body()`, and `dcm()`
all return plain values, never `std::optional`.

**Why:** `DCM` (spec 2 DD-1) already makes every constructible instance
orthonormal — there is no further invariant for `BodyNedAttitude` to
protect at construction time, the same "plain value carrier, no invariant
of its own" reasoning `EulerAngles` DD-1 already used for wrapping a
different already-validated-elsewhere representation. `to_body()`'s
`inverse()` call (DD-3) cannot fail (spec 2 DD-6), so there is no degenerate
case anywhere in this type's operations for EDD-5's `std::optional` policy
to apply to.

**Alternatives rejected:** A validated `from_dcm()` factory returning
`std::optional<BodyNedAttitude>` mirroring `DCM::from_matrix()` — rejected
because there is no failure condition to check; every `DCM` value that
exists is already a valid input, unlike `DCM::from_matrix()`'s raw
`Matrix<3,3>` input, which is not guaranteed orthonormal.

## Technical Approach

### Files

- `include/gnc/frames/body_ned.hpp` — new header, `gnc::frames` namespace.
- `src/body_ned.cpp` — new implementation file (concrete, non-templated
  class; the CLAUDE.md compile-time-dimensioned-template exception does not
  apply).
- `tests/test_body_ned.cpp` — new test executable.

### Signature

```cpp
// include/gnc/frames/body_ned.hpp
#pragma once

#include "gnc/frames/dcm.hpp"
#include "gnc/math/linalg.hpp"

namespace gnc::frames {

// Wraps a DCM representing the passive Body->NED local-tangent-plane
// attitude transform, per epic-05 EDD-3: to_ned() maps a vector's
// coordinates from the vehicle body frame into the local NED frame;
// to_body() maps the reverse direction. See DD-1.
class BodyNedAttitude
{
public:
    // Body frame aligned with NED (zero rotation).
    BodyNedAttitude();

    static BodyNedAttitude identity();

    // Wraps a DCM representing the passive Body->NED transform. Stored
    // as-is -- no additional validation, since DCM already guarantees
    // orthonormality (spec 2 DD-1). See DD-4.
    explicit BodyNedAttitude(const DCM& body_to_ned);

    // Body-frame vector -> NED-frame vector. See DD-1.
    gnc::math::Vector<3> to_ned(const gnc::math::Vector<3>& v_body) const;

    // NED-frame vector -> Body-frame vector, via dcm().inverse(). See DD-3.
    gnc::math::Vector<3> to_body(const gnc::math::Vector<3>& v_ned) const;

    // Underlying Body->NED DCM, for composing with later frame transforms
    // (spec 6/7) per EDD-2.
    DCM dcm() const;

private:
    DCM body_to_ned_;
};

}  // namespace gnc::frames
```

### Implementation notes (`src/body_ned.cpp`)

```
BodyNedAttitude()                         : body_to_ned_(DCM::identity())
BodyNedAttitude(const DCM& body_to_ned)   : body_to_ned_(body_to_ned)

identity() -> BodyNedAttitude()

to_ned(v_body) const:
    return body_to_ned_.rotate(v_body);          // DD-1

to_body(v_ned) const:
    return body_to_ned_.inverse().rotate(v_ned); // DD-3

dcm() const:
    return body_to_ned_;
```

### CMakeLists.txt edits

By the time this spec is implemented, spec 2 must already be re-approved
and implemented with DD-6's `inverse()` (`src/dcm.cpp`, `test_dcm`). This
spec adds `src/body_ned.cpp` to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    src/dcm.cpp
    src/body_ned.cpp
)
```

(Sources for any of specs 1, 3, 4 that have also landed by then — e.g.
`src/quaternion.cpp` — are omitted above since this spec does not depend on
them; the actual list at implementation time includes whatever has already
landed per the epic's table order.)

Add a new test executable and CTest entry, mirroring the existing
`test_dcm` pattern:

```cmake
add_executable(
    test_body_ned
    tests/test_body_ned.cpp
)

target_link_libraries(
    test_body_ned
    PRIVATE
        gnc
)

add_test(
    NAME body_ned_test
    COMMAND test_body_ned
)
```

### Connection to existing code

Includes `gnc/frames/dcm.hpp` (spec 2, as amended by DD-6) for `DCM`,
`DCM::identity()`, `DCM::rotate()`, and `DCM::inverse()`; and
`gnc/math/linalg.hpp` (epic-04 spec 1) for `Vector<3>`. Does not include
`gnc/frames/quaternion.hpp` (spec 1) or `gnc/frames/quaternion_dcm.hpp`
(spec 3) — per the epic's table, this spec depends only on spec 2. A caller
holding a `Quaternion` instead of a `DCM` converts it via spec 3's
`quaternion_to_dcm()` before constructing a `BodyNedAttitude`; this
satisfies epic-05's own Acceptance Criteria ("given a body attitude
expressed as either a DCM or a Quaternion") through composition with spec 3
rather than this spec depending on `Quaternion` directly.

## Constraints

- Must live in the `gnc::frames` namespace per `CLAUDE.md` and epic-05's
  metadata (`Namespace path: include/gnc/frames/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md).
  NED↔ECEF (spec 6) and ECEF↔ECI (spec 7) transforms, and any geodetic
  lat/lon/altitude handling, are not in scope for this spec.
- `double` scalar precision throughout, per epic-04 EDD-2.
- Must implement EDD-3's passive rotation convention exactly, via DD-1/DD-3:
  `to_ned()` is the direct `rotate()` call on the wrapped Body→NED `DCM`;
  `to_body()` uses `inverse().rotate()`.
- This spec's implementation is blocked on spec 2's DD-6 amendment
  (`DCM::inverse()`) being re-approved and landed first, in addition to
  spec 2's original DD-1 through DD-5 — see DD-3.
- Must not expose any Eigen-specific type through `BodyNedAttitude`'s public
  interface — only `DCM`, `gnc::math::Vector<3>` (both already-established
  toolkit types) appear in the public API.
- No `std::optional` anywhere in this type's public API — every operation
  is total, per DD-4.

## Acceptance Criteria

- `BodyNedAttitude()` and `BodyNedAttitude::identity()` both have
  `dcm().matrix()` equal to `gnc::math::Matrix<3,3>::Identity()` (within
  1e-9 per element).
- `BodyNedAttitude::identity().to_ned(v)` returns a value equal to `v`
  (within 1e-9) for at least one non-trivial `v` (e.g. `{1.0, 2.0, 3.0}`).
- `BodyNedAttitude::identity().to_body(v)` likewise returns a value equal
  to `v` (within 1e-9) for the same test `v`.
- For `attitude = BodyNedAttitude(DCM::from_axis_angle({0.0, 0.0, 1.0},
  M_PI / 2.0).value())`, `attitude.to_ned({1.0, 0.0, 0.0})` returns a value
  within 1e-9 of `{0.0, -1.0, 0.0}` (the same worked 90°-about-Z result
  spec 2 DD-2 pins down for `DCM::rotate()`, since `to_ned()` is a direct
  pass-through).
- For the same `attitude` and any test vector `v` (e.g. `{2.0, -1.0,
  0.5}`), `attitude.to_body(attitude.to_ned(v))` equals `v` within 1e-9
  (round trip via `DCM::inverse()`).
- For the same `attitude` and `v`, `attitude.to_ned(attitude.to_body(v))`
  equals `v` within 1e-9 (round trip in the other order).
- `BodyNedAttitude(d).dcm().matrix()` equals `d.matrix()` (within 1e-9 per
  element) for `d = DCM::from_axis_angle({0.0, 1.0, 0.0}, 1.234).value()` —
  the `dcm()` accessor returns exactly what was passed to the constructor.

## Testing Requirements

All in `tests/test_body_ned.cpp`, using plain `assert()` and a
`nearly_equal(double, double, double tol = 1e-9)` helper plus a
`vectors_nearly_equal`/`matrices_nearly_equal` helper, mirroring
`test_dcm.cpp`'s:

1. **Default/identity construction:** assert `BodyNedAttitude()` and
   `BodyNedAttitude::identity()` both yield `dcm().matrix()` equal to
   `Matrix<3,3>::Identity()`.
2. **Identity `to_ned()`/`to_body()` are no-ops:**
   `BodyNedAttitude::identity().to_ned({1.0, 2.0, 3.0})` and
   `.to_body({1.0, 2.0, 3.0})`; assert both equal `{1.0, 2.0, 3.0}`.
3. **`dcm()` accessor round-trip:** for `d = DCM::from_axis_angle({0.0,
   1.0, 0.0}, 1.234).value()`, assert `BodyNedAttitude(d).dcm().matrix()`
   equals `d.matrix()`.
4. **`to_ned()` worked 90°-about-Z example:** `attitude =
   BodyNedAttitude(DCM::from_axis_angle({0.0, 0.0, 1.0}, M_PI /
   2.0).value())`; assert `attitude.to_ned({1.0, 0.0, 0.0})` is within
   tolerance of `{0.0, -1.0, 0.0}`.
5. **`to_body()` is the inverse of `to_ned()`:** for `attitude` from test 4
   and `v = {2.0, -1.0, 0.5}`, assert `attitude.to_body(attitude.to_ned(v))`
   equals `v`.
6. **`to_ned()` is the inverse of `to_body()`:** for the same `attitude`
   and `v`, assert `attitude.to_ned(attitude.to_body(v))` equals `v`.
7. **`to_body()` matches `dcm().inverse().rotate()` directly:** for
   `attitude` from test 4 and `v = {1.0, 0.0, 0.0}`, assert
   `attitude.to_body(v)` equals `attitude.dcm().inverse().rotate(v)` —
   confirms DD-3's implementation is exactly the composition it claims to
   be, not an independently reimplemented formula.

## Out of Scope

- NED↔ECEF transform, geodetic lat/lon/altitude ↔ ECEF conversion (spec 6),
  and ECEF↔ECI transform (spec 7).
- Any Quaternion-based constructor or accessor on `BodyNedAttitude` — per
  the epic's table this spec depends only on spec 2 (`DCM`); a caller with
  a `Quaternion` converts via spec 3's `quaternion_to_dcm()` first.
- Dedicated multi-hop composition helpers (e.g. a single `body_to_ecef()`
  or `body_to_eci()`) — epic-05's scope boundary explicitly defers these;
  achievable by composing `dcm()` with spec 6/7's DCMs directly via
  `DCM::compose()`, per EDD-2.
- `operator*`, `operator==`, or any other operator overload — matches
  `Quaternion`/`DCM`/`EulerAngles`' existing style of no operator overloads
  beyond what their own specs defined.
- Any `assert()`- or exception-based error signaling, or `std::optional`
  return anywhere in this type — DD-4; every operation here is total.
- Re-deriving or independently re-verifying `DCM::inverse()`'s transpose
  formula inside this spec — spec 2 DD-6 owns that; this spec only calls
  it.

## Notes

This spec's implementation is coupled to a change in an already-existing
spec: spec 2 (DCM) has been reopened (`Status: Draft`) and amended with
DD-6 (`DCM::inverse()`) specifically to support DD-3 above. Both spec 2's
amendment and this spec must be reviewed and approved together — approving
this spec alone without spec 2's DD-6 leaves `to_body()` referencing a
method that does not exist.
