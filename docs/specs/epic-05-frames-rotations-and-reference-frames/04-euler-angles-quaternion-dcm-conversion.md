# Euler angles (3-2-1) ↔ Quaternion/DCM conversion

Status: Approved

## Problem

`gnc::frames` has `Quaternion` (spec 1), `DCM` (spec 2), and a conversion
between them (spec 3), but no way to construct an attitude from, or extract
one as, the human-readable 3-2-1 (yaw-pitch-roll) Euler angle convention
that EDD-4 names as this epic's aerospace convention. This is spec 4 of
[epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md),
depending on spec 1, spec 2, and spec 3 (all `Status: Approved`, not yet
implemented in code as of this writing — this spec's implementation is
blocked on theirs landing first, the same coordination stance spec 3 already
took on specs 1/2). It delivers the `EulerAngles` type and four conversion
functions — `euler_to_dcm`, `dcm_to_euler`, `euler_to_quaternion`,
`quaternion_to_euler` — exactly what epic-05's scope boundary lists for this
spec ("Euler angle (3-2-1 aerospace) ↔ Quaternion/DCM conversion"), no more.

Drift check: scope aligns with parent epic. No drift detected.

## Design Decisions

### DD-1: `EulerAngles` is a dedicated class, not a plain struct; stores `[yaw, pitch, roll]` as-is, no validation or wrapping

**Choice:** `gnc::frames::EulerAngles` has private `double` storage and
`yaw()`, `pitch()`, `roll()` accessors, constructed via `EulerAngles(double
yaw_rad, double pitch_rad, double roll_rad)` (argument order matches
EDD-4's 3-2-1 naming order) and `static EulerAngles zero()` (all three
angles 0.0; `EulerAngles()` default-constructs to the same). The
constructor stores the three values exactly as given — no range wrapping
(e.g. into `(-π, π]`) and no validation.

**Why:** Matches `Quaternion`/`DCM`'s established style (private storage +
accessors) for consistency across the epic's attitude types, per the user's
explicit choice during spec planning. Storing as-is (no wrapping) mirrors
`Quaternion`'s own raw constructor (spec 1 DD-1's "stores as-is, does NOT
normalize") — `EulerAngles` is a plain value carrier with no invariant to
protect at construction time, unlike `DCM` (spec 2 DD-1), which does
enforce one. `zero()`/default-construction mirrors `Quaternion::identity()`/
`DCM::identity()`'s "trivial constructible instance" convenience.

**Alternatives rejected:** A plain struct with public `yaw`/`pitch`/`roll`
fields — rejected by explicit user choice, in favor of consistency with
`Quaternion`/`DCM`'s accessor style.

### DD-2: `euler_to_dcm()` is built by composing three `DCM::from_axis_angle()` calls, not a hand-derived matrix formula; always succeeds

**Choice:** `DCM euler_to_dcm(const EulerAngles& e)` (not
`std::optional<DCM>`) is implemented as:

```
DCM::from_axis_angle({0,0,1}, e.yaw()).value()
    .compose(DCM::from_axis_angle({0,1,0}, e.pitch()).value())
    .compose(DCM::from_axis_angle({1,0,0}, e.roll()).value())
```

i.e. the passive transform for "rotate by yaw about Z, then by pitch about
the new Y, then by roll about the new X", built entirely from spec 2's
already-tested `from_axis_angle()`/`compose()` primitives. Each
`from_axis_angle()` call here uses a hardcoded unit basis vector as its
axis, so `axis.norm() < 1e-9` (spec 2 DD-2's only failure case) can never
trigger — the three `.value()` calls are therefore provably safe, not an
unchecked assumption.

**Why:** Reuses spec 2's already-approved, already-tested rotation-
composition primitives instead of hand-deriving and independently verifying
a new 9-element trigonometric matrix formula from scratch — the same
"don't re-derive what an approved unit already provides correctly"
reasoning spec 3 DD-1/DD-3 applied to `DCM`/`Quaternion`, per the user's
explicit choice during spec planning. Because `DCM::from_axis_angle()`
already implements EDD-3's passive convention (spec 2 DD-2) and
`DCM::compose()` already implements EDD-2's chain-composition rule (spec 2
DD-3), the resulting composed matrix is *by construction* the standard
aerospace 3-2-1 passive DCM (`C = C1(roll) · C2(pitch) · C3(yaw)`, the
Titterton & Weston convention EDD-3 already cites) — this was confirmed by
hand-expanding the composed matrix and checking it against that textbook
formula element-by-element during spec planning (see Technical Approach for
the resulting closed form, which `dcm_to_euler()`'s extraction in DD-3
depends on being correct). No input `EulerAngles` can make this fail, so it
returns a plain `DCM`, not `std::optional<DCM>`.

**Alternatives rejected:** A hand-derived 3×3 matrix formula written
directly into `euler_to_dcm()` — rejected by explicit user choice in favor
of composing already-tested primitives; would duplicate (and risk
diverging from) `DCM::from_axis_angle()`'s own transpose/passive-convention
logic. `std::optional<DCM>` return type for API symmetry with
`dcm_to_euler()` — rejected because there is no degenerate input case to
signal, mirroring spec 3 DD-4's reasoning for `dcm_to_quaternion()`.

### DD-3: `dcm_to_euler()` uses closed-form `asin`/`atan2` extraction; gimbal lock detected via `|cos(pitch)| < 1e-9`, signaled as `std::nullopt`

**Choice:** `std::optional<EulerAngles> dcm_to_euler(const DCM& dcm)` reads
`m = dcm.matrix()` and computes:

```
pitch = -asin(clamp(m(0,2), -1.0, 1.0))
if (std::fabs(std::cos(pitch)) < 1e-9) return std::nullopt;   // gimbal lock
yaw  = atan2(m(0,1), m(0,0))
roll = atan2(m(1,2), m(2,2))
return EulerAngles(yaw, pitch, roll)
```

`clamp` guards `asin`'s domain against a `m(0,2)` of e.g. `1.0000000001`
from floating-point round-off on an otherwise-valid DCM. This is the
closed-form inverse of DD-2's composed matrix (see Technical Approach for
the derivation and full element layout).

**Why:** `pitch = ±90°` (`m(0,2) = ∓1`, i.e. `cos(pitch) = 0`) is the
well-known 3-2-1 gimbal-lock singularity: `yaw` and `roll` become
individually indeterminate (only their sum or difference is recoverable),
so no single correct `EulerAngles` exists to return. Per EDD-5 and the
epic's own open question ("concrete numerical threshold... left to Spec 4
to decide"), this is signaled via `std::nullopt` rather than returning a
partially-arbitrary result, `assert()`ing, or throwing. `1e-9` matches the
threshold already used throughout this epic (`Quaternion::normalized()`
spec 1 DD-3, `DCM::is_orthonormal()` spec 2 DD-5) rather than introducing a
new, inconsistent tolerance, per the user's explicit choice.

**Alternatives rejected:** A looser `1e-6` threshold — considered, since
gimbal lock is a wider practical concern near `±90°` than a knife-edge
tolerance suggests, but rejected in favor of `1e-9` per the user's explicit
choice, for consistency with the rest of the epic; can be revisited later
if `±90°`-adjacent numerical instability proves to be a real problem in
practice. Returning a best-effort `EulerAngles` at gimbal lock (e.g. roll
forced to 0) instead of `std::nullopt` — rejected because it silently
produces one arbitrary answer out of infinitely many equally-valid ones,
exactly the kind of silent-degenerate-propagation EDD-5 exists to prevent.

### DD-4: `euler_to_quaternion()`/`quaternion_to_euler()` chain through `DCM` via specs 2/3's existing conversions — no independent quaternion-specific formula

**Choice:**

```cpp
Quaternion euler_to_quaternion(const EulerAngles& e) {
    return dcm_to_quaternion(euler_to_dcm(e));
}

std::optional<EulerAngles> quaternion_to_euler(const Quaternion& q) {
    auto dcm = quaternion_to_dcm(q);
    if (!dcm.has_value()) return std::nullopt;
    return dcm_to_euler(dcm.value());
}
```

`euler_to_quaternion()` always succeeds (returns a plain `Quaternion`, not
`std::optional`) since both `euler_to_dcm()` (DD-2) and `dcm_to_quaternion()`
(spec 3 DD-4) always succeed. `quaternion_to_euler()` returns
`std::nullopt` for either of two reasons: `q`'s magnitude is below `1e-9`
(propagated from `quaternion_to_dcm()`, spec 3 DD-3), or the resulting
attitude is at gimbal lock (propagated from `dcm_to_euler()`, DD-3 above)
— both causes collapse to the same `std::nullopt`, with no way for a caller
to distinguish which occurred from the return value alone.

**Why:** Per the user's explicit choice during spec planning: reusing
specs 2/3's already-approved, already-tested `DCM`⇄`Quaternion` conversion
means this spec never has to hand-derive or independently verify a second,
quaternion-specific 3-2-1 extraction/construction formula that could
silently drift from the DCM-based one — `EulerAngles` always means exactly
the same physical attitude whether reached via `DCM` or `Quaternion`, by
construction. This is consistent with EDD-2's stance that `DCM` is the
epic's canonical representation for composition; here it is also the
canonical intermediate for `EulerAngles` conversion. Collapsing both
failure causes into one `std::nullopt` (rather than a richer status/error
type) is consistent with EDD-5's `std::optional`-only policy and every
other fallible operation in this epic, none of which distinguish *why* a
`std::nullopt` occurred.

**Alternatives rejected:** Independent direct quaternion↔Euler formulas
(e.g. `atan2`/`asin` expressions in terms of `q`'s components directly) —
rejected by explicit user choice; more trigonometric code to write and
verify by hand for no behavioral difference from chaining through the
already-correct `DCM` path. A richer return type distinguishing
"zero-magnitude input" from "gimbal lock" — rejected as unnecessary
complexity beyond what any consumer in this epic requires; a caller who
needs the distinction can call `quaternion_to_dcm()` and `dcm_to_euler()`
separately.

### DD-5: New type in its own header; conversions in a separate header — mirrors spec 1/2 (type) + spec 3 (conversion) file separation

**Choice:** `EulerAngles` lives in `include/gnc/frames/euler_angles.hpp`
(type only, no conversion functions). The four conversion functions live in
a separate `include/gnc/frames/euler_conversions.hpp`, as free functions
(not static methods on `EulerAngles`, `Quaternion`, or `DCM`).

**Why:** Mirrors this epic's established pattern: specs 1/2 each define one
attitude type in its own header with no cross-dependency, and spec 3 adds
conversions as a separate unit that includes both without modifying either
already-approved header. Following the same shape here means
`euler_angles.hpp` has no dependency on `quaternion.hpp`/`dcm.hpp` (a
consumer who only wants the `EulerAngles` value type pulls in nothing else),
and `euler_conversions.hpp` — like `quaternion_dcm.hpp` — is the one unit in
the epic allowed to depend on multiple other frames headers at once, per
the user's explicit choice during spec planning. Free functions (not static
factories on the existing types) avoids touching `quaternion.hpp`, `dcm.hpp`,
or `quaternion_dcm.hpp` — all three already `Approved` — for the same
circular-include-avoidance reason spec 3 DD-1 gave.

**Alternatives rejected:** A single combined `euler_angles.hpp` with both
the type and all four conversions — rejected by explicit user choice, in
favor of consistency with the established type/conversion-unit separation.
Static factory methods (`Quaternion::from_euler()`,
`DCM::from_euler()`, etc.) — rejected for the same circular-include and
already-approved-header reasons spec 3 DD-1 gave.

## Technical Approach

### Files

- `include/gnc/frames/euler_angles.hpp` — new header, `gnc::frames`
  namespace; the `EulerAngles` type only.
- `src/euler_angles.cpp` — new implementation file (concrete,
  non-templated class; the CLAUDE.md compile-time-dimensioned-template
  exception does not apply).
- `tests/test_euler_angles.cpp` — new test executable for the type.
- `include/gnc/frames/euler_conversions.hpp` — new header, `gnc::frames`
  namespace; the four conversion functions.
- `src/euler_conversions.cpp` — new implementation file.
- `tests/test_euler_conversions.cpp` — new test executable for the
  conversions.

### Signatures

```cpp
// include/gnc/frames/euler_angles.hpp
#pragma once

namespace gnc::frames {

// 3-2-1 (yaw-pitch-roll) aerospace Euler angle attitude representation, in
// radians, per epic-05 EDD-4. Represents the same passive (frame-to-frame
// coordinate) rotation convention as Quaternion/DCM per EDD-3: applying the
// intrinsic sequence "rotate by yaw about Z, then by pitch about the new Y,
// then by roll about the new X" maps a vector's coordinates from the old
// frame into the new frame. See euler_conversions.hpp for conversion to/from
// Quaternion and DCM.
class EulerAngles
{
public:
    // Zero rotation: yaw = pitch = roll = 0.0.
    EulerAngles();

    // Stores the given angles (radians) as-is -- does NOT wrap or validate.
    EulerAngles(double yaw_rad, double pitch_rad, double roll_rad);

    static EulerAngles zero();

    double yaw() const;
    double pitch() const;
    double roll() const;

private:
    double yaw_;
    double pitch_;
    double roll_;
};

}  // namespace gnc::frames
```

```cpp
// include/gnc/frames/euler_conversions.hpp
#pragma once

#include <optional>

#include "gnc/frames/dcm.hpp"
#include "gnc/frames/euler_angles.hpp"
#include "gnc/frames/quaternion.hpp"

namespace gnc::frames {

// Converts EulerAngles to the equivalent passive DCM by composing three
// single-axis DCM::from_axis_angle() rotations (Z, then Y, then X). Always
// succeeds -- see DD-2.
DCM euler_to_dcm(const EulerAngles& e);

// Converts a DCM to the equivalent EulerAngles via closed-form asin/atan2
// extraction. Returns std::nullopt at gimbal lock (pitch = +-90 deg,
// detected as |cos(pitch)| < 1e-9) -- see DD-3.
std::optional<EulerAngles> dcm_to_euler(const DCM& dcm);

// Converts EulerAngles to the equivalent Quaternion by chaining
// euler_to_dcm() then dcm_to_quaternion(). Always succeeds -- see DD-4.
Quaternion euler_to_quaternion(const EulerAngles& e);

// Converts a Quaternion to the equivalent EulerAngles by chaining
// quaternion_to_dcm() then dcm_to_euler(). Returns std::nullopt if q's
// magnitude is below 1e-9 (Quaternion::normalized()'s threshold) or if the
// resulting attitude is at gimbal lock -- see DD-4. The two causes are not
// distinguishable from the return value alone.
std::optional<EulerAngles> quaternion_to_euler(const Quaternion& q);

}  // namespace gnc::frames
```

### Implementation notes (`src/euler_angles.cpp`)

```
EulerAngles()                         : yaw_(0.0), pitch_(0.0), roll_(0.0)
EulerAngles(yaw, pitch, roll)         : yaw_(yaw), pitch_(pitch), roll_(roll)

zero()  -> EulerAngles()

yaw()/pitch()/roll()  -> yaw_ / pitch_ / roll_
```

### Implementation notes (`src/euler_conversions.cpp`)

```
#include "gnc/frames/euler_conversions.hpp"

#include "gnc/frames/quaternion_dcm.hpp"

#include <cmath>
#include <algorithm>

euler_to_dcm(e):
    DCM r_yaw   = DCM::from_axis_angle({0.0, 0.0, 1.0}, e.yaw()).value();
    DCM r_pitch = DCM::from_axis_angle({0.0, 1.0, 0.0}, e.pitch()).value();
    DCM r_roll  = DCM::from_axis_angle({1.0, 0.0, 0.0}, e.roll()).value();
    // .value() is safe -- each axis is a hardcoded unit vector, so
    // from_axis_angle()'s only failure case (axis.norm() < 1e-9) can never
    // trigger. See DD-2.
    return r_yaw.compose(r_pitch).compose(r_roll);

    // Resulting matrix m = euler_to_dcm(e).matrix() (per DD-2's derivation,
    // phi=roll, theta=pitch, psi=yaw, c=cos, s=sin):
    //   m(0,0) =  c(theta) c(psi)
    //   m(0,1) =  c(theta) s(psi)
    //   m(0,2) = -s(theta)
    //   m(1,0) =  s(phi) s(theta) c(psi) - c(phi) s(psi)
    //   m(1,1) =  s(phi) s(theta) s(psi) + c(phi) c(psi)
    //   m(1,2) =  s(phi) c(theta)
    //   m(2,0) =  c(phi) s(theta) c(psi) + s(phi) s(psi)
    //   m(2,1) =  c(phi) s(theta) s(psi) - s(phi) c(psi)
    //   m(2,2) =  c(phi) c(theta)

dcm_to_euler(dcm):
    auto m = dcm.matrix();
    double m02 = std::clamp(m(0, 2), -1.0, 1.0);
    double pitch = -std::asin(m02);
    if (std::fabs(std::cos(pitch)) < 1e-9) return std::nullopt;   // DD-3
    double yaw  = std::atan2(m(0, 1), m(0, 0));
    double roll = std::atan2(m(1, 2), m(2, 2));
    return EulerAngles(yaw, pitch, roll);

euler_to_quaternion(e):
    return dcm_to_quaternion(euler_to_dcm(e));         // DD-4

quaternion_to_euler(q):
    auto dcm = quaternion_to_dcm(q);
    if (!dcm.has_value()) return std::nullopt;
    return dcm_to_euler(dcm.value());                  // DD-4
```

### CMakeLists.txt edits

By the time this spec is implemented, specs 1-3 must already be implemented
and registered (`src/quaternion.cpp`, `src/dcm.cpp`,
`src/quaternion_dcm.cpp`, `test_quaternion`, `test_dcm`,
`test_quaternion_dcm`). This spec adds `src/euler_angles.cpp` and
`src/euler_conversions.cpp` to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    src/quaternion.cpp
    src/dcm.cpp
    src/quaternion_dcm.cpp
    src/euler_angles.cpp
    src/euler_conversions.cpp
)
```

Add two new test executables and CTest entries, mirroring the existing
`test_quaternion_dcm` pattern:

```cmake
add_executable(
    test_euler_angles
    tests/test_euler_angles.cpp
)

target_link_libraries(
    test_euler_angles
    PRIVATE
        gnc
)

add_test(
    NAME euler_angles_test
    COMMAND test_euler_angles
)

add_executable(
    test_euler_conversions
    tests/test_euler_conversions.cpp
)

target_link_libraries(
    test_euler_conversions
    PRIVATE
        gnc
)

add_test(
    NAME euler_conversions_test
    COMMAND test_euler_conversions
)
```

### Connection to existing code

`euler_angles.hpp` has no dependency on any other `gnc::frames` header.
`euler_conversions.hpp` includes `gnc/frames/euler_angles.hpp`,
`gnc/frames/dcm.hpp` (spec 2), and `gnc/frames/quaternion.hpp` (spec 1);
`src/euler_conversions.cpp` additionally includes
`gnc/frames/quaternion_dcm.hpp` (spec 3) for `quaternion_to_dcm()`/
`dcm_to_quaternion()`. Uses `DCM::from_axis_angle()`, `DCM::compose()`,
`DCM::matrix()` (spec 2) and `Quaternion` only via spec 3's conversions —
does not modify `quaternion.hpp`, `dcm.hpp`, or `quaternion_dcm.hpp`.

## Constraints

- Must live in the `gnc::frames` namespace per `CLAUDE.md` and epic-05's
  metadata (`Namespace path: include/gnc/frames/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-05](../../epics/epic-05-frames-rotations-and-reference-frames.md).
  Body/NED/ECEF/ECI frame transforms (specs 5-7) are not in scope for this
  spec.
- Must not modify `include/gnc/frames/quaternion.hpp`,
  `include/gnc/frames/dcm.hpp`, or `include/gnc/frames/quaternion_dcm.hpp`
  (DD-5) — all three are already `Approved`.
- `double` scalar precision, angles in radians throughout, per epic-04
  EDD-2 and this epic's existing `angle_rad` convention
  (`DCM::from_axis_angle`).
- Must implement EDD-4's 3-2-1 (yaw-Z, pitch-Y, roll-X) intrinsic rotation
  sequence exactly, and EDD-3's passive rotation convention exactly, as
  derived in DD-2/DD-3.
- `dcm_to_euler()` and `quaternion_to_euler()` must never `assert()`,
  throw, or return an unchecked/arbitrary result at gimbal lock or on a
  zero-magnitude quaternion input — both return `std::nullopt` per EDD-5
  and DD-3/DD-4.
- Must not expose any Eigen type through either new header's public
  interface — only `EulerAngles`, `Quaternion`, `DCM`, and `std::optional`
  appear in the public API, consistent with specs 1-3's own constraint.

## Acceptance Criteria

- `EulerAngles()` and `EulerAngles::zero()` both have `yaw() == 0.0`,
  `pitch() == 0.0`, `roll() == 0.0` (within 1e-9).
- `EulerAngles(0.3, -0.2, 1.1)` has `yaw() == 0.3`, `pitch() == -0.2`,
  `roll() == 1.1` (within 1e-9) — construction does not wrap or validate.
- `euler_to_dcm(EulerAngles::zero())` returns a value whose `matrix()`
  equals `gnc::math::Matrix<3,3>::Identity()` (within 1e-9 per element).
- `euler_to_dcm(EulerAngles(M_PI / 2.0, 0.0, 0.0))` (yaw-only 90°) returns a
  value whose `matrix()` equals
  `DCM::from_axis_angle({0,0,1}, M_PI/2).value().matrix()` within 1e-9 per
  element; likewise for `EulerAngles(0.0, M_PI/2.0, 0.0)` against
  `from_axis_angle({0,1,0}, M_PI/2)`, and `EulerAngles(0.0, 0.0, M_PI/2.0)`
  against `from_axis_angle({1,0,0}, M_PI/2)`.
- `euler_to_dcm(EulerAngles(radians(30), radians(20), radians(10)))`
  returns a value whose `matrix()` equals, within 1e-9 per element:
  ```
  [[ 0.813797681349,  0.469846310393, -0.342020143326],
   [-0.440969610530,  0.882564119259,  0.163175911167],
   [ 0.378522306370,  0.018028311236,  0.925416578398]]
  ```
  and `.rotate({1.0, 0.0, 0.0})` is within 1e-9 of
  `{0.813797681349, -0.440969610530, 0.378522306370}`.
- `dcm_to_euler(euler_to_dcm(EulerAngles(radians(30), radians(20),
  radians(10))).value_or(...))` — i.e. round-tripping the same angles
  through `dcm_to_euler(euler_to_dcm(e))` — returns a value within 1e-9 of
  `EulerAngles(radians(30), radians(20), radians(10))` on each of
  `yaw()`/`pitch()`/`roll()`.
- `dcm_to_euler(DCM::from_axis_angle({0,1,0}, M_PI/2.0).value())` (pure
  +90° pitch, gimbal lock) returns `std::nullopt`; likewise for
  `-M_PI/2.0`.
- `euler_to_quaternion(EulerAngles::zero())` returns a value equal to
  `Quaternion::identity()` (within 1e-9 on each component).
- `euler_to_quaternion(e)` for `e = EulerAngles(radians(30), radians(20),
  radians(10))` returns a value equal to
  `dcm_to_quaternion(euler_to_dcm(e))` within 1e-9 on each component
  (cross-checking DD-4's chained implementation is internally consistent).
- `quaternion_to_euler(Quaternion(0.0, 0.0, 0.0, 0.0))` returns
  `std::nullopt` (zero-magnitude propagated from `quaternion_to_dcm()`).
- `quaternion_to_euler(euler_to_quaternion(e))` for a non-gimbal-lock `e`
  (e.g. `EulerAngles(radians(30), radians(20), radians(10))`) returns a
  value within 1e-9 of `e` on each of `yaw()`/`pitch()`/`roll()`.

## Testing Requirements

`tests/test_euler_angles.cpp`, using plain `assert()`:

1. **Default/zero construction:** assert `EulerAngles()` and
   `EulerAngles::zero()` both yield `yaw()==0, pitch()==0, roll()==0`.
2. **Explicit construction, no wrapping:** `EulerAngles(0.3, -0.2, 1.1)`;
   assert `yaw()==0.3`, `pitch()==-0.2`, `roll()==1.1`.

`tests/test_euler_conversions.cpp`, using plain `assert()` and
`nearly_equal(double, double, double tol = 1e-9)` /
`matrices_nearly_equal`/`vectors_nearly_equal`/`quaternions_nearly_equal`
helpers mirroring `test_quaternion_dcm.cpp`'s, plus an
`eulers_nearly_equal(EulerAngles, EulerAngles, double tol = 1e-9)` helper
comparing `yaw()`/`pitch()`/`roll()` component-wise:

1. **`euler_to_dcm()` zero rotation is identity:**
   `euler_to_dcm(EulerAngles::zero())`; assert `matrix()` equals
   `Matrix<3,3>::Identity()`.
2. **`euler_to_dcm()` single-axis cross-checks against spec 2:** for each
   of yaw-only, pitch-only, roll-only `EulerAngles` at `M_PI/2.0`, assert
   `euler_to_dcm(...)`'s `matrix()` equals the corresponding
   `DCM::from_axis_angle(...)`'s `matrix()`.
3. **`euler_to_dcm()` worked multi-axis example:**
   `euler_to_dcm(EulerAngles(radians(30), radians(20), radians(10)))`;
   assert `matrix()` equals the 9-element matrix given in Acceptance
   Criteria (within tolerance), and `.rotate({1.0, 0.0, 0.0})` equals the
   given 3-element result.
4. **`dcm_to_euler()` round-trips the multi-axis example:**
   `dcm_to_euler(euler_to_dcm(e))` for `e` from test 3; assert the result
   `has_value()` and equals `e` via `eulers_nearly_equal`.
5. **`dcm_to_euler()` gimbal lock, both signs:**
   `dcm_to_euler(DCM::from_axis_angle({0,1,0}, M_PI/2.0).value())` and
   `dcm_to_euler(DCM::from_axis_angle({0,1,0}, -M_PI/2.0).value())`; assert
   both `!has_value()`.
6. **`dcm_to_euler()` non-gimbal-lock single-axis cross-check:**
   `dcm_to_euler(DCM::from_axis_angle({0,0,1}, M_PI/2.0).value())`; assert
   `has_value()` and result equals `EulerAngles(M_PI/2.0, 0.0, 0.0)`.
7. **`euler_to_quaternion()` zero rotation is identity:**
   `euler_to_quaternion(EulerAngles::zero())`; assert equals
   `Quaternion::identity()`.
8. **`euler_to_quaternion()` consistency with `euler_to_dcm()`+
   `dcm_to_quaternion()`:** for `e` from test 3, assert
   `euler_to_quaternion(e)` equals `dcm_to_quaternion(euler_to_dcm(e))`.
9. **`quaternion_to_euler()` zero-magnitude failure:**
   `quaternion_to_euler(Quaternion(0.0, 0.0, 0.0, 0.0))`; assert
   `!has_value()`.
10. **`quaternion_to_euler()` gimbal lock failure:**
    `quaternion_to_euler(dcm_to_quaternion(DCM::from_axis_angle({0,1,0},
    M_PI/2.0).value()))`; assert `!has_value()`.
11. **Quaternion round trip for a non-gimbal-lock case:**
    `quaternion_to_euler(euler_to_quaternion(e))` for `e` from test 3;
    assert `has_value()` and result equals `e` via `eulers_nearly_equal`.

## Out of Scope

- Body/NED/ECEF/ECI frame transforms — specs 5 through 7 of this epic.
- Range-wrapping or canonicalizing `EulerAngles`' constructor input (e.g.
  forcing `yaw` into `(-π, π]`) — DD-1; the constructor stores values as
  given. (`dcm_to_euler()`'s *output* is inherently in a fixed range as a
  consequence of the `asin`/`atan2` formula — see DD-3 — but that is a
  property of the extraction, not of construction.)
- A way for `quaternion_to_euler()`'s caller to distinguish a
  zero-magnitude-input failure from a gimbal-lock failure — DD-4; both
  collapse to the same `std::nullopt`.
- Best-effort or partial `EulerAngles` output at gimbal lock (e.g. an
  arbitrary roll/yaw split) — DD-3; the only gimbal-lock behavior is
  `std::nullopt`.
- Any Euler sequence other than 3-2-1 (yaw-pitch-roll) — fixed by EDD-4 for
  this whole epic.
- `operator==` or any other operator overload on `EulerAngles` — matches
  `Quaternion`/`DCM`'s existing style of no operator overloads beyond what
  their own specs defined.
- Any `assert()`- or exception-based error signaling — EDD-5; the two
  fallible operations (`dcm_to_euler()`, `quaternion_to_euler()`) use
  `std::optional` exclusively.
