# Trajectory Target Type

Status: Approved

## Problem

`gnc::guidance` does not yet exist. This is spec 1 of
[epic-02](../../epics/epic-02-guidance-apogee-targeting.md), which delivers
exactly what the epic's scope boundary lists for this spec: "`TrajectoryTarget`
type holding a full 3D target state for guidance to steer toward." It has no
dependency on any other spec in this epic (per the epic's Specs Table, spec 1
and spec 2 are independent and can land in either order) and introduces no
prediction or decision logic of its own — it is a pure data-holder type that
spec 3's guidance decision will later read from.

Drift check: scope aligns with parent epic. No drift detected.

## Design Decisions

### DD-1: `TrajectoryTarget` stores both target position and target velocity, as `gnc::math::Vector<3>`

**Choice:** `TrajectoryTarget` holds a target position and a target velocity,
both `gnc::math::Vector<3>` (per EDD-2), rather than position alone.

**Why:** Per the user's explicit choice during spec planning. EDD-5 requires
"at minimum target position; target velocity to be finalized by spec 1" —
this resolves that open question in favor of the epic's stated intent that
`TrajectoryTarget` "keep guidance state consistent with a real rocket's
flight state," and pays the generality cost once (per EDD-5's own reasoning)
rather than risking a later spec needing target velocity and being unable to
add it without care under EDD-4's no-rework guarantee. Spec 3 does not read
target velocity in this epic, but its presence costs nothing at this layer
and matches the analogous full-state fields a future non-apogee trajectory
algorithm (README's "future trajectory algorithms") would need.

**Alternatives rejected:** Position-only, deferring velocity to a later
spec — rejected by explicit user choice; EDD-5's own rationale (pay the
generality cost once, in spec 1) applies equally to velocity as to the
position-vs-scalar-altitude question EDD-5 already resolved.

### DD-2: Target position uses a local Z-up convention; `altitude()` is a convenience accessor returning `position().z()`

**Choice:** `TrajectoryTarget`'s position `Vector<3>` is expressed in an
unspecified local tangent frame where the Z component is "up" (altitude
increases with positive Z) — not `gnc::frames`' NED convention (Z is Down).
`altitude() const` returns `position().z()` directly; there is no separate
stored altitude field.

**Why:** Per the user's explicit choice during spec planning.
`gnc::guidance` has not adopted any `gnc::frames` convention yet (this epic's
`gnc::math` vector dependency is explicitly frame-agnostic per EDD-2), so
inheriting NED's down-positive convention here would silently couple
`gnc::guidance` to a frame decision it never made. A single Z-up position
vector as the one source of truth avoids a two-field (position + separate
altitude) representation that could disagree with itself. This is also the
simplest convention for this epic's stated ballistic, sub-orbital,
flat-Earth physics (Risks & Open Questions), where "up" is well-defined
without needing a geodetic frame.

**Alternatives rejected:** NED down-positive convention (`altitude() =
-position().z()`) — rejected by explicit user choice; couples
`gnc::guidance` to `gnc::frames`' convention with no current need. A
separate explicit `altitude_` field alongside `position_` — rejected by
explicit user choice; creates two values that could disagree, where a single
accessor derived from the position vector cannot.

### DD-3: Unvalidated storage — no `assert()`, no `std::optional`

**Choice:** `TrajectoryTarget`'s constructor stores the given position and
velocity vectors exactly as given, with no validation, clamping, or
rejection of any input (including non-finite values).

**Why:** Per the user's explicit choice during spec planning. Mirrors
`GeodeticPosition` (epic-05 spec 6, DD-1): "stores as-is — does NOT
validate," the codebase's existing precedent for a pure data-holder type.
There is no degenerate case to signal for a value that is only ever read
back out unchanged — EDD-3's `std::optional` convention applies to spec 2's
predictor and spec 3's decision function (which can genuinely fail), not to
this spec, which introduces no computation that can fail.

**Alternatives rejected:** `assert()` on non-finite or non-physical values
(e.g. negative altitude) — rejected by explicit user choice; diverges from
`GeodeticPosition`'s precedent for no clear benefit, since a "non-physical"
target (e.g. a negative target altitude, meaning "below the launch point")
is not actually meaningless the way an ECEF origin point is for
`ecef_to_geodetic()`.

### DD-4: `TrajectoryTarget::apogee(double altitude_m)` named factory for the vertical-only common case

**Choice:** In addition to the general constructor taking explicit position
and velocity vectors, `TrajectoryTarget` provides a static named factory
`apogee(double altitude_m)` that returns a target with position `(0, 0,
altitude_m)` and velocity `(0, 0, 0)`.

**Why:** Per the user's explicit choice during spec planning. Epic-02's
primary use case (apogee targeting) only ever needs a target altitude; this
factory makes that the one-liner it should be at call sites, rather than
forcing every caller to hand-build a mostly-zero `Vector<3>`. Mirrors
`GeodeticPosition::zero()`'s existing named-factory pattern (epic-05 spec 6)
for a common degenerate case of a more general constructor.

**Alternatives rejected:** No convenience factory, general constructor
only — rejected by explicit user choice; would make the epic's own stated
primary use case more verbose than necessary at every call site.

## Technical Approach

### Files

- `include/gnc/guidance/trajectory_target.hpp` — new header, `gnc::guidance`
  namespace.
- `src/trajectory_target.cpp` — new implementation file.
- `tests/test_trajectory_target.cpp` — new test executable.

### Signatures

```cpp
// include/gnc/guidance/trajectory_target.hpp
#pragma once

#include "gnc/math/linalg.hpp"

namespace gnc::guidance {

// A full 3D trajectory target: position and velocity in a local,
// frame-agnostic tangent frame where Z is "up" (altitude increases with
// positive Z) -- NOT gnc::frames' NED down-positive convention. See DD-2.
// Stores values exactly as given -- does NOT validate. See DD-3.
class TrajectoryTarget
{
public:
    // Origin, at rest: position (0,0,0), velocity (0,0,0).
    TrajectoryTarget();

    TrajectoryTarget(const gnc::math::Vector<3>& position,
                      const gnc::math::Vector<3>& velocity);

    // Vertical-only target: position (0, 0, altitude_m), velocity (0,0,0).
    // See DD-4.
    static TrajectoryTarget apogee(double altitude_m);

    gnc::math::Vector<3> position() const;
    gnc::math::Vector<3> velocity() const;

    // Convenience accessor: position().z(). See DD-2.
    double altitude() const;

private:
    gnc::math::Vector<3> position_;
    gnc::math::Vector<3> velocity_;
};

}  // namespace gnc::guidance
```

### Implementation notes (`src/trajectory_target.cpp`)

```
TrajectoryTarget()                          : position_(Vector<3>::Zero()),
                                               velocity_(Vector<3>::Zero())

TrajectoryTarget(position, velocity)        : position_(position),
                                               velocity_(velocity)

apogee(altitude_m) -> TrajectoryTarget(Vector<3>(0.0, 0.0, altitude_m),
                                        Vector<3>::Zero())

position() const  -> position_
velocity() const  -> velocity_
altitude() const  -> position_.z()
```

### CMakeLists.txt edits

Add `src/trajectory_target.cpp` to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    ...
    src/trajectory_target.cpp
)
```

(Ellipsis stands in for whatever sources have already landed by
implementation time — this spec depends on none of them.)

Add a new test executable and CTest entry, mirroring the existing
`test_geodetic` pattern:

```cmake
add_executable(
    test_trajectory_target
    tests/test_trajectory_target.cpp
)

target_link_libraries(
    test_trajectory_target
    PRIVATE
        gnc
)

add_test(
    NAME trajectory_target_test
    COMMAND test_trajectory_target
)
```

### Connection to existing code

`trajectory_target.hpp`/`.cpp` include only `gnc/math/linalg.hpp` (epic-04
spec 1, for `gnc::math::Vector<3>`). This spec introduces the
`gnc::guidance` namespace for the first time — no other file in the
repository currently uses it. It does not include, depend on, or interact
with any `gnc::frames` header.

## Constraints

- Must live in the `gnc::guidance` namespace per `CLAUDE.md` and epic-02's
  metadata (`Namespace path: include/gnc/guidance/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-02](../../epics/epic-02-guidance-apogee-targeting.md). Prediction
  and guidance-decision logic (specs 2 and 3) are not in scope for this
  spec.
- `double` scalar precision throughout, per epic-04 EDD-2.
- Storage must use `gnc::math::Vector<3>` directly for position and
  velocity, per EDD-2 and DD-1.
- No `assert()`, no `std::optional`, no validation of any kind on
  construction — per DD-3. Every method in this spec is total.
- Must not modify any already-approved spec's header (there are none yet
  in `gnc::guidance`; this is the first spec in the subsystem).

## Acceptance Criteria

- `TrajectoryTarget()` has `position()` and `velocity()` both equal to
  `Vector<3>(0, 0, 0)` exactly, and `altitude() == 0.0`.
- `TrajectoryTarget(Vector<3>(1.0, 2.0, 3.0), Vector<3>(4.0, 5.0, 6.0))` has
  `position() == Vector<3>(1.0, 2.0, 3.0)` and `velocity() == Vector<3>(4.0,
  5.0, 6.0)` exactly — demonstrating DD-3's no-validation, stored-as-given
  policy.
- `TrajectoryTarget(Vector<3>(0.0, 0.0, -50.0), Vector<3>::Zero()).altitude()
  == -50.0` — a negative target altitude is stored and read back unchanged,
  not rejected or clamped.
- `TrajectoryTarget::apogee(1000.0)` has `position() == Vector<3>(0.0, 0.0,
  1000.0)`, `velocity() == Vector<3>(0.0, 0.0, 0.0)`, and `altitude() ==
  1000.0`.
- `altitude()` equals `position().z()` exactly for an arbitrary non-zero
  target (e.g. `TrajectoryTarget(Vector<3>(10.0, -20.0, 305.0),
  Vector<3>::Zero())` has `altitude() == 305.0`) — confirms DD-2's
  single-source-of-truth accessor, not an independently stored value.
- Constructing a `TrajectoryTarget` and calling every accessor compiles and
  links against only `gnc/math/linalg.hpp` — no `gnc/frames/*` header is
  required, confirming this spec has no frame dependency.

## Testing Requirements

`tests/test_trajectory_target.cpp`, using plain `assert()`, mirroring
`test_geodetic.cpp`'s style (a `vectors_nearly_equal` helper is not strictly
required since all values in this spec's tests are exact doubles/vectors
with no floating-point accumulation, but including one for consistency with
the rest of the codebase is fine).

1. **Default construction:** assert `TrajectoryTarget()` has `position() ==
   Vector<3>(0, 0, 0)`, `velocity() == Vector<3>(0, 0, 0)`, and
   `altitude() == 0.0`.
2. **Explicit construction, no validation:** construct with a non-trivial
   position and velocity; assert both accessors return the exact values
   given.
3. **Negative altitude stored unchanged:** construct with position `(0, 0,
   -50.0)`; assert `altitude() == -50.0` — demonstrates DD-3.
4. **`apogee()` factory:** assert `TrajectoryTarget::apogee(1000.0)` has
   `position() == Vector<3>(0, 0, 1000.0)`, `velocity() == Vector<3>(0, 0,
   0)`, and `altitude() == 1000.0`.
5. **`apogee()` with a negative altitude:** assert
   `TrajectoryTarget::apogee(-10.0).altitude() == -10.0` — the factory
   applies no validation either, consistent with DD-3.
6. **`altitude()` derives from `position().z()`:** construct with an
   arbitrary non-zero position; assert `altitude() == position().z()`
   exactly, for at least two distinct targets with different Z values.

## Out of Scope

- Ballistic apogee prediction (spec 2) and the guidance decision function
  (spec 3) — this spec is a pure data holder with no prediction or decision
  logic.
- Any `gnc::frames` integration (e.g. constructing a `TrajectoryTarget` from
  a `GeodeticPosition`, or converting between Z-up and NED conventions) —
  epic-02's scope boundary excludes the underlying `gnc::math`/`gnc::frames`
  dependency questions; this spec only fixes the local Z-up convention
  described in DD-2.
- Validating or rejecting non-physical target values (negative altitude,
  non-finite components) — DD-3; the type stores whatever it is given.
- `operator+`, `operator-`, or any other operator overload on
  `TrajectoryTarget` — matches the existing codebase's "named methods only"
  style for multi-component types.
- A target orientation/attitude component — the epic's scope is position
  and (per DD-1) velocity only; attitude targeting is not part of
  apogee-targeting guidance.
