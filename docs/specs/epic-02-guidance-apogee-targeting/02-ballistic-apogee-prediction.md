# Ballistic Apogee Prediction

Status: Approved

## Problem

`gnc::guidance` needs a way to predict how high a coasting, unpowered rocket
will ultimately fly, given its current position and velocity. This is spec 2
of [epic-02](../../epics/epic-02-guidance-apogee-targeting.md), which
delivers exactly what the epic's scope boundary lists for this spec:
"Ballistic (no-drag) apogee prediction from a current 3D position/velocity
state, with the deceleration model supplied as a pluggable callback
(gravity-only model used for v1)." It has no dependency on spec 1
(`TrajectoryTarget`) — per the epic's Specs Table, spec 1 and spec 2 are
independent and can land in either order — and produces only a predicted
apogee altitude; comparing that prediction against a target and producing a
guidance command is spec 3's job.

Drift check: scope aligns with parent epic. No drift detected.

## Design Decisions

### DD-1: Deceleration model callback takes the full state and returns a scalar magnitude

**Choice:** The pluggable deceleration model (EDD-1) has the signature
`std::function<double(const gnc::math::Vector<3>& position, const gnc::math::Vector<3>& velocity)>`,
returning a positive scalar deceleration magnitude (e.g. gravity's
magnitude, ~9.80665 m/s² for Earth sea level) opposing vertical motion. v1's
model ignores both arguments and returns a constant.

**Why:** Per the user's explicit choice during spec planning. EDD-1 requires
this callback to be the extension point a future drag-inclusive model plugs
into "without any rework of spec 2's completed interface." A drag model
fundamentally needs velocity (and typically altitude, for air density) to
compute a drag deceleration, so accepting `(position, velocity)` now means
that future model fits this exact signature. A no-arg `std::function<double()>`
would be simpler for v1 but would force a signature change the moment drag
is added — a direct violation of EDD-4's no-rework guarantee — so it is
rejected outright rather than treated as a style preference.

**Alternatives rejected:** `std::function<double()>` (no-arg) — rejected
because it cannot accommodate a future drag model without breaking EDD-4.
`std::function<Vector<3>(position, velocity)>` (full acceleration vector) —
rejected as unnecessary generality: this epic's physics (Risks & Open
Questions in epic-02) is flat-Earth, purely-vertical deceleration, and the
epic's own acceptance criterion is a 1D closed-form (`v²/2g`) check: a full
vector would require deciding how horizontal acceleration components fold
into a vertical-only concept (apogee), which nothing in scope needs.

### DD-2: `predict_apogee` is a free function, not a class

**Choice:** The predictor is a single free function,
`gnc::guidance::predict_apogee(position, velocity, deceleration_model)`,
not a class.

**Why:** Per the user's explicit choice during spec planning. The
computation is stateless — nothing needs to persist between calls — matching
the codebase's existing free-function style for stateless math
(`gnc::math::clamp`, `gnc::math::safe_inverse`) rather than the stateful
class shape used by `KalmanFilter`/`ExtendedKalmanFilter`, which exists
specifically because those types carry state (estimate, covariance) across
calls.

**Alternatives rejected:** An `ApogeePredictor` class mirroring
`ExtendedKalmanFilter` — rejected by explicit user choice; would introduce a
class with no state to hold, adding ceremony with no benefit.

### DD-3: A non-ascending state (`velocity.z() <= 0`) is degenerate

**Choice:** If `velocity.z() <= 0` (the vehicle is not moving upward — on
the pad, exactly at apex, or already descending), `predict_apogee` returns
`std::nullopt` rather than a computed value.

**Why:** Per the user's explicit choice during spec planning. This function
predicts a *future* apogee from an *ascending* state; a non-ascending input
means "there is no future apogee to predict from here" (any prior apogee has
already happened, or is happening exactly now, and this function has no way
to distinguish those two cases from the instantaneous state alone). Signaling
this via EDD-3's `std::optional` convention avoids guessing at a fallback
value (e.g. "return current altitude") that would silently conflate
"already past apogee" with "apogee is exactly here."

**Alternatives rejected:** Returning `position.z()` (current altitude) for
`velocity.z() <= 0` — rejected by explicit user choice; conflates two
different physical situations behind one non-signaling return value.

### DD-4: Non-finite state and non-finite/non-positive deceleration are also degenerate

**Choice:** In addition to DD-3, `predict_apogee` returns `std::nullopt` if:
- any component of `position` or `velocity` is non-finite (NaN or Inf), or
- `deceleration_model(position, velocity)` returns a non-finite value, or
- `deceleration_model(position, velocity)` returns a non-positive value
  (`<= 0.0`).

**Why:** Per the user's explicit choice during spec planning. None of these
conditions arise from v1's own gravity-only model under normal flight — the
value is in defending against garbage *arriving* at this function, not
against v1's own code producing it. Non-finite position/velocity can occur
if an upstream component (e.g. a diverging navigation filter) hands this
function bad state; a non-positive/non-finite deceleration guards against a
bug in a future pluggable model (EDD-1's whole point is that models more
complex than v1's constant get plugged in here). This mirrors
`gnc::math::safe_inverse`'s existing precedent: checking a condition
(non-invertibility) that's rare by construction for well-formed input, as
cheap insurance against the exceptional case, consistent with EDD-3's
stated reasoning that a degenerate input must never silently drive an
actuator command.

**Alternatives rejected:** Checking only what v1's own model can produce
(i.e., dropping the deceleration-callback checks) — rejected by explicit
user choice; the checks exist for the pluggable callback's future models,
not for v1's own code path.

### DD-5: Only the vertical (Z) components of position and velocity participate in the calculation

**Choice:** `predict_apogee` accepts full `Vector<3>` position and velocity
(per EDD-2), but its calculation uses only `position.z()` and
`velocity.z()`; the X and Y components are accepted and validated for
finiteness (DD-4) but otherwise unused.

**Why:** In vacuum/no-drag ballistic flight, horizontal motion does not
affect vertical apogee altitude — this is standard projectile-motion
decomposition, not a simplification specific to this codebase. EDD-2
requires the function's *signature* to use full 3D vectors ("not scalars
restricted to a single vertical axis") so that a future non-ballistic or
non-vertical guidance algorithm can reuse the same state shape without a
breaking change — it does not require every component to be substantively
used by every consumer of that state, matching how spec 1's
`TrajectoryTarget` (DD-1/DD-2) stores a full 3D position while apogee
guidance (this epic) only ever reads its Z component.

**Alternatives rejected:** A scalar (altitude, vertical velocity) signature
— rejected because it would violate EDD-2's explicit requirement for
vector-based 3D state.

## Technical Approach

### Files

- `include/gnc/guidance/apogee_predictor.hpp` — new header, `gnc::guidance`
  namespace.
- `src/apogee_predictor.cpp` — new implementation file.
- `tests/test_apogee_predictor.cpp` — new test executable.

### Signatures

```cpp
// include/gnc/guidance/apogee_predictor.hpp
#pragma once

#include <functional>
#include <optional>

#include "gnc/math/linalg.hpp"

namespace gnc::guidance {

// Predicts apogee altitude for a coasting, unpowered, ballistic (no-drag)
// vehicle from its current 3D position and velocity, using a pluggable
// deceleration model (see EDD-1, DD-1). v1 callers supply a gravity-only
// model; a future drag-aware model plugs into this same callback signature
// without any change to this function or its tests (EDD-4).
//
// deceleration_model(position, velocity) must return a positive scalar
// deceleration magnitude (e.g. gravity's magnitude, ~9.80665 for Earth sea
// level) opposing vertical motion. Only the Z components of position and
// velocity participate in the calculation (see DD-5); X and Y are accepted
// (per EDD-2's vector-based state) and checked for finiteness, but
// otherwise unused, since horizontal motion does not affect apogee
// altitude in no-drag ballistic flight.
//
// Returns std::nullopt (never a nonsensical value) if:
//   - any component of position or velocity is non-finite (see DD-4)
//   - velocity.z() <= 0 -- the vehicle is not ascending (see DD-3)
//   - deceleration_model(position, velocity) returns a non-finite value
//     (see DD-4)
//   - deceleration_model(position, velocity) returns a value <= 0.0
//     (see DD-4)
//
// Otherwise, returns:
//   position.z() + (velocity.z() * velocity.z()) / (2.0 * deceleration)
std::optional<double> predict_apogee(
    const gnc::math::Vector<3>& position,
    const gnc::math::Vector<3>& velocity,
    const std::function<double(const gnc::math::Vector<3>&, const gnc::math::Vector<3>&)>& deceleration_model);

}  // namespace gnc::guidance
```

### Implementation notes (`src/apogee_predictor.cpp`)

```cpp
#include "gnc/guidance/apogee_predictor.hpp"

#include <cmath>

namespace gnc::guidance {

namespace {

bool is_finite_vector(const gnc::math::Vector<3>& v)
{
    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

}  // namespace

std::optional<double> predict_apogee(
    const gnc::math::Vector<3>& position,
    const gnc::math::Vector<3>& velocity,
    const std::function<double(const gnc::math::Vector<3>&, const gnc::math::Vector<3>&)>& deceleration_model)
{
    if (!is_finite_vector(position) || !is_finite_vector(velocity)) {
        return std::nullopt;
    }

    if (velocity.z() <= 0.0) {
        return std::nullopt;
    }

    const double deceleration = deceleration_model(position, velocity);

    if (!std::isfinite(deceleration) || deceleration <= 0.0) {
        return std::nullopt;
    }

    return position.z() + (velocity.z() * velocity.z()) / (2.0 * deceleration);
}

}  // namespace gnc::guidance
```

### CMakeLists.txt edits

Add `src/apogee_predictor.cpp` to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    ...
    src/apogee_predictor.cpp
)
```

(Ellipsis stands in for whatever sources have already landed by
implementation time — this spec depends on none of them.)

Add a new test executable and CTest entry, mirroring the existing
`test_safe_inverse` pattern:

```cmake
add_executable(
    test_apogee_predictor
    tests/test_apogee_predictor.cpp
)

target_link_libraries(
    test_apogee_predictor
    PRIVATE
        gnc
)

add_test(
    NAME apogee_predictor_test
    COMMAND test_apogee_predictor
)
```

### Connection to existing code

`apogee_predictor.hpp`/`.cpp` include `gnc/math/linalg.hpp` (epic-04 spec 1,
for `gnc::math::Vector<3>`), `<functional>` (for the callback type), and
`<optional>` (for the return type) — the same dependency shape as
`gnc::navigation::ExtendedKalmanFilter`. This spec adds a second file to the
`gnc::guidance` namespace (alongside spec 1's `TrajectoryTarget`, if already
landed) but does not include or depend on `trajectory_target.hpp` — the two
specs are independent per the epic's Specs Table.

## Constraints

- Must live in the `gnc::guidance` namespace per `CLAUDE.md` and epic-02's
  metadata (`Namespace path: include/gnc/guidance/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-02](../../epics/epic-02-guidance-apogee-targeting.md).
  `TrajectoryTarget` (spec 1) and the guidance decision function (spec 3)
  are not in scope for this spec; neither is any drag-inclusive
  deceleration model (only the injection point for one).
- `double` scalar precision throughout, per epic-04 EDD-2.
- The deceleration-model callback signature must match DD-1 exactly
  (`std::function<double(const Vector<3>&, const Vector<3>&)>`) so a future
  drag-inclusive model can plug in without changing this spec's interface,
  per EDD-1/EDD-4.
- Must return `std::optional<double>`, never `assert()` or throw on
  degenerate input, per EDD-3.
- Must not modify `trajectory_target.hpp`/`.cpp` (spec 1) or any other
  already-landed file in `gnc::guidance`.

## Acceptance Criteria

- `predict_apogee` returns a value within `1e-6` of the closed-form
  `position.z() + velocity.z()² / (2 * g)` result for a known
  constant-deceleration, ascending, no-drag state (e.g. position `(0, 0,
  100)`, velocity `(0, 0, 20)`, deceleration model returning a constant
  `10.0` → expected `100 + 400/20 = 120.0`).
- `predict_apogee` returns `std::nullopt` when `velocity.z() <= 0` (not
  ascending), for both `velocity.z() == 0` and `velocity.z() < 0` cases —
  confirms DD-3.
- `predict_apogee` returns `std::nullopt` when any component of `position`
  or `velocity` is non-finite (NaN or Inf) — confirms DD-4.
- `predict_apogee` returns `std::nullopt` when `deceleration_model` returns
  a non-positive value (zero and negative) or a non-finite value (NaN or
  Inf) — confirms DD-4.
- `predict_apogee`'s result is unaffected by the X/Y components of
  `position` and `velocity` when the Z components and deceleration model
  are held fixed — confirms DD-5 (only vertical motion drives the
  prediction).
- Substituting a different deceleration-model lambda (e.g. a stub
  "velocity-dependent" model standing in for a future drag-aware model) in
  a test changes the predicted result without requiring any change to
  `predict_apogee`'s code, header, or signature — demonstrates epic-02's
  EDD-1/EDD-4 no-rework guarantee end-to-end for this spec.

## Testing Requirements

`tests/test_apogee_predictor.cpp`, using plain `assert()`, mirroring
`test_geodetic.cpp`'s style (a `nearly_equal` helper with
`constexpr double kLengthTol = 1e-6;`, matching the codebase's existing
altitude/length-comparison tolerance convention).

1. **Closed-form match, clean numbers:** position `(0, 0, 100)`, velocity
   `(0, 0, 20)`, deceleration model returns constant `10.0`. Assert the
   result is present and equals `120.0` (exact, since `400.0 / 20.0` has no
   floating-point rounding).
2. **Closed-form match, realistic gravity:** position `(0, 0, 0)`, velocity
   `(0, 0, 60.0)`, deceleration model returns constant `9.80665`. Assert
   the result is present and within `kLengthTol` of
   `60.0 * 60.0 / (2.0 * 9.80665)` computed independently in the test.
3. **Not ascending, zero velocity:** velocity `(0, 0, 0)`. Assert
   `predict_apogee` returns `std::nullopt`.
4. **Not ascending, descending:** velocity `(0, 0, -5.0)`. Assert
   `predict_apogee` returns `std::nullopt`.
5. **Non-finite position:** position `(0, 0, NaN)` (or `Inf`), velocity
   ascending. Assert `predict_apogee` returns `std::nullopt`.
6. **Non-finite velocity:** velocity `(0, 0, NaN)` (or `Inf`) in the Z
   component (with a finite but nonsensical value, since NaN/Inf make the
   "ascending" check meaningless). Assert `predict_apogee` returns
   `std::nullopt`.
7. **Non-positive deceleration:** ascending state; deceleration model
   returns `0.0`, then returns `-1.0`. Assert both calls return
   `std::nullopt`.
8. **Non-finite deceleration:** ascending state; deceleration model returns
   NaN, then returns Inf. Assert both calls return `std::nullopt`.
9. **Horizontal components don't affect result:** two calls with identical
   Z components of position/velocity and identical deceleration model, but
   different X/Y values in position and velocity. Assert both calls return
   the same (present) value — confirms DD-5.
10. **Pluggable model swap, no rework:** call `predict_apogee` once with a
    constant-deceleration lambda and once with a different lambda (e.g. one
    that reads `velocity.z()` and returns a different constant, standing in
    for a future drag-aware model) against the same ascending state.
    Assert the two calls produce different (both present) results —
    demonstrates the callback is genuinely pluggable per EDD-1, with no
    change needed to `predict_apogee` itself.

## Out of Scope

- A drag-inclusive deceleration model — only the injection point (DD-1's
  callback signature) is in scope; a real drag model is deferred per
  epic-02's scope boundary.
- `TrajectoryTarget` (spec 1) and the apogee guidance decision function
  (spec 3) — this spec produces only a predicted apogee altitude, with no
  awareness of a target or a deploy/hold decision.
- Time-to-apogee or any other derived quantity beyond the predicted apogee
  altitude itself — the epic's acceptance criteria and this spec's scope
  are altitude-only.
- Horizontal-position or full-trajectory prediction — only a vertical
  apogee altitude is produced; X/Y motion is accepted in the signature (per
  EDD-2) but not modeled or predicted.
- Numerical/time-stepped integration of any kind — v1 uses a single
  closed-form evaluation, consistent with a constant-deceleration model; a
  future non-constant (e.g. altitude-dependent drag) model may need a
  different integration approach internally, but that is that future
  spec's concern, not this one's, per EDD-4.
