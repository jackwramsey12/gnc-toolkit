# Apogee Guidance Decision

Status: Approved

## Problem

`gnc::guidance` has a target representation (spec 1, `TrajectoryTarget`) and
a ballistic apogee predictor (spec 2, `predict_apogee`), but nothing yet
compares the two to produce an actionable signal. This is spec 3 of
[epic-02](../../epics/epic-02-guidance-apogee-targeting.md), which delivers
exactly what the epic's scope boundary lists for this spec: "Apogee guidance
decision comparing a predicted apogee altitude against a `TrajectoryTarget`'s
altitude component, producing a deterministic guidance command (e.g.
deploy/hold)." Per the epic's Specs Table, this spec depends on both spec 1
and spec 2 (it consumes `TrajectoryTarget` and takes a predicted-apogee value
shaped like `predict_apogee`'s return type), but per EDD-4 it must not
require any change to either of their already-completed interfaces.

Drift check: scope aligns with parent epic. No drift detected.

## Design Decisions

### DD-1: Guidance command is a struct carrying both the command and the altitude margin

**Choice:** The decision function returns a `GuidanceDecision` struct with
two fields — `GuidanceCommand command` (an enum: `Deploy` or `Hold`) and
`double margin_m` (the signed difference between predicted apogee and target
altitude) — rather than a bare enum.

**Why:** Per the user's explicit choice during spec planning. The epic's
Risks & Open Questions section explicitly left "simple enum vs. a richer
struct with margin/confidence" for this spec to decide. Carrying the margin
alongside the command costs one `double` field and gives a caller (e.g. a
telemetry logger, or a future hysteresis/deadband policy building on this
one) the "how marginal was this call" information for free, without that
caller needing to independently recompute `predicted - target.altitude()`
and duplicate this function's own arithmetic.

**Alternatives rejected:** A bare `enum class GuidanceCommand` return —
rejected by explicit user choice; discards information this function
already computes internally to make the deploy/hold decision.

### DD-2: The predicted apogee is accepted as `std::optional<double>`, matching `predict_apogee`'s return type directly

**Choice:** `decide_apogee_guidance` takes `const std::optional<double>&
predicted_apogee_m` — the same type `predict_apogee` (spec 2) returns —
rather than a plain `double` that callers must unwrap first.

**Why:** Per the user's explicit choice during spec planning. This lets a
caller chain `predict_apogee(...)`'s result straight into
`decide_apogee_guidance(...)` with no intermediate unwrapping or branching.
It also gives this function direct ownership of the "no valid prediction"
degenerate case the epic's acceptance criteria explicitly calls out ("a
decision call made without a valid prediction... returns a 'no data' signal
rather than a nonsensical command") instead of relying on every call site to
check spec 2's optional before calling in.

**Alternatives rejected:** Plain `double predicted_apogee_m` parameter,
pushing the null-check to the caller — rejected by explicit user choice;
duplicates a check this function needs to make anyway (see DD-5) at every
call site, and doesn't compose directly with spec 2's return type.

### DD-3: Deploy when predicted apogee is greater than or equal to target altitude; margin is `predicted - target`

**Choice:** `command` is `GuidanceCommand::Deploy` when `predicted_apogee_m
>= target.altitude()`, and `GuidanceCommand::Hold` otherwise (strictly
less). Exact equality deploys. `margin_m` is computed as `predicted_apogee_m
- target.altitude()` — positive when predicted apogee is at or above target,
negative when below.

**Why:** Per the user's explicit choice during spec planning. Inclusive
`>=` errs toward not overshooting a real airbrake-equipped rocket's target
apogee: at the moment prediction exactly matches target, deploying is the
conservative choice (waiting one more decision cycle risks predicted apogee
drifting above target as the vehicle continues to accelerate/decelerate).
`predicted - target` (rather than `target - predicted`) is the natural
reading paired with the deploy condition: a non-negative margin corresponds
exactly to `Deploy`, and a negative margin to `Hold`, so the sign of
`margin_m` alone determines `command` with no separate lookup needed.

**Alternatives rejected:** Strict `>` (equality holds) — rejected by
explicit user choice. A margin/deadband threshold requiring predicted apogee
to exceed target by more than a configurable amount before deploying —
rejected by explicit user choice as scope creep beyond what this spec was
asked to decide; `margin_m` (DD-1) already exposes the raw margin for a
future spec to build a deadband policy on top of, without this spec's
interface needing to change (per EDD-4).

### DD-4: `decide_apogee_guidance` is a free function, not a class

**Choice:** The decision is a single free function,
`gnc::guidance::decide_apogee_guidance(predicted_apogee_m, target)`, not a
class.

**Why:** Per the user's explicit choice during spec planning. Same
reasoning as spec 2's DD-2: the computation is stateless — nothing persists
between calls — matching the codebase's free-function style for stateless
math (`gnc::math::clamp`, `gnc::guidance::predict_apogee`) rather than
introducing a class with no state to hold.

**Alternatives rejected:** A `GuidanceDecisionMaker`-style class — rejected
by explicit user choice; no state exists for it to carry.

### DD-5: Degenerate inputs — missing prediction, non-finite prediction, or non-finite target altitude — all return `std::nullopt`

**Choice:** `decide_apogee_guidance` returns `std::nullopt` (never a
`GuidanceDecision`) if:
- `predicted_apogee_m` is `std::nullopt` (no valid prediction was made), or
- `predicted_apogee_m` holds a non-finite value (NaN or Inf), or
- `target.altitude()` is non-finite (NaN or Inf).

**Why:** The first condition is the epic's own explicitly named degenerate
case ("a decision call made without a valid prediction"). The second and
third are defensive against garbage arriving at this function from elsewhere
via EDD-3's convention that "a degenerate input must never silently drive an
actuator command" — mirroring spec 2's DD-4 reasoning. Both are reachable in
practice despite each producer's own guarantees: `predict_apogee` validates
its own inputs, but its closed-form arithmetic can still produce `Inf` for a
present result (e.g. a caller-supplied deceleration model returning a value
close enough to zero that `velocity.z()² / (2 * deceleration)` overflows) —
so checking the value it hands over is cheap insurance, not redundant.
Separately, `TrajectoryTarget` (spec 1, DD-3) stores its position
unvalidated, so a `TrajectoryTarget` built from a non-finite altitude is
constructible and must not be allowed to silently drive a command here.

**Alternatives rejected:** Checking only for `predicted_apogee_m ==
std::nullopt` and trusting both values are otherwise well-formed — rejected
because it would let a non-finite value from either producer silently
compare against `>=` (where NaN comparisons are always `false`, producing a
misleading `Hold` rather than a signaled failure) and reach a caller as a
seemingly valid `GuidanceDecision`.

## Technical Approach

### Files

- `include/gnc/guidance/apogee_guidance.hpp` — new header, `gnc::guidance`
  namespace.
- `src/apogee_guidance.cpp` — new implementation file.
- `tests/test_apogee_guidance.cpp` — new test executable.

### Signatures

```cpp
// include/gnc/guidance/apogee_guidance.hpp
#pragma once

#include <optional>

#include "gnc/guidance/trajectory_target.hpp"

namespace gnc::guidance {

// Deploy/hold command produced by comparing a predicted apogee altitude
// against a TrajectoryTarget's altitude. See DD-1, DD-3.
enum class GuidanceCommand
{
    Deploy,
    Hold
};

// command and the signed altitude margin (predicted - target) that produced
// it. A non-negative margin always corresponds to Deploy; a negative margin
// always corresponds to Hold. See DD-1, DD-3.
struct GuidanceDecision
{
    GuidanceCommand command;
    double margin_m;
};

// Compares a predicted apogee altitude (e.g. from predict_apogee, spec 2)
// against target's altitude component (TrajectoryTarget::altitude(), spec
// 1) and produces a deploy/hold command with its margin. Only target's
// altitude is read; target's velocity and X/Y position are not consulted
// (per EDD-5, this epic's guidance decision only ever reads target
// altitude).
//
// Returns std::nullopt (never a nonsensical command) if:
//   - predicted_apogee_m is std::nullopt -- no valid prediction (see DD-5)
//   - predicted_apogee_m holds a non-finite value (see DD-5)
//   - target.altitude() is non-finite (see DD-5)
//
// Otherwise, returns a GuidanceDecision with:
//   margin_m = *predicted_apogee_m - target.altitude()
//   command  = GuidanceCommand::Deploy if margin_m >= 0.0, else Hold
std::optional<GuidanceDecision> decide_apogee_guidance(
    const std::optional<double>& predicted_apogee_m,
    const TrajectoryTarget& target);

}  // namespace gnc::guidance
```

### Implementation notes (`src/apogee_guidance.cpp`)

```cpp
#include "gnc/guidance/apogee_guidance.hpp"

#include <cmath>

namespace gnc::guidance {

std::optional<GuidanceDecision> decide_apogee_guidance(
    const std::optional<double>& predicted_apogee_m,
    const TrajectoryTarget& target)
{
    if (!predicted_apogee_m.has_value()) {
        return std::nullopt;
    }

    const double predicted = *predicted_apogee_m;
    const double target_altitude = target.altitude();

    if (!std::isfinite(predicted) || !std::isfinite(target_altitude)) {
        return std::nullopt;
    }

    const double margin_m = predicted - target_altitude;
    const GuidanceCommand command =
        (margin_m >= 0.0) ? GuidanceCommand::Deploy : GuidanceCommand::Hold;

    return GuidanceDecision{command, margin_m};
}

}  // namespace gnc::guidance
```

### CMakeLists.txt edits

Add `src/apogee_guidance.cpp` to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    ...
    src/apogee_guidance.cpp
)
```

(Ellipsis stands in for whatever sources have already landed by
implementation time, including `src/trajectory_target.cpp` and
`src/apogee_predictor.cpp` if spec 1/spec 2 have been implemented — this
spec's implementation includes their headers and must not compile without
them.)

Add a new test executable and CTest entry, mirroring the existing
`test_apogee_predictor` pattern:

```cmake
add_executable(
    test_apogee_guidance
    tests/test_apogee_guidance.cpp
)

target_link_libraries(
    test_apogee_guidance
    PRIVATE
        gnc
)

add_test(
    NAME apogee_guidance_test
    COMMAND test_apogee_guidance
)
```

### Connection to existing code

`apogee_guidance.hpp`/`.cpp` include `gnc/guidance/trajectory_target.hpp`
(spec 1, for the `TrajectoryTarget` parameter type) and `<optional>` (for
both the parameter and return types); the implementation additionally
includes `<cmath>` for `std::isfinite`. This spec does not include
`apogee_predictor.hpp` directly — it has no compile-time dependency on
`predict_apogee`'s declaration, only a type-compatible expectation that a
caller will typically pass `predict_apogee`'s `std::optional<double>` result
as `predicted_apogee_m` (confirmed by an integration-style test in this
spec's test file, not by an `#include`).

## Constraints

- Must live in the `gnc::guidance` namespace per `CLAUDE.md` and epic-02's
  metadata (`Namespace path: include/gnc/guidance/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-02](../../epics/epic-02-guidance-apogee-targeting.md). A
  margin/deadband deploy policy, actuator interfacing, and any non-altitude
  use of `TrajectoryTarget` are not in scope for this spec.
- `double` scalar precision throughout, per epic-04 EDD-2.
- Must accept the predicted apogee as `std::optional<double>` and return
  `std::optional<GuidanceDecision>`, never `assert()` or throw on degenerate
  input, per EDD-3 and DD-2/DD-5.
- Must not modify `trajectory_target.hpp`/`.cpp` (spec 1) or
  `apogee_predictor.hpp`/`.cpp` (spec 2), or any other already-landed file
  in `gnc::guidance`, per EDD-4.
- Must only read `target.altitude()` — must not read `target.position()`'s
  X/Y components or `target.velocity()` for any part of the decision, per
  EDD-5.

## Acceptance Criteria

- `decide_apogee_guidance` returns a present `GuidanceDecision` with
  `command == GuidanceCommand::Deploy` and `margin_m == 0.0` exactly when
  the predicted apogee exactly equals `target.altitude()` — confirms DD-3's
  inclusive deploy-at-equality policy.
- `decide_apogee_guidance` returns `command == GuidanceCommand::Deploy` with
  a positive `margin_m` when predicted apogee exceeds target altitude (e.g.
  predicted `1200.0`, target altitude `1000.0` → `margin_m == 200.0`
  exactly).
- `decide_apogee_guidance` returns `command == GuidanceCommand::Hold` with a
  negative `margin_m` when predicted apogee is below target altitude (e.g.
  predicted `800.0`, target altitude `1000.0` → `margin_m == -200.0`
  exactly).
- `decide_apogee_guidance` returns `std::nullopt` when `predicted_apogee_m`
  is `std::nullopt` — confirms the epic's explicitly named "decision call
  made without a valid prediction" degenerate case.
- `decide_apogee_guidance` returns `std::nullopt` when `predicted_apogee_m`
  holds a non-finite value (NaN, then Inf, tested separately) against an
  otherwise valid target — confirms DD-5.
- `decide_apogee_guidance` returns `std::nullopt` when `target.altitude()`
  is non-finite (NaN, then Inf, tested separately) against an otherwise
  valid present prediction — confirms DD-5, exercising `TrajectoryTarget`'s
  unvalidated-storage behavior (spec 1, DD-3) as the source of the
  non-finite value.
- Two `TrajectoryTarget` instances with identical altitude but different
  X/Y position and different velocity produce identical `GuidanceDecision`
  results for the same predicted apogee — confirms EDD-5 (only altitude is
  read).
- Feeding `predict_apogee`'s (spec 2) actual `std::optional<double>` return
  value directly into `decide_apogee_guidance` — for both an ascending state
  (present prediction) and a non-ascending state (`std::nullopt`
  prediction) — produces the expected `GuidanceDecision` or `std::nullopt`
  respectively, with no unwrapping code at the call site — demonstrates the
  epic's end-to-end acceptance criterion ("a consumer can feed a
  `TrajectoryTarget` and a predicted apogee into the guidance decision
  function and get back a deterministic command") and DD-2's composability
  choice.

## Testing Requirements

`tests/test_apogee_guidance.cpp`, using plain `assert()`, mirroring
`test_apogee_predictor.cpp`'s style. Include both `apogee_guidance.hpp` and
`apogee_predictor.hpp`/`trajectory_target.hpp` for the integration test.

1. **Exact equality deploys, zero margin:** predicted `1000.0`, target
   `TrajectoryTarget::apogee(1000.0)`. Assert result is present,
   `command == GuidanceCommand::Deploy`, `margin_m == 0.0` exactly.
2. **Above target deploys, positive margin:** predicted `1200.0`, target
   altitude `1000.0`. Assert `command == GuidanceCommand::Deploy`,
   `margin_m == 200.0` exactly.
3. **Below target holds, negative margin:** predicted `800.0`, target
   altitude `1000.0`. Assert `command == GuidanceCommand::Hold`,
   `margin_m == -200.0` exactly.
4. **No valid prediction:** `predicted_apogee_m = std::nullopt`, any valid
   target. Assert the result is `std::nullopt`.
5. **Non-finite prediction:** `predicted_apogee_m` holding NaN, then a
   separate call holding Inf; valid target. Assert both return
   `std::nullopt`.
6. **Non-finite target altitude:** construct `TrajectoryTarget` with
   position `(0, 0, NaN)`, then separately `(0, 0, Inf)` (per spec 1's DD-3,
   this constructs without error); valid present prediction. Assert both
   calls return `std::nullopt`.
7. **Target X/Y position and velocity are ignored:** two targets with
   identical altitude (e.g. `1000.0`) but different X/Y position components
   and different (non-zero) velocity vectors; same predicted apogee. Assert
   both calls return an identical `GuidanceDecision` (same `command`, same
   `margin_m`) — confirms EDD-5.
8. **End-to-end composition with `predict_apogee` (ascending state):** call
   `predict_apogee` with an ascending, no-drag state and a constant-gravity
   model to get a present `std::optional<double>`; pass that result
   directly into `decide_apogee_guidance` against a target below the
   expected predicted apogee. Assert the final result is present with
   `command == GuidanceCommand::Deploy`.
9. **End-to-end composition with `predict_apogee` (non-ascending state):**
   call `predict_apogee` with a descending (or zero-velocity) state to get
   `std::nullopt`; pass that directly into `decide_apogee_guidance`. Assert
   the final result is `std::nullopt`, with no intermediate unwrapping code
   in the test.

## Out of Scope

- `TrajectoryTarget` (spec 1) and `predict_apogee` (spec 2) — this spec
  consumes both through their existing public interfaces without modifying
  either.
- A margin/deadband hysteresis policy (e.g. requiring the margin to exceed
  some threshold before deploying) — per DD-3, only a plain `>=` comparison
  is in scope; `margin_m` is exposed for a future spec to build such a
  policy on top of, without needing to change this spec's interface.
- Any use of `TrajectoryTarget`'s X/Y position or velocity components — per
  EDD-5 and this spec's Constraints, only `target.altitude()` is read.
- Actuator interfacing (e.g. actually driving an airbrake servo from a
  `GuidanceCommand`) — per epic-02's scope boundary, this belongs to
  `gnc::control`.
- Any state or history carried across calls (e.g. debouncing a rapidly
  toggling command, or requiring N consecutive `Deploy` decisions before
  acting) — `decide_apogee_guidance` is a pure, stateless function per DD-4.
- Confidence or uncertainty quantification beyond the raw altitude margin —
  the epic's Risks & Open Questions mentioned "margin/confidence" as one
  possibility; this spec implements margin only, per the user's explicit
  choice (DD-1).
