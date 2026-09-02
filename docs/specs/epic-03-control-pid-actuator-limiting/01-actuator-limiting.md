# Actuator Limiting

Status: Approved

## Problem

`gnc::control` does not yet exist. This is spec 1 of
[epic-03](../../epics/epic-03-control-pid-actuator-limiting.md), which
establishes the subsystem starting with actuator output limiting: bounds
saturation for a commanded control signal that reports back whether/how it
constrained its input. Per the epic's Specs Table, spec 2 (PID Controller)
depends directly on this spec's output for saturation-aware anti-windup
(EDD-3) — the integrator needs to know not just that its output was clamped,
but which direction, to correctly halt accumulation. This spec exists to
supply that signal, not just a bare clamp.

Drift check: scope aligns with parent epic. No drift detected — this spec
covers exactly the epic's scope boundary item "Actuator limiting: output
saturation (min/max clamping) for a commanded control signal, structured so
it reports back whether/how it constrained its input (needed by EDD-3's
anti-windup)."

## Design Decisions

### DD-1: `limit_actuator` is a free function, not a class

**Choice:** Actuator limiting is a single free function,
`gnc::control::limit_actuator(value, lower, upper)`, not a class or struct
holding the bounds.

**Why:** Per the user's explicit choice during spec planning. The
computation is stateless — nothing persists between calls, and bounds are
supplied fresh by the caller each time — matching the codebase's existing
free-function style for stateless math (`gnc::math::clamp`,
`gnc::guidance::decide_apogee_guidance`) rather than introducing a class
with no state to hold. This also keeps EDD-3's "PID takes the Actuator
Limiting function as a direct dependency" as a plain function call from
spec 2's update loop.

**Alternatives rejected:** An `ActuatorLimiter` class constructed once with
fixed bounds and an `.apply(value)` method — rejected by explicit user
choice; there is no existing precedent for this shape in the codebase, and
control-loop bounds are typically supplied per-call rather than fixed at
construction.

### DD-2: Result is a struct carrying both the bounded output and a signed constraint direction

**Choice:** `limit_actuator` returns `std::optional<LimitResult>`, where
`LimitResult` is a struct with two fields — `double output` (the bounded
signal) and `LimitDirection direction` (an enum: `None`, `Lower`, `Upper`)
— rather than a bare bounded `double` or a boolean "was constrained" flag.

**Why:** Per the user's explicit choice during spec planning, and per the
epic's own stated requirement: spec 2's anti-windup needs "at least
direction-of-saturation" (epic's Risks & Open Questions). A signed direction
lets spec 2 distinguish "clamped low" from "clamped high" without
re-deriving it from `output` vs. the original commanded value — the same
reasoning `decide_apogee_guidance`'s `GuidanceDecision` struct (epic-02 spec
3, DD-1) used to avoid a caller re-deriving information this function
already computes. This follows EDD-2's shape: `std::optional<T>` where `T`
is a named result struct when the success case carries more than one value.

**Alternatives rejected:** A bare `std::optional<double>` bounded output —
rejected by explicit user choice; discards direction information spec 2's
anti-windup needs, forcing every call site to re-derive it by comparing
output to input. A boolean `was_constrained` flag — rejected by explicit
user choice; loses which bound was hit, again forcing spec 2 to duplicate
comparison logic this function already performs.

### DD-3: Degenerate inputs — inverted bounds or any non-finite value — return `std::nullopt`

**Choice:** `limit_actuator` returns `std::nullopt` (never a `LimitResult`)
if:
- `lower > upper` (inverted bounds), or
- `value`, `lower`, or `upper` is non-finite (NaN or Inf).

**Why:** The first condition is the epic's own explicitly named degenerate
case for this spec ("inverted limiter bounds for spec 1" in the epic's
Acceptance Criteria). The second is per the user's explicit choice during
spec planning, mirroring `decide_apogee_guidance`'s defensive `isfinite()`
checks (epic-02 spec 3, DD-5) and EDD-2's framing that a degenerate input
must never silently drive an actuator command. A NaN commanded value would
otherwise compare `false` against both `<` and `>` bound checks and fall
through unclamped — exactly the "nonsensical or garbage control command"
EDD-2 and the epic's own Acceptance Criteria rule out.

**Alternatives rejected:** Checking only `lower > upper` and trusting
`value`/`lower`/`upper` are otherwise well-formed — rejected by explicit
user choice; would let a NaN commanded value pass through unclamped and
reach a caller as a seemingly valid `LimitResult`.

### DD-4: Constraint direction uses strict inequality — exactly-at-bound is `None`

**Choice:** `direction` is `LimitDirection::Lower` only when `value <
lower` (strictly below), `LimitDirection::Upper` only when `value > upper`
(strictly above), and `LimitDirection::None` otherwise — including when
`value` exactly equals `lower` or `upper`. Equivalently: `direction !=
None` if and only if `output != value`.

**Why:** Per the user's explicit choice during spec planning, reasoned from
real-world anti-windup practice: saturation means the actuator's raw
commanded value had to be *altered* to keep it within range. If the raw
value already equals the limit exactly, nothing is altered — the actuator
gets exactly what was commanded, so there is no discrepancy for
anti-windup to correct. This also matches the existing
`gnc::math::clamp`'s strict `<` / `>` boundary checks (`src/clamp.cpp`),
keeping `limit_actuator`'s clamping arithmetic consistent with the
codebase's only prior clamp implementation.

**Alternatives rejected:** Treating `value == lower` or `value == upper` as
constrained (`Lower`/`Upper`) — rejected by explicit user choice; would
report saturation on a value the actuator can already achieve exactly, and
would diverge from `clamp`'s existing boundary convention.

## Technical Approach

### Files

- `include/gnc/control/actuator_limit.hpp` — new header, `gnc::control`
  namespace.
- `src/actuator_limit.cpp` — new implementation file.
- `tests/test_actuator_limit.cpp` — new test executable.

### Signatures

```cpp
// include/gnc/control/actuator_limit.hpp
#pragma once

#include <optional>

namespace gnc::control {

// Which bound (if any) constrained the commanded value. See DD-2, DD-4.
enum class LimitDirection
{
    None,
    Lower,
    Upper
};

// output is value clamped to [lower, upper]; direction indicates which
// bound (if any) constrained it, using strict inequality (see DD-4):
// direction != None if and only if output != value. See DD-2.
struct LimitResult
{
    double output;
    LimitDirection direction;
};

// Clamps value to [lower, upper] and reports which bound (if any)
// constrained it.
//
// Returns std::nullopt (never a nonsensical result) if:
//   - lower > upper -- inverted bounds (see DD-3)
//   - value, lower, or upper is non-finite (NaN or Inf) (see DD-3)
//
// Otherwise, returns a LimitResult with:
//   output    = lower if value < lower
//             = upper if value > upper
//             = value otherwise
//   direction = LimitDirection::Lower if value < lower
//             = LimitDirection::Upper if value > upper
//             = LimitDirection::None  otherwise (including value == lower
//               or value == upper exactly; see DD-4)
std::optional<LimitResult> limit_actuator(double value, double lower, double upper);

}  // namespace gnc::control
```

### Implementation notes (`src/actuator_limit.cpp`)

```cpp
#include "gnc/control/actuator_limit.hpp"

#include <cmath>

namespace gnc::control {

std::optional<LimitResult> limit_actuator(double value, double lower, double upper)
{
    if (!std::isfinite(value) || !std::isfinite(lower) || !std::isfinite(upper)) {
        return std::nullopt;
    }

    if (lower > upper) {
        return std::nullopt;
    }

    if (value < lower) {
        return LimitResult{lower, LimitDirection::Lower};
    }

    if (value > upper) {
        return LimitResult{upper, LimitDirection::Upper};
    }

    return LimitResult{value, LimitDirection::None};
}

}  // namespace gnc::control
```

### CMakeLists.txt edits

Add `src/actuator_limit.cpp` to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    ...
    src/actuator_limit.cpp
)
```

(Ellipsis stands in for whatever sources have already landed by
implementation time.)

Add a new test executable and CTest entry, mirroring the existing
`test_apogee_guidance` pattern:

```cmake
add_executable(
    test_actuator_limit
    tests/test_actuator_limit.cpp
)

target_link_libraries(
    test_actuator_limit
    PRIVATE
        gnc
)

add_test(
    NAME actuator_limit_test
    COMMAND test_actuator_limit
)
```

### Connection to existing code

`actuator_limit.hpp`/`.cpp` include only `<optional>` (header) and
`<cmath>` (implementation, for `std::isfinite`) — no dependency on any
other `gnc::*` header. This is the first file under `include/gnc/control/`
and `src/`, so it also introduces the `gnc::control` namespace and
`include/gnc/control/` directory to the codebase. Spec 2 (PID Controller)
will include this header directly and call `limit_actuator` per EDD-3, but
that dependency runs spec-2-on-spec-1 only; this spec has no dependency on
spec 2.

## Constraints

- Must live in the `gnc::control` namespace per `CLAUDE.md` and epic-03's
  metadata (`Namespace path: include/gnc/control/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-03](../../epics/epic-03-control-pid-actuator-limiting.md).
  Rate-of-change (slew) limiting is explicitly deferred and not in scope
  for this spec.
- `double` scalar precision throughout, per EDD-1.
- Must return `std::optional<LimitResult>`, never `assert()` or throw, on
  degenerate input, per EDD-2 and DD-3.
- Must use strict-inequality boundary semantics per DD-4 — this spec must
  not later be reworked to change this without a corresponding change to
  spec 2, since spec 2 depends on this exact direction signal (EDD-3).

## Acceptance Criteria

- `limit_actuator(0.5, -1.0, 1.0)` returns a present `LimitResult` with
  `output == 0.5` and `direction == LimitDirection::None` — value already
  within bounds.
- `limit_actuator(2.0, -1.0, 1.0)` returns `output == 1.0` and `direction
  == LimitDirection::Upper` — value above upper bound.
- `limit_actuator(-2.0, -1.0, 1.0)` returns `output == -1.0` and `direction
  == LimitDirection::Lower` — value below lower bound.
- `limit_actuator(1.0, -1.0, 1.0)` (value exactly equals upper bound)
  returns `output == 1.0` and `direction == LimitDirection::None` —
  confirms DD-4's strict-inequality boundary semantics.
- `limit_actuator(-1.0, -1.0, 1.0)` (value exactly equals lower bound)
  returns `output == -1.0` and `direction == LimitDirection::None` —
  confirms DD-4 for the lower bound.
- `limit_actuator(0.0, 1.0, -1.0)` (inverted bounds, `lower > upper`)
  returns `std::nullopt` — confirms the epic's explicitly named degenerate
  case.
- `limit_actuator` returns `std::nullopt` when `value` is NaN, then
  separately Inf, against otherwise valid bounds — confirms DD-3's
  non-finite-value check.
- `limit_actuator` returns `std::nullopt` when `lower` is NaN, then
  separately when `upper` is Inf, against an otherwise valid input —
  confirms DD-3's non-finite-bound checks.

## Testing Requirements

`tests/test_actuator_limit.cpp`, using plain `assert()`, mirroring
`test_clamp.cpp`'s style.

1. **Unconstrained, within bounds:** `limit_actuator(0.5, -1.0, 1.0)`.
   Assert result is present, `output == 0.5`, `direction ==
   LimitDirection::None`.
2. **Constrained above:** `limit_actuator(2.0, -1.0, 1.0)`. Assert
   `output == 1.0`, `direction == LimitDirection::Upper`.
3. **Constrained below:** `limit_actuator(-2.0, -1.0, 1.0)`. Assert
   `output == -1.0`, `direction == LimitDirection::Lower`.
4. **Exactly at upper bound:** `limit_actuator(1.0, -1.0, 1.0)`. Assert
   `output == 1.0`, `direction == LimitDirection::None` — confirms DD-4.
5. **Exactly at lower bound:** `limit_actuator(-1.0, -1.0, 1.0)`. Assert
   `output == -1.0`, `direction == LimitDirection::None` — confirms DD-4.
6. **Degenerate zero-width bounds (not inverted):** `limit_actuator(5.0,
   2.0, 2.0)` (`lower == upper`). Assert result is present, `output ==
   2.0`, `direction == LimitDirection::Upper` — confirms zero-width bounds
   are valid (not inverted) and clamp to the single allowed value.
7. **Inverted bounds:** `limit_actuator(0.0, 1.0, -1.0)`. Assert the
   result is `std::nullopt`.
8. **Non-finite value:** `limit_actuator` with `value` = NaN, then
   separately Inf; valid bounds `(-1.0, 1.0)` both times. Assert both
   return `std::nullopt`.
9. **Non-finite lower bound:** `limit_actuator` with `lower` = NaN, valid
   `value` and `upper`. Assert `std::nullopt`.
10. **Non-finite upper bound:** `limit_actuator` with `upper` = Inf, valid
    `value` and `lower`. Assert `std::nullopt`.

## Out of Scope

- Rate-of-change (slew) limiting — per the epic's Scope Boundary, deferred
  as a distinct concern that can be added later without reworking this
  spec's interface.
- PID anti-windup logic itself — this spec only supplies the saturation
  signal (`LimitResult`); spec 2 (PID Controller) is responsible for
  consuming `direction` to implement anti-windup.
- State-space control (`u = -Kx`) — belongs to spec 3, unrelated to this
  spec's scalar bounds-clamping scope.
- Actuator interfacing / hardware output (e.g. actually driving a servo or
  motor driver) — per epic-03's Scope Boundary, this produces a control
  signal value, not hardware I/O.
- A margin/numeric-overshoot field in `LimitResult` (how far past the bound
  `value` was) — per DD-2, only a signed direction is in scope; a caller
  needing the raw overshoot amount can compute it as `value - output`
  without this spec's interface needing to change.
