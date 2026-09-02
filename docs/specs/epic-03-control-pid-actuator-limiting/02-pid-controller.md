# PID Controller

Status: Approved

## Problem

This is spec 2 of
[epic-03](../../epics/epic-03-control-pid-actuator-limiting.md), which adds
a proportional-integral-derivative control law to `gnc::control`: given a
scalar error and the elapsed time since the previous step, produce a
saturation-bounded control output. Per the epic's Specs Table this spec
depends on spec 1 (Actuator Limiting), and per EDD-3 that dependency is not
a bolted-on clamp applied after the fact — the integral term must know
*whether and which way* its output was constrained so it can implement
anti-windup, which is exactly the signal spec 1's `limit_actuator` already
computes via `LimitResult::direction`.

Drift check: scope aligns with parent epic. No drift detected — this spec
covers exactly the epic's scope boundary item "PID controller:
proportional-integral-derivative control law over scalar error and dt, with
saturation-aware anti-windup built on spec 1," and its dependency direction
(spec 2 depends on spec 1, never the reverse) matches the Specs Table.

## Design Decisions

### DD-1: `PidController` is a stateful class, not a free function

**Choice:** Unlike spec 1's stateless `limit_actuator`, the PID controller
is a class, `gnc::control::PidController`, constructed once with its gains
and actuator bounds and then driven per-step via `update(error, dt)`.

**Why:** A PID control law is inherently stateful — the integral
accumulator and previous error must persist between calls, which a free
function has nowhere to hold. This matches the codebase's existing
stateful-class precedent, `gnc::navigation::KalmanFilter`
(`include/gnc/navigation/kalman_filter.hpp`): constructed once, then driven
per-step via methods that return `std::optional<...>` and leave state
unmodified on failure (see DD-4).

**Alternatives rejected:** A free function taking and returning an explicit
state struct (`PidState update(error, dt, gains, bounds, PidState
previous)`) — rejected as unnecessary ceremony for a toolkit still in
early, minimal-surface stages (EDD-1), and inconsistent with the
`KalmanFilter` precedent already established for stateful control/estimation
types.

### DD-2: Gains and actuator bounds are fixed at construction, not per-call

**Choice:** `PidController`'s constructor takes `kp`, `ki`, `kd`, `lower`,
`upper` together and stores them for the object's lifetime. `update(error,
dt)` takes no gain or bound arguments. There are no setters — changing
gains or bounds requires constructing a new `PidController`.

**Why:** Per the user's explicit choice during spec planning. A single
control loop's gains and its actuator's bounds are properties of the loop
itself, not something that varies call-to-call; fixing them at construction
keeps `update()`'s signature to exactly the two things that do vary each
step (error, dt), matching the epic's own framing ("call it in a loop with
error and dt" — epic Acceptance Criteria). Gain scheduling (bounds/gains
that vary at runtime) is explicitly out of scope for this epic (epic Scope
Boundary, "Gain scheduling, tuning utilities, or auto-tuning for PID").

**Alternatives rejected:** Passing bounds per-call (`update(error, dt,
lower, upper)`) — rejected by explicit user choice; no consumer need in
this epic, and it would force every call site to repeat two arguments that
never change within a loop.

### DD-3: Anti-windup via conditional integration, informed by spec 1's constraint direction

**Choice:** Each `update(error, dt)` call computes a *tentative* integral
accumulation (`integral_ + error * dt`) and an unconstrained P+I+D output
using that tentative value, then passes the unconstrained output through
`limit_actuator(unconstrained, lower, upper)` (spec 1). The tentative
integral accumulation is committed (replaces the stored integral) unless
`limit_actuator`'s returned `direction` indicates the output saturated in
the same sign `error` would push it further into saturation:

- `direction == LimitDirection::Upper && error > 0.0`, or
- `direction == LimitDirection::Lower && error < 0.0`

In either case, the integral accumulator is left unchanged for that call
(frozen) instead of committing the tentative value. The derivative term and
`previous_error` are unaffected by this freeze — only integral
accumulation is conditional.

**Why:** Per the user's explicit choice during spec planning (conditional
integration over back-calculation) and required by EDD-3: PID must use
spec 1's saturation feedback for anti-windup rather than an external clamp.
Conditional integration is the standard anti-windup convention that needs
no additional tuning parameter — freezing accumulation exactly when
continuing to accumulate would drive the *unconstrained* output even
further past the bound the actuator has already hit prevents integral
windup without introducing a second gain to tune. This directly reuses
`LimitDirection` from spec 1 (`gnc::control::LimitDirection`) rather than
re-deriving saturation state from `output` vs. the unconstrained value,
consistent with why spec 1's DD-2 put direction in the result in the first
place.

**Alternatives rejected:** Back-calculation (feeding `bounded_output -
unconstrained_output` into the integral via an added tracking-gain
constructor parameter `Kt`) — rejected by explicit user choice; more
tunable but adds a fourth gain and more surface area than a v1 PID needs.

### DD-4: Degenerate input returns `std::nullopt` with no state mutation

**Choice:** `update(error, dt)` returns `std::nullopt` — leaving
`integral()`, `last_direction()`, and the internal previous-error state
completely unchanged from before the call — if any of the following hold:

- `error` or `dt` is non-finite (NaN or Inf)
- `dt <= 0.0`
- `kp`, `ki`, or `kd` (as stored at construction) is non-finite
- `limit_actuator(unconstrained, lower, upper)` itself returns
  `std::nullopt` (e.g. inverted bounds, or a non-finite unconstrained
  output) — see spec 1 DD-3

All four checks happen before any state is committed; the function either
fully commits (integral possibly updated per DD-3, `previous_error` and
`last_direction()` always updated) or fully declines, never partially.

**Why:** Matches EDD-2 and the epic's own explicitly named degenerate cases
for this spec ("non-finite gain or non-positive dt for spec 2" — epic
Acceptance Criteria). The "no partial mutation on failure" rule mirrors
`KalmanFilter::update()`'s existing precedent (state/covariance left
unmodified when the innovation covariance isn't invertible). Re-validating
gains on every call (rather than only at construction) is necessary because
DD-2 stores gains with no validation step of its own (construction cannot
return `std::optional`, unlike a free function) — this spec follows
`TrajectoryTarget`'s "store exactly as given, don't validate at
construction" precedent (epic-02 spec 1, DD-3) and instead validates
lazily, matching `decide_apogee_guidance`'s per-call `isfinite()` checks
(epic-02 spec 3, DD-5). Delegating bounds validity to `limit_actuator`
itself avoids duplicating spec 1's own inverted-bounds/non-finite checks.

### DD-5: `update()` returns `std::optional<double>`; saturation state is exposed via separate accessors

**Choice:** `update(error, dt)` returns `std::optional<double>` — just the
bounded control output, nothing more. Two additional `const` accessor
methods expose introspection state: `integral()` (the current accumulator
value) and `last_direction()` (the `LimitDirection` from the most recent
successful `update()` call, or `LimitDirection::None` before the first
successful call or after `reset()`).

**Why:** Per the user's explicit choice during spec planning, weighing a
bare `optional<double>` against an `optional<PidResult>` struct carrying
output plus direction (the shape spec 1's DD-2 uses). A bare
`optional<double>` keeps the common call site minimal — the return value
*is* the actuator command, usable directly (`actuator.drive(*pid.update(e,
dt))`) — while separate accessors mirror `KalmanFilter::state()` /
`KalmanFilter::covariance()` (two independent accessors alongside
`predict()`/`update()`'s own return) and additionally expose the integral
accumulator itself, which a bundled `PidResult{output, direction}` would
not have covered. This gives both a minimal common-path call site and full
introspection (direction *and* accumulated integral) for callers that want
it — e.g. telemetry/logging code polling `integral()` at its own cadence,
not just unit tests asserting on anti-windup behavior.

**Alternatives rejected:** `std::optional<PidResult>` bundling output and
direction (mirroring spec 1's `LimitResult`) — rejected by explicit user
choice; makes the common call site do `result->output` instead of using
the return value directly, and still wouldn't expose the integral
accumulator without a separate accessor anyway, so the bundling bought
little.

### DD-6: `reset()` clears per-call state but not gains or bounds

**Choice:** `PidController` has a `void reset()` method that sets the
integral accumulator to `0.0`, the internal previous-error to `0.0`, and
`last_direction()` to `LimitDirection::None` — the same values a
newly-constructed object with the same gains/bounds would have. `kp`,
`ki`, `kd`, `lower`, and `upper` are untouched by `reset()`.

**Why:** Per the user's explicit choice during spec planning. Real
flight-software control loops commonly need to re-arm a controller (e.g.
between a ground test and a flight, or between mission phases) without
losing its tuned gains and bounds, and without the caller needing to
remember and re-supply the original constructor arguments to build a fresh
object.

**Alternatives rejected:** Omitting `reset()` and requiring callers to
construct a new `PidController` to restart — rejected by explicit user
choice in favor of the more ergonomic in-place reset, even though it is not
literally required by the epic's stated Acceptance Criteria.

### DD-7: Derivative is computed on error, not on measurement

**Choice:** The derivative term is `(error - previous_error) / dt` —
derivative-on-error — not derivative-on-measurement (which would require a
separate setpoint and measurement input instead of a single pre-computed
error).

**Why:** Dictated by the epic itself, not re-decided here: the epic's
Acceptance Criteria describes the consumer calling PID "in a loop with
error and dt," i.e. the caller has already reduced setpoint and measurement
to a single scalar error before calling `update()`. There is no setpoint or
measurement input in this spec's interface for a measurement-derivative to
be computed from.

**Alternatives rejected:** N/A — not a free choice; the single-`error`-input
interface is fixed by the parent epic's scope.

### DD-8: No special-cased first call — the first `update()` computes a derivative kick from a zero previous error

**Choice:** `previous_error` starts at `0.0` (both at construction and
after `reset()`), with no "is this the first call" flag. Consequently, the
very first `update(error, dt)` call after construction or `reset()`
computes `derivative = (error - 0.0) / dt = error / dt`, contributing a
"derivative kick" proportional to `kd * error / dt` on that first call.

**Why:** This is the well-known, expected behavior of a straightforward
derivative-on-error PID implementation with no additional first-call
suppression logic, and keeping it as-is (rather than adding an
`is_first_call_` flag to zero the derivative term on the first call only)
is consistent with EDD-1's minimal-surface framing for this early-stage
toolkit. A caller who wants to suppress it can call `update(0.0, dt)` once
before its real control loop starts, or simply expects the standard
first-step transient.

**Alternatives rejected:** Suppressing the derivative term on the first
call via an internal flag — rejected as unneeded complexity for a v1 PID;
not requested during spec planning and not required by the epic's
Acceptance Criteria.

## Technical Approach

### Files

- `include/gnc/control/pid_controller.hpp` — new header, `gnc::control`
  namespace.
- `src/pid_controller.cpp` — new implementation file.
- `tests/test_pid_controller.cpp` — new test executable.

### Signatures

```cpp
// include/gnc/control/pid_controller.hpp
#pragma once

#include <optional>

#include "gnc/control/actuator_limit.hpp"

namespace gnc::control {

// Stateful proportional-integral-derivative controller producing a
// saturation-bounded control output. Gains and actuator bounds are fixed
// at construction (see DD-2) and stored exactly as given -- not validated
// there; a degenerate gain, bound, or per-call input is instead caught by
// update() each call (see DD-4).
//
// Integral anti-windup uses conditional integration informed by spec 1's
// gnc::control::limit_actuator: whenever a call's unconstrained output
// saturates in the direction error would push it further into saturation,
// that call's integral accumulation is frozen rather than committed (see
// DD-3).
class PidController
{
public:
    PidController(double kp, double ki, double kd, double lower, double upper);

    // Advances the controller by one step given the current error and the
    // elapsed time dt since the previous step, and returns the
    // saturation-bounded control output.
    //
    // Returns std::nullopt (all internal state left unmodified) if:
    //   - error or dt is non-finite (see DD-4)
    //   - dt <= 0.0 (see DD-4)
    //   - kp, ki, or kd (as stored at construction) is non-finite (see DD-4)
    //   - limit_actuator(unconstrained_output, lower, upper) itself
    //     returns std::nullopt, e.g. inverted bounds (see DD-4, spec 1 DD-3)
    //
    // Otherwise: computes a tentative integral accumulation and the
    // unconstrained P+I+D output (derivative on error, see DD-7, DD-8),
    // passes it through limit_actuator, and:
    //   - commits the tentative integral accumulation unless doing so
    //     would be conditional-integration-frozen per DD-3
    //   - always updates the internal previous error and last_direction()
    // then returns the bounded output.
    std::optional<double> update(double error, double dt);

    // Current integral accumulator value. 0.0 at construction and after
    // reset(). See DD-5.
    double integral() const;

    // Constraint direction from the most recent successful update() call,
    // or LimitDirection::None before the first successful call or after
    // reset(). See DD-5.
    LimitDirection last_direction() const;

    // Clears the integral accumulator, internal previous error, and
    // last_direction() back to construction defaults. kp, ki, kd, lower,
    // and upper are unchanged. See DD-6.
    void reset();

private:
    double kp_;
    double ki_;
    double kd_;
    double lower_;
    double upper_;

    double integral_ = 0.0;
    double previous_error_ = 0.0;
    LimitDirection last_direction_ = LimitDirection::None;
};

}  // namespace gnc::control
```

### Implementation notes (`src/pid_controller.cpp`)

```cpp
#include "gnc/control/pid_controller.hpp"

#include <cmath>

namespace gnc::control {

PidController::PidController(double kp, double ki, double kd, double lower, double upper)
    : kp_(kp), ki_(ki), kd_(kd), lower_(lower), upper_(upper)
{
}

std::optional<double> PidController::update(double error, double dt)
{
    if (!std::isfinite(error) || !std::isfinite(dt) || dt <= 0.0) {
        return std::nullopt;
    }

    if (!std::isfinite(kp_) || !std::isfinite(ki_) || !std::isfinite(kd_)) {
        return std::nullopt;
    }

    const double tentative_integral = integral_ + error * dt;
    const double derivative = (error - previous_error_) / dt;
    const double unconstrained = kp_ * error + ki_ * tentative_integral + kd_ * derivative;

    const auto limited = limit_actuator(unconstrained, lower_, upper_);
    if (!limited) {
        return std::nullopt;
    }

    const bool freeze_integral =
        (limited->direction == LimitDirection::Upper && error > 0.0) ||
        (limited->direction == LimitDirection::Lower && error < 0.0);

    if (!freeze_integral) {
        integral_ = tentative_integral;
    }

    previous_error_ = error;
    last_direction_ = limited->direction;

    return limited->output;
}

double PidController::integral() const
{
    return integral_;
}

LimitDirection PidController::last_direction() const
{
    return last_direction_;
}

void PidController::reset()
{
    integral_ = 0.0;
    previous_error_ = 0.0;
    last_direction_ = LimitDirection::None;
}

}  // namespace gnc::control
```

### CMakeLists.txt edits

Add `src/pid_controller.cpp` to `add_library(gnc ...)`'s sources:

```cmake
add_library(
    gnc
    src/clamp.cpp
    ...
    src/actuator_limit.cpp
    src/pid_controller.cpp
)
```

(Ellipsis stands in for whatever sources have already landed by
implementation time, including `src/actuator_limit.cpp` from spec 1.)

Add a new test executable and CTest entry, mirroring the existing
`test_actuator_limit` pattern:

```cmake
add_executable(
    test_pid_controller
    tests/test_pid_controller.cpp
)

target_link_libraries(
    test_pid_controller
    PRIVATE
        gnc
)

add_test(
    NAME pid_controller_test
    COMMAND test_pid_controller
)
```

### Connection to existing code

`pid_controller.hpp` includes `gnc/control/actuator_limit.hpp` (spec 1)
directly — this is the dependency EDD-3 and the epic's Specs Table
require: `PidController::update()` calls `limit_actuator()` and reuses its
returned `LimitDirection` both for the DD-3 anti-windup decision and as the
value exposed by `last_direction()`. `pid_controller.cpp` additionally
includes `<cmath>` for `std::isfinite`. No other `gnc::*` dependency.

## Constraints

- Must live in the `gnc::control` namespace per `CLAUDE.md` and epic-03's
  metadata (`Namespace path: include/gnc/control/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-03](../../epics/epic-03-control-pid-actuator-limiting.md). Gain
  scheduling, tuning utilities, and auto-tuning are explicitly deferred and
  not in scope for this spec.
- `double` scalar precision throughout, per EDD-1.
- Must return `std::optional<double>` from `update()`, never `assert()` or
  throw, on degenerate input, per EDD-2 and DD-4.
- Must implement anti-windup via spec 1's `limit_actuator` and
  `LimitDirection` per EDD-3 and DD-3 — must not compute an unconstrained
  output and clamp it separately without feeding the constraint direction
  back into the integral decision.
- Must not depend on spec 1's strict-inequality boundary semantics
  (`LimitDirection::None` exactly at a bound) changing; this spec's
  anti-windup freeze condition assumes spec 1 DD-4 holds as specified.

## Acceptance Criteria

- A `PidController` with `kp = 1.0, ki = 0.0, kd = 0.0` and wide bounds
  (e.g. `[-100.0, 100.0]`), given `update(2.0, 1.0)`, returns a present
  value within `1e-9` of `2.0` — confirms proportional-only combination.
- A `PidController` with `kp = 0.0, ki = 1.0, kd = 0.0` and wide bounds,
  given `update(2.0, 1.0)` then `update(3.0, 1.0)`, returns (on the second
  call) a value within `1e-9` of `5.0` (`integral = 2.0*1.0 + 3.0*1.0`) —
  confirms integral accumulation across steps.
- A `PidController` with `kp = 0.0, ki = 0.0, kd = 1.0` and wide bounds,
  given `update(2.0, 1.0)` then `update(5.0, 1.0)`, returns (on the second
  call) a value within `1e-9` of `3.0` (`(5.0 - 2.0) / 1.0`) — confirms
  derivative-on-error.
- Anti-windup: a `PidController` with `ki = 1.0` and tight bounds (e.g.
  `[-1.0, 1.0]`) driven by a large positive error (e.g. `10.0`) for several
  successive `update(10.0, 1.0)` calls saturates (`last_direction() ==
  LimitDirection::Upper`) and `integral()` does **not** grow across those
  saturated calls, versus an otherwise-identical controller with wide
  bounds where `integral()` does grow call over call for the same error
  sequence — demonstrates DD-3's conditional-integration freeze.
- `update(error, dt)` returns `std::nullopt` when `dt <= 0.0` (e.g.
  `dt = 0.0`, then separately `dt = -1.0`), and `integral()` /
  `last_direction()` are unchanged from before the call — confirms DD-4's
  non-positive-`dt` check and no-partial-mutation rule.
- `update(error, dt)` returns `std::nullopt` when `error` is NaN, and
  separately when `dt` is Inf, against otherwise valid gains/bounds —
  confirms DD-4's non-finite-input checks.
- A `PidController` constructed with inverted bounds (`lower > upper`)
  returns `std::nullopt` from `update()` for an otherwise valid call —
  confirms DD-4's delegation to spec 1's inverted-bounds check.
- After a sequence of `update()` calls that saturates the controller (as in
  the anti-windup case above), calling `reset()` sets `integral() == 0.0`
  and `last_direction() == LimitDirection::None`, and gains/bounds continue
  to produce the same output as a freshly-constructed controller given the
  same first call — confirms DD-6.
- `last_direction()` on a freshly-constructed `PidController` (before any
  `update()` call) is `LimitDirection::None` — confirms the documented
  default.

## Testing Requirements

`tests/test_pid_controller.cpp`, using plain `assert()`, mirroring
`test_actuator_limit.cpp`'s style.

1. **Proportional-only:** `PidController(1.0, 0.0, 0.0, -100.0, 100.0)`.
   `update(2.0, 1.0)`. Assert result present and within `1e-9` of `2.0`.
2. **Integral accumulation:** `PidController(0.0, 1.0, 0.0, -100.0,
   100.0)`. `update(2.0, 1.0)`, then `update(3.0, 1.0)`. Assert the second
   result is present and within `1e-9` of `5.0`. Assert `integral() ==
   5.0` (within `1e-9`) after the second call.
3. **Derivative-on-error:** `PidController(0.0, 0.0, 1.0, -100.0, 100.0)`.
   `update(2.0, 1.0)`, then `update(5.0, 1.0)`. Assert the second result is
   present and within `1e-9` of `3.0`.
4. **First-call derivative kick (DD-8):** `PidController(0.0, 0.0, 1.0,
   -100.0, 100.0)`. `update(4.0, 2.0)` as the very first call. Assert
   result present and within `1e-9` of `2.0` (`(4.0 - 0.0) / 2.0`).
5. **Anti-windup freezes integral while saturated:**
   `PidController(0.0, 1.0, 0.0, -1.0, 1.0)`. Call `update(10.0, 1.0)`
   three times in a row. Assert every result is present and equals `1.0`
   (clamped), `last_direction() == LimitDirection::Upper` after each call,
   and `integral()` after the third call equals `integral()` after the
   first call (frozen, not growing) — while a companion
   `PidController(0.0, 1.0, 0.0, -1000.0, 1000.0)` given the same three
   `update(10.0, 1.0)` calls shows `integral()` strictly increasing each
   call (`10.0`, `20.0`, `30.0`).
6. **Anti-windup does not freeze when error pulls back toward range:**
   `PidController(0.0, 1.0, 0.0, -1.0, 1.0)`. Call `update(10.0, 1.0)`
   once (saturates Upper, integral commits to `10.0`), then
   `update(-5.0, 1.0)`. Assert the second call's `integral()` equals
   `5.0` (`10.0 + (-5.0)*1.0`, not frozen, since `direction == Upper` but
   `error < 0.0`) and `last_direction()` after the second call reflects
   whatever `limit_actuator` returns for that step's unconstrained output.
7. **Non-positive dt:** `PidController(1.0, 0.0, 0.0, -1.0, 1.0)`. Call
   `update(0.5, 0.0)`; assert `std::nullopt`, `integral() == 0.0`. Call
   `update(0.5, -1.0)`; assert `std::nullopt`, `integral() == 0.0`.
8. **Non-finite error:** `update` with `error` = NaN, `dt = 1.0`. Assert
   `std::nullopt`.
9. **Non-finite dt:** `update` with `error = 0.5`, `dt` = Inf. Assert
   `std::nullopt`.
10. **Inverted bounds:** `PidController(1.0, 0.0, 0.0, 1.0, -1.0)`
    (`lower > upper`). `update(0.5, 1.0)`. Assert `std::nullopt`.
11. **reset():** `PidController(0.0, 1.0, 0.0, -1.0, 1.0)`. Call
    `update(10.0, 1.0)` twice (accumulating/saturating). Call `reset()`.
    Assert `integral() == 0.0` and `last_direction() ==
    LimitDirection::None`. Call `update(2.0, 1.0)` and assert it returns
    the same value a freshly-constructed, otherwise-identical
    `PidController`'s first `update(2.0, 1.0)` call would return.
12. **Default `last_direction()`:** A freshly-constructed
    `PidController(1.0, 0.0, 0.0, -1.0, 1.0)`, before any `update()` call.
    Assert `last_direction() == LimitDirection::None`.

## Out of Scope

- Back-calculation anti-windup — per DD-3, only conditional integration is
  in scope for this spec.
- Runtime-adjustable gains or bounds (setters, or per-call gain/bound
  arguments) — per DD-2, gains and bounds are fixed at construction; a
  caller needing different values constructs a new `PidController`.
- Derivative-on-measurement or derivative filtering (e.g. a low-pass on the
  D term to reduce noise sensitivity) — per DD-7, this spec's interface
  only ever receives a pre-computed scalar error, and no filtering is
  required by the epic's Acceptance Criteria.
- Suppressing the first-call derivative kick — per DD-8, left as the
  natural consequence of a zero-initialized previous error, not
  special-cased.
- State-space control (`u = -Kx`) — belongs to spec 3, unrelated to this
  spec's scalar PID scope.
- Actuator interfacing / hardware output — per epic-03's Scope Boundary,
  this produces a control signal value, not hardware I/O.
- Gain scheduling, tuning utilities, or auto-tuning — per epic-03's Scope
  Boundary, gains are supplied by the caller in v1.
