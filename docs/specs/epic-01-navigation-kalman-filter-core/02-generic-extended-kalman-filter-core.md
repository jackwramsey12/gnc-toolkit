# Generic Extended Kalman Filter Core

Status: Approved

## Problem

`gnc::navigation` needs a generic Extended Kalman Filter (EKF) core that
extends spec 1's linear Kalman filter mechanics to nonlinear process and
measurement models, so that future estimation problems (attitude, position)
that are not well modeled as strictly linear can still reuse a shared,
generic filter engine rather than each hand-writing bespoke linearization
logic. This is spec 2 of
[epic-01](../../epics/epic-01-navigation-kalman-filter-core.md), which
depends on spec 1
([01-generic-linear-kalman-filter-core.md](01-generic-linear-kalman-filter-core.md))
for its interface shape. It delivers `ExtendedKalmanFilter<StateDim,
MeasDim>`: `predict()` (nonlinear state transition, linearized via a
process Jacobian, plus process noise) and `update()` (nonlinear measurement
model, linearized via a measurement Jacobian, plus Kalman gain), over the
same fixed-size state vector and covariance matrix conventions spec 1
established.

## Design Decisions

### DD-1: Follow epic-01's EDD-1 through EDD-4 as given, not re-decided here

**Choice:** This spec implements, without modification: EDD-1 (models and
Jacobians supplied as `std::function` callbacks, not template parameters or
a virtual base class), EDD-2 (state and measurement dimensions are
compile-time template parameters, no heap allocation), EDD-3
(`predict()`/`update()` return `std::optional<bool>`, using
`gnc::math::safe_inverse()` — never Eigen's raw `.inverse()` — wherever the
innovation covariance is inverted), and EDD-4 (this spec's own test suite
must demonstrate multi-step convergence against a genuinely nonlinear model
with real Jacobians, not a single hand-computed step).

**Why:** These are epic-level shared decisions spanning both specs in
epic-01 (EDD-1 through EDD-4 all list "Affects specs: 1, 2") —
re-deciding any of them locally here would risk this spec's interface
drifting from what spec 1 already established.

**Alternatives rejected:** None considered locally — see spec 1's DD-1 for
the alternatives already weighed and rejected at the epic level.

### DD-2: `ExtendedKalmanFilter<StateDim, MeasDim>` is a separate sibling class, not derived from `KalmanFilter`

**Choice:** `gnc::navigation::ExtendedKalmanFilter<int StateDim, int
MeasDim>` is its own class, holding its own `x_`/`P_` members and its own
constructor/accessors, mirroring `KalmanFilter`'s shape (per spec 1 DD-2's
note that spec 2 "is expected to mirror this same shape"). It does not
inherit from or wrap `gnc::navigation::KalmanFilter`.

**Why:** The linear KF's `predict()`/`update()` signatures take model
matrices directly via zero-argument callbacks (`std::function<Matrix<...>()>`);
the EKF's nonlinear model and Jacobian callbacks must be evaluated at the
current state estimate, so they take `x_` as an argument (see DD-4). This
is a genuinely different method signature, not an override of the same
virtual signature — inheritance would buy no code reuse (there is no shared
implementation to factor into a base class; `x_`/`P_` storage is trivial to
duplicate) while adding a base-class/virtual-dispatch relationship that
EDD-1 already rejected in spirit (favoring free-standing, low-ceremony
constructs over class hierarchies).

**Alternatives rejected:** Deriving `ExtendedKalmanFilter` from
`KalmanFilter<StateDim, MeasDim>` to reuse `x_`/`P_` storage and the
`state()`/`covariance()` accessors was considered. Rejected because
`predict()`/`update()` would need incompatible signatures from the base
class (nonlinear callbacks taking `x_` as an argument vs. the base's
zero-argument callbacks), which either forces hiding the base methods
(confusing, error-prone `using`/shadowing) or an interface mismatch that
defeats the point of inheriting in the first place.

### DD-3: Jacobians are always supplied analytically; no finite-difference fallback

**Choice:** `process_jacobian` and `measurement_jacobian` are mandatory
`std::function` callbacks the caller supplies. This spec does not provide a
finite-difference (numerical differentiation) fallback for computing a
Jacobian when one isn't supplied.

**Why:** Resolves epic-01's open question ("Whether EKF Jacobians may ever
be supplied via finite-difference approximation as a fallback... is
undecided — deferred to spec 2.") in favor of the simpler, more predictable
option. Finite-difference Jacobians introduce a whole additional concern
(step-size selection, truncation vs. round-off error trade-offs, silently
degraded accuracy) that has nothing to do with this spec's core purpose
(the predict/update linearization mechanics) and is straightforward for a
consumer to add themselves outside the filter if ever needed. Mandatory
analytic Jacobians also keep the callback-injection style consistent with
EDD-1's existing pattern for models.

**Alternatives rejected:** An optional finite-difference fallback,
triggered when no Jacobian callback is supplied, was considered. Rejected
as unnecessary scope for a generic core spec — every concrete model epic-01
anticipates (constant-velocity-style, pendulum, eventually attitude/position)
can supply an analytic Jacobian without excessive difficulty, and adding
the fallback path would roughly double this spec's surface area (a second
Jacobian-acquisition mechanism, its own edge cases and tests) for a
convenience feature nothing in this epic's scope currently needs.

### DD-4: Process and measurement models/Jacobians are evaluated at the current state, so their callbacks take `x_` as an argument

**Choice:** Unlike spec 1's zero-argument `std::function<Matrix<...>()>`
callbacks (a strictly linear KF's `F`/`H`/`Q`/`R` don't depend on the
current state), this spec's `process_model`, `process_jacobian`,
`measurement_model`, and `measurement_jacobian` callbacks all take `const
gnc::math::Vector<StateDim>&` (the current state estimate) as their
argument. `process_noise` and `measurement_noise` remain zero-argument,
matching spec 1, since `Q`/`R` are not derived from the state in either
filter.

**Why:** This is the defining mechanic of an EKF: linearization happens
*around the current state estimate* at each step (`F = df/dx` evaluated at
`x_`, `H = dh/dx` evaluated at `x_pred`), not around a fixed operating
point. A zero-argument callback (spec 1's shape) cannot express this: it
would force the caller to close over a mutable reference to the filter's
internal state from outside the class, which is exactly the kind of
external, easy-to-desync mutable state EDD-1's callback-injection design is
meant to avoid.

**Alternatives rejected:** Keeping zero-argument callbacks and requiring
the caller to manage current-state closure state themselves (e.g. a lambda
capturing a `Vector<StateDim>&` the caller updates each loop iteration) was
considered. Rejected as needlessly error-prone — nothing would prevent the
caller from forgetting to update the captured state before calling
`predict()`/`update()`, silently linearizing around a stale point.

### DD-5: Innovation uses the nonlinear measurement model directly, not `H * x_pred`

**Choice:** The measurement update's innovation is computed as `y =
measurement - measurement_model(x_pred)` (the true nonlinear observation
function evaluated at the predicted state), not `y = measurement - H *
x_pred` (the linearized approximation). `H` (from `measurement_jacobian`)
is used only to propagate covariance (`S`, `K`) and in the covariance
update (`P_ = (I - K*H) * P_`), never as a stand-in for the measurement
model itself.

**Why:** This is standard EKF practice and the entire point of
distinguishing `measurement_model` from `measurement_jacobian` as two
separate callbacks: using the true nonlinear `h(x)` for the innovation
keeps the residual accurate, while `H` only needs to be a good *local*
linear approximation for propagating uncertainty. Collapsing this to
`H * x_pred` (treating the EKF as if it were exactly linear at each step)
would silently degrade filter accuracy on any model where `h` is
meaningfully nonlinear — exactly the case this spec exists to handle.

**Alternatives rejected:** Using `H * x_pred` as the innovation baseline
(mirroring spec 1's linear-KF innovation shape exactly) was considered for
implementation simplicity. Rejected because it is not actually an EKF at
that point — it would produce a filter that is correct only when `h` is
already linear, making this spec redundant with spec 1.

### DD-6: Test scenario is a 1D pendulum with a nonlinear process model and a nonlinear measurement model

**Choice:** Per EDD-4, this spec's convergence test uses a simple pendulum:
state `x = [theta, theta_dot]` (angle from vertical, angular velocity),
with nonlinear process dynamics (`theta_dot' = -(g/L) * sin(theta)`,
Euler-discretized) and a nonlinear measurement — the pendulum bob's
horizontal displacement, `y = L * sin(theta)` — rather than a direct
(linear) angle measurement.

**Why:** EDD-4 requires "a genuinely nonlinear model with real Jacobians."
A nonlinear process model alone would still leave the measurement Jacobian
trivial/constant (e.g. `H = [1, 0]` for a direct angle measurement),
understating what `measurement_jacobian` needs to do in a real EKF use
case. Using `y = L * sin(theta)` makes `H(x) = [L * cos(theta), 0]`
genuinely state-dependent, exercising both Jacobian callbacks non-trivially
and matching a realistic sensor setup (e.g. a camera or position sensor
observing bob position rather than an idealized angle sensor).

**Alternatives rejected:** Range/bearing tracking (linear process, nonlinear
measurement) was considered, as suggested in this spec's planning
questions. Rejected in favor of the pendulum because a nonlinear *process*
model is also required to exercise `process_jacobian` non-trivially, and
the pendulum's single scalar nonlinearity (`sin(theta)`) is easier to
verify by hand for the Jacobian unit test (Testing Requirements below) than
a 2D range/bearing setup.

## Technical Approach

### Files

- `include/gnc/navigation/extended_kalman_filter.hpp` — new header,
  `gnc::navigation` namespace. Header-only for the same reason spec 1's
  `kalman_filter.hpp` is: per CLAUDE.md's compile-time-dimensioned-template
  exception, `ExtendedKalmanFilter<StateDim, MeasDim>`'s method bodies have
  no fixed symbol set a `.cpp` could define, so there is no corresponding
  `src/*.cpp` file and no `add_library` registration.
- `tests/test_extended_kalman_filter.cpp` — new test executable.

### Signature

```cpp
#pragma once

#include <functional>
#include <optional>

#include "gnc/math/linalg.hpp"
#include "gnc/math/safe_inverse.hpp"

namespace gnc::navigation {

template <int StateDim, int MeasDim>
class ExtendedKalmanFilter
{
public:
    ExtendedKalmanFilter(const gnc::math::Vector<StateDim>& initial_state,
                          const gnc::math::Matrix<StateDim, StateDim>& initial_covariance);

    // process_model: nonlinear state transition, x -> f(x)
    // process_jacobian: df/dx evaluated at the given state (StateDim x StateDim)
    // process_noise: returns the process noise covariance Q (StateDim x StateDim)
    // Always succeeds: x_pred = f(x_), F = process_jacobian(x_),
    //                  P_ = F*P_*F^T + Q, x_ = x_pred
    std::optional<bool> predict(
        const std::function<gnc::math::Vector<StateDim>(const gnc::math::Vector<StateDim>&)>& process_model,
        const std::function<gnc::math::Matrix<StateDim, StateDim>(const gnc::math::Vector<StateDim>&)>& process_jacobian,
        const std::function<gnc::math::Matrix<StateDim, StateDim>()>& process_noise);

    // measurement: the actual measurement vector z (MeasDim)
    // measurement_model: nonlinear observation function, x -> h(x) (MeasDim)
    // measurement_jacobian: dh/dx evaluated at the given state (MeasDim x StateDim)
    // measurement_noise: returns the measurement noise covariance R (MeasDim x MeasDim)
    // Returns std::nullopt (state/covariance left unmodified) if the innovation
    // covariance S = H*P_*H^T + R is not invertible per gnc::math::safe_inverse().
    std::optional<bool> update(
        const gnc::math::Vector<MeasDim>& measurement,
        const std::function<gnc::math::Vector<MeasDim>(const gnc::math::Vector<StateDim>&)>& measurement_model,
        const std::function<gnc::math::Matrix<MeasDim, StateDim>(const gnc::math::Vector<StateDim>&)>& measurement_jacobian,
        const std::function<gnc::math::Matrix<MeasDim, MeasDim>()>& measurement_noise);

    const gnc::math::Vector<StateDim>& state() const;
    const gnc::math::Matrix<StateDim, StateDim>& covariance() const;

private:
    gnc::math::Vector<StateDim> x_;
    gnc::math::Matrix<StateDim, StateDim> P_;
};

}
```

### Predict step (`x_`, `P_` mutated in place)

```
x_pred = process_model(x_)
F = process_jacobian(x_)
Q = process_noise()
P_ = F * P_ * F.transpose() + Q
x_ = x_pred
return true
```

### Update step

```
H = measurement_jacobian(x_)
R = measurement_noise()
S = H * P_ * H.transpose() + R
S_inv = gnc::math::safe_inverse(S)
if (!S_inv) return std::nullopt   // x_, P_ unchanged
K = P_ * H.transpose() * (*S_inv)
y = measurement - measurement_model(x_)   // nonlinear innovation, per DD-5
x_ = x_ + K * y
P_ = (Matrix<StateDim, StateDim>::Identity() - K * H) * P_
return true
```

### CMakeLists.txt edits

`ExtendedKalmanFilter` is header-only (per the Files section above), so
there is no `src/*.cpp` addition to `add_library(gnc ...)`. Add a new test
executable and CTest entry, mirroring the existing `test_kalman_filter`
pattern from spec 1:

```cmake
add_executable(
    test_extended_kalman_filter
    tests/test_extended_kalman_filter.cpp
)

target_link_libraries(
    test_extended_kalman_filter
    PRIVATE
        gnc
)

add_test(
    NAME extended_kalman_filter_test
    COMMAND test_extended_kalman_filter
)
```

### Connection to existing code

Includes `gnc/math/linalg.hpp` (for `Vector<N>`/`Matrix<Rows,Cols>`, epic-04
spec 1) and `gnc/math/safe_inverse.hpp` (epic-04 spec 2), same as spec 1.
Does not include or depend on `gnc/navigation/kalman_filter.hpp` at the
code level (per DD-2, `ExtendedKalmanFilter` is a standalone sibling class,
not derived from `KalmanFilter`) — the dependency on spec 1 is on its
established interface conventions (constructor shape, `std::optional<bool>`
return, `state()`/`covariance()` accessors), not a header include.

## Constraints

- Must live in the `gnc::navigation` namespace per `CLAUDE.md`.
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-01](../../epics/epic-01-navigation-kalman-filter-core.md). Concrete
  attitude/position estimation, UKF/particle filters, finite-difference
  Jacobian fallbacks, and sensor-specific modeling are not in scope for
  this spec.
- `StateDim` and `MeasDim` are compile-time template parameters (`int`),
  never runtime-sized, per EDD-2.
- No heap allocation in `predict()`/`update()` beyond whatever
  `std::function`'s small-buffer optimization does or does not provide for
  the supplied callbacks.
- `predict()`/`update()` must never leave `x_`/`P_` partially updated on a
  failure path — `update()`'s `std::nullopt` case leaves both fields
  exactly as they were before the call.
- Jacobian callbacks are always evaluated at the state the predict/update
  math specifies (`process_jacobian(x_)` before `x_` is overwritten with
  `x_pred`; `measurement_jacobian(x_)` where `x_` is already the
  post-predict state at update time) — never at a stale or default state.

## Acceptance Criteria

- Constructing an `ExtendedKalmanFilter<2, 1>` with a given initial state
  and covariance, then calling `state()`/`covariance()` immediately after,
  returns exactly the values passed to the constructor.
- Calling `predict()` on an `ExtendedKalmanFilter<2, 1>` with a hand-chosen
  nonlinear `process_model`/`process_jacobian` pair and `Q = 0` advances
  `state()` to exactly `process_model(x0)` (within 1e-9) and leaves
  `covariance()` equal to `F * P0 * F^T` (within 1e-9), where `F =
  process_jacobian(x0)`.
- Calling `update()` with a measurement, nonlinear `measurement_model`,
  `measurement_jacobian`, and `R` such that the innovation covariance `S`
  is well-conditioned returns a `std::optional` holding `true`, and the
  resulting state's innovation-relevant component moves strictly closer to
  the true simulated value than it was before the call.
- Calling `update()` with a `measurement_jacobian` and `R` chosen to make
  `S` singular (e.g. `measurement_jacobian` returning a zero matrix, `R` =
  zero matrix) returns `std::nullopt`, and `state()`/`covariance()` after
  the call are bit-for-bit unchanged from their values immediately before
  the call.
- Running `predict()`/`update()` in a loop for at least 100 steps against a
  simulated pendulum (state `[theta, theta_dot]`, nonlinear dynamics,
  nonlinear horizontal-displacement measurements per DD-6) converges: the
  absolute error between `state()`'s `theta` component and the true
  simulated `theta` is below a defined tolerance for at least the last 20
  steps.
- A unit test verifies `process_jacobian`/`measurement_jacobian` are called
  with the expected state argument at least once (e.g. a jacobian callback
  that records its input and asserts it matches the state at the point in
  the algorithm DD-4/the Predict/Update step pseudocode specifies), proving
  linearization happens around the current estimate rather than a fixed or
  stale point.

## Testing Requirements

All in `tests/test_extended_kalman_filter.cpp`, using plain `assert()`.
Pendulum constants used throughout: `g = 9.81`, `L = 1.0`, `dt = 0.05`.

1. **Construction round-trip:** `ExtendedKalmanFilter<2, 1> ekf({0.3, 0.0},
   Matrix<2,2>::Identity() * 0.1)`; assert `ekf.state() == Vector<2>{0.3,
   0.0}` and `ekf.covariance() == Matrix<2,2>::Identity() * 0.1`.
2. **Predict-only, zero process noise, hand-computable Jacobian:** state
   `{theta=0.3, theta_dot=0.0}`. `process_model(x) = {x[0] + x[1]*dt,
   x[1] - (g/L)*sin(x[0])*dt}`. `process_jacobian(x) = [[1, dt], [-(g/L)*
   cos(x[0])*dt, 1]]`. `Q` = zero matrix. After one `predict()`, assert
   `state()` is within 1e-9 of the hand-computed `process_model(x0)`
   result, and `covariance()` equals `F * P0 * F^T` (within 1e-9) using the
   hand-computed `F` at `x0`.
3. **Update with well-conditioned `S`, nonlinear measurement:** state
   `{theta=0.3, theta_dot=0.0}`, `P0 = Identity * 0.1`.
   `measurement_model(x) = {L * sin(x[0])}`, `measurement_jacobian(x) =
   [L*cos(x[0]), 0]`, `R = [[0.01]]`, measurement `z = {L * sin(0.35)}`
   (simulating a true angle slightly different from the filter's estimate).
   Assert `update(...)` returns a value equal to `true`, and the resulting
   `theta` estimate moved from `0.3` strictly toward `0.35`.
4. **Update with singular `S`:** same setup as test 3 but
   `measurement_jacobian` returns `[0, 0]` and `R = [[0.0]]`, making `S`
   the zero matrix (singular). Assert `update(...)` returns
   `std::nullopt`, and `state()`/`covariance()` after the call exactly
   equal their values before the call.
5. **Jacobian evaluated at current state, not a stale/default one:**
   construct an `ExtendedKalmanFilter<2, 1>` with a non-zero initial state,
   supply a `process_jacobian` lambda that captures a reference to a local
   `Vector<2>` and stores its input argument into it each call, call
   `predict()` once, then assert the captured value equals the *state
   passed into `predict()`*, not a default-constructed or previously-seen
   state. Repeat the same check for `measurement_jacobian` via `update()`.
6. **Multi-step convergence (pendulum tracking):** simulate a true
   pendulum with `theta_true = 0.3`, `theta_dot_true = 0.0` initially,
   integrated forward each step with the same Euler discretization as
   `process_model` above (`g = 9.81`, `L = 1.0`, `dt = 0.05`), for 100
   steps. Filter initialized with a deliberately offset estimate
   (`theta=0.1`, `theta_dot=0.0`, `P0 = Identity * 0.1`). At each step:
   `predict()` with the process model/Jacobian from test 2 and a fixed
   small `Q = diag(1e-6, 1e-6)`; generate a noisy horizontal-displacement
   measurement (`L * sin(theta_true)` plus a fixed, deterministic per-step
   offset drawn from a small pre-computed repeating sequence — no
   non-deterministic RNG, so the test is reproducible) and `update()` with
   the measurement model/Jacobian from test 3 and `R = [[0.0004]]`. After
   the loop, assert the absolute error between `state()`'s `theta`
   component and `theta_true` is below `0.05` radians for each of the last
   20 steps.
7. **Dimension-parameter independence:** the singular-update test (test 4)
   and the convergence test (test 6) instantiate `ExtendedKalmanFilter` at
   different `<StateDim, MeasDim>` values than each other (e.g. add a
   `<3, 1>` variant — pendulum state augmented with a constant bias term,
   or any structurally distinct nonlinear model — for one of the tests if
   both would otherwise use `<2, 1>`), demonstrating the template isn't
   hard-coded to one dimension pair.

## Out of Scope

- Finite-difference/numerical Jacobian approximation — resolved by DD-3;
  Jacobians must always be supplied analytically by the caller.
- The Unscented Kalman Filter (UKF) or particle filters — deferred at the
  epic level, not this spec's concern.
- Concrete attitude or position/velocity estimators built on top of this
  core — deferred to future navigation epics per epic-01's scope boundary.
- Any relationship (inheritance, shared base class, code reuse) with
  `gnc::navigation::KalmanFilter` beyond matching its interface
  conventions — see DD-2.
- Time-varying model dimensions or runtime-selected linearization points
  beyond what the `std::function` callback shape already permits by
  construction.
- Non-deterministic/random-number-based test scenarios — the convergence
  test uses a fixed, reproducible measurement-noise sequence, not a live
  RNG.
- Numerical threshold tuning for what counts as "singular" — inherited
  as-is from `gnc::math::safe_inverse()` (epic-04 spec 2); this spec does
  not add its own singularity check.
- Serialization, logging, or introspection of filter internals beyond the
  `state()`/`covariance()` accessors.
