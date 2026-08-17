# Generic Linear Kalman Filter Core

Status: Approved

## Problem

`gnc::navigation` needs a reusable state-estimation engine that later specs
(attitude estimation, position estimation, and eventually a full 6-DOF
navigation filter) can build on by plugging in their own process and
measurement models, rather than each hand-writing a bespoke filter. This is
spec 1 of
[epic-01](../../epics/epic-01-navigation-kalman-filter-core.md), which has
no dependency on any other spec in this epic. It delivers a generic linear
Kalman filter core: `predict()` (state transition + process noise) and
`update()` (measurement model + Kalman gain), over a fixed-size state
vector and covariance matrix, with process/measurement models supplied as
`std::function` callbacks per the epic's EDD-1. Spec 2 (Extended Kalman
Filter) depends on this spec's interface shape for its own predict/update
mechanics.

## Design Decisions

### DD-1: Follow epic-01's EDD-1 through EDD-4 as given, not re-decided here

**Choice:** This spec implements, without modification: EDD-1 (process and
measurement models supplied as `std::function` callbacks, not template
parameters or a virtual base class), EDD-2 (state and measurement
dimensions are compile-time template parameters, no heap allocation),
EDD-3 (`predict()`/`update()` return `std::optional<T>`, using
`gnc::math::safe_inverse()` — never Eigen's raw `.inverse()` — wherever the
innovation covariance is inverted), and EDD-4 (this spec's own test suite
must demonstrate multi-step convergence against a realistic
constant-velocity tracking scenario, not a single hand-computed step).

**Why:** These are epic-level shared decisions spanning both specs in
epic-01 (EDD-1 through EDD-4 all list "Affects specs: 1, 2") —
re-deciding any of them locally here would risk spec 2's EKF interface
drifting from what this spec establishes.

**Alternatives rejected:** A plain-matrix-argument interface (`predict(F,
Q)` / `update(z, H, R)` taking `Matrix` values directly instead of
callbacks) was considered, since a strictly linear KF has no nonlinearity
to inject. Rejected because EDD-1 explicitly covers specs 1 and 2 together
specifically to keep the linear KF and EKF interfaces consistent; wrapping
a constant matrix in a capturing lambda (`[F]{ return F; }`) costs the
caller almost nothing, and keeping the callback shape from the start means
spec 2 doesn't have to reconcile a different spec-1 convention.

### DD-2: `KalmanFilter<StateDim, MeasDim>` is a stateful class holding `x`/`P`, constructed once and driven in a loop

**Choice:** `gnc::navigation::KalmanFilter<int StateDim, int MeasDim>`
holds the current state estimate `x_` (`Vector<StateDim>`) and covariance
`P_` (`Matrix<StateDim, StateDim>`) as private members, initialized via
constructor. `predict()` and `update()` mutate `x_`/`P_` in place and
return `std::optional<bool>` (see DD-3) rather than returning a new state
object. Accessors `state()` and `covariance()` expose the current estimate
by const reference.

**Why:** Matches conventional Kalman filter usage (construct once, call
`predict()`/`update()` repeatedly in a sim/flight loop) and avoids copying
`Vector`/`Matrix` on every step. This is the toolkit's first stateful
class-based unit — a deliberate, explicit deviation from the codebase's
otherwise all-free-function style, justified because EDD-2's fixed
dimensions and the predict/update loop's implicit state (you cannot
meaningfully call `update()` without a prior `predict()`'s output) map
naturally onto a class holding that state, and because spec 2's EKF is
expected to mirror this same shape as a related-but-distinct class.

**Alternatives rejected:** A plain `KalmanState<N>{x, P}` struct with free
functions `predict(state, ...) -> std::optional<KalmanState<N>>` was
considered, staying closer to the codebase's existing free-function style.
Rejected in favor of the stateful class to keep caller code in a
predict/update loop simple (no reassigning a returned struct every step)
and because it more directly matches how spec 2's EKF will need to carry
linearization state across calls.

### DD-3: `predict()`/`update()` return `std::optional<bool>`; only `update()` can fail

**Choice:** `predict()` always succeeds and returns `std::optional<bool>`
holding `true` (never `std::nullopt`) — process noise addition (`P_pred =
F·P·Fᵀ + Q`) cannot itself produce a singular-matrix failure. `update()`
returns `std::optional<bool>`: `true` on success (state and covariance
updated in place), `std::nullopt` if `gnc::math::safe_inverse()` fails to
invert the innovation covariance `S = H·P_pred·Hᵀ + R`, in which case
`x_`/`P_` are left unmodified (the failed update is a no-op, not a partial
corruption).

**Why:** Follows EDD-3's `std::optional` convention exactly. Giving
`predict()` the same return shape as `update()` (rather than `void`) keeps
the two calls symmetric and lets a caller chain `if
(!kf.predict(F,Q)->...)` / `if (!kf.update(...))` checks uniformly in a
loop without special-casing which call can fail, even though today only
`update()`'s branch can actually yield `std::nullopt`.

**Alternatives rejected:** `predict()` returning plain `void` was
considered, since it cannot fail today. Rejected for the symmetry reason
above, and because a future process-noise model could plausibly gain a
fallible path without changing `predict()`'s signature again.

## Technical Approach

### Files

- `include/gnc/navigation/kalman_filter.hpp` — new header, `gnc::navigation` namespace. Header-only is **not** used here: `KalmanFilter` is templated on `<int StateDim, int MeasDim>` but its methods are not instantiation-dimension-agnostic boilerplate the way `Vector<N>`/`Matrix<Rows,Cols>` aliases are — however, per CLAUDE.md's exception for compile-time-dimensioned templates, a class template's method bodies must still live in the header (no fixed symbol set for a `.cpp` to define at a specific `<StateDim, MeasDim>`). So this is header-only, following the same exception epic-04's `Vector<N>`/`safe_inverse()` used, with no corresponding `src/*.cpp` file and no `add_library` registration.
- `tests/test_kalman_filter.cpp` — new test executable.

### Signature

```cpp
#pragma once

#include <functional>
#include <optional>

#include "gnc/math/linalg.hpp"
#include "gnc/math/safe_inverse.hpp"

namespace gnc::navigation {

template <int StateDim, int MeasDim>
class KalmanFilter
{
public:
    KalmanFilter(const gnc::math::Vector<StateDim>& initial_state,
                 const gnc::math::Matrix<StateDim, StateDim>& initial_covariance);

    // process_model: returns the state-transition matrix F (StateDim x StateDim)
    // process_noise: returns the process noise covariance Q (StateDim x StateDim)
    // Always succeeds: x = F*x, P = F*P*F^T + Q
    std::optional<bool> predict(
        const std::function<gnc::math::Matrix<StateDim, StateDim>()>& process_model,
        const std::function<gnc::math::Matrix<StateDim, StateDim>()>& process_noise);

    // measurement: the actual measurement vector z (MeasDim)
    // measurement_model: returns the observation matrix H (MeasDim x StateDim)
    // measurement_noise: returns the measurement noise covariance R (MeasDim x MeasDim)
    // Returns std::nullopt (state/covariance left unmodified) if the innovation
    // covariance S = H*P*H^T + R is not invertible per gnc::math::safe_inverse().
    std::optional<bool> update(
        const gnc::math::Vector<MeasDim>& measurement,
        const std::function<gnc::math::Matrix<MeasDim, StateDim>()>& measurement_model,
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
F = process_model()
Q = process_noise()
x_ = F * x_
P_ = F * P_ * F.transpose() + Q
return true
```

### Update step

```
H = measurement_model()
R = measurement_noise()
S = H * P_ * H.transpose() + R
S_inv = gnc::math::safe_inverse(S)
if (!S_inv) return std::nullopt   // x_, P_ unchanged
K = P_ * H.transpose() * (*S_inv)
y = measurement - H * x_
x_ = x_ + K * y
P_ = (Matrix<StateDim, StateDim>::Identity() - K * H) * P_
return true
```

### CMakeLists.txt edits

`KalmanFilter` is header-only (per the Files section above), so there is no
`src/*.cpp` addition to `add_library(gnc ...)`. Add a new test executable
and CTest entry, mirroring the existing `test_safe_inverse` pattern:

```cmake
add_executable(
    test_kalman_filter
    tests/test_kalman_filter.cpp
)

target_link_libraries(
    test_kalman_filter
    PRIVATE
        gnc
)

add_test(
    NAME kalman_filter_test
    COMMAND test_kalman_filter
)
```

### Connection to existing code

Includes `gnc/math/linalg.hpp` (for `Vector<N>`/`Matrix<Rows,Cols>`, epic-04
spec 1) and `gnc/math/safe_inverse.hpp` (epic-04 spec 2). Uses Eigen
operators/methods directly through those aliases (`*`, `+`, `.transpose()`,
`Matrix<N,N>::Identity()`) with no new math primitives introduced by this
spec.

## Constraints

- Must live in the `gnc::navigation` namespace per `CLAUDE.md`.
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-01](../../epics/epic-01-navigation-kalman-filter-core.md). Concrete
  attitude/position estimation, UKF/particle filters, and sensor-specific
  modeling are not in scope for this spec.
- `StateDim` and `MeasDim` are compile-time template parameters (`int`),
  never runtime-sized, per EDD-2.
- No heap allocation in `predict()`/`update()` beyond whatever
  `std::function`'s small-buffer optimization does or does not provide for
  the supplied callbacks (this spec does not restrict callers to
  non-capturing lambdas).
- `predict()`/`update()` must never leave `x_`/`P_` partially updated on a
  failure path — `update()`'s `std::nullopt` case leaves both fields
  exactly as they were before the call.

## Acceptance Criteria

- Constructing a `KalmanFilter<2, 1>` with a given initial state and
  covariance, then calling `state()`/`covariance()` immediately after,
  returns exactly the values passed to the constructor.
- Calling `predict()` on a `KalmanFilter<2, 1>` with `F = [[1, dt], [0,
  1]]` and `Q = 0` (zero matrix) advances `state()` to exactly `F * x0`
  (within 1e-9) and leaves `covariance()` equal to `F * P0 * F^T` (within
  1e-9).
- Calling `update()` with a measurement, `H`, and `R` such that the
  innovation covariance `S` is well-conditioned returns a `std::optional`
  holding `true`, and `state()` afterward moves strictly closer to the true
  simulated state than it was before the call (measured by absolute error
  on the position component).
- Calling `update()` with an `H` and `R` chosen to make `S` singular (e.g.
  `H` = zero matrix, `R` = zero matrix) returns `std::nullopt`, and
  `state()`/`covariance()` after the call are bit-for-bit unchanged from
  their values immediately before the call.
- Running `predict()`/`update()` in a loop for at least 50 steps against a
  constant-velocity 1D tracking scenario (state `[position, velocity]`,
  noisy position-only measurements) converges: the absolute error between
  `state()`'s position component and the true simulated position is below
  a defined tolerance (e.g. 0.5 units, given the scenario's noise levels)
  for at least the last 10 steps.
- The same `KalmanFilter<StateDim, MeasDim>` template is exercised at two
  different `<StateDim, MeasDim>` instantiations across the test suite
  (e.g. `<2, 1>` for the constant-velocity scenario and a smaller/degenerate
  shape for the singular-update test), demonstrating the interface isn't
  hard-coded to one dimension pair.

## Testing Requirements

All in `tests/test_kalman_filter.cpp`, using plain `assert()`:

1. **Construction round-trip:** `KalmanFilter<2, 1> kf({1.0, 2.0},
   Matrix<2,2>::Identity())`; assert `kf.state() == Vector<2>{1.0, 2.0}`
   and `kf.covariance() == Matrix<2,2>::Identity()`.
2. **Predict-only, zero process noise:** `F = [[1, 1], [0, 1]]` (dt = 1),
   `Q` = zero matrix, initial state `{0.0, 1.0}` (position 0, velocity 1).
   After one `predict()`, assert `state()` is within 1e-9 of `{1.0, 1.0}`
   and covariance grew consistently with `F * P0 * F^T` (no `Q` added).
3. **Update with well-conditioned `S`:** initial state `{0.0, 0.0}`,
   `P0 = Identity`, `H = [1, 0]` (observe position only), `R = [[0.1]]`,
   measurement `z = {5.0}`. Assert `update(...)` returns a value equal to
   `true`, and the resulting position estimate moved from `0.0` toward
   `5.0` (strictly greater than `0.0`, strictly less than or equal to
   `5.0`).
4. **Update with singular `S`:** same setup as above but `H = [0, 0]`
   (zero row) and `R = [[0.0]]`, making `S` the zero matrix (singular).
   Assert `update(...)` returns `std::nullopt`, and `state()`/`covariance()`
   after the call exactly equal their values before the call.
5. **Multi-step convergence (constant-velocity tracking):** simulate a true
   1D state evolving as `position += velocity * dt` with `dt = 1.0`,
   `velocity = 2.0` held constant, for 50 steps. At each step: `predict()`
   with `F = [[1, dt], [0, 1]]`, fixed `Q = diag(0.01, 0.01)`; generate a
   noisy position-only measurement (true position + a fixed, deterministic
   per-step offset drawn from a small pre-computed sequence — no
   non-deterministic RNG, so the test is reproducible) and `update()` with
   `H = [1, 0]`, `R = [[0.25]]`. After the loop, assert the absolute error
   between `state()`'s position component and the true simulated position
   is below `0.5` for each of the last 10 steps.
6. **Dimension-parameter independence:** the singular-update test (test 4)
   and the convergence test (test 5) instantiate `KalmanFilter` at
   different `<StateDim, MeasDim>` values than each other (e.g. `<2,1>` for
   both is acceptable only if a third instantiation elsewhere in the file
   uses a different pair — otherwise adjust one test's dimensions, e.g. add
   a `<3,1>` position/velocity/acceleration variant of test 5, to
   demonstrate the template isn't hard-coded to `<2,1>`).

## Out of Scope

- The Extended Kalman Filter (nonlinear models, Jacobians) — spec 2 of this
  epic.
- Concrete attitude or position/velocity estimators built on top of this
  core — deferred to future navigation epics per epic-01's scope boundary.
- Time-varying `F`/`H`/`Q`/`R` beyond what the `std::function` callback
  shape already permits by construction (a caller *can* supply a callback
  that returns a different matrix each call, e.g. reading `dt` from
  outside; this spec does not add any explicit time/step parameter to
  `predict()`/`update()`'s signature to make time-variation more
  convenient).
- Non-deterministic/random-number-based test scenarios — the convergence
  test uses a fixed, reproducible measurement-noise sequence, not a live
  RNG.
- Numerical threshold tuning for what counts as "singular" — inherited
  as-is from `gnc::math::safe_inverse()` (epic-04 spec 2); this spec does
  not add its own singularity check.
- Serialization, logging, or introspection of filter internals beyond the
  `state()`/`covariance()` accessors.
