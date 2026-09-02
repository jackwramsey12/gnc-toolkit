# State-Space Controller

Status: Approved

## Problem

This is spec 3 of
[epic-03](../../epics/epic-03-control-pid-actuator-limiting.md), which adds
a linear state-feedback control law to `gnc::control`: given a state vector
`x` and a gain matrix `K`, produce the control command `u = -Kx`. Per the
epic's Specs Table, spec 3 has no dependency on specs 1 or 2 — its only
dependency is the `gnc::math` fixed-size vector/matrix primitive named in
EDD-4.

Drift check: scope aligns with parent epic — this spec covers exactly the
epic's scope boundary item "State-space controller: linear state-feedback
control law (`u = -Kx`) over a fixed-size state vector and gain matrix."
One correction to the epic's own framing, flagged per the write-spec
skill's drift-check step: EDD-4 describes the `gnc::math` vector/matrix
dependency as "external and unresolved," and epic-04's own document still
says `Status: Draft`. In fact `gnc::math::Vector<N>`, `Matrix<Rows, Cols>`,
and `safe_inverse()` already exist in the repository
(`include/gnc/math/linalg.hpp`, `include/gnc/math/safe_inverse.hpp`,
exercised by `tests/test_linalg.cpp` and `tests/test_safe_inverse.cpp`, and
already consumed by `gnc::navigation::KalmanFilter`). This is not scope
drift — no epic-deferred item is being pulled in — it is simply that the
blocking dependency EDD-4 flagged as open has since landed. This spec is
written against the real, existing API rather than an assumed one.

## Design Decisions

### DD-1: `control_law` is a stateless free function, not a class

**Choice:** The state-space control law is a single function template,
`gnc::control::control_law<InputDim, StateDim>(K, x)`, not a class holding
the gain matrix.

**Why:** Per the user's explicit choice during spec planning. `u = -Kx` has
no state that persists between calls — no integrator, no previous value,
nothing a class constructor would meaningfully fix ahead of per-call
arguments. This mirrors spec 1's DD-1 reasoning exactly: `limit_actuator`
is a free function because its computation is stateless, in contrast to
spec 2's `PidController`, which is a class specifically because a PID loop
*does* need to persist an integral accumulator and previous error across
calls. `control_law` has no such need.

**Alternatives rejected:** A `StateSpaceController` class constructed with
`K` and driven via `.compute(x)` (mirroring `PidController`/
`KalmanFilter`'s "fix config at construction" shape) — rejected by explicit
user choice; there is nothing for such a class to hold that the function
call doesn't already receive as an argument, so a class would add
construction ceremony with no corresponding state to justify it.

### DD-2: General multi-input gain matrix, `K: Matrix<InputDim, StateDim>`, `u: Vector<InputDim>`

**Choice:** `control_law` is templated on two independent compile-time
dimensions, `InputDim` and `StateDim`. The gain matrix is
`gnc::math::Matrix<InputDim, StateDim>`, the state vector is
`gnc::math::Vector<StateDim>`, and the returned control command is
`gnc::math::Vector<InputDim>`. A single-actuator controller is simply the
`InputDim = 1` case — there is no separate scalar-output overload.

**Why:** Per the user's explicit choice during spec planning, and
consistent with epic-04 EDD-5: `gnc::math::Matrix<Rows, Cols>` is already
general-rectangular (`KalmanFilter`'s `H` is `MeasDim x StateDim`, generally
non-square), and the epic's own framing of `u = -Kx` does not restrict `u`
to a scalar. Templating on `InputDim` separately from `StateDim` costs
nothing beyond what `Matrix<Rows, Cols>` already provides and avoids
needing a second, differently-shaped version of this function later if a
consumer needs more than one actuator.

**Alternatives rejected:** A single-control-input restriction (`K` as a
`1 x StateDim` row, `u` as a plain `double`) — rejected by explicit user
choice; would need a breaking rework to add multi-input support later,
where the general form costs nothing extra now.

### DD-3: Degenerate input is non-finite elements in `K` or `x`, checked via `allFinite()`; dimension mismatch is a compile-time error, not a runtime case

**Choice:** `control_law` returns `std::nullopt` if `K.allFinite()` is
`false` or `x.allFinite()` is `false` (Eigen's built-in per-element
finiteness check), and otherwise always returns a present
`gnc::math::Vector<InputDim>` equal to `-K * x`. The epic's own Acceptance
Criteria names "mismatched state/gain dimensions" as this spec's
degenerate case, but with `K` and `x` as fixed-size types parameterized on
the same `StateDim`, a shape mismatch between them is a template
type-deduction failure at compile time — there is no way to call
`control_law` with incompatible shapes in the first place, so there is
nothing left for a runtime check to catch. This spec substitutes
element-wise non-finiteness as its concrete degenerate case instead.

**Why:** Per the user's explicit choice during spec planning, made after
confirming the epic's named example no longer applies: `Matrix<Rows, Cols>`
already uses exactly this compile-time-restriction pattern elsewhere (per
epic-04 EDD-5, `safe_inverse()`'s square-only requirement is a compile
error via its `Matrix<N, N>` signature, not a runtime check), so relying on
the type system here rather than re-deriving a runtime shape check is
consistent with that precedent. Once shape correctness is guaranteed by the
compiler, the only way `-K * x` can still produce a nonsensical result
(EDD-2's concern) is a non-finite element already present in `K` or `x` —
e.g. a caller passing a NaN sensor reading or an unset gain — so checking
that is what keeps this spec's `std::optional` return meaningful rather
than vestigial, and keeps it consistent with specs 1-2's non-finite checks
(spec 1 DD-3, spec 2 DD-4) and EDD-2's general policy.

**Alternatives rejected:** Dropping `std::optional` entirely and returning
a plain `gnc::math::Vector<InputDim>` (reasoning that a fixed-size,
compile-time-shape-checked multiply can never fail) — considered and
rejected by explicit user choice in favor of keeping the `std::optional`
convention EDD-2 establishes toolkit-wide, using non-finite-element
checking as this spec's concrete degenerate case rather than declaring
there is none.

## Technical Approach

### Files

- `include/gnc/control/state_space_controller.hpp` — new header,
  `gnc::control` namespace. Header-only: `control_law` is templated on the
  compile-time dimensions `InputDim`/`StateDim`, so per `CLAUDE.md`'s
  compile-time-dimensioned-template exception there is no fixed set of
  symbols a `.cpp` file could define. This mirrors
  `include/gnc/math/linalg.hpp` and `include/gnc/math/safe_inverse.hpp`,
  which are header-only for the same reason.
- `tests/test_state_space_controller.cpp` — new test executable.

There is no corresponding `src/*.cpp` file and no
`add_library(gnc ...)` registration for this spec.

### Signature

```cpp
// include/gnc/control/state_space_controller.hpp
#pragma once

#include <optional>

#include "gnc/math/linalg.hpp"

namespace gnc::control {

// Linear state-feedback control law u = -Kx.
//
// K: InputDim x StateDim gain matrix
// x: StateDim state vector
//
// Returns std::nullopt if K or x contains a non-finite (NaN/Inf) element
// (see DD-3); otherwise always returns a present Vector<InputDim> equal to
// -K * x. Dimension compatibility between K and x is enforced at compile
// time via the InputDim/StateDim template parameters -- there is no
// runtime dimension-mismatch case (see DD-3).
template <int InputDim, int StateDim>
std::optional<gnc::math::Vector<InputDim>> control_law(
    const gnc::math::Matrix<InputDim, StateDim>& K,
    const gnc::math::Vector<StateDim>& x)
{
    if (!K.allFinite() || !x.allFinite()) {
        return std::nullopt;
    }

    return -K * x;
}

}  // namespace gnc::control
```

### CMakeLists.txt edits

No change to `add_library(gnc ...)`'s sources (header-only, see Files
above). Add a new test executable and CTest entry, mirroring the existing
`test_apogee_guidance` pattern:

```cmake
add_executable(
    test_state_space_controller
    tests/test_state_space_controller.cpp
)

target_link_libraries(
    test_state_space_controller
    PRIVATE
        gnc
)

add_test(
    NAME state_space_controller_test
    COMMAND test_state_space_controller
)
```

### Connection to existing code

`state_space_controller.hpp` includes `gnc/math/linalg.hpp` directly for
`gnc::math::Vector<N>`/`Matrix<Rows, Cols>` — the same primitives
`gnc::navigation::KalmanFilter` already consumes
(`include/gnc/navigation/kalman_filter.hpp`). No dependency on spec 1 or
spec 2's headers, matching the epic's Specs Table ("Spec 3 has no
dependency on specs 1 or 2 within this epic").

## Constraints

- Must live in the `gnc::control` namespace per `CLAUDE.md` and epic-03's
  metadata (`Namespace path: include/gnc/control/`).
- Must follow the existing test convention: plain `assert()`, no test
  framework dependency.
- Must stay within the scope boundary defined in
  [epic-03](../../epics/epic-03-control-pid-actuator-limiting.md). LQR
  (gain computation) is explicitly deferred and not in scope for this
  spec — `control_law` takes `K` as a caller-supplied input, never computes
  it.
- `double` scalar precision throughout, via `gnc::math::Vector`/`Matrix`'s
  existing `double`-only convention (epic-04 EDD-2), per EDD-1.
- Must return `std::optional<gnc::math::Vector<InputDim>>`, never
  `assert()` or throw, on a non-finite input element, per EDD-2 and DD-3.
- Must not introduce a runtime dimension check — dimension compatibility
  between `K` and `x` is a compile-time property of the `InputDim`/
  `StateDim` template parameters, per DD-3.

## Acceptance Criteria

- `control_law(K, x)` with `K` a `Matrix<2, 2>` identity matrix and
  `x = Vector<2>(2.0, 3.0)` returns a present value within `1e-9` of
  `Vector<2>(-2.0, -3.0)` — confirms `u = -Kx` for the simplest case.
- `control_law(K, x)` with `K` a `Matrix<1, 3>` row `[1.0, 2.0, 3.0]` and
  `x = Vector<3>(1.0, 1.0, 1.0)` (single-input, 3-state) returns a present
  value within `1e-9` of `Vector<1>(-6.0)` — confirms the `InputDim = 1`
  case and a non-square gain matrix.
- `control_law(K, x)` with `K` a `Matrix<2, 3>` and a hand-computed
  3-state example returns a present `Vector<2>` matching the hand-computed
  `-Kx` result within `1e-9` — confirms the general multi-input,
  non-square case (DD-2), matching the epic's own Acceptance Criteria
  wording ("matching a hand-computed result for a small ... example within
  a defined tolerance").
- `control_law(K, x)` with `x = Vector<N>::Zero()` for any valid `K`
  returns a present value equal to `Vector<InputDim>::Zero()` — confirms
  the zero-state edge case.
- `control_law(K, x)` returns `std::nullopt` when `K` contains a NaN
  element, with an otherwise-valid finite `x` — confirms DD-3's
  non-finite-`K` check.
- `control_law(K, x)` returns `std::nullopt` when `x` contains an Inf
  element, with an otherwise-valid finite `K` — confirms DD-3's
  non-finite-`x` check.

## Testing Requirements

`tests/test_state_space_controller.cpp`, using plain `assert()`, mirroring
`test_linalg.cpp`/`test_safe_inverse.cpp`'s style (a `nearly_equal` helper
with `1e-9` tolerance, one `{ ... }`-scoped block per scenario).

1. **Identity gain, 2-state:** `K = Matrix<2, 2>::Identity()`,
   `x = Vector<2>(2.0, 3.0)`. Assert result present and within `1e-9` of
   `Vector<2>(-2.0, -3.0)`.
2. **Single-input, 3-state:** `K` a `Matrix<1, 3>` row `[1.0, 2.0, 3.0]`,
   `x = Vector<3>(1.0, 1.0, 1.0)`. Assert result present and within
   `1e-9` of `Vector<1>(-6.0)`.
3. **General multi-input, non-square, 3-state:** `K` a `Matrix<2, 3>`:
   ```
   1.0, 0.0, 2.0
   0.0, 1.0, 1.0
   ```
   `x = Vector<3>(1.0, 2.0, 3.0)`. Hand-computed `Kx = (1.0*1.0 + 0.0*2.0 +
   2.0*3.0, 0.0*1.0 + 1.0*2.0 + 1.0*3.0) = (7.0, 5.0)`, so expected result
   is `Vector<2>(-7.0, -5.0)`. Assert result present and within `1e-9` of
   that.
4. **Zero state vector:** `K` any valid finite `Matrix<2, 2>` (e.g. the
   identity), `x = Vector<2>::Zero()`. Assert result present and equal to
   `Vector<2>::Zero()` (within `1e-9`).
5. **Zero gain matrix:** `K = Matrix<2, 2>::Zero()`,
   `x = Vector<2>(5.0, -3.0)`. Assert result present and equal to
   `Vector<2>::Zero()` (within `1e-9`) — confirms an all-zero (but finite)
   gain is not itself treated as degenerate.
6. **Non-finite K:** `K` a `Matrix<2, 2>` with one element set to
   `std::nan("")`, otherwise valid; `x = Vector<2>(1.0, 1.0)`. Assert
   `std::nullopt`.
7. **Non-finite x:** `K = Matrix<2, 2>::Identity()`; `x` a `Vector<2>`
   with one element set to positive infinity. Assert `std::nullopt`.
8. **Negative gains:** `K` a `Matrix<2, 2>` with negative diagonal entries
   (e.g. `-1.0, -2.0`), `x = Vector<2>(3.0, 4.0)`. Assert result present
   and within `1e-9` of the hand-computed `-Kx` (`Vector<2>(3.0, 8.0)`) —
   confirms no unintended sign handling beyond the single negation in
   `u = -Kx`.

## Out of Scope

- Computing `K` itself (pole placement, LQR/Riccati-based gain synthesis)
  — per epic-03's Scope Boundary, `control_law` takes `K` as a
  caller-supplied input; LQR is explicitly deferred at the epic level.
- Reference tracking (`u = -K(x - x_ref)`) or feedforward terms — this
  spec implements only the regulator-to-origin form the epic names
  (`u = -Kx`); a nonzero setpoint is not part of this spec's interface.
- State estimation / observers — producing the state vector `x` this
  function consumes is `gnc::navigation::KalmanFilter`'s responsibility,
  not this spec's.
- A runtime dimension-mismatch check or error path — per DD-3, dimension
  compatibility between `K` and `x` is a compile-time property of the
  `InputDim`/`StateDim` template parameters.
- Actuator interfacing / hardware output, and actuator bounds/saturation
  on the returned `u` — per epic-03's Scope Boundary, this produces a
  control signal value, not hardware I/O; a caller needing saturation can
  pass this spec's output through spec 1's `limit_actuator` per element,
  but this spec does not do so itself.
- `float` or other scalar-type support — per epic-04 EDD-2 and epic-03
  EDD-1, `double` only.
