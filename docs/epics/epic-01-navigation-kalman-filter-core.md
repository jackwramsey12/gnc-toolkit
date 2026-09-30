# Epic 01: Navigation — Generic Kalman Filter Core

Status: Approved

## Goal

Establish a reusable, generic state-estimation engine for `gnc::navigation` that later specs and epics (attitude estimation, position estimation, and eventually a full 6-DOF navigation filter) can build on by supplying their own process and measurement models. Rather than hand-writing a bespoke filter per estimation problem, this epic delivers a linear Kalman filter core and an Extended Kalman filter core that are agnostic to what they're estimating — the same engine that tracks a toy constant-velocity state in this epic's own tests should, unmodified, be able to track a rocket's full state once a suitable model is plugged in. This is the foundation the toolkit's eventual 6-DOF simulator use case is expected to sit on top of.

## Metadata

```markdown
Subsystem: gnc::navigation
Namespace path: include/gnc/navigation/
Dependencies: gnc::math fixed-size vector/matrix primitives (multiply, transpose, safe_inverse, add, subtract) — not yet implemented. add/subtract are needed for the predict/update equations themselves (e.g. P_pred = F·P·Fᵀ + Q, x_new = x_pred + K·y), not just multiply/transpose/inverse. Per epic-04, gnc::math::Vector<N>/Matrix<Rows,Cols> are Eigen-backed type aliases; this epic must call gnc::math::safe_inverse() specifically (not Eigen's raw, unchecked Matrix::inverse()) wherever it inverts the innovation covariance, since only safe_inverse() provides the checkable std::optional failure signal EDD-3 requires.

**Resolved:** epic-04 is implemented — `gnc::math::Vector<N>`/`Matrix<Rows, Cols>` (Eigen-backed aliases in `gnc/math/linalg.hpp`) and `safe_inverse()` now exist, and this epic's specs were built on them.
```

## Specs Table

| # | Spec title | Depends on | Status |
|---|-----------|------------|--------|
| 1 | Generic Linear Kalman Filter Core | — | Implemented |
| 2 | Generic Extended Kalman Filter Core | Spec 1 | Implemented |

Each spec must reach its definition of done using only specs already listed above it — no spec may require changes to a spec that comes after it in this table.

## Shared Design Decisions

### EDD-1: Model injection via `std::function` callbacks
**Choice:** Process models, measurement models, and (for the EKF) their Jacobians are supplied to the filter as `std::function` callbacks, not as template parameters or a virtual base-class interface.
**Why:** Lowest ceremony for adding a new model (a lambda, no new class or template instantiation), easiest to unit test without inheritance or template boilerplate, and consistent with the codebase's current all-free-function style. The runtime cost of type erasure is acceptable at this stage (simulation/prototyping, not hard-real-time flight firmware); if embedded-grade performance is needed later, this is a contained interface to swap out.
**Affects specs:** 1, 2

### EDD-2: Fixed-size state and measurement vectors
**Choice:** State and measurement dimensions are compile-time constants (the filter is templated on dimension N), not runtime-sized.
**Why:** No heap allocation, aligns with the toolkit's stated flight-software-prototyping goal (README), and matches common practice in embedded GNC filter implementations. This also fixes the shape of the assumed `gnc::math` vector/matrix primitive as fixed-size, which the future math epic must honor.
**Affects specs:** 1, 2

### EDD-3: Error handling via `std::optional` return
**Choice:** `predict()`/`update()` return `std::optional<T>` (per the toolkit-wide convention in epic-04 EDD-6) rather than using `assert()` or throwing an exception when a numerically singular condition (e.g. non-invertible innovation covariance) is hit.
**Why:** `assert()` compiles to a no-op in release builds, which would let a singular-covariance case silently fall through to garbage/NaN state with no signal to an outside consumer — unacceptable for a library other people depend on. Exceptions are incompatible with `-fno-exceptions` embedded toolchains, which conflicts with the flight-software-prototyping goal. A status/optional return keeps the failure path visible in the function signature and lets the calling application (sim loop, flight computer) decide how to recover, rather than the library deciding for it. Following epic-04 EDD-6's concrete shape (rather than each epic inventing its own) keeps this consistent with `gnc::guidance`, `gnc::control`, and `gnc::frames`. Concretely, this signal originates from computing the Kalman gain via `gnc::math::safe_inverse()` on the innovation covariance `S`, not Eigen's raw `S.inverse()` — `predict()`/`update()` propagate `safe_inverse()`'s `std::nullopt` outward rather than independently re-deriving a singularity check.
**Affects specs:** 1, 2

### EDD-4: Each spec validates its own abstraction against a non-trivial model, in its own tests
**Choice:** Spec 1's test suite must demonstrate multi-step convergence against a realistic (not single-hand-computed-step) linear model, e.g. constant-velocity tracking. Spec 2's test suite must demonstrate multi-step convergence against a genuinely nonlinear model with real Jacobians, e.g. a pendulum or range/bearing tracking problem. No later spec exists whose purpose is to validate an earlier spec's interface.
**Why:** A prior draft of this epic included a third "worked example" spec whose job was to prove the abstraction against a realistic model after the core specs were already done — but if that spec found the interface couldn't cleanly express a real model, the fix would require reopening an already-completed spec. Folding realistic validation into each spec's own definition of done keeps every spec's completion final and self-contained.
**Affects specs:** 1, 2

## Scope Boundary

**In scope:**
- Generic linear Kalman filter core: predict step (state transition + process noise) and update step (measurement model + Kalman gain) over a fixed-size state vector and covariance matrix, with process/measurement models supplied as `std::function` callbacks.
- Generic Extended Kalman filter core: linearization via Jacobian callbacks (state-transition Jacobian, measurement Jacobian), extending spec 1's update mechanics to nonlinear models.
- Optional/status-based error signaling for numerically singular conditions in both cores.
- Self-contained, non-trivial convergence validation within each spec's own tests (per EDD-4).

**Out of scope (deferred):**
- Concrete attitude estimation (quaternion/DCM-based orientation filter) — reason: requires a rotation representation from a future `gnc::frames` epic; this epic only builds the generic engine, not any specific estimator.
- Concrete position/velocity estimation — reason: belongs to a future navigation epic that consumes this generic core with a position-specific model.
- The underlying vector/matrix linear-algebra type itself — reason: assumed as an external dependency on a future `gnc::math` epic; this epic only describes the primitives it needs (fixed-size vector, fixed-size matrix, multiply/transpose/inverse) without pinning down that type's actual API.
- Unscented Kalman Filter (UKF) or particle filters — reason: not required for the stated 6-DOF sim use case at this stage; can be added later if EKF-level linearization proves insufficient.
- Sensor-specific noise modeling or sensor drivers — reason: belongs to whatever consumes this filter core (sim harness or hardware abstraction layer), not the filter math itself.

## Acceptance Criteria

- A consumer can construct a linear KF instance for an N-dimensional state, supply process/measurement model callbacks, and run predict/update in a loop that converges to the true state within a defined tolerance for a constant-velocity tracking scenario.
- A consumer can construct an EKF instance for an N-dimensional state, supply nonlinear process/measurement model callbacks plus their Jacobians, and run predict/update in a loop that converges to the true state within a defined tolerance for a nonlinear tracking scenario.
- The same generic core code path (no attitude- or position-specific code) is exercised by two structurally different plugged-in models across the two specs, demonstrating expandability without modification to the core itself.
- Predict/update calls return a status/optional value a caller can check; a deliberately singular-covariance test case demonstrates the failure path returns a "no update" signal rather than corrupting filter state or crashing the process.

## Risks & Open Questions

- The `gnc::math` fixed-size vector/matrix primitives this epic assumes (multiply, transpose, inverse) don't exist yet. Until a math epic supplies a compatible type, these specs may need to stub or locally define minimal support to unblock implementation — a coordination risk if the eventual `gnc::math` API differs from what's assumed here. *(Resolved: epic-04 landed first; no stub or local reimplementation was needed.)*
- `std::function` overhead (type erasure, possible allocation) is accepted for now; revisiting model injection (e.g. templates) may be needed if this library later targets genuinely hard-real-time embedded flight firmware.
- The specific convergence tolerance and step count for "converges within tolerance" is left for each spec to define concretely; this epic only requires that such a criterion exists and is testable.
- Whether EKF Jacobians may ever be supplied via finite-difference approximation as a fallback, or must always be user-supplied analytically, is undecided — deferred to spec 2.
- **Unlike `gnc::guidance` and `gnc::frames`, this epic's core carries no sub-orbital assumption.** EDD-1's model injection and EDD-2's dimension-as-template-parameter mean the filter core itself doesn't hard-code gravity, flat-Earth kinematics, or any physics — that all lives in whatever process/measurement model callback a consumer supplies. A future orbital state-estimation use case would need a different model callback (and, likely, a different `gnc::math`-level state representation upstream), but not a rework of this epic's `predict()`/`update()` interface. See epic-02's Risks & Open Questions for the toolkit-wide orbital-expansion discussion — this epic is the one piece of that picture that's already orbital-agnostic by construction.
