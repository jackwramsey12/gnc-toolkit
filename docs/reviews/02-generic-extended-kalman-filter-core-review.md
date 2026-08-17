# Review: Generic Extended Kalman Filter Core

Reviewer: Claude Code (clean context: yes)
Date: 2026-08-17
Spec: docs/specs/epic-01-navigation-kalman-filter-core/02-generic-extended-kalman-filter-core.md
Code: include/gnc/navigation/extended_kalman_filter.hpp, tests/test_extended_kalman_filter.cpp, CMakeLists.txt
Build: PASS
CTest: 5 passed / 0 failed / 5 total

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | 10/10 | All 5 ACs verified — see checklist below. |
| Design decisions followed | 10/10 | DD-1 through DD-6 all followed precisely; predict()/update() bodies match the spec's pseudocode line-for-line, including evaluating `process_jacobian(x_)` before `x_` is overwritten and using `measurement_model(x_)` (not `H*x_pred`) for the innovation per DD-5. |
| Constraints respected | 10/10 | `gnc::navigation` namespace, plain `assert()` tests, compile-time `int` template params, no heap allocation beyond `std::function`, no partial mutation on the `update()` failure path (S computed into locals before any write to `x_`/`P_`), Jacobians evaluated at the exact states the spec specifies (verified independently by test 5). |
| Nothing out of scope added | 10/10 | No finite-difference fallback, no inheritance from `KalmanFilter`, no attitude/position estimator, no RNG in tests (deterministic offset sequence, documented in decision D-1). |
**Subtotal: 40/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | 9/10 | Mirrors `kalman_filter.hpp`'s structure and comment style closely (consistent with the existing codebase convention, not a violation of the "don't restate what code does" guideline since it matches the established pattern). Minor nit: `CMakeLists.txt` now ends without a trailing newline (visible in the diff as `\ No newline at end of file`) — harmless but inconsistent with typical POSIX text-file convention. |
| Error handling | 10/10 | `std::optional<bool>` used exactly as spec'd; `update()`'s singular-`S` path returns `std::nullopt` before touching any member state, verified bit-for-bit by test 4. |
| No hardcoded values or shortcuts | 10/10 | No magic numbers without named constants (`kG`, `kL`, `kDt` in tests), no TODO/FIXME/HACK markers found. |
**Subtotal: 29/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | 10/10 | All 7 Testing Requirements from the spec are implemented as discrete blocks in `test_extended_kalman_filter.cpp`, registered as both a CMake executable and a CTest entry (`extended_kalman_filter_test`). |
| Tests verify behavior | 10/10 | Real numeric assertions with appropriate tolerance (`nearly_equal` at 1e-9 for predict-step checks, exact `==` for the bit-for-bit-unchanged singular-update case), not mere "did it run" checks. |
| Edge cases covered | 10/10 | Singular `S`, Jacobian-called-with-correct-state verification (test 5), 100-step convergence with deterministic noise, and a structurally distinct `<3,1>` dimension pair (test 7) satisfying EDD-4/DD-6 and the dimension-independence AC. |
**Subtotal: 30/30**

---
## Total: 99/100

## Verdict
**APPROVED**

Two trivial, non-blocking nits (not deducted beyond the 1 point above, informational only):
1. `CMakeLists.txt` is missing a trailing newline after the new `add_test` block — cosmetic.
2. Test 1 (construction round-trip) uses `isApprox()` rather than exact equality; the spec's wording says "returns exactly the values passed to the constructor." Functionally equivalent here since `x_`/`P_` are unmodified copies with no intervening arithmetic, so this does not affect correctness, but a literal reading of the AC would use `==`/exact componentwise comparison.

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| Construction round-trip returns exactly the constructor's values | PASS — test 1 (via `isApprox`, see nit above) |
| `predict()` with hand-chosen nonlinear model/Jacobian, `Q=0`, advances state to `process_model(x0)` and covariance to `F*P0*F^T` within 1e-9 | PASS — test 2 |
| `update()` with well-conditioned `S` returns `true` and moves the state strictly closer to the true value | PASS — test 3 |
| `update()` with singular `S` returns `std::nullopt` and leaves state/covariance bit-for-bit unchanged | PASS — test 4 |
| 100-step pendulum convergence: `theta` error below tolerance for the last 20 steps | PASS — test 6 |
| Jacobians called with the expected state argument (linearization at current estimate, not stale/default) | PASS — test 5 |
| Dimension-parameter independence (distinct `<StateDim, MeasDim>` instantiations) | PASS — test 7 (`<3,1>`) |
