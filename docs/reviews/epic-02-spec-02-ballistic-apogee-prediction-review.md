# Review: Ballistic Apogee Prediction

Reviewer: Claude Code (clean context: yes)
Date: 2026-09-02
Spec: docs/specs/epic-02-guidance-apogee-targeting/02-ballistic-apogee-prediction.md
Code: working tree (untracked: `include/gnc/guidance/apogee_predictor.hpp`, `src/apogee_predictor.cpp`, `tests/test_apogee_predictor.cpp`, `docs/decisions/epic-02-spec-02-ballistic-apogee-prediction-decisions.md`; modified: `CMakeLists.txt`)
Build: PASS
CTest: 16 passed / 0 failed / 16 total

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | 10/10 | All six ACs verified against actual test assertions (see checklist below). |
| Design decisions followed | 10/10 | DD-1 through DD-5 all followed exactly, including check ordering (finite → ascending → deceleration finite/positive) matching the spec's own prescribed implementation. |
| Constraints respected | 10/10 | Correct namespace, `assert()`-only tests, `std::optional` (no throw/assert on degenerate input), `double` throughout, callback signature matches DD-1 verbatim, `trajectory_target.hpp/.cpp` untouched (`git diff HEAD` on those files is empty). |
| Nothing out of scope added | 10/10 | No drag model, no `TrajectoryTarget`/decision logic, no time-to-apogee, no horizontal prediction, no numerical integration. |
**Subtotal: 40/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | 9/10 | Small anonymous-namespace `is_finite_vector` helper, linear guard-clause body, matches the header-comment/namespace-brace style of `trajectory_target.hpp`/`safe_inverse.cpp`. Nothing meaningfully improvable. |
| Error handling | 10/10 | Consistently returns `std::nullopt` for every degenerate case listed in DD-3/DD-4; no path silently produces a nonsensical value. |
| No hardcoded values or shortcuts | 10/10 | No magic numbers in the implementation (deceleration is caller-supplied); no TODO/FIXME/HACK markers. |
**Subtotal: 29/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | 10/10 | All 10 Testing Requirements items present in `tests/test_apogee_predictor.cpp`; registered as both `add_executable(test_apogee_predictor ...)` and `add_test(NAME apogee_predictor_test ...)`. |
| Tests verify behavior | 10/10 | Uses exact-value assertions where the arithmetic is exact (test 1) and `nearly_equal`/`kLengthTol = 1e-6` against an independently-computed closed-form value elsewhere (test 2) — real value checks, not just "didn't crash." |
| Edge cases covered | 9/10 | Covers both `velocity.z()` boundary cases (zero, negative), non-positive/non-finite deceleration (zero, negative, NaN, Inf), horizontal invariance, and pluggable-model swap. Minor gap: non-finite checks (tests 5–6) only exercise NaN/Inf in the Z component of position/velocity, not X or Y, even though DD-4 says "any component" and the implementation's `is_finite_vector` checks all three — low risk since the checked code path is component-agnostic, but an X/Y NaN case would have closed the loop completely. |
**Subtotal: 29/30**

---
## Total: 98/100

## Verdict
**APPROVED**

No fixes required to merge. Optional, non-blocking suggestion for a future pass: add an X/Y-component NaN/Inf case to `test_apogee_predictor.cpp`'s non-finite tests (5–6) to fully exercise DD-4's "any component" wording, since the current cases only vary the Z component.

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| Returns a value within `1e-6` of closed-form `v²/2g` for a known constant-deceleration ascending state | PASS — tests 1 (exact, `120.0`) and 2 (`nearly_equal` within `kLengthTol`) |
| Returns `std::nullopt` when `velocity.z() <= 0`, both `== 0` and `< 0` | PASS — tests 3 and 4 |
| Returns `std::nullopt` when any component of `position`/`velocity` is non-finite | PASS — tests 5 and 6 (Z-component NaN/Inf checked; implementation's `is_finite_vector` checks all three components) |
| Returns `std::nullopt` when `deceleration_model` returns non-positive or non-finite | PASS — tests 7 and 8 (zero, negative, NaN, Inf) |
| Result unaffected by X/Y components when Z and deceleration model are fixed | PASS — test 9 |
| Swapping the deceleration-model lambda changes the result with no change to `predict_apogee`'s code/header/signature | PASS — test 10, matches decision log D-1's chosen formula |
