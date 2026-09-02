# Review: PID Controller

Reviewer: Claude Code (clean context: yes)
Date: 2026-09-02
Spec: docs/specs/epic-03-control-pid-actuator-limiting/02-pid-controller.md
Code: working tree (untracked) — `include/gnc/control/pid_controller.hpp`, `src/pid_controller.cpp`, `tests/test_pid_controller.cpp`, `CMakeLists.txt` (modified)
Build: PASS
CTest: 19 passed / 0 failed / 19 total

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | 10/10 | All 9 Acceptance Criteria bullets verified: proportional-only, integral accumulation, derivative-on-error, anti-windup freeze vs. wide-bounds growth, `dt <= 0.0` rejection, non-finite `error`/`dt` rejection, inverted-bounds rejection, `reset()` behavior, default `last_direction()`. |
| Design decisions followed | 10/10 | DD-1 through DD-8 all followed exactly. `update()` in `src/pid_controller.cpp:12-43` is a line-for-line match of the Technical Approach's reference implementation — same check order (finite `error`/`dt` → `dt <= 0.0` → finite gains → tentative integral/derivative/unconstrained output → `limit_actuator` → DD-3 freeze condition → unconditional `previous_error_`/`last_direction_` update). No deviations to evaluate. |
| Constraints respected | 10/10 | `gnc::control` namespace; `assert()`-only tests; `double` throughout; `update()` returns `std::optional<double>`, never throws/asserts on bad input; anti-windup routes through `limit_actuator`'s `LimitDirection` rather than a second independent clamp; no dependency on spec 1's boundary semantics changing. |
| Nothing out of scope added | 10/10 | No setters, no back-calculation path, no derivative filtering, no first-call suppression flag, no gain scheduling. Public surface is exactly what's in the spec's Signatures block. |
**Subtotal: 40/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | 10/10 | Single-purpose, guard-clause style identical to `src/actuator_limit.cpp` (early-return validation, then straight-line computation). Class fields are minimal and named consistently with the header's `_` suffix convention. |
| Error handling | 10/10 | Consistent `std::optional` policy matching `EDD-2`/DD-4: no partial state mutation on any failure path (the two early `return std::nullopt` statements at `src/pid_controller.cpp:14-20` and the `limit_actuator` nullopt-forwarding at `src/pid_controller.cpp:27-29` all occur before `integral_`, `previous_error_`, or `last_direction_` are touched). |
| No hardcoded values or shortcuts | 10/10 | No magic numbers, no TODO/FIXME/HACK markers. The only literal (`0.0` for `dt <= 0.0`) is the documented DD-4 threshold, not a hidden constant. |
**Subtotal: 30/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | 10/10 | All 12 Testing Requirements have a corresponding block in `tests/test_pid_controller.cpp`, registered as both a CMake executable (`test_pid_controller`) and a CTest entry (`pid_controller_test`) — verified passing. |
| Tests verify behavior | 10/10 | Assertions check real numeric values with `1e-9` tolerance (`kTol`) via `std::fabs`, not just "did it return." Test 5 additionally cross-checks a tight-bounds controller against a wide-bounds companion to demonstrate the freeze is saturation-driven, not incidental. |
| Edge cases covered | 10/10 | Good coverage of boundary/invalid-input paths (non-positive `dt`, NaN `error`, Inf `dt`, inverted bounds, `reset()`, default `last_direction()`). Tests 7-9 now drive the controller to a non-zero `integral()` (`0.5`) and non-`None` `last_direction()` (`Upper`) via two setup calls before each degenerate call, then assert both stay unchanged — genuinely exercising DD-4's no-partial-mutation guarantee rather than confirming it trivially against the zero default. Test 10 (inverted bounds) is correctly left checking only the zero default, since `limit_actuator` rejects every call on such a controller (spec 1 DD-3) — it can never reach non-zero state in the first place, so there is nothing further to test there. |
**Subtotal: 30/30**

---
## Total: 100/100

## Verdict
**APPROVED**

Update: the Edge Cases gap noted below (Tests 7-10 only checking state-unchanged against the trivial zero default) has been closed — Tests 7-9 were strengthened post-review to set up non-zero `integral()`/`last_direction()` state first. See `tests/test_pid_controller.cpp` Tests 7-9.

Process note: `docs/decisions/epic-03-spec-02-pid-controller-decisions.md` (AMEND-1) documents a caught-and-fixed spec bug — Testing Requirement #6's original numbers contradicted DD-3's own freeze condition. The implementation was correct throughout; the spec's narrative was the error. The redesigned 3-call sequence in Test 6 correctly demonstrates freeze-then-release under DD-3's actual per-call semantics. This is exactly the kind of deviation that should be documented rather than silently "fixed" — well handled.

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| Proportional-only: `kp=1,ki=0,kd=0`, `update(2.0,1.0)` ≈ `2.0` | PASS |
| Integral accumulation: `update(2,1)` then `update(3,1)` ≈ `5.0` | PASS |
| Derivative-on-error: `update(2,1)` then `update(5,1)` ≈ `3.0` | PASS |
| Anti-windup: tight bounds freeze `integral()` while saturated vs. wide bounds grow | PASS |
| `dt <= 0.0` → `nullopt`, state unchanged | PASS (see Edge Cases note above) |
| Non-finite `error`/`dt` → `nullopt` | PASS |
| Inverted bounds (`lower > upper`) → `nullopt` | PASS |
| `reset()` clears `integral()`/`last_direction()`, gains/bounds retained | PASS |
| Default `last_direction()` is `None` before first call | PASS |
