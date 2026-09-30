# Review: State-Space Controller

Reviewer: Claude Code (clean context: yes)
Date: 2026-09-29
Spec: docs/specs/epic-03-control-pid-actuator-limiting/03-state-space-controller.md
Code: working tree (uncommitted) — `include/gnc/control/state_space_controller.hpp` (new), `tests/test_state_space_controller.cpp` (new), `CMakeLists.txt` (modified), `docs/decisions/epic-03-spec-03-state-space-controller-decisions.md` (new)
Build: PASS
CTest: 20 passed / 0 failed / 20 total

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | 10/10 | All 6 AC bullets verified by a passing assertion (see checklist below). Build type is unset (`CMAKE_BUILD_TYPE:STRING=` in the cache), so `NDEBUG` is not defined and the `assert()`s actually execute. |
| Design decisions followed | 10/10 | DD-1: stateless free function template, no class. DD-2: templated on independent `InputDim`/`StateDim`, returns `Vector<InputDim>`; `InputDim = 1` handled by the same template (test 2). DD-3: `allFinite()` on both `K` and `x`, `std::nullopt` on failure, no runtime shape check. I also confirmed DD-3's compile-time claim directly: calling `control_law` with a `Matrix<2, 3>` and a `Vector<2>` fails with `no matching function for call to 'control_law'`. The header matches the spec's Signature block exactly, character for character. |
| Constraints respected | 10/10 | `gnc::control` namespace. Header-only with no `src/*.cpp` and no `add_library` entry, which follows CLAUDE.md's exception for compile-time-dimensioned templates. `double` throughout via `gnc::math` aliases. Never asserts or throws on bad input. Depends only on `gnc/math/linalg.hpp`, with no dependency on spec 1 or 2 headers, as the epic's Specs Table requires. |
| Nothing out of scope added | 10/10 | No gain computation, no reference tracking or feedforward, no saturation of `u`, no runtime dimension check, no `float` overload. The public surface is the single function template. |
**Subtotal: 40/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | 10/10 | The whole thing is a 7-line function body: a guard clause and then the computation, the same early-return shape as `src/actuator_limit.cpp`. The doc comment gives the dimensions of `K` and `x`, the nullopt condition and the compile-time dimension guarantee, and points to DD-3. |
| Error handling | 10/10 | One consistent `std::optional` policy (EDD-2 / DD-3). No invalid state gets through silently: any NaN/Inf in either operand is caught before the multiply. |
| No hardcoded values or shortcuts | 10/10 | No literals in the implementation. No TODO/FIXME/HACK markers. |
**Subtotal: 30/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | 10/10 | All 8 Testing Requirements scenarios have a scoped block, in spec order. The test is registered as executable `test_state_space_controller` and CTest entry `state_space_controller_test` (`CMakeLists.txt:375-389`), following the existing pattern. |
| Tests verify behavior | 10/10 | Every expected element is checked against a hand-computed value with an absolute `1e-9` tolerance. Decision D-1 records a reasonable choice: element-wise `nearly_equal` instead of `isApprox`, because `isApprox` uses a relative tolerance and the spec specifies an absolute `1e-9`. Test 8 (negative gains) specifically guards against a double negation, and test 5 confirms an all-zero `K` is not treated as degenerate. |
| Edge cases covered | 8/10 | The non-finite cases cover only NaN in `K` (test 6) and +Inf in `x` (test 7), which is exactly what the spec asks for. Not covered: −Inf, NaN in `x`, Inf in `K`, and a non-finite value in a non-first row of a non-square `K` (for example, `Matrix<2, 3>` element `(1, 2)`). `allFinite()` handles all of these, so the risk is low. Still, one or two more cases would protect against a future refactor that replaces `allFinite()` with something narrower, such as `hasNaN()`. Also untested is DD-3's compile-time rejection of mismatched shapes. A plain-`assert()` suite can't express a negative compile test, but an `is_invocable`-style `static_assert` could. |
**Subtotal: 28/30**

---
## Total: 98/100

## Verdict
**APPROVED**

Optional, non-blocking follow-ups:
1. Add one or two more non-finite scenarios to `tests/test_state_space_controller.cpp`, for example NaN in `x` and −Inf in an off-diagonal element of a `Matrix<2, 3>` gain, so the check can't later be narrowed to NaN-only or +Inf-only without a test failing.
2. Optionally encode DD-3's compile-time guarantee as a `static_assert` using a detection idiom (`!std::is_invocable_v<...>` on a lambda wrapper, or a SFINAE helper) with `Matrix<2, 3>` and `Vector<2>`, so the "no runtime dimension case" claim is checked by the build and not only described.

## Spec feedback
- The spec is precise and testable. Every AC names concrete inputs, expected outputs and a tolerance.
- As the spec's own drift check notes, epic-03's EDD-4 still calls the `gnc::math` dependency "external and unresolved", and epic-04 is still marked `Status: Draft`. These documents should be updated so the next spec doesn't have to re-derive this.
- Epic-03's Acceptance Criteria still names "mismatched state/gain dimensions" as the degenerate case. DD-3 correctly substitutes non-finite elements for it, but the epic text should be amended to match.

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| Identity `Matrix<2, 2>`, `x = (2, 3)` → `(-2, -3)` within `1e-9` | PASS — test 1 |
| `Matrix<1, 3>` `[1, 2, 3]`, `x = (1, 1, 1)` → `(-6)` within `1e-9` | PASS — test 2 |
| `Matrix<2, 3>` hand-computed example → `-Kx` within `1e-9` | PASS — test 3, `(-7, -5)` |
| `x = Zero()` → `Vector<InputDim>::Zero()` | PASS — test 4 (identity `K`) |
| NaN in `K`, finite `x` → `std::nullopt` | PASS — test 6 |
| Inf in `x`, finite `K` → `std::nullopt` | PASS — test 7 |
