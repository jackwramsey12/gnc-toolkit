# Review: Apogee Guidance Decision

Reviewer: Claude Code (clean context: yes)
Date: 2026-09-02
Spec: docs/specs/epic-02-guidance-apogee-targeting/03-apogee-guidance-decision.md
Code: working tree (untracked: `include/gnc/guidance/apogee_guidance.hpp`, `src/apogee_guidance.cpp`, `tests/test_apogee_guidance.cpp`; modified: `CMakeLists.txt`)
Build: PASS
CTest: 17 passed / 0 failed / 17 total

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | 10/10 | All 8 epic/spec acceptance criteria verified against actual assertions — see checklist below. |
| Design decisions followed | 10/10 | DD-1 (struct with command+margin), DD-2 (`optional<double>` param), DD-3 (`>=` deploy, `predicted - target` margin), DD-4 (free function), DD-5 (nullopt on missing/non-finite input, in the exact has_value → isfinite order the spec's implementation notes show) all followed exactly, including the check ordering. |
| Constraints respected | 10/10 | Namespace `gnc::guidance` ✓. `std::optional` param/return, no `assert()`/throw on degenerate input ✓. `double` throughout ✓. `git status` confirms `trajectory_target.hpp/.cpp` and `apogee_predictor.hpp/.cpp` are untouched (only `CMakeLists.txt` modified plus new files) ✓. Implementation reads only `target.altitude()` — no `.position()` X/Y or `.velocity()` access anywhere in `apogee_guidance.cpp` ✓. |
| Nothing out of scope added | 10/10 | No deadband/hysteresis, no actuator interfacing, no cross-call state, no confidence/uncertainty field beyond `margin_m`. The struct, function, and test file contain exactly what the spec's Technical Approach lists and nothing more. |
**Subtotal: 40/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | 10/10 | Single small function, descriptive locals (`predicted`, `target_altitude`, `margin_m`), matches `clamp.hpp`/`clamp.cpp`'s brace/indent/early-return style exactly. |
| Error handling | 10/10 | Consistently returns `std::nullopt` for every degenerate case named in DD-5 (missing prediction, non-finite prediction, non-finite target altitude) — no path silently produces a `GuidanceDecision` from bad input. |
| No hardcoded values or shortcuts | 10/10 | No magic numbers in the implementation (the `0.0` comparison threshold is the spec's own named policy, not an unexplained constant); no TODO/FIXME/HACK markers. |
**Subtotal: 30/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | 10/10 | All 9 numbered Testing Requirements scenarios present in `test_apogee_guidance.cpp`, registered as both a CMake executable (`test_apogee_guidance`) and a CTest entry (`apogee_guidance_test`), mirroring `test_apogee_predictor`'s pattern. |
| Tests verify behavior | 10/10 | Assertions check exact expected values (`margin_m == 200.0`, `== -200.0`, `== 0.0` — safe here since these are the result of one exact `double` subtraction of representable literals, not accumulated float error) and exact command enum values, not just "didn't crash." |
| Edge cases covered | 10/10 | NaN and Inf tested separately for both the prediction and the target altitude (per spec's explicit "tested separately" instruction); exact-equality boundary; X/Y-and-velocity-ignored case; both ends of the `predict_apogee` end-to-end composition (ascending → Deploy, non-ascending → nullopt) with no intermediate unwrapping code, as the spec required. |
**Subtotal: 30/30**

---
## Total: 100/100

## Verdict
**APPROVED**

No fixes requested. The implementation is a near-literal transcription of the spec's own Technical Approach code (header, implementation, and CMake edits), and the test file covers every numbered acceptance criterion and testing requirement with exact-value assertions. Build is clean, all 17 CTest cases pass, and `git status` confirms no already-landed file in `gnc::guidance` was touched.

One process note, not a scoring deduction: `docs/decisions/epic-02-spec-03-apogee-guidance-decision-decisions.md` contains only its header (no `D-*` entries), unlike spec 2's decisions log. This is consistent with the spec itself leaving no open implementation-time judgment calls — every signature, formula, and test value was pinned down in the spec's Technical Approach and Testing Requirements — so there was nothing to log, not an omission.

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| Present result, `Deploy`, `margin_m == 0.0` at exact equality (DD-3) | PASS — test 1 |
| `Deploy` with positive `margin_m` when predicted > target (1200/1000 → 200.0) | PASS — test 2 |
| `Hold` with negative `margin_m` when predicted < target (800/1000 → -200.0) | PASS — test 3 |
| `nullopt` when `predicted_apogee_m` is `nullopt` | PASS — test 4 |
| `nullopt` when prediction is non-finite (NaN, then Inf) | PASS — test 5 |
| `nullopt` when `target.altitude()` is non-finite (NaN, then Inf) | PASS — test 6 |
| Identical decision regardless of target X/Y position or velocity (EDD-5) | PASS — test 7 |
| End-to-end with `predict_apogee` ascending state → `Deploy` | PASS — test 8 |
| End-to-end with `predict_apogee` non-ascending state → `nullopt` | PASS — test 9 |
