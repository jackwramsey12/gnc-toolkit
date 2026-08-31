# Review: Safe Inverse

Reviewer: Claude Code (clean context: yes — this session was opened fresh for `/review`, with no prior turns writing the spec or implementation)
Date: 2026-08-13
Spec: docs/specs/epic-04-math-fixed-size-vector-matrix/02-safe-inverse.md
Code: working tree changes — `include/gnc/math/safe_inverse.hpp`, `tests/test_safe_inverse.cpp`, `CMakeLists.txt` (safe_inverse test registration), `docs/decisions/epic-04-spec-02-safe-inverse-decisions.md`
Build: PASS (clean rebuild of `test_safe_inverse`, no warnings)
CTest: 3 passed / 0 failed / 3 total

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | 10/10 | All 7 criteria verified directly: build succeeds with `test_safe_inverse`; 2×2, 3×3, 6×6 invertible/singular/near-singular cases all pass with correct values; non-square rejection is structural (DD-4 signature), matching the spec's own verification method. |
| Design decisions followed | 10/10 | DD-1 (inherits epic-04 EDDs) through DD-4 (single-`N` signature for the square restriction) all followed exactly, including DD-3's choice to leave Eigen's `FullPivLU` threshold untouched (no `setThreshold()` call anywhere in the header). |
| Constraints respected | 10/10 | `gnc::math` namespace, header-only per EDD-3/CLAUDE.md's compile-time-dimension exception, `assert()`-only test convention, `1e-9` tolerance helper — all present. `safe_inverse()` never calls `.inverse()` without first checking `isInvertible()`. |
| Nothing out of scope added | 10/10 | Diff is limited to the new header, new test, the `CMakeLists.txt` test-registration block, and the spec/decision docs. `linalg.hpp`, `clamp.*`, and `examples/` are untouched; no rotation types, no `float` support, no custom threshold parameter, no other Eigen decompositions. |
**Subtotal: 40/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | 10/10 | Single small function, one doc comment explaining the failure policy, matches the style of `linalg.hpp`/`clamp.hpp` (minimal, no incidental complexity). |
| Error handling | 10/10 | Matches the spec's stated policy precisely: `std::nullopt` is the only failure signal, no `assert`/`throw`, and the ill-conditioned path is caught before any unchecked `.inverse()` call — the exact bug this spec exists to prevent. |
| No hardcoded values or shortcuts | 10/10 | No magic numbers (the `1e-9` tolerance lives only in the test helper's default argument, as spec'd), no TODO/FIXME/HACK markers. |
**Subtotal: 30/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | 10/10 | All 8 cases from Testing Requirements are implemented 1:1 in `tests/test_safe_inverse.cpp`, registered as both a CMake executable and a CTest `add_test` entry (`safe_inverse_test`). |
| Tests verify behavior | 10/10 | Assertions check concrete hand-computed values via `nearly_equal` (not just "didn't crash"), and test 8 explicitly exercises `std::optional` usage (`has_value()` before dereference) as the spec requires. |
| Edge cases covered | 10/10 | Exact singularity, near-singularity/ill-conditioning (`1e-20` diagonal entry — below `FullPivLU`'s default relative threshold but not exactly zero), and both small (2×2/3×3) and larger (6×6) dimensions are all covered per spec. |
**Subtotal: 30/30**

---
## Total: 100/100

## Verdict
**APPROVED**

No deviations found between spec, decision log, implementation, and tests. The decision log's claim that the spec's code snippets were used verbatim checks out against the actual files. Build is clean (fresh rebuild, no warnings) and all three CTest targets pass.

One observation outside this spec's scope, noted for awareness rather than as a scoring factor: the repository currently has `build/` tracked in git (visible as numerous modified/untracked `build/*` entries in `git status`), which is unusual and unrelated to this change — worth a separate look, not a mark against this implementation.

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| `cmake -S . -B build && cmake --build build` succeeds with `test_safe_inverse` built | PASS |
| `safe_inverse(Matrix<2,2>{{2,0},{0,4}})` matches `{{0.5,0},{0,0.25}}` within 1e-9 | PASS |
| `safe_inverse(Matrix<3,3>` singular row-combo `)` returns `std::nullopt` | PASS |
| `safe_inverse()` on well-conditioned diagonal `Matrix<6,6>` matches hand-computed inverse | PASS |
| `safe_inverse()` on `Matrix<6,6>` with two identical rows returns `std::nullopt` | PASS |
| `safe_inverse()` on near-singular `Matrix<2,2>` (1e-20 diagonal entry) returns `std::nullopt` | PASS |
| Non-square `Matrix<Rows,Cols>` call fails to compile (via DD-4 signature) | PASS (verified structurally, per spec's own verification method) |
