# Review: ECEF ↔ ECI (Earth-rotation) transform

Reviewer: Claude Code (clean context: yes)
Date: 2026-08-31
Spec: docs/specs/epic-05-frames-rotations-and-reference-frames/07-ecef-eci-transform.md
Code: `include/gnc/frames/ecef_eci.hpp`, `src/ecef_eci.cpp`, `tests/test_ecef_eci.cpp`, `CMakeLists.txt` (untracked/uncommitted working-tree changes)
Build: PASS
CTest: 14 passed / 0 failed / 14 total (including `ecef_eci_test`)

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | 10/10 | All 8 spec ACs map 1:1 to the 9 numbered tests in `test_ecef_eci.cpp` and pass. Quarter-rotation math hand-verified: `theta=π/2` gives `R=[[0,-1,0],[1,0,0],[0,0,1]]`, `rotate({1,0,0})=(0,1,0)` and the inverse round-trip both check out exactly as the spec claims. |
| Design decisions followed | 10/10 | DD-1 (direct closed-form matrix via `DCM::from_matrix(m).value()`, not `from_axis_angle`, avoiding its sign trap), DD-2 (no `position_to_*` split), DD-3 (`kEarthRotationRateRadPerSec` public in the header), DD-4 (default ctor / `identity()` both at `elapsed_s=0`) are all implemented exactly as specified, matching the spec's own pseudocode nearly verbatim. |
| Constraints respected | 10/10 | `gnc::frames` namespace, plain-`assert()` tests, no IAU/precession/multi-hop scope creep, `double`/radians/seconds throughout, EDD-3 passive convention, every operation total (no `optional`/assert/throw in the type itself), storage via `Vector<3>`/`Matrix<3,3>`/`DCM`, and `dcm.hpp` untouched (confirmed via `git diff --stat`, only `CMakeLists.txt` + new files changed). |
| Nothing out of scope added | 10/10 | Checked against the Out of Scope list point by point: no IAU precision, no epoch/date type, no `position_to_*` methods, no `body_to_eci()`-style convenience function, no operator overloads, no `GeodeticPosition`/`NedEcefFrame` dependency. Header only includes `dcm.hpp` and `linalg.hpp`, per spec. |
**Subtotal: 40/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | 9/10 | Small, single-purpose methods; matches the established `DCM`-wrapper-type shape (`NedEcefFrame`, `BodyNedAttitude`). Element-wise `m(r,c) = ...` matrix construction differs slightly from `NedEcefFrame`'s `m.col(n) = Vector<3>(...)` style, but that's what the spec's own Implementation Notes prescribe for this closed-form matrix, so it's an intentional, justified difference rather than an inconsistency. |
| Error handling | 10/10 | Correctly implements the "every operation is total" policy: no `assert()`, `optional`, or throw anywhere in the type, matching DD-1's provably-orthonormal-by-construction guarantee and the spec's explicit Out-of-Scope exclusion of error signaling in this type. |
| No hardcoded values or shortcuts | 10/10 | `kEarthRotationRateRadPerSec` is a single named constant, used everywhere `theta` is derived; no TODO/FIXME/HACK; no other magic numbers beyond the `0.0`/`1.0` structural entries of a Z-axis rotation matrix, which is standard and matches sibling files. |
**Subtotal: 29/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | 10/10 | All 9 numbered scenarios from the spec's Testing Requirements are present, in order, and registered as both a CMake executable (`test_ecef_eci`) and a CTest entry (`ecef_eci_test`), matching the `test_dcm`/`test_ned_ecef` pattern exactly. |
| Tests verify behavior | 10/10 | Assertions check real expected values (identity matrix, hand-derived 90°-rotation vectors, exact `elapsed_seconds()` equality) with the two named tolerances (`kAngleTol=1e-9`, `kRotationTol=1e-6`) applied exactly where the spec calls for the looser one — not just "doesn't crash" checks. |
| Edge cases covered | 10/10 | Zero, quarter-rotation, large-magnitude (`1e7`), and negative `elapsed_s` are all exercised, plus an explicit NaN check on the negative-time path and a `dcm()`-vs-`rotate_to_eci()` cross-check (test 9) that guards against a divergent reimplementation. |
**Subtotal: 30/30**

---
## Total: 99/100

## Verdict
**APPROVED**

No fixes required. The one point off code quality is a cosmetic, spec-directed stylistic difference from a sibling file's matrix-construction idiom (element-wise vs. column-wise assignment) — not a defect.

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| `EcefEciFrame()`/`identity()` → identity matrix, `elapsed_seconds()==0.0` | PASS — test 1 |
| `identity().rotate_to_eci`/`rotate_to_ecef` are no-ops for `{1,2,3}` | PASS — test 2 |
| Quarter-rotation ECEF→ECI: `{1,0,0}` → `{0,1,0}` within `1e-6` | PASS — test 3 |
| Quarter-rotation ECI→ECEF: `{0,1,0}` → `{1,0,0}` within `1e-6` | PASS — test 4 |
| `is_orthonormal()` true for `{0, quarter-rotation, 1e7}` | PASS — test 5 |
| Round trip, `elapsed_s=1234.5`, `v={2,-1,0.5}` within `1e-9` | PASS — test 6 |
| Round trip, `elapsed_s=-1234.5`, no NaN, within `1e-9` | PASS — test 7 |
| `elapsed_seconds()` exact for `42.0` | PASS — test 8 |
