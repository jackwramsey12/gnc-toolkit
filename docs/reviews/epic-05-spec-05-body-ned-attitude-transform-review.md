# Review: Body ↔ NED local-tangent-plane attitude transform

Reviewer: Claude Code (clean context: yes)
Date: 2026-08-21
Spec: docs/specs/epic-05-frames-rotations-and-reference-frames/05-body-ned-attitude-transform.md
Code: working tree (uncommitted) — `include/gnc/frames/body_ned.hpp`, `src/body_ned.cpp`, `tests/test_body_ned.cpp`, `CMakeLists.txt`
Build: PASS
CTest: 11 passed / 0 failed / 11 total

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | 10/10 | All 6 acceptance criteria have a direct, passing `assert()`. See checklist below. |
| Design decisions followed | 10/10 | DD-1 (wraps passive Body→NED `DCM`, `to_ned()` is the direct call), DD-2 (dedicated class, not free functions over raw `DCM`), DD-3 (`to_body()` implemented as `body_to_ned_.inverse().rotate(v_ned)`, reusing spec 2 DD-6's `DCM::inverse()` rather than inline transpose algebra), and DD-4 (no validation at construction, no `std::optional` anywhere) are all followed exactly as specified, with no deviation. |
| Constraints respected | 10/10 | `gnc::frames` namespace; plain-`assert()` test convention; scope boundary respected (no NED/ECEF/geodetic code); `double` precision throughout via `Vector<3>`/`Matrix<3,3>`; passive-rotation convention implemented via DD-1/DD-3 exactly as stated; blocker (spec 2 DD-6 `DCM::inverse()`) verified already landed (`include/gnc/frames/dcm.hpp:46`, `src/dcm.cpp:59`) before proceeding, per the spec's own decision log; no Eigen type leaks through the public API — only `DCM` and `Vector<3>` appear; no `std::optional` anywhere in this type. |
| Nothing out of scope added | 10/10 | Checked against the Out of Scope list: no Quaternion-based constructor/accessor, no `operator*`/`operator==`/other operators, no multi-hop composition helper, no assert/exception-based error signaling or `std::optional`, no re-derivation of `DCM::inverse()`'s transpose formula. The implementation is exactly the six-method surface (`BodyNedAttitude()`, `identity()`, constructor, `to_ned()`, `to_body()`, `dcm()`) the spec's Technical Approach signature calls for — nothing more. |
**Subtotal: 40/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | 9/10 | Small, single-purpose methods; header comments document the Body→NED direction convention at the type and per-method level, matching `dcm.hpp`/`quaternion.hpp`'s existing doc-comment style. Implementation file mirrors `dcm.cpp`'s plain-definition-per-line structure. |
| Error handling | 10/10 | Consistent with DD-4's "every operation total, no invariant to protect" policy — no `assert()`, no `std::optional`, no dead validation code paths. Matches `EulerAngles`' precedent for wrapping an already-validated representation. |
| No hardcoded values or shortcuts | 10/10 | No magic numbers, no TODO/FIXME/HACK markers, no incomplete paths. |
**Subtotal: 29/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | 10/10 | All 7 items from the spec's Testing Requirements are present in `tests/test_body_ned.cpp` as separate numbered blocks, registered as both `add_executable(test_body_ned ...)` and `add_test(NAME body_ned_test ...)` in `CMakeLists.txt`, mirroring `test_dcm`'s pattern. |
| Tests verify behavior | 10/10 | Assertions check real numeric expected values (identity matrix, worked 90°-about-Z result `{0,-1,0}`, round-trip equality) via a `nearly_equal`/`vectors_nearly_equal`/`matrices_nearly_equal` helper trio at 1e-9 tolerance, not mere execution checks. |
| Edge cases covered | 9/10 | Covers identity no-op, both round-trip directions, the `dcm()` accessor pass-through, the worked 90° example, and (test 7) a direct comparison against `dcm().inverse().rotate()` that specifically guards against DD-3 being reimplemented rather than composed. All cases the spec calls out are present; nothing beyond the spec's own scenario list was tested (e.g., no additional non-90°, non-identity attitude exercised through `to_ned()` alone), but the spec did not call for one either. |
**Subtotal: 29/30**

---
## Total: 98/100

## Verdict
**APPROVED**

No fixes required. Two minor, non-blocking observations for awareness only (not scored down beyond the above, and not requiring action):
- The parent epic's Specs Table (`docs/epics/epic-05-frames-rotations-and-reference-frames.md`) still lists spec 5 as `Draft`, but this is stale epic-wide (specs 1-4 show the same despite being implemented and committed) — not something introduced or owned by this spec.
- `CMakeLists.txt` lacks a trailing newline, but this predates this change (confirmed via `git show HEAD:CMakeLists.txt`) — not introduced by this diff.

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| `BodyNedAttitude()` and `identity()` both have `dcm().matrix()` equal to `Matrix<3,3>::Identity()` (1e-9) | PASS — test 1 |
| `identity().to_ned(v)` equals `v` for a non-trivial `v` | PASS — test 2 |
| `identity().to_body(v)` equals `v` for the same `v` | PASS — test 2 |
| 90°-about-Z `attitude.to_ned({1,0,0})` equals `{0,-1,0}` (1e-9) | PASS — test 4 |
| `attitude.to_body(attitude.to_ned(v))` equals `v` (round trip) | PASS — test 5 |
| `attitude.to_ned(attitude.to_body(v))` equals `v` (round trip, other order) | PASS — test 6 |
| `BodyNedAttitude(d).dcm().matrix()` equals `d.matrix()` (accessor round-trip) | PASS — test 3 |
