# Review: NED ↔ ECEF (WGS84 geodetic) transform

Reviewer: Claude Code (clean context: yes)
Date: 2026-08-31
Spec: docs/specs/epic-05-frames-rotations-and-reference-frames/06-ned-ecef-transform.md
Code: include/gnc/frames/geodetic.hpp, src/geodetic.cpp, tests/test_geodetic.cpp, include/gnc/frames/ned_ecef.hpp, src/ned_ecef.cpp, tests/test_ned_ecef.cpp, CMakeLists.txt
Build: PASS
CTest: 13 passed / 0 failed / 13 total

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | 10/10 | All 14 acceptance criteria verified directly against test assertions and worked examples; see checklist below. |
| Design decisions followed | 10/10 | DD-1 through DD-6 all followed with no deviation — `GeodeticPosition` unvalidated storage, Heikkinen's closed-form `ecef_to_geodetic` (formula transcribed term-for-term from the spec's pseudocode), total `geodetic_to_ecef`, the four-method `NedEcefFrame` split, the exact North/East/Down closed-form matrix construction via `DCM::from_matrix(m).value()`, and the explicit non-default constructor. |
| Constraints respected | 10/10 | `gnc::frames` namespace, plain `assert()` tests, `double`/radians throughout, WGS84-only constants, `Vector<3>`/`Matrix<3,3>` storage, `std::optional` used only where specified, and no other approved spec-05 header (`dcm.hpp`, etc.) was touched — confirmed via `git diff --stat`. |
| Nothing out of scope added | 10/10 | No ECEF↔ECI code, no geoid/MSL handling, no `body_to_ecef`-style composition helper, no operator overloads on `NedEcefFrame`/`GeodeticPosition`. |
**Subtotal: 40/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | 10/10 | Matches sibling files' style closely (constructor init lists, anonymous-namespace constants, one function per accessor — cf. `src/body_ned.cpp`). `src/geodetic.cpp` now carries a comment naming Heikkinen's algorithm and mapping its single-letter locals to the published notation, and `CMakeLists.txt`'s trailing-newline nit is fixed. |
| Error handling | 10/10 | Exactly matches EDD-5/DD-2/DD-3: `ecef_to_geodetic` is the only function returning `std::optional`, triggered only by the `norm() < 1e-9` origin check; every other operation (`geodetic_to_ecef`, all four `NedEcefFrame` methods) is total, with no stray `assert()` on reachable input. |
| No hardcoded values or shortcuts | 10/10 | All WGS84 constants are named and derived (`kA`, `kF`, `kB`, `kE2`, `kEp2`) with units in comments; no TODO/FIXME/HACK; Heikkinen formula literals (54.0, 3.0, 0.5, etc.) are the algorithm's own constants, matching the spec's technical notes verbatim rather than being invented magic numbers. |
**Subtotal: 30/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | 10/10 | Every one of the spec's 9 `test_geodetic.cpp` and 9 `test_ned_ecef.cpp` scenarios has a corresponding `assert()`, and both are registered as CMake executables + `add_test` entries, mirroring `test_dcm.cpp`'s pattern. |
| Tests verify behavior | 10/10 | Assertions check real worked values (WGS84 semi-major/semi-minor axis, equator/pole/altitude-offset points) with the spec's named tolerances (`kAngleTol = 1e-9`, `kLengthTol = 1e-6`), not just "did it run." DD-4's exact method-pair relationship (`position_to_ecef == origin() + rotate_to_ecef()`) is asserted directly rather than just independently re-checked. |
| Edge cases covered | 10/10 | Origin degeneracy (`nullopt`), out-of-conventional-range latitude (DD-1's no-validation policy), north pole, both hemispheres for round-trip, and `dcm().is_orthonormal()` for DD-5's orthonormality claim — full coverage of everything the spec's Testing Requirements section calls out, nothing more, nothing less. |
**Subtotal: 30/30**

---
## Total: 100/100

## Verdict
**APPROVED**

Both polish items from the initial pass (Heikkinen algorithm attribution comment in `src/geodetic.cpp`, trailing newline in `CMakeLists.txt`) have been applied and verified; rebuild and full CTest suite (13/13) still pass.

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| `GeodeticPosition()`/`::zero()` both zero in all three components | PASS |
| `GeodeticPosition(1.5, -2.5, 100.0)` exact accessors, including out-of-range `latitude() == 4.0` | PASS |
| `geodetic_to_ecef` at equator/prime meridian ≈ `{6378137.0, 0, 0}` | PASS |
| `geodetic_to_ecef` at north pole ≈ `{0, 0, 6356752.314245}` | PASS |
| `geodetic_to_ecef` altitude offset ≈ `{6379137.0, 0, 0}` | PASS |
| `ecef_to_geodetic({0,0,0})` returns `nullopt` | PASS |
| `ecef_to_geodetic({6378137.0,0,0})` inverts equator worked example | PASS |
| Round trip at (28.5°N, -80.6°E, 100 m) within tolerance | PASS |
| Round trip at (-33.9°, 151.2°, 500 m) within tolerance | PASS |
| `rotate_to_ecef` North/East/Down worked example at equator | PASS |
| `origin()` equals `geodetic_to_ecef(reference())` exactly and ≈ `{6378137.0,0,0}` | PASS |
| `position_to_ecef({0,0,0})` equals `origin()` | PASS |
| `position_to_ecef({1,0,0})` ≈ `{6378137.0, 0, 1.0}` | PASS |
| Free-vector round trip at 45°N/-122°E reference | PASS |
| Absolute-position round trip at same reference | PASS |
| `position_to_ecef(v) == origin() + rotate_to_ecef(v)` (DD-4 relationship) | PASS |
| `reference()` accessors equal constructor input exactly | PASS |
