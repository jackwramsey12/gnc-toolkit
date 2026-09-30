# Epic 05: Frames — Rotations and Reference Frames

Status: Approved

## Goal

Establish `gnc::frames`, the toolkit's attitude-representation and coordinate-frame layer, so that consumers can express a rocket's orientation and position consistently across the frames a collegiate-rocketry flight actually needs: the vehicle body frame, a launch-site local-tangent-plane (NED) frame, Earth-Centered-Earth-Fixed (ECEF), and a simplified Earth-Centered-Inertial (ECI) frame. This epic delivers Quaternion and DCM attitude types, conversions between them and 3-2-1 Euler angles, and the three chained frame-to-frame transforms (Body↔NED, NED↔ECEF, ECEF↔ECI) needed to carry a vector or attitude from the vehicle all the way out to an inertial frame. Epic-01 (navigation) already named this epic's rotation representations as a blocking dependency for concrete attitude estimation; this epic unblocks that, along with any future guidance/control work that needs to reason about orientation or position in more than one frame.

## Metadata

```markdown
Subsystem: gnc::frames
Namespace path: include/gnc/frames/
Dependencies: gnc::math fixed-size Vector<3>/Matrix<3,3> primitives (epic-04, Status: Draft, not yet implemented). This epic assumes epic-04's Vector<N>/Matrix<Rows,Cols> API exists as described and is blocked on it landing first, the same coordination stance epic-01 already took on the same dependency.

**Resolved:** epic-04 is implemented — `gnc::math::Vector<N>`/`Matrix<Rows, Cols>` (Eigen-backed aliases in `gnc/math/linalg.hpp`) and `safe_inverse()` now exist, and this epic's specs were built on them.
```

## Specs Table

| # | Spec title | Depends on | Status |
|---|-----------|------------|--------|
| 1 | Quaternion (attitude representation) | — (external: epic-04 `Vector<3>`) | Implemented |
| 2 | DCM (rotation matrix, attitude representation) | — (external: epic-04 `Vector<3>`, `Matrix<3,3>`) | Implemented |
| 3 | Quaternion ↔ DCM conversion | Spec 1, Spec 2 | Implemented |
| 4 | Euler angles (3-2-1) ↔ Quaternion/DCM conversion | Spec 1, Spec 2, Spec 3 | Implemented |
| 5 | Body ↔ NED local-tangent-plane attitude transform | Spec 2 | Implemented |
| 6 | NED ↔ ECEF (WGS84 geodetic) transform | Spec 2 | Implemented |
| 7 | ECEF ↔ ECI (Earth-rotation) transform | Spec 6 | Implemented |

Each spec must reach its definition of done using only specs already listed above it — no spec may require changes to a spec that comes before it in this table.

## Shared Design Decisions

### EDD-1: Blocked on epic-04 for `Vector<3>`/`Matrix<3,3>`, no local reimplementation
**Choice:** Every spec in this epic uses epic-04's `Vector<3>` and `Matrix<3,3>` directly for storage and arithmetic. No spec defines its own ad hoc 3-element or 3×3 storage as a stopgap.
**Why:** Epic-01 already established this stance for its own `gnc::math` dependency rather than accepting local reimplementation risk. A stopgap type here would need to be reworked (or would silently diverge) once epic-04 lands, and this epic's whole purpose — giving epic-01 a real rotation representation — is undermined if it introduces its own parallel numeric type instead.
**Affects specs:** 1, 2, 3, 4, 5, 6, 7

### EDD-2: DCM is the canonical representation for composing frame-to-frame transforms
**Choice:** `Matrix<3,3>`-backed DCM composition (matrix multiplication) is the mechanism used to chain sequential frame rotations (Body→NED, NED→ECEF, ECEF→ECI). Quaternion is a supported, fully-convertible alternative attitude representation (Spec 3), but multi-frame chain composition is not separately implemented for quaternions.
**Why:** Matrix multiplication composition is the standard, well-understood way to chain several sequential frame rotations, and keeping composition logic in one representation avoids duplicating (and potentially diverging) chain-composition behavior between quaternion and DCM code paths. A consumer who wants a quaternion result from a composed chain converts once via Spec 3 at the end.
**Affects specs:** 2, 3, 5, 6, 7

### EDD-3: Passive, right-handed rotation convention throughout
**Choice:** All rotations in this epic are passive (frame-to-frame coordinate transforms, not active vector rotations): a DCM `R` maps a vector's coordinates from the old frame into the new frame via `v_new = R * v_old`, consistent across Quaternion, DCM, and Euler representations. All frames are right-handed.
**Why:** Active vs. passive and pre- vs. post-multiply convention mismatches are a common source of silent sign/order bugs that are expensive to track down once several specs depend on each other. Passive/coordinate-transform convention matches standard aerospace/GNC textbook treatment (e.g. Titterton & Weston, Zipfel) and is the natural fit for "transform this vector from body frame into NED" style usage this epic exists to support.
**Affects specs:** 1, 2, 3, 4, 5, 6, 7

### EDD-4: Euler angles use the aerospace 3-2-1 (yaw-pitch-roll) convention
**Choice:** Euler angle support (Spec 4) uses the 3-2-1 intrinsic rotation sequence (yaw about Z, then pitch about Y', then roll about X''), the standard aerospace/rocketry body-attitude convention.
**Why:** Matches how rocket/aircraft attitude is conventionally described and expected to be consumed downstream by guidance/control specs, and pairs directly with the Body↔NED attitude usage in Spec 5.
**Affects specs:** 4, 5

### EDD-5: Degenerate/singular cases signaled via `std::optional` return, never `assert()` or throw
**Choice:** Operations with a numerically degenerate case — Euler conversion at gimbal lock (pitch = ±90°), DCM input that fails an orthonormality check, quaternion normalization of a zero-magnitude quaternion — return `std::optional<T>` (per the toolkit-wide convention in epic-04 EDD-6) rather than asserting or throwing.
**Why:** Matches the convention already established in epic-01 EDD-3, epic-02 EDD-3, epic-03 EDD-2, and formalized as the toolkit-wide shape in epic-04 EDD-6, keeping this library consistent end-to-end. `assert()` is a release-mode no-op that would let a degenerate attitude silently propagate as garbage/NaN state; exceptions are incompatible with `-fno-exceptions` embedded targets, which conflicts with the flight-software-prototyping goal these frames types are meant to eventually support.
**Affects specs:** 1, 2, 3, 4

### EDD-6: WGS84 is the sole geodetic ellipsoid model
**Choice:** The NED↔ECEF transform (Spec 6) and any geodetic lat/lon/altitude handling it needs use WGS84 ellipsoid parameters exclusively. No alternate ellipsoid or datum is supported.
**Why:** WGS84 is the de facto standard for GPS and rocketry telemetry/ground-station tooling. Supporting alternate datums pulls in real complexity (datum transformation parameters) with no named consumer requiring it.
**Affects specs:** 6

### EDD-7: ECI is a simplified Earth-rotation-only inertial frame, not a full IAU-precision frame
**Choice:** ECI (Spec 7) is defined as a frame aligned with ECEF at a reference epoch and related to it purely by Earth's mean rotation rate (~7.2921150×10⁻⁵ rad/s) about the Z-axis over elapsed time since that epoch. No precession, nutation, polar motion, or UT1-UTC correction is modeled.
**Why:** Full IAU-conformant ECI is orbital-mechanics-grade precision, beyond the collegiate-rocketry/sim-prototyping scope this toolkit targets (README). A simple rotating-frame model is the standard simplification used in introductory 6-DOF rocket simulations, and this must be stated explicitly since "ECI" without qualification implies the full-precision definition to some readers.
**Affects specs:** 7

## Scope Boundary

**In scope:**
- Quaternion type: construction, normalize, conjugate, compose (Hamilton product), rotate a `Vector<3>`.
- DCM type/operations over `Matrix<3,3>`: construction (identity, axis-angle), compose, rotate a `Vector<3>`, orthonormality check, inverse (added retroactively per spec 2 DD-6, needed by spec 5's Body↔NED reverse transform).
- Quaternion ↔ DCM conversion.
- Euler angle (3-2-1 aerospace) ↔ Quaternion/DCM conversion.
- Body ↔ NED local-tangent-plane attitude transform.
- NED ↔ ECEF transform, including geodetic lat/lon/altitude ↔ ECEF Cartesian conversion at a chosen reference point, using WGS84.
- ECEF ↔ ECI transform using the simplified Earth-rotation-only model (EDD-7).

**Out of scope (deferred):**
- Full IAU-precision ECI (precession, nutation, polar motion, UT1-UTC corrections) — reason: orbital-mechanics-grade precision beyond this epic's collegiate-rocketry/sim scope; revisit only if a consumer needs high-precision orbit propagation.
- Alternate geodetic datums/ellipsoids beyond WGS84 — reason: no named consumer; WGS84 is the standard for GPS/rocketry telemetry.
- Magnetic or gravity field models (e.g. WMM, EGM96) — reason: belongs to a future navigation/sensor-modeling epic, not frame math itself.
- Dedicated multi-hop convenience functions (e.g. a single `body_to_eci`) — reason: achievable by composing Specs 5, 6, and 7's DCMs directly per EDD-2; a convenience spec can be added later if repeated manual composition proves error-prone in practice.
- The `gnc::math` `Vector<N>`/`Matrix<Rows,Cols>` primitives themselves — reason: external dependency on epic-04, not this epic's concern.

## Acceptance Criteria

- A Quaternion and a DCM can each be constructed and converted to the other; round-tripping (Quaternion→DCM→Quaternion or DCM→Quaternion→DCM) reproduces the original within a defined tolerance.
- A DCM constructed from 3-2-1 Euler angles rotates a test `Vector<3>` to match a hand-computed result within tolerance; converting that DCM back to Euler angles reproduces the original angles within tolerance outside of gimbal lock.
- A body-frame vector can be transformed into the local NED frame (and back) given a body attitude expressed as either a DCM or a Quaternion, matching a hand-computed result.
- A geodetic position (lat, lon, alt) at a chosen WGS84 reference point can be converted to ECEF Cartesian coordinates and back within a defined tolerance, and a NED-frame vector at that reference point can be transformed to/from ECEF.
- An ECEF-frame vector can be transformed to/from ECI given elapsed time since a reference epoch, matching a hand-computed rotation for known cases (e.g. zero elapsed time reproduces ECEF == ECI; a quarter-Earth-rotation elapsed time matches a 90° rotation about Z).
- Composing Specs 5, 6, and 7's transforms in sequence (Body → NED → ECEF → ECI) produces a correct end-to-end result for a hand-computed scenario, without requiring a dedicated composition function beyond what EDD-2 already provides.

## Risks & Open Questions

- Epic-04 (`gnc::math` `Vector<3>`/`Matrix<3,3>`) is Status: Draft and not yet implemented; this entire epic is blocked on it landing first, the same coordination risk epic-01 already flagged against the same dependency. *(Resolved: epic-04 landed first; no stub or local reimplementation was needed.)*
- The exact reference-epoch definition for ECI (e.g. a true astronomical epoch like J2000, vs. an arbitrary "t=0 at simulation start") is left to Spec 7 to decide; this epic's collegiate-rocketry scope suggests an arbitrary sim-start epoch may be sufficient rather than true J2000.
- Quaternion internal component order (scalar-first `[w, x, y, z]` vs. scalar-last `[x, y, z, w]`) is left to Spec 1 to decide, but must be documented clearly since this is a common cross-library inconsistency.
- `Quaternion::normalize()`'s mutate-in-place vs. return-new-value convention (Spec 1) should match whatever epic-04 spec 1 decides for `Vector<N>::normalize()` (see epic-04's own open question on this) — the two types are unrelated but a reader of both APIs will expect `normalize()` to mean the same thing everywhere in the toolkit.
- Whether DCM wraps `Matrix<3,3>` directly or is a distinct type enforcing its own orthonormality invariant is left to Spec 2 to decide.
- The concrete numerical threshold and behavior for gimbal lock (pitch = ±90°) in Euler conversion is left to Spec 4 to decide, within the `std::optional`/status policy of EDD-5.
- Whether the WGS84 geodetic ↔ ECEF conversion (Spec 6) uses a closed-form or iterative algorithm is left to Spec 6 to decide.
- **Orbital-mechanics-grade frames are a future-epic question, not this one's.** EDD-7's simplified Earth-rotation-only ECI is the concrete instance of this; epic-02's Risks & Open Questions has a more substantial writeup of what orbital support would require toolkit-wide (gravity model, guidance objective, vehicle model) and what would carry over from the existing epics. See that note for the fuller picture — this epic's piece of it is specifically "full IAU-precision ECI (precession, nutation, polar motion, UT1-UTC)," already called out above.
