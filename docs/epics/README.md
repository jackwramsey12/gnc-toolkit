# Epics Index

Status of each epic and how they depend on one another. See the individual
epic files for full detail; this file exists so the cross-epic build order
doesn't have to be reconstructed by reading all five Metadata sections.

| Epic | Subsystem | Status | Blocked on |
|---|---|---|---|
| [epic-01](epic-01-navigation-kalman-filter-core.md) | `gnc::navigation` | Draft | epic-04 (all specs) |
| [epic-02](epic-02-guidance-apogee-targeting.md) | `gnc::guidance` | Draft | epic-04 (all specs) |
| [epic-03](epic-03-control-pid-actuator-limiting.md) | `gnc::control` | Draft | epic-04 (spec 3 only) |
| [epic-04](epic-04-math-fixed-size-vector-matrix.md) | `gnc::math` | Draft | none |
| [epic-05](epic-05-frames-rotations-and-reference-frames.md) | `gnc::frames` | Draft | epic-04 (all specs) |

## Build order

```
epic-04 (math)
  │
  ├── unblocks ──> epic-01 (navigation)          [specs 1, 2 — both need Vector<N>/Matrix<Rows,Cols>]
  ├── unblocks ──> epic-02 (guidance)             [specs 1, 2, 3 — all need Vector<3>, per EDD-2]
  ├── unblocks ──> epic-03 spec 3 (state-space)   [needs Vector<N>/Matrix<Rows,Cols>]
  └── unblocks ──> epic-05 (frames)               [all specs — need Vector<3>/Matrix<3,3>]

epic-03 specs 1–2 (actuator limiting, PID)
  — no gnc::math dependency, double scalars only — can proceed independently, in parallel with epic-04
```

**epic-04 must land first.** Every other epic's Metadata section names it as an
open dependency, but only epic-03 spec 3 calls that out at the per-spec level;
epic-01 and epic-02 are blocked in their entirety, including specs whose own
specs-table "Depends on" column shows no entry (e.g. epic-02 spec 1
`TrajectoryTarget`, which still needs `Vector<3>` per epic-02's EDD-2).
epic-04 itself is now a thin integration layer — Eigen (vendored via CMake
`FetchContent`) provides essentially everything, and `gnc::math::Vector<N>`/
`Matrix<Rows,Cols>` are just type aliases over Eigen types, so this is
expected to be quick to land relative to a from-scratch math library.

**epic-03 specs 1–2 are the only work items with zero `gnc::math` dependency**
and can be built/tested before or during epic-04, per epic-03's EDD-1
(`double` scalars throughout).

**epic-05 additionally depends on epic-04 being API-stable**, not just
existing in draft form — per epic-05 EDD-1, no spec in epic-05 may locally
reimplement `Vector<3>`/`Matrix<3,3>` as a stopgap, so epic-05 work shouldn't
start until epic-04's specs 1–2 are actually complete, not just drafted.

## Cross-cutting conventions

- **Error signaling:** all fallible operations across every epic return
  `std::optional<T>` — see epic-04 EDD-6, the canonical definition referenced
  by epic-01 EDD-3, epic-02 EDD-3, epic-03 EDD-2, and epic-05 EDD-5.
  `gnc::math::safe_inverse()` (epic-04 spec 2) is the concrete instance
  epic-01 depends on directly — Eigen's own `Matrix::inverse()` is unchecked
  and must never be called where this convention applies.
- **Namespace layout:** `gnc::<subsystem>`, headers under
  `include/gnc/<subsystem>/`, per CLAUDE.md and README's intended structure.
- **External dependencies:** Eigen3 (header-only, vendored via CMake
  `FetchContent`) is the toolkit's first and, for now, only external
  dependency — introduced by epic-04, consumed by epic-01/02/03/05 only
  through the `gnc::math::Vector<N>`/`Matrix<Rows,Cols>` aliases, never
  referenced directly by name outside `gnc::math`.
