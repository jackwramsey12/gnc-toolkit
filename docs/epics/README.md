# Epics Index

Status of each epic and how they depend on one another. See the individual
epic files for full detail; this file exists so the cross-epic build order
doesn't have to be reconstructed by reading all five Metadata sections.

| Epic | Subsystem | Status | Implementation | Depended on |
|---|---|---|---|---|
| [epic-01](epic-01-navigation-kalman-filter-core.md) | `gnc::navigation` | Approved | Complete (2/2 specs) | epic-04 (all specs) |
| [epic-02](epic-02-guidance-apogee-targeting.md) | `gnc::guidance` | Approved | Complete (3/3 specs) | epic-04 (all specs) |
| [epic-03](epic-03-control-pid-actuator-limiting.md) | `gnc::control` | Draft | Complete (3/3 specs) | epic-04 (spec 3 only) |
| [epic-04](epic-04-math-fixed-size-vector-matrix.md) | `gnc::math` | Draft | Complete (2/2 specs) | none |
| [epic-05](epic-05-frames-rotations-and-reference-frames.md) | `gnc::frames` | Approved | Complete (7/7 specs) | epic-04 (all specs) |

"Status" is the epic document's own `Status:` line; "Implementation" tracks
whether every spec in the epic's Specs Table has been built and reviewed
(each has a matching file under `docs/decisions/` and `docs/reviews/`).

## Build order

All five epics are implemented. The order below is the dependency order they
were built in, kept for reference when adding new epics that build on these.

```
epic-04 (math)
  │
  ├── unblocked ──> epic-01 (navigation)          [specs 1, 2 — both need Vector<N>/Matrix<Rows,Cols>]
  ├── unblocked ──> epic-02 (guidance)             [specs 1, 2, 3 — all need Vector<3>, per EDD-2]
  ├── unblocked ──> epic-03 spec 3 (state-space)   [needs Vector<N>/Matrix<Rows,Cols>]
  └── unblocked ──> epic-05 (frames)               [all specs — need Vector<3>/Matrix<3,3>]

epic-03 specs 1–2 (actuator limiting, PID)
  — no gnc::math dependency, double scalars only — independent of epic-04
```

epic-04 landed first as a thin integration layer: Eigen (vendored via CMake
`FetchContent`) provides essentially everything, and `gnc::math::Vector<N>`/
`Matrix<Rows,Cols>` are type aliases over Eigen types. Per epic-05 EDD-1, no
downstream epic reimplemented `Vector<3>`/`Matrix<3,3>` locally as a stopgap.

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
