# Epic 04: Math — Eigen Integration & Safe Inverse

Status: Draft

## Goal

Establish `gnc::math`'s fixed-size linear-algebra primitives — the open dependency epic-01 (navigation), epic-02 (guidance), epic-03 (control), and epic-05 (frames) each already named — by adopting Eigen rather than hand-rolling a `Vector<N>`/`Matrix<Rows, Cols>` type from scratch. Eigen already implements everything those epics need — construction, element access, `add`/`subtract`/`scale`, `dot`, `magnitude`/`normalize`, matrix-matrix and matrix-vector `multiply`, `transpose` — as mature, well-tested, fixed-size (no-heap-allocation) compile-time-dimensioned types. The one thing Eigen deliberately does *not* provide is what this toolkit's error-handling convention (EDD-6) requires: Eigen's own `Matrix::inverse()` does not check for singularity and will silently return garbage/Inf/NaN on a singular or ill-conditioned input. This epic's entire remaining scope is wiring Eigen into the build, defining the `gnc::math::Vector<N>`/`Matrix<Rows, Cols>` aliases every other epic already references by name, and supplying the one missing piece: a `safe_inverse()` wrapper that closes that gap.

## Metadata

```markdown
Subsystem: gnc::math
Namespace path: include/gnc/math/
Dependencies: Eigen3 (header-only C++ template library) — a build-system dependency, not a prior gnc-toolkit epic. Vendored via CMake FetchContent rather than requiring a system install, so `cmake -S . -B build && cmake --build build` keeps working with no prior setup, matching README's "approachable for students" goal.
```

## Specs Table

| # | Spec title | Depends on | Status |
|---|-----------|------------|--------|
| 1 | Eigen Integration & Fixed-Size Type Aliases | — | Implemented |
| 2 | Safe Inverse | Spec 1 | Implemented |

Each spec must reach its definition of done using only specs already listed above it — no spec may require changes to a spec that comes before it in this table.

## Shared Design Decisions

### EDD-1: Adopt Eigen instead of a hand-rolled `Vector<N>`/`Matrix<Rows, Cols>`
**Choice:** `gnc::math`'s fixed-size vector/matrix support is built on Eigen (`Eigen::Matrix<double, N, 1>` for vectors, `Eigen::Matrix<double, Rows, Cols>` for matrices) rather than a toolkit-original type implementing the same operations from scratch.
**Why:** A hand-rolled fixed-size linear-algebra type is a well-understood but nontrivial unit of work (storage layout, multiply/transpose correctness, numerical edge cases) that Eigen has already solved, tested, and optimized far beyond what a first implementation here would achieve. Building it from scratch would spend this epic's effort re-deriving something Eigen gives for free, with no toolkit-specific requirement that justifies the reimplementation. The only genuine gap between Eigen and what epic-01's EDD-3 (and this toolkit's EDD-6) requires is checked-singularity inverse — see EDD-6 below — which is a small, contained wrapper, not a reason to avoid Eigen for everything else.
**Affects specs:** 1, 2

### EDD-2: `double` scalar only, fixed compile-time dimensions
**Choice:** `gnc::math::Vector<N>` and `gnc::math::Matrix<Rows, Cols>` are aliases over Eigen's fixed-size, `double`-scalar types (`Eigen::Matrix<double, N, 1>` / `Eigen::Matrix<double, Rows, Cols>`), never Eigen's dynamically-sized (`Eigen::MatrixXd`-style) types.
**Why:** Matches `gnc::math::clamp`'s existing `double`-only convention and the explicit choice epic-03's EDD-2 already made. Fixed compile-time dimensions give no-heap-allocation storage, satisfying epic-01 EDD-2's flight-software-prototyping rationale — Eigen's fixed-size types already guarantee this; using its dynamic types instead would silently reintroduce the heap allocation epic-01 explicitly ruled out.
**Affects specs:** 1, 2

### EDD-3: `Vector<N>`/`Matrix<Rows, Cols>` are type aliases, not wrapper classes — header-only, no `src/*.cpp` registration
**Choice:** `gnc::math::Vector<N>` and `gnc::math::Matrix<Rows, Cols>` are `using` aliases directly over the corresponding Eigen type (e.g. `template<int N> using Vector = Eigen::Matrix<double, N, 1>;`), not a toolkit-defined class that wraps or forwards to Eigen. Every Eigen operator/method (`+`, `-`, `*`, `.dot()`, `.norm()`, `.normalize()`/`.normalized()`, `.transpose()`, etc.) is therefore used directly through the alias with no forwarding boilerplate. Both the aliases and `safe_inverse()` (spec 2) live entirely in headers under `include/gnc/math/`; there is no corresponding `.cpp` file added to `add_library(gnc ...)` in `CMakeLists.txt`.
**Why:** A wrapper class would need to re-expose every Eigen operation this toolkit uses, adding forwarding code that can drift out of sync with Eigen's actual API for no behavioral benefit — the whole point of EDD-1 is to stop reimplementing what Eigen already provides. Aliasing directly also means the type name every other epic already references (`gnc::math::Vector<N>`, `gnc::math::Matrix<Rows, Cols>`) resolves to something real without those epics needing any changes. These are templated on compile-time dimensions, so — per CLAUDE.md's noted exception — there is no fixed set of symbols a `.cpp` file could define; header-only is the only sensible structure.
**Affects specs:** 1, 2

### EDD-4: One generic `Vector<N>` alias, reused for both 3D and N-dimensional state use
**Choice:** There is a single `Vector<N>` alias, not a separate specialized 3D vector type. Guidance's 3D position/velocity state (epic-02) and navigation/control's N-dimensional filter/controller state (epic-01, epic-03) both use `Vector<N>` with `N` fixed at the call site (`Vector<3>`, `Vector<6>`, etc.).
**Why:** Avoids maintaining a second parallel vector type. `N` as a template parameter already gives epic-02 its 3D case for free, exactly as before — this decision is unaffected by the switch from a hand-rolled type to an Eigen alias.
**Affects specs:** 1

### EDD-5: `Matrix<Rows, Cols>` is general, not square-only; `safe_inverse()` alone is square-restricted
**Choice:** `gnc::math::Matrix<Rows, Cols>` supports rectangular shapes for every Eigen operation it exposes (construction, `add`, `scale`, `multiply`, `transpose`). Only `safe_inverse()` (spec 2) is restricted to `Matrix<N, N>`, enforced at compile time — Eigen itself already `static_assert`s that its own `.inverse()` is only callable on a square compile-time shape, so `safe_inverse()` inherits that restriction directly rather than re-implementing it.
**Why:** epic-01's Kalman filter needs a measurement Jacobian `H` that is `measurement_dim × state_dim` — generally non-square — for its `multiply` and `transpose` operations. Restricting `Matrix` itself to square shapes would force epic-01 to invent its own rectangular type. Confining the square restriction to `safe_inverse()` alone keeps the general alias usable everywhere multiply/transpose is needed while still making a rectangular matrix passed to `safe_inverse()` a compile error, not a runtime one.
**Affects specs:** 1, 2

### EDD-6: `safe_inverse()` returns `std::optional<Matrix<N, N>>`, never asserts, throws, or silently returns garbage — the toolkit-wide canonical error-signaling shape
**Choice:** `gnc::math::safe_inverse(const Matrix<N, N>&)` is a free function returning `std::optional<Matrix<N, N>>`: it checks invertibility (e.g. via `Eigen::FullPivLU::isInvertible()` against a documented numerical threshold) before computing, yielding `std::nullopt` on a singular or numerically ill-conditioned input rather than calling Eigen's raw `.inverse()` unchecked. This `std::optional<T>` shape (where `T` is a scalar/vector/matrix result, or a small named result struct when a function's success case must carry more than one value) is the canonical fallible-return shape for the entire `gnc-toolkit`, referenced as such by epic-01 EDD-3, epic-02 EDD-3, epic-03 EDD-2, and epic-05 EDD-5.
**Why:** Eigen's own `.inverse()` is deliberately unchecked for performance and will silently produce garbage/Inf/NaN on a singular input — this is the one gap EDD-1 flagged between "use Eigen directly" and this toolkit's own error-handling policy. epic-01's `predict()`/`update()` require exactly this checkable failure signal for a non-invertible innovation covariance (its EDD-3), so `safe_inverse()` closing that gap is what makes "use Eigen directly for everything else" viable at all instead of requiring every consumer to independently wrap `.inverse()` themselves. Committing to a single concrete shape here — rather than leaving each epic to invent its own — is what keeps `gnc::navigation`, `gnc::guidance`, `gnc::control`, and `gnc::frames` consistent with each other.
**Affects specs:** 2 (and, by reference, epic-01 EDD-3, epic-02 EDD-3, epic-03 EDD-2, epic-05 EDD-5)

## Scope Boundary

**In scope:**
- CMake integration: vendor Eigen3 via `FetchContent`, make its headers available to the `gnc` target and its consumers.
- `gnc::math::Vector<N>` and `gnc::math::Matrix<Rows, Cols>`: type aliases over Eigen's fixed-size `double` types, plus tests exercising `add`, `subtract`, `scale`, `dot`, `magnitude`, `normalize`, matrix-matrix `multiply`, matrix-vector `multiply`, and `transpose` — every operation named as a dependency by epic-01, epic-02, epic-03, and epic-05.
- `safe_inverse()`: a free function over `Matrix<N, N>` returning `std::optional<Matrix<N, N>>`, restricted to square shapes at compile time.

**Out of scope (deferred):**
- A hand-rolled `Vector<N>`/`Matrix<Rows, Cols>` implementation — reason: superseded by EDD-1; Eigen already provides this.
- Rotation representations (quaternion, DCM, Euler angles) and frame-transformation math — reason: belongs to `gnc::frames` (epic-05), which uses `gnc::math::Vector<3>`/`Matrix<3, 3>` as its storage but builds its own attitude types on top.
- `float` or other scalar-type support — reason: epic-03 already chose `double`-only over this; revisit only if a concrete consumer needs it.
- Eigen features this toolkit has no named consumer for (eigenvalues/eigenvectors, SVD, QR/Cholesky decomposition, sparse matrices, dynamically-sized matrices) — reason: Eigen provides these already if a future spec needs them; this epic only establishes the fixed-size aliases and `safe_inverse()`, not a curated re-export of Eigen's full surface.
- Performance work (SIMD tuning, cache-blocking, expression-template profiling) — reason: Eigen already handles this internally for the operations in scope; no consumer spec exists yet to profile against.

## Acceptance Criteria

- `cmake -S . -B build && cmake --build build` succeeds with no manual Eigen install step, on a machine with only a standard C++17 toolchain and CMake present.
- A `gnc::math::Vector<3>` can be constructed and used for `add`, `scale`, `dot`, and `magnitude`/`normalize`, matching hand-computed results within a defined tolerance — directly exercising what epic-02's guidance specs need.
- A `gnc::math::Matrix<Rows, Cols>` can be multiplied against a `Vector<Cols>` and against a `Matrix<Cols, Other>`, and transposed, matching hand-computed results within a defined tolerance — directly exercising what epic-01's Kalman filter and epic-03's state-space controller need.
- `safe_inverse()` on a known-invertible `Matrix<N, N>` returns a value matching the hand-computed inverse within a defined tolerance; `safe_inverse()` on a deliberately singular `Matrix<N, N>` returns `std::nullopt` rather than asserting, throwing, or returning garbage.
- Passing a non-square `Matrix<Rows, Cols>` to `safe_inverse()` fails to compile, not fails at runtime.
- Every primitive named as a dependency in epic-01, epic-02, and epic-03's "Dependencies" lines (`multiply`, `transpose`, `safe_inverse`, `add`, `subtract`, `scale`, `dot`, `magnitude`) exists in this epic's delivered API without any consuming epic needing to locally stub or redefine it.

## Risks & Open Questions

- This is the first external (non-toolkit) dependency in `gnc-toolkit`. `FetchContent` avoids a system-install requirement, but it does mean the first `cmake -S . -B build` invocation downloads Eigen — worth a one-line README/CLAUDE.md note (see CLAUDE.md) so this isn't mistaken for a broken build on a machine without network access.
- The numerical threshold `safe_inverse()` uses to classify a matrix as "singular enough to fail" (via `Eigen::FullPivLU` or a determinant-based check) is left to spec 2 to decide concretely; dimensions in practice are expected to be small (rocket state/measurement dimensions, roughly N ≤ 6–10).
- `Vector<N>`'s `normalize()`/`normalized()` question that a hand-rolled type would have had to decide (mutate-in-place vs. return-new) is resolved for free: Eigen provides both (`.normalize()` in-place, `.normalized()` returning a new vector), so `gnc::math::Vector<N>` inherits both with no separate decision needed here. epic-05's `Quaternion` (a distinct type, not a `Vector<N>` alias) still makes its own `normalize()` convention choice independently; since both conventions are available on `Vector<N>`, `Quaternion` can pick either without creating an inconsistency.
- Because `gnc::math::Vector<N>`/`Matrix<Rows, Cols>` resolve to the same names epic-01, epic-02, epic-03, and epic-05 already reference, those epics need little to no follow-up once this epic lands — the one exception is epic-01, which specifically calls out `safe_inverse()` (not Eigen's raw `Matrix::inverse()`) as the function it depends on, since only `safe_inverse()` provides the checkable failure signal its own EDD-3 requires.
