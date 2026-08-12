# Epic 04: Math — Fixed-Size Vector/Matrix Primitives

Status: Draft

## Goal

Establish the fixed-size linear-algebra primitives that `gnc::math` is currently missing, so that epic-01 (navigation Kalman filter core), epic-02 (guidance apogee targeting), and epic-03 (control PID/actuator-limiting/state-space) can each resolve the open `gnc::math` dependency they were written against without pinning down. This epic delivers one `Vector<N>` type and one `Matrix<Rows, Cols>` type covering every operation those three epics named — `add`, `scale`, `dot`, `magnitude` (epic-02); `multiply`, `transpose`, `inverse`, `add`, `subtract` (epic-01); `multiply` (epic-03) — plus a square-matrix inverse that signals a singular input through a status value rather than crashing or silently corrupting state, matching epic-01's own error-handling policy for its predict/update steps. Nothing here is specific to navigation, guidance, or control; it is the shared numeric foundation all three sit on.

## Metadata

```markdown
Subsystem: gnc::math
Namespace path: include/gnc/math/
Dependencies: none. This epic is itself the dependency epic-01, epic-02, and epic-03 each flagged as open and unresolved.
```

## Specs Table

| # | Spec title | Depends on | Status |
|---|-----------|------------|--------|
| 1 | Fixed-size Vector\<N\> | — | Draft |
| 2 | Fixed-size Matrix\<Rows, Cols\> | Spec 1 (matrix-vector multiply) | Draft |
| 3 | Square Matrix Inverse | Spec 2 | Draft |

Each spec must reach its definition of done using only specs already listed above it — no spec may require changes to a spec that comes before it in this table.

## Shared Design Decisions

### EDD-1: Header-only templates, no `src/*.cpp` registration
**Choice:** `Vector<N>` and `Matrix<Rows, Cols>` (and the free function `inverse()`) are implemented entirely in their headers under `include/gnc/math/`. There is no corresponding `.cpp` file added to the `add_library(gnc ...)` sources list in `CMakeLists.txt` for these three specs.
**Why:** These types are templated on compile-time dimensions, so there is no fixed set of symbols a `.cpp` file could define — the CLAUDE.md "add the implementation under `src/`, register it in `add_library`" workflow assumes non-template code like `clamp`. Header-only is the standard C++ approach for fixed-size numeric templates (no heap allocation, dimensions known at compile time, full inlining). Each spec still gets its own `tests/test_<name>.cpp`, its own CMake test executable, and its own `add_test` entry — only the library-source-registration step is skipped.
**Affects specs:** 1, 2, 3

### EDD-2: `double` scalar only, dimensions as template parameters
**Choice:** `Vector<N>` and `Matrix<Rows, Cols>` are templated on dimension(s) only; the underlying scalar is always `double`, not a template parameter.
**Why:** Matches `gnc::math::clamp`'s existing convention and the explicit choice epic-03's EDD-2 already made ("matching `gnc::math::clamp`'s existing convention rather than introducing a scalar-type template parameter"). Fixed compile-time dimensions give no-heap-allocation fixed-size storage, consistent with epic-01 EDD-2's flight-software-prototyping rationale, which explicitly says this epic "must honor" that fixed-size shape.
**Affects specs:** 1, 2, 3

### EDD-3: `inverse()` returns `std::optional<Matrix<N, N>>`, never asserts or throws
**Choice:** The square-matrix inverse is a free function returning `std::optional<Matrix<N, N>>`, yielding `std::nullopt` on a singular or numerically ill-conditioned input rather than calling `assert()` or throwing.
**Why:** Directly serves epic-01 EDD-3, which requires the Kalman filter's `predict()`/`update()` to signal a singular-covariance condition through a checkable status/optional return rather than crashing or producing silent garbage — that guarantee is only possible if the `inverse()` this epic supplies already exposes failure the same way instead of asserting (a release-mode no-op) or throwing (incompatible with `-fno-exceptions` embedded targets, per epic-01's own reasoning).
**Affects specs:** 3

### EDD-4: One generic `Vector<N>`, reused for both 3D and N-dimensional state use
**Choice:** There is a single `Vector<N>` template, not a separate specialized 3D vector type. Guidance's 3D position/velocity state (epic-02) and navigation/control's N-dimensional filter/controller state (epic-01, epic-03) both use `Vector<N>` with `N` fixed at the call site (`Vector<3>`, `Vector<6>`, etc.).
**Why:** Avoids maintaining two parallel vector types with duplicated `add`/`scale`/`dot`/`magnitude` implementations, and avoids a future rework if a consumer needs an operation on both a 3D vector and a larger state vector. `N` as a template parameter already gives epic-02 its 3D case for free.
**Affects specs:** 1

### EDD-5: `Matrix<Rows, Cols>` is general, not square-only; inversion alone is square-restricted
**Choice:** `Matrix<Rows, Cols>` supports rectangular shapes for construction, `add`, `scale`, `multiply`, and `transpose`. Only `inverse()` (spec 3) is restricted to `Matrix<N, N>`, enforced at compile time (e.g. via `static_assert` or a template constraint), rather than making the whole `Matrix` type square-only.
**Why:** epic-01's Kalman filter needs a measurement Jacobian `H` that is `measurement_dim × state_dim` — generally non-square — for its `multiply` and `transpose` operations. Restricting `Matrix` itself to square shapes would force epic-01 to invent its own rectangular type later, reopening a "finished" spec. Confining the square restriction to `inverse()` alone keeps the general type usable everywhere multiply/transpose is needed while still making a rectangular matrix passed to `inverse()` a compile error, not a runtime one.
**Affects specs:** 2, 3

### EDD-6: Canonical error-signaling shape for the whole toolkit — `std::optional<T>`
**Choice:** `inverse()`'s `std::optional<Matrix<N, N>>` (EDD-3) is not just this epic's local choice — it is the canonical shape for every fallible operation across every `gnc-toolkit` epic. Concretely: a fallible function returns `std::optional<T>`, where `T` is the plain result type (a scalar, `Vector<N>`, `Matrix<Rows,Cols>`, an enum command value, etc.) for the common case, or a small named result struct when the success case needs to carry more than one value (e.g. a bounded output *and* a constraint-direction indicator, as epic-03's actuator limiter needs). `std::nullopt` uniformly signals the degenerate/failure case. No spec introduces its own enum-based status code, an out-parameter style API, or a bespoke `Result<T, E>` type instead.
**Why:** Epic-01 EDD-3, epic-02 EDD-3, epic-03 EDD-2, and epic-05 EDD-5 each independently arrived at "a status- or `std::optional`-style result" for the same reason (`assert()` is a release-mode no-op; exceptions conflict with `-fno-exceptions` embedded targets) but none of them commits to a concrete shape. Left unresolved, five independently-written specs across four subsystems could each invent a different concrete return shape while still technically satisfying their epic's EDD — producing a public API that is inconsistent from one namespace to the next for no reason other than which spec was written first. Since this epic already has to commit to a concrete shape for `inverse()` regardless, promoting that shape to the toolkit-wide convention costs nothing extra here and removes the ambiguity for every later epic.
**Affects specs:** 1, 2, 3 (and, by reference, epic-01 EDD-3, epic-02 EDD-3, epic-03 EDD-2, epic-05 EDD-5)

## Scope Boundary

**In scope:**
- `Vector<N>`: construction, element access, `add`, `subtract`, `scale`, `dot`, `magnitude`, `normalize`.
- `Matrix<Rows, Cols>`: construction, element access, `add`, `subtract`, `scale`, matrix-matrix `multiply`, matrix-vector `multiply` (against `Vector<Cols>`), `transpose`.
- Square-matrix `inverse()` as a free function over `Matrix<N, N>`, returning `std::optional<Matrix<N, N>>`.

**Out of scope (deferred):**
- Rotation representations (quaternion, DCM, Euler angles) and any frame-transformation math — reason: belongs to the `gnc::frames` epic named in README's intended structure, not `gnc::math`.
- `float` or other scalar-type support (templating on scalar type) — reason: epic-03 already chose `double`-only over this for the codebase; revisit only if a concrete consumer needs it.
- Eigenvalues/eigenvectors, SVD, QR/Cholesky decomposition, or any decomposition beyond what `inverse()` needs internally — reason: no epic currently names a need for these; adding them speculatively risks unused surface area.
- Dynamically-sized (heap-allocated) vectors or matrices — reason: conflicts directly with epic-01 EDD-2's no-heap-allocation, fixed-size rationale that this epic is required to honor.
- Performance work (SIMD, cache-blocking, expression templates) — reason: premature before any consumer spec exists to profile against; the dimensions involved (rocket state vectors, small gain matrices) are small enough that a straightforward implementation is expected to be adequate.

## Acceptance Criteria

- A `Vector<3>` can be constructed and used for `add`, `scale`, `dot`, and `magnitude`/`normalize`, matching hand-computed results within a defined tolerance — directly exercising what epic-02's guidance specs need.
- A `Matrix<Rows, Cols>` can be multiplied against a `Vector<Cols>` and against a `Matrix<Cols, Other>`, and transposed, matching hand-computed results within a defined tolerance — directly exercising what epic-01's Kalman filter and epic-03's state-space controller need.
- `inverse()` on a known-invertible `Matrix<N, N>` returns a value matching the hand-computed inverse within a defined tolerance; `inverse()` on a deliberately singular `Matrix<N, N>` returns `std::nullopt` rather than asserting, throwing, or returning garbage.
- Passing a non-square `Matrix<Rows, Cols>` to `inverse()` fails to compile, not fails at runtime.
- Every primitive named as a dependency in epic-01, epic-02, and epic-03's "Dependencies" lines (`multiply`, `transpose`, `inverse`, `add`, `subtract`, `scale`, `dot`, `magnitude`) exists in this epic's delivered API without any consuming epic needing to locally stub or redefine it.

## Risks & Open Questions

- This epic's header-only approach (EDD-1) deviates from the literal "add the implementation under `src/`, register it in `add_library`" step in CLAUDE.md's "adding a new unit" workflow. CLAUDE.md may need a follow-up note once this epic is approved, so future contributors don't treat the deviation as an oversight.
- The internal storage layout for `Matrix<Rows, Cols>` (e.g. nested `std::array<std::array<double, Cols>, Rows>` vs. a flat `std::array<double, Rows * Cols>`) is left to spec 2 to decide.
- The concrete inversion algorithm (Gauss-Jordan elimination, LU decomposition, or cofactor expansion) and the numerical threshold used to classify a matrix as "singular" are left to spec 3 to decide; dimensions in practice are expected to be small (rocket state/measurement dimensions, roughly N ≤ 6–10).
- Whether `normalize()` mutates `Vector<N>` in place or returns a new normalized `Vector<N>` is left to spec 1 to decide. epic-05's Quaternion (a separate type, not a `Vector<N>` wrapper) also has a `normalize()` operation in its own scope — spec 1 here should decide this convention with an eye toward epic-05 landing the same choice for `Quaternion::normalize()`, so the two don't silently diverge (mutate-in-place vs. return-new) the way epic-05 already flags as a risk for its own quaternion component-order choice.
- Once specs land, epic-01/02/03's own "Dependencies" lines still name the primitives only abstractly (not this epic's concrete API) — updating those epics to point at the concrete `Vector`/`Matrix` API this epic delivers is follow-up work outside this epic's own scope.
