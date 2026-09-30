# Epic 03: Control — PID and Actuator Limiting

Status: Draft

## Goal

Establish the foundation of `gnc::control` for the toolkit's stated collegiate-rocketry and flight-software-prototyping use case: an actuator output-limiting utility and a PID controller that uses it to produce anti-windup-aware control signals. This epic deliberately builds actuator limiting first so the PID controller can depend on it directly, giving PID correct saturation behavior (not just a bolted-on clamp) from its first release rather than requiring a rework once limiting exists — the same "don't reopen a finished spec" discipline epic-01 and epic-02 already established for `gnc::navigation` and `gnc::guidance`. A state-space controller is included as this epic's third spec to keep README's full stated `gnc::control` scope (PID, state-space controllers, actuator limiting) together in one place, even though it is blocked on a `gnc::math` primitive that doesn't exist yet — the same open dependency both prior epics already carry. LQR is explicitly out of scope, per README's "future LQR" framing.

## Metadata

```markdown
Subsystem: gnc::control
Namespace path: include/gnc/control/
Dependencies: gnc::math fixed-size vector/matrix primitives (multiply, at minimum) for the State-Space Controller spec only — not yet spec'd. Same open dependency already flagged by epic-01 (navigation) and epic-02 (guidance); a future gnc::math epic is responsible for supplying a compatible implementation. PID and Actuator Limiting have no such dependency and use plain double scalars.

**Resolved:** epic-04 is implemented — `gnc::math::Vector<N>`/`Matrix<Rows, Cols>` (Eigen-backed aliases in `gnc/math/linalg.hpp`) and `safe_inverse()` now exist, and this epic's specs were built on them.
```

## Specs Table

| # | Spec title | Depends on | Status |
|---|-----------|------------|--------|
| 1 | Actuator Limiting | — | Implemented |
| 2 | PID Controller | Spec 1 | Implemented |
| 3 | State-Space Controller | — | Implemented |

Spec 3 has no dependency on specs 1 or 2 within this epic; it depends only on the external `gnc::math` vector/matrix primitive noted above (since delivered by epic-04). It could be implemented in any order relative to specs 1–2 once that primitive existed. No spec may require changes to a spec that comes before it in this table.

## Shared Design Decisions

### EDD-1: `double` scalars throughout, no templating
**Choice:** All `gnc::control` functions in this epic operate on `double` (scalar error/output for specs 1–2; `double`-backed vector/matrix types for spec 3), matching `gnc::math::clamp`'s existing convention rather than introducing a scalar-type template parameter.
**Why:** Consistent with the only precedent currently in the codebase, and avoids template ceremony for a toolkit still in early, minimal-surface stages. Revisit only if a concrete need for `float`-only embedded targets emerges.
**Affects specs:** 1, 2, 3

### EDD-2: Error handling via `std::optional` return
**Choice:** Functions in this epic (limiter apply, PID update, state-space control law) return `std::optional<T>` (per the toolkit-wide convention in epic-04 EDD-6) rather than using `assert()` or throwing when given a degenerate input (e.g. non-finite gains, zero/negative dt, lower bound greater than upper bound). Where a function's success case needs to carry more than one value — e.g. the actuator limiter's bounded output plus a constraint-direction indicator — the `T` in `std::optional<T>` is a small named result struct, per epic-04 EDD-6, rather than a second out-parameter.
**Why:** Matches EDD-3 in epic-01 and EDD-3 in epic-02: `assert()` compiles to a no-op in release builds, silently letting a degenerate case produce a nonsensical control signal — unacceptable for logic that could drive a real actuator. Exceptions are incompatible with `-fno-exceptions` embedded toolchains, which conflicts with the flight-software-prototyping goal. A status/optional return keeps the failure path visible in the signature. This is a deliberate departure from `clamp`'s bare-`assert()` precedent, adopted because control-loop degenerate cases (unlike a simple bounds clamp) can directly command hardware. Following epic-04 EDD-6's concrete shape keeps this consistent with `gnc::navigation`, `gnc::guidance`, and `gnc::frames`.
**Affects specs:** 1, 2, 3

### EDD-3: PID depends on Actuator Limiting for anti-windup, not a bolted-on clamp
**Choice:** The PID controller (spec 2) takes the Actuator Limiting type/function from spec 1 as a direct dependency and uses it to implement saturation-aware anti-windup (e.g. clamping or back-calculation informed by whether the limiter actually constrained the output), rather than PID computing an unconstrained output that some other layer clamps separately after the fact.
**Why:** Explicit choice by the epic owner over keeping the two specs fully independent: correct anti-windup behavior requires the integrator to know when its output was actually saturated, which an external, decoupled clamp applied after PID returns cannot provide. Accepting the sequencing dependency (limiting must land first) buys correct control-theory behavior in PID's first release instead of a v2 rework.
**Affects specs:** 1, 2

### EDD-4: State-space controller's vector/matrix dependency is external and unresolved
**Choice:** The state-space controller (spec 3) is written against an assumed fixed-size `gnc::math` vector/matrix primitive (state vector, gain matrix, matrix-vector multiply) without pinning down that type's concrete API, exactly as epic-01 and epic-02 already do for their own specs.
**Why:** Keeps this epic's scope aligned with README's full `gnc::control` list without blocking specs 1–2 on unrelated math work, and avoids a third, slightly-different local redefinition of "the vector/matrix type we're assuming" across three epics — the API shape should ultimately come from one future `gnc::math` epic, not be invented ad hoc per consumer.
**Affects specs:** 3

## Scope Boundary

**In scope:**
- Actuator limiting: output saturation (min/max clamping) for a commanded control signal, structured so it reports back whether/how it constrained its input (needed by EDD-3's anti-windup).
- PID controller: proportional-integral-derivative control law over scalar error and dt, with saturation-aware anti-windup built on spec 1.
- State-space controller: linear state-feedback control law (`u = -Kx`) over a fixed-size state vector and gain matrix.
- Optional/status-based error signaling for degenerate inputs across all three specs.

**Out of scope (deferred):**
- Rate-of-change (slew) limiting on actuator output — reason: v1 of Actuator Limiting covers bounds saturation only; rate limiting is a distinct concern that can be added as a later spec without reworking spec 1's interface if it's designed as an additive option.
- LQR — reason: README explicitly frames this as "future LQR"; it also depends on the same unresolved `gnc::math` primitives as spec 3 plus a gain-computation algorithm (e.g. Riccati solving) that is a substantial unit of its own, better scoped once spec 3 and a real `gnc::math` epic both exist.
- The underlying `gnc::math` vector/matrix type itself — reason: assumed as an external dependency, same open risk epic-01 and epic-02 already flagged; this epic only describes the operations spec 3 needs.
- Actuator interfacing / hardware output (e.g. actually driving a servo or motor driver) — reason: this epic produces control signal values, not hardware I/O; that belongs to whatever consumes `gnc::control`'s output.
- Gain scheduling, tuning utilities, or auto-tuning for PID — reason: not required for a first usable PID; gains are supplied by the caller in v1.

## Acceptance Criteria

- A consumer can call the actuator limiter with a signal and bounds and get back a bounded output plus an indication of whether/how it was constrained, usable by an anti-windup consumer.
- A consumer can construct a PID controller with gains, call it in a loop with error and dt, and observe: (a) correct P+I+D combination in the unsaturated case, and (b) integrator anti-windup behavior (no runaway integral term) when the output is deliberately driven into saturation via spec 1's limiter, demonstrated in spec 2's own tests.
- A consumer can construct a state-space controller with a gain matrix, supply a state vector, and get back `u = -Kx` computed via the assumed `gnc::math` primitives, matching a hand-computed result for a small (e.g. 2- or 3-state) example within a defined tolerance.
- All three functions return a status/optional value a caller can check; a degenerate case per spec (e.g. inverted limiter bounds for spec 1, non-finite gain or non-positive dt for spec 2, mismatched state/gain dimensions for spec 3) demonstrates the failure path returns a "no output" signal rather than a nonsensical or garbage control command.

## Risks & Open Questions

- The `gnc::math` fixed-size vector/matrix primitives spec 3 assumes (state vector, gain matrix, multiply) don't exist yet — same open risk epic-01 and epic-02 already carry. Until a math epic supplies a compatible type, spec 3 may need to stub or locally define minimal support to unblock implementation, or simply remain blocked until that epic lands. *(Resolved: epic-04 landed first; no stub or local reimplementation was needed.)*
- The exact anti-windup mechanism (simple integrator clamping vs. back-calculation) is left for spec 2 to decide concretely; EDD-3 only requires that spec 2 uses spec 1's saturation feedback, not which algorithm it uses.
- Whether Actuator Limiting's "was constrained" signal is a boolean, a signed direction (upper/lower/none), or a numeric margin is left for spec 1 to define concretely — spec 2's anti-windup needs at least direction-of-saturation, which should inform that decision.
- Rate-of-change limiting was deferred (see Scope Boundary); if a near-term consumer needs it, it may warrant pulling forward into this epic rather than a separate future one — flagged here rather than decided.
