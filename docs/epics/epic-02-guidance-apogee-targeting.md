# Epic 02: Guidance — Trajectory Targets & Apogee Prediction

Status: Approved

## Goal

Establish the foundation of `gnc::guidance` for the toolkit's stated collegiate-rocketry use case: a trajectory target representation, a ballistic apogee predictor, and a guidance decision that compares the two to produce a command signal (e.g. for airbrake deploy/hold logic). This epic deliberately starts with pure ballistic (no-drag) physics, but every interface is shaped so a later drag-inclusive predictor can be plugged in without reopening any spec completed here — the same "supply a different model, don't touch the core" pattern epic-01 established for `gnc::navigation`. This is the minimum slice of `gnc::guidance` that is independently useful (predict apogee, compare to a target, get a decision) while leaving room for the "future trajectory algorithms" README calls out.

## Metadata

```markdown
Subsystem: gnc::guidance
Namespace path: include/gnc/guidance/
Dependencies: gnc::math fixed-size 3D vector primitives (add, scale, dot, magnitude) — not yet spec'd. This epic assumes such a type exists with the operations its specs need, without pinning down that type's concrete API; the same open dependency epic-01 (navigation) already flagged. A future gnc::math epic is responsible for supplying a compatible implementation.

**Resolved:** epic-04 is implemented — `gnc::math::Vector<N>`/`Matrix<Rows, Cols>` (Eigen-backed aliases in `gnc/math/linalg.hpp`) and `safe_inverse()` now exist, and this epic's specs were built on them.
```

## Specs Table

| # | Spec title | Depends on | Status |
|---|-----------|------------|--------|
| 1 | Trajectory Target Type | — | Implemented |
| 2 | Ballistic Apogee Prediction | — | Implemented |
| 3 | Apogee Guidance Decision | Spec 1, Spec 2 | Implemented |

Specs 1 and 2 are independent of each other and can be built/tested in either order. Spec 3 depends on both. No spec may require changes to a spec that comes before it in this table — see EDD-4.

## Shared Design Decisions

### EDD-1: Apogee prediction takes its deceleration model as a pluggable callback
**Choice:** The ballistic apogee predictor (spec 2) accepts the deceleration behavior (gravity only, for v1) as a `std::function`-style callback parameter rather than hard-coding gravity internally or templating on a model type.
**Why:** v1 targets pure ballistic (no-drag) physics, but the intent from the start is to add drag-inclusive prediction later. Injecting the model means a future spec can supply a drag-aware deceleration callback through the *same* function signature — no rework of spec 2's completed interface or tests. Mirrors epic-01's EDD-1 (model injection via `std::function`) for the same reason: lowest ceremony, easiest to unit test, consistent with the codebase's free-function style.
**Affects specs:** 2 (and any future drag-inclusive spec, which plugs into this same extension point)

### EDD-2: Vector-based 3D state
**Choice:** Position and velocity used by prediction and targeting are 3D vectors (via the assumed `gnc::math` vector type), not scalars restricted to a single vertical axis.
**Why:** Keeps guidance state consistent with a real rocket's flight state and with the full 3D target type (EDD-5), rather than special-casing a vertical-only world that would need rework once off-vertical trajectory algorithms arrive. This carries the same open `gnc::math` dependency risk epic-01 already accepted.
**Affects specs:** 1, 2, 3

### EDD-3: Error handling via `std::optional` return
**Choice:** The apogee predictor and the guidance decision function return `std::optional<T>` (per the toolkit-wide convention in epic-04 EDD-6) rather than using `assert()` or throwing when given a degenerate input (e.g. non-physical velocity, or a decision call made without a valid prediction).
**Why:** Same reasoning as epic-01's EDD-3 — `assert()` is compiled out in release builds and would let a degenerate case silently produce a nonsensical guidance command with no signal to the caller, which is unacceptable for logic that could drive a real actuator. Exceptions are incompatible with `-fno-exceptions` embedded toolchains. A status/optional return keeps the failure path visible in the signature. Following epic-04 EDD-6's concrete shape keeps the failure-signaling API consistent with `gnc::navigation`, `gnc::control`, and `gnc::frames` rather than inventing a `gnc::guidance`-local variant.
**Affects specs:** 2, 3

### EDD-4: Interface stability — completed specs are never reopened
**Choice:** Once a spec in this epic is complete, no later spec (in this epic or a future one, e.g. a drag-inclusive predictor) may require changing its public interface or its existing tests. Extensibility happens through the injection points this epic deliberately builds in (EDD-1's model callback, EDD-5's full target state), not through revisiting finished work.
**Why:** Explicit requirement from the epic owner: each spec must be individually testable as soon as it lands, and finishing a spec must be final. This is the same intent as epic-01's EDD-4, generalized from "don't add a validation-only spec later" to "don't add *any* spec later that forces a rework."
**Affects specs:** 1, 2, 3

### EDD-5: Trajectory target holds full 3D target state, not just a scalar apogee altitude
**Choice:** `gnc::guidance::TrajectoryTarget` (spec 1) stores a full 3D target state (at minimum target position; target velocity to be finalized by spec 1), even though this epic's guidance decision (spec 3) only ever reads the target's altitude component.
**Why:** README scopes `gnc::guidance` to include "future trajectory algorithms" beyond apogee guidance alone. Building the target type scalar-only now would force a breaking rework the moment a future spec needs more than altitude — violating EDD-4. Paying that generality cost once, in spec 1, keeps the type stable indefinitely.
**Affects specs:** 1, 3

## Scope Boundary

**In scope:**
- `TrajectoryTarget` type holding a full 3D target state for guidance to steer toward.
- Ballistic (no-drag) apogee prediction from a current 3D position/velocity state, with the deceleration model supplied as a pluggable callback (gravity-only model used for v1).
- Apogee guidance decision comparing a predicted apogee altitude against a `TrajectoryTarget`'s altitude component, producing a deterministic guidance command (e.g. deploy/hold).
- Optional/status-based error signaling for degenerate inputs in the predictor and the decision function.

**Out of scope (deferred):**
- Drag-inclusive apogee prediction — reason: v1 is pure ballistic; a later spec supplies a drag-aware model through EDD-1's existing injection point, so no spec here needs to change when it lands.
- Full 3D trajectory guidance beyond apogee (e.g. general waypoint or trajectory-following guidance) — reason: README lists this as forward-looking ("future trajectory algorithms"); EDD-5 keeps the target type ready for it, but building the algorithms themselves is out of scope here.
- The underlying `gnc::math` 3D vector type — reason: assumed as an external dependency, same open risk epic-01 already flagged; this epic only describes the operations it needs.
- Guidance command execution or actuator interfacing (e.g. actually driving an airbrake servo) — reason: belongs to `gnc::control`, not `gnc::guidance`; this epic only produces the decision/command value.

## Acceptance Criteria

- A consumer can construct a `TrajectoryTarget` representing a target apogee (and its full 3D state), independent of any prediction or decision logic.
- A consumer can call the ballistic apogee predictor with a known constant-gravity, no-drag state and get back a predicted apogee altitude matching the closed-form `v²/2g` result within a defined tolerance.
- A consumer can feed a `TrajectoryTarget` and a predicted apogee into the guidance decision function and get back a deterministic command (e.g. deploy vs. hold) reflecting whether predicted apogee is above or below target.
- Substituting a stub drag-aware deceleration model into the predictor (via EDD-1's callback) in a test does not require changing any code or test in spec 1 or spec 3 — demonstrating the no-rework guarantee (EDD-4) end to end.
- Predictor and decision functions return a status/optional value a caller can check; a degenerate case (e.g. non-physical input velocity, or a decision call made without a valid prediction) demonstrates the failure path returns a "no data" signal rather than a nonsensical command.

## Risks & Open Questions

- The `gnc::math` 3D vector primitives this epic assumes (add, scale, dot, magnitude) don't exist yet — same open risk epic-01 already carries. Until a math epic supplies a compatible type, both epics may need to stub or locally define minimal support to unblock implementation. *(Resolved: epic-04 landed first; no stub or local reimplementation was needed.)*
- Whether `TrajectoryTarget` needs a target velocity in addition to target position for v1, given spec 3 only consumes the altitude component — left for spec 1 to decide concretely.
- Exact guidance command representation (simple enum vs. a richer struct with margin/confidence) is left for spec 3 to define concretely.
- `std::function` overhead for the deceleration-model callback is accepted for now, matching epic-01's EDD-1 risk note; revisit if this ever targets genuinely hard-real-time embedded firmware.
- **Thrust vectoring is out of scope, and doesn't belong in this epic even as a future extension.** Thrust-vector control (TVC) — steering pitch/yaw during powered ascent — is a fundamentally different guidance problem from apogee-targeting: this epic's guidance decision (spec 3) reads a coasting, unpowered vehicle's predicted apogee and picks deploy/hold, while TVC guidance would need to close a loop against a target attitude/trajectory during a powered burn. It doesn't fit by generalizing `TrajectoryTarget` or the guidance-command type defined here. If pursued, it should be its own future epic (e.g. an ascent/attitude guidance epic), consuming `gnc::frames`' attitude representation once that exists, rather than reopening this one — consistent with EDD-4's no-rework guarantee.
- **This epic's physics assumes a single sub-orbital, unpowered coast to apogee under constant gravity.** That's consistent with README's stated collegiate-rocketry use case (competition-class flights on the order of low-tens-of-thousands of feet, not orbital altitudes/velocities). The acceptance criteria's closed-form `v²/2g` check and EDD-1's gravity-only v1 model both assume flat-Earth, constant-g physics with no meaningful Earth curvature or rotation effects. This is a limitation of what v1 supplies through EDD-1's callback, not of the injection point itself.
- **Potential future expansion: orbital insertion guidance.** Supporting an orbital-insertion mission — as opposed to this epic's sub-orbital apogee-targeting one — would be substantially larger than plugging a new model into EDD-1's callback, and should be scoped as its own epic rather than an extension of this one:
  - *Gravity model:* constant-g point-mass breaks down once altitude is a meaningful fraction of Earth's radius. An orbital-capable predictor needs inverse-square (or full two-body Keplerian) gravity, which changes both the propagation model and the closed-form checks used to validate it — the `v²/2g` acceptance criterion in this epic would not carry over.
  - *Guidance objective:* apogee-targeting compares one predicted peak altitude against a target and picks deploy/hold. Orbital insertion instead targets a full orbital state (altitude, velocity magnitude and direction at engine cutoff) and needs closed-loop ascent/burn guidance during a powered arc, not a coast phase — a different algorithm family, not a parameterization of this epic's.
  - *Vehicle model:* a coasting, airbrake-equipped rocket has no thrust to command during its guided phase. Orbital insertion couples guidance to engine throttle/cutoff timing and, likely, staging events — closer to the TVC problem above than to apogee-targeting.
  - *What would carry over:* EDD-2's vector-based 3D state, EDD-3's `std::optional` error-signaling convention, and EDD-4's interface-stability discipline are reusable *patterns*, not physics-specific — a future orbital `gnc::guidance` epic could follow the same shape even though none of its types or specs would extend this epic's.
  - Given README currently scopes the toolkit to collegiate rocketry, orbital insertion is deliberately not in this epic's scope or dependency chain. Recording the reasoning here so a future orbital epic doesn't have to rediscover why the existing types don't reach that far.
