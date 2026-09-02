# Decisions: Ballistic Apogee Prediction

Spec: docs/specs/epic-02-guidance-apogee-targeting/02-ballistic-apogee-prediction.md
Started: 2026-09-02T13:42:51Z

## D-1: Exact formula for the test-10 "velocity-dependent" stand-in model

**When:** 2026-09-02T14:05:00Z
**Relates to:** Testing Requirements, test case 10

**Question:** Testing Requirements case 10 asks for "a different lambda (e.g.
one that reads `velocity.z()` and returns a different constant, standing in
for a future drag-aware model)" without pinning down the exact formula —
what should it be?

**Options considered:**
- `9.80665 + 0.01 * velocity.z()`: reads velocity.z() per the spec's example,
  produces a deceleration that differs from the constant-9.80665 case for
  the test's chosen velocity (20.0), stays positive/finite for realistic
  ascent speeds.
- A hardcoded different constant (e.g. `12.0`) ignoring velocity.z()
  entirely: simpler, but doesn't actually exercise "reads velocity.z()" as
  the spec's example describes, so it demonstrates less of the pluggability
  the AC is checking for.

**Chosen:** `9.80665 + 0.01 * velocity.z()`
**Reason:** Matches the spec's own example wording most closely and
produces a genuinely different (not just differently-labeled) result for
the test's ascending state, without affecting `predict_apogee`'s public
interface or any other test.
**Files affected:** tests/test_apogee_predictor.cpp
