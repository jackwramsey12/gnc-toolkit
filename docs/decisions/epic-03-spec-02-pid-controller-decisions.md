# Decisions: PID Controller

Spec: docs/specs/epic-03-control-pid-actuator-limiting/02-pid-controller.md
Started: 2026-09-02T20:50:35Z

## AMEND-1: Testing Requirement #6's scenario/numbers contradict DD-3's own freeze condition

**When:** 2026-09-02T21:00:21Z
**Type:** SPEC AMENDMENT
**Spec section amended:** Testing Requirement #6 (and the corresponding
Acceptance Criteria bullet "Anti-windup does not freeze when error pulls
back toward range")

**Question:** Testing Requirement #6 as written (`PidController(0.0, 1.0,
0.0, -1.0, 1.0)`, `update(10.0, 1.0)` once, narrated as "saturates Upper,
integral commits to 10.0", then `update(-5.0, 1.0)` asserted to yield
`integral() == 5.0`) does not match DD-3's freeze condition, which the
Technical Approach's reference code implements verbatim and which Test 5
already validates and passes. Tracing the actual arithmetic: call 1's
tentative integral is `0.0 + 10.0*1.0 = 10.0`, unconstrained output
`ki*10.0 = 10.0`, which saturates `Upper` with `error(10.0) > 0.0` — DD-3's
freeze condition is true on this very first call (a single step's own
`ki*error*dt` term already exceeds the `[-1.0, 1.0]` bounds on its own,
before any prior accumulated integral is in play), so `integral()` stays
`0.0` after call 1, not `10.0`. The spec's own numbers make it impossible
for call 1 to ever "commit" under DD-3's stated algorithm.

Discussed with the engineer directly: conditional integration is meant to
gate *every* call's commit prospectively (would committing this step's
accumulation keep the output saturated in the direction the error is
already pushing?), not to grant one free commit before the freeze
mechanism "engages." DD-3's algorithm and reference code are correct
control-theoretic behavior; Testing Requirement #6's narrative and specific
numbers were the error, not the implementation.

**Resolution:** Redesigned Test 6's scenario to a 3-call sequence that
actually demonstrates freeze-then-release under DD-3's real per-call
semantics, using the same `PidController(0.0, 1.0, 0.0, -1.0, 1.0)`:
1. `update(0.5, 1.0)` — moderate error, doesn't saturate: tentative
   integral `0.5`, unconstrained `0.5`, within bounds (`direction ==
   None`) → commits. `integral() == 0.5`.
2. `update(10.0, 1.0)` — large error, saturates: tentative integral
   `10.5`, unconstrained `10.5`, saturates `Upper` with `error > 0.0` →
   frozen. `integral()` stays `0.5`, `last_direction() == Upper`.
3. `update(-0.3, 1.0)` — mild pull-back: tentative integral `0.2`,
   unconstrained `0.2`, within bounds (`direction == None`, since
   `Upper && error < 0.0` doesn't hold and the tentative output doesn't
   saturate either way) → commits. `integral()` becomes `0.2`, confirming
   accumulation resumed once the pull-back error no longer produced a
   same-direction-saturating tentative output.

This preserves the scenario's original intent (show that a saturation
freeze releases once the error stops pushing further into the same rail)
without relying on numbers that DD-3's own algorithm can't actually
produce.

**Files affected:** tests/test_pid_controller.cpp (scenario 6 rewritten)
