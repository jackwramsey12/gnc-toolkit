# Decisions: State-Space Controller

Spec: docs/specs/epic-03-control-pid-actuator-limiting/03-state-space-controller.md
Started: 2026-09-30T01:09:30Z

## D-1: How should test scenarios assert on the expected control vector?

**When:** 2026-09-30T01:14:00Z
**Relates to:** Testing Requirements scenarios 1-5, 8; AC-1 through AC-4

**Question:** The spec words several acceptance criteria as "returns a
present value within `1e-9` of `Vector<2>(-2.0, -3.0)`" — i.e. phrased as a
comparison against a constructed expected vector. Should the tests build
that expected `Vector<N>` and compare vector-to-vector, or assert
element-by-element through the existing scalar `nearly_equal` helper?

**Options considered:**
- Construct the expected `Vector<N>` and compare it to the result: reads
  closest to the spec's own wording, but needs either an added
  vector-comparison helper or Eigen's `isApprox` (whose relative-tolerance
  semantics are *not* the absolute `1e-9` the spec specifies).
- Element-wise `nearly_equal((*result)(i), expected_i)`: exactly the
  absolute `1e-9` tolerance the spec asks for, and matches how
  `tests/test_linalg.cpp` and `tests/test_safe_inverse.cpp` already assert
  on vector/matrix results; slightly more verbose per scenario.

**Chosen:** Element-wise `nearly_equal`.
**Reason:** The spec's Testing Requirements explicitly say to mirror
`test_linalg.cpp`/`test_safe_inverse.cpp`'s style ("a `nearly_equal` helper
with `1e-9` tolerance, one `{ ... }`-scoped block per scenario"), and both
of those files assert element-wise. It also keeps the tolerance
*absolute* at `1e-9` as specified, which `Eigen::isApprox` would not.
No behavior is untested by this choice — every element the spec names an
expected value for is asserted.

Worth recording because the implementation plan flagged a *different*
reason to consider this form: a concern that `Vector<1>(-6.0)` (scenario 2)
might not compile via Eigen's single-scalar constructor. That concern turned
out to be unfounded — `gnc::math::Vector<1> v(-6.0);` compiles cleanly
against Eigen 3.4.0 (verified directly). So the element-wise form here is a
deliberate consistency-with-the-analogs choice, not a workaround for a
compile failure.

**Files affected:** tests/test_state_space_controller.cpp
