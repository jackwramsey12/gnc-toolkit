# Decisions: Generic Extended Kalman Filter Core

Spec: docs/specs/epic-01-navigation-kalman-filter-core/02-generic-extended-kalman-filter-core.md
Started: 2026-08-17T23:03:58Z

## D-1: Magnitude of the deterministic measurement-offset sequence in test 6

**When:** 2026-08-17T23:20:00Z
**Relates to:** Testing Requirements, test 6

**Question:** The spec specifies test 6's measurement offsets as "a small
pre-computed repeating sequence" without giving exact values (unlike tests
3/4, which give exact numbers). What magnitude counts as "small" here?

**Options considered:**
- Reuse spec 1's KF test offsets (0.05-0.30 range): those were tuned for a
  position-tracking scale (R = 0.25) an order of magnitude different from
  this test's R = 0.0004.
- Scale offsets to R's implied noise std dev (~0.02 for R = 0.0004): stays
  proportionate to the measurement noise the filter is told to expect.

**Chosen:** Offsets in [-0.025, 0.03], proportionate to sqrt(R) ~= 0.02.
**Reason:** An offset sequence much larger than sqrt(R) would tell the
filter (via R) that measurements are far more trustworthy than they
actually are in the test, risking a convergence test that either doesn't
converge within the 0.05 rad tolerance or only "passes" by accident of R
being loose. Keeping offsets proportionate to R's implied noise keeps the
scenario physically consistent.
**Files affected:** tests/test_extended_kalman_filter.cpp

## D-2: Concrete `<3, MeasDim>` model for the dimension-independence test (test 7)

**When:** 2026-08-17T23:20:00Z
**Relates to:** Testing Requirements, test 7

**Question:** Spec test 7 requires "a `<3, 1>` variant — pendulum state
augmented with a constant bias term, or any structurally distinct nonlinear
model" but leaves the exact model to the implementer.

**Chosen:** State `[theta, theta_dot, bias]`; process model leaves `bias`
unchanged (identity row); measurement model adds `bias` into the
horizontal-displacement observation (`h(x) = L*sin(theta) + bias`), with
`bias` fixed at 0 in the simulated truth so the same convergence check
(theta error < 0.05 rad over the last 20 steps) applies directly.
**Reason:** This is exactly the "pendulum state augmented with a constant
bias term" example the spec names directly, requires no new convergence
tolerance, and non-trivially exercises a `<3, 1>` Jacobian shape (3x3
process Jacobian, 1x3 measurement Jacobian) distinct from tests 1-6's
`<2, 1>`.
**Files affected:** tests/test_extended_kalman_filter.cpp
