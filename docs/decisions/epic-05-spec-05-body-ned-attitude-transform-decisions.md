# Decisions: Body ↔ NED local-tangent-plane attitude transform

Spec: docs/specs/epic-05-frames-rotations-and-reference-frames/05-body-ned-attitude-transform.md
Started: 2026-08-21T19:16:29Z

## D-1: Is spec 5's stated blocker (spec 2 DD-6 `DCM::inverse()`) actually cleared?

**When:** 2026-08-21T19:16:29Z
**Relates to:** Spec 5's "Notes" section and DD-3

**Question:** Spec 5's Notes say implementation is blocked on spec 2's DD-6
amendment (`DCM::inverse()`) being re-approved and landed before this spec
can be built. Is that true as of now?

**Options considered:**
- Treat as still blocked, stop and ask: unnecessary if already landed.
- Verify directly against current repo state.

**Chosen:** Verify directly against current repo state.
**Reason:** `include/gnc/frames/dcm.hpp` and `src/dcm.cpp` already contain
`DCM::inverse()` exactly as spec 2 DD-6 describes (transpose, no
revalidation), and `tests/test_dcm.cpp` already has tests 11-12 covering it.
Git log shows `c739f02 Approve epic-01, epic-02, and epic-05, and epic-05
specs 2-7`, confirming spec 2's re-approval (including DD-6) already
happened. Blocker is cleared; proceeding with spec 5 as written.
**Files affected:** none (verification only)
