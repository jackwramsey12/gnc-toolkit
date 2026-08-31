---
name: review
description: "Review an implementation against its spec and produce a scored review. Use this skill when the user says '/review', 'review this against the spec', 'review the implementation', or asks to evaluate code against a specification. This skill should run in a CLEAN CONTEXT — it should not be used in the same session that wrote the implementation. It reads the spec and the code changes, builds and runs the test suite, then produces a scored review."
---

# Review Skill

Score an implementation against its specification in a clean context.

## What This Skill Does

1. Reads the spec (what was supposed to be built)
2. Reads the code changes (what was actually built)
3. Builds the project and runs the CTest suite
4. Evaluates spec compliance, code quality, and testing
5. Produces a scored review
6. Gives a clear verdict: Approved, Changes Requested, or Needs Discussion

## Critical Rule

**This skill should run in a clean context.** If you wrote the spec or the implementation in this same session, say so and recommend a fresh session before proceeding — bias from implementation context defeats the point of review. If the user insists on continuing anyway, proceed but note the caveat in the final report.

## Workflow

### Step 1: Gather the Artifacts

The user provides:
- A path to the spec file (e.g. `docs/specs/frames/02-quaternion.md`)
- The code changes: a branch name, a diff, or specific file paths

Ask for anything missing:

```
REVIEW SETUP
============
1. Spec:          [path or "not provided"]
2. Code changes:   [branch/diff/paths or "not provided"]
```

### Step 2: Read the Spec

Extract and hold:
- All acceptance criteria
- All design decisions (DD-*)
- All constraints
- Testing requirements
- The Out of Scope section

### Step 3: Read the Code Changes

- **Branch name:** `git diff main...[branch] --stat` for an overview, then read the changed files.
- **File paths:** read them directly.

For each changed file, understand what it does and how it maps to the spec's Technical Approach.

### Step 4: Build and Test

```bash
cmake -S . -B build
cmake --build build
cd build && ctest --output-on-failure
```

Capture: build success/failure, and CTest pass/fail counts. A spec whose tests don't build or don't pass cannot score above "Changes Requested" regardless of code quality.

### Step 5: Evaluate

#### Spec Compliance (out of 40)

**Acceptance Criteria Met (0-10):** Go through every acceptance criterion. Verify each by reading the code and, where possible, by checking the actual test assertions or running a quick manual check. Note specifically what's missing for any not met.

**Design Decisions Followed (0-10):** For each DD-*, was it followed? An undocumented deviation scores lower than one with a clear comment explaining why.

**Constraints Respected (0-10):** Namespace placement (`gnc::<subsystem>`), the stated error-handling policy, numeric type choice, and any epic-level scope boundary the spec cited.

**Nothing Out of Scope Added (0-10):** Check the Out of Scope section — did the implementation add anything explicitly excluded, or anything not mentioned in the spec at all?

#### Code Quality (out of 30)

**Readable and Well-Structured (0-10):** Small, focused functions; descriptive names; logical organization; matches the style of neighboring files like `clamp.cpp`/`clamp.hpp`.

**Error Handling (0-10):** Matches the spec's stated policy (e.g. `assert()` on invalid input) consistently. No silently swallowed invalid states.

**No Hardcoded Values or Shortcuts (0-10):** No magic numbers without named constants, no TODO/FIXME/HACK comments indicating incomplete work.

#### Testing (out of 30)

**Required Tests Present (0-10):** Every scenario in the spec's Testing Requirements has a corresponding `assert()` in `tests/test_<name>.cpp`, and the test is registered as both an executable and an `add_test` entry in `CMakeLists.txt`.

**Tests Verify Behavior (0-10):** Read the actual assertions — do they check real expected values (with appropriate floating-point tolerance), not just that the function ran without crashing?

**Edge Cases Covered (0-10):** Boundary values, invalid input paths, and any edge cases the spec called out explicitly.

### Step 6: Produce the Scorecard

```markdown
# Review: [Spec Title]

Reviewer: Claude Code (clean context: [yes/no — same-session caveat if applicable])
Date: [current date]
Spec: [path]
Code: [branch/paths]
Build: [PASS/FAIL]
CTest: [N passed / M failed / total]

---

## Spec Compliance (out of 40)
| Criterion | Score | Notes |
|---|---|---|
| Acceptance criteria met | [N]/10 | |
| Design decisions followed | [N]/10 | |
| Constraints respected | [N]/10 | |
| Nothing out of scope added | [N]/10 | |
**Subtotal: [N]/40**

## Code Quality (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Readable and well-structured | [N]/10 | |
| Error handling | [N]/10 | |
| No hardcoded values or shortcuts | [N]/10 | |
**Subtotal: [N]/30**

## Testing (out of 30)
| Criterion | Score | Notes |
|---|---|---|
| Required tests present | [N]/10 | |
| Tests verify behavior | [N]/10 | |
| Edge cases covered | [N]/10 | |
**Subtotal: [N]/30**

---
## Total: [N]/100

## Verdict
**[APPROVED / CHANGES REQUESTED / NEEDS DISCUSSION]**

[If CHANGES REQUESTED, numbered list of specific fixes.]
[If NEEDS DISCUSSION, the architectural concerns worth a second opinion.]

## Acceptance Criteria Checklist
| Criterion | Status |
|---|---|
| [from spec] | PASS/FAIL — [note] |
```

### Verdict Rules

- **Build fails or any CTest case fails:** CHANGES REQUESTED, regardless of other scores.
- **Score ≥ 80, build passes, all tests pass, no unjustified deviations:** APPROVED
- **Score 60-79, or a questionable but non-blocking deviation:** CHANGES REQUESTED with specific fixes
- **Score < 60, or an unjustified deviation from a design decision:** NEEDS DISCUSSION

## Important Rules

1. **Be specific.** "Code quality could be better" is not a review. "`wrap_angle` recomputes `2*M_PI` on every call — hoist it to a named constant" is a review.
2. **Score honestly.** A 10 (nothing to improve) should be rare; most land 6-8.
3. **Every failing acceptance criterion gets called out individually**, not folded into a general note.
4. **Actually run the build and CTest** — don't assume from reading the code that it compiles or passes.
5. **If the spec itself was vague or untestable, say so.** That's useful feedback for the next spec, not a review failure.
6. **Save the scorecard** to `docs/reviews/epic-NN-spec-NN-[spec-slug]-review.md`, using the epic and spec numbers from the spec's path (e.g. `docs/specs/epic-05-frames-rotations-and-reference-frames/07-ecef-eci-transform.md` → `docs/reviews/epic-05-spec-07-ecef-eci-transform-review.md`). `docs/reviews/` is flat across all epics, so the epic prefix is required even for a spec's first review — do not drop it.
