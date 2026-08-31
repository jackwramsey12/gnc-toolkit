---
name: implement
description: "Execute an approved spec into working code, with a lightweight decision log and a clean build+test run. Use this skill when the user says '/implement', 'implement this spec', 'build this spec', or names a spec file and asks to build it. Requires an approved spec as input — pushes back if the spec hasn't been reviewed. Runs the full CMake/CTest suite before declaring the build done, and hands off to the review skill rather than reviewing its own work."
---

# Implement Skill

Turn an approved spec into working code in `gnc-toolkit`. The output is three things, together: code that satisfies the spec, a decision log recording material choices as they were made (not reconstructed afterward), and a clean `ctest` run. If any one is missing, the build isn't done.

## What This Skill Does

1. Reads the spec, `CLAUDE.md`, and the closest existing analog code
2. Proposes a plan and waits for the engineer to approve it before writing any code
3. Builds in passes (header → implementation → edge cases → tests → polish), running the build and test suite after each
4. Logs material decisions to a lightweight decision log as they happen
5. Produces an end-of-build summary with an acceptance-criteria → test → code table
6. Hands off to `/review` — never reviews its own work in the same session

## When to Use / Not Use

Use when:
- A spec exists under `docs/specs/` and the engineer confirms it's approved (or its `Status:` line already says `Approved`)
- The work matches the spec's scope: one header/impl/test unit, or the header-only compile-time-dimensioned-template exception from `CLAUDE.md`

Don't use when:
- The spec's status is `Draft` — ask the engineer to confirm it's actually approved before proceeding. If a spec has no `Status:` line at all (the current `write-spec` skill doesn't always emit one), ask directly: "Has this spec been reviewed? Treating it as approved on your say-so — confirm?"
- The change is non-trivial (new file, new public function, behavior change) and has no spec at all — point the engineer at `/write-spec` first. Trivial fixes (typo, one-liner, no new test needed) don't need this skill.
- The spec turns out mid-read to cover more than one header/impl/test unit's worth of work — stop and suggest sending it back to `/write-spec` for a split, rather than building an oversized diff.

## Required Reading Before Writing Any Code

1. **The spec.** All of it, twice.
2. **`CLAUDE.md`** — build/test commands, the "adding a new unit" steps, the header-only template exception.
3. **The parent epic**, if the spec references one — confirm the spec still matches the epic's scope boundary and any cited `EDD-*` it's supposed to follow.
4. **The closest existing analog** — e.g. `include/gnc/math/clamp.hpp`, `src/clamp.cpp`, `tests/test_clamp.cpp` — for naming, namespace, header-guard/pragma style, doc-comments, and error-handling pattern.
5. **`CMakeLists.txt`** — the exact current registration pattern (`add_library(gnc ...)` sources list; test executable + `add_test` entry).

If anything here contradicts the spec, stop and ask before writing the plan in Step 1.

## Step 1: Propose a Plan and Wait for Approval

**Hard gate. No code is written before the engineer says go.**

```
IMPLEMENTATION PLAN: [Spec Title]
===================================
Spec: docs/specs/.../NN-title.md (Status: [Approved / unconfirmed — please confirm])

Understanding: [one paragraph, in your own words — not a paraphrase of the spec]

Approach: [2-3 sentences — the shape of the implementation, not function names]

Files to touch:
- include/gnc/<subsystem>/<name>.hpp   [new/modified]
- src/<name>.cpp                        [new/modified, or "none — header-only template exception"]
- tests/test_<name>.cpp                 [new]
- CMakeLists.txt                        [add_library sources; test executable + add_test entry]

Passes: [confirm the default 5-pass structure in Step 3 fits, or say what's different]

Open questions: [anything the spec doesn't answer that blocks starting — batch them, don't trickle]
```

Wait for a response. If the engineer corrects you, revise the plan and reconfirm. If there's more than one or two real ambiguities, the spec wasn't ready — send it back to `/write-spec` rather than guessing your way through the build.

## Step 2: Start the Decision Log

Before writing any code, create `docs/decisions/epic-NN-spec-NN-[spec-slug]-decisions.md`, using the epic and spec numbers from the spec's path (e.g. `docs/specs/epic-05-frames-rotations-and-reference-frames/07-ecef-eci-transform.md` → `docs/decisions/epic-05-spec-07-ecef-eci-transform-decisions.md`). `docs/decisions/` is flat across all epics, so the epic prefix is required even though the spec-local number alone matches the spec file's own name — do not drop it. Start the file with just a header:

```markdown
# Decisions: [Spec Title]

Spec: docs/specs/.../NN-title.md
Started: [ISO timestamp]
```

Decisions get appended as they happen during Steps 3-4 — not written from memory at the end. See the format in "Decision Log Format" below.

## Step 3: Build in Passes

Don't implement the whole spec in one sweep. Work in passes, and don't carry broken state between them:

1. **Header pass** — write the header under `include/gnc/<subsystem>/` with the exact signature(s) from the spec's Technical Approach. `cmake --build build` should still succeed (even if the new symbol is unused/stubbed).
2. **Implementation pass** — write `src/<name>.cpp` (skip this pass entirely for compile-time-dimensioned templates per `CLAUDE.md`'s header-only exception). Implement the core behavior the spec describes.
3. **Edge cases pass** — handle every edge case the spec's Testing Requirements or Design Decisions call out (invalid input policy, boundary values, NaN, etc.).
4. **Tests pass** — write `tests/test_<name>.cpp` using plain `assert()`, covering every scenario in the spec's Testing Requirements. Register it in `CMakeLists.txt`: a new test executable and its `add_test(...)` entry, following the existing `test_clamp` pattern exactly.
5. **Polish pass** — remove magic numbers without named constants, remove any `TODO`/`FIXME`/`HACK`, match the doc-comment and formatting style of the nearest analog file.

After each pass: `cmake --build build`, and `ctest --output-on-failure` once the test file exists. Fix breakage before starting the next pass.

## Step 4: Record Decisions As They Happen

A decision is any choice where a reasonable engineer could have chosen differently. Log it to the decision log the moment you make it — not at the end.

**Always log:**
- Any new dependency (rare and significant in this repo — Eigen, added in epic-04, is the only one so far; a second one deserves the same scrutiny and should probably stop-and-ask rather than being decided solo, see Step 5)
- Touching a file or module the spec didn't anticipate
- An interpretation of anything the spec left ambiguous
- Any deviation from a `DD-*`/`EDD-*` the spec cites — deviating without logging why is a review-blocking issue

**Don't bother logging:**
- Obvious stylistic choices that already match the codebase (naming a local variable, formatting)
- Routine single-file refactors (extract a variable, rename, reorder)

When in doubt, log it — a slightly-too-verbose log beats one with gaps.

## Step 5: Stop and Ask When Blocked

**Decide and log** (proceed, record it, move on):
- The spec gives clear direction and you're choosing between two reasonable ways to implement *that* direction
- The spec is silent on something tactical with no effect on the public signature or observable behavior

**Stop and ask** (pause, get input, don't guess):
- The spec is genuinely ambiguous about signature, behavior, or numeric policy
- The spec conflicts with `CLAUDE.md` or a cited `DD-*`/`EDD-*`
- The build needs a file, module, or dependency the spec didn't anticipate
- A test fails in a way that points to a bug in code that already existed, not code you just wrote
- Mid-build, the spec turns out to actually be more than one unit of work

When you stop and ask, batch the questions — one clear message with enough context to answer without re-reading the whole spec, not a string of small interruptions.

## Step 6: Amend the Spec Only via Logged Notes, Before Writing Code Against the New Interpretation

If you discover the spec is wrong, incomplete, or ambiguous in a way that needs resolving before you can continue:

**A clarification** (typo in a signature, disambiguating a phrase, picking between two obviously-compatible readings) gets a logged `AMEND-n` entry in the decision log *before* any code is written against the new interpretation:

```markdown
## AMEND-1: Clarify [thing]

**When:** [ISO timestamp]
**Type:** SPEC AMENDMENT
**Spec section amended:** [e.g. AC-3, DD-2]

**Question:** [what the spec left unclear]
**Resolution:** [what was decided, and by whom — the engineer, or your own reasonable inference if genuinely trivial]
**Files affected:** [list]
```

**Anything bigger is not a clarification — it's a stop-and-ask**, and it kicks back toward `/write-spec`, not this skill:
- A new or changed acceptance criterion
- A change in observable behavior
- Touching a new module or adding a dependency
- A change to a public signature

If you're not sure which one it is, treat it as the bigger one and ask.

## Step 7: Manage Context

Long builds drain context, and mistakes cluster near the end of a long session. Keep the spec, `CLAUDE.md`, and the decision log in context; offload the rest. When you've used roughly half your context window, finish the current pass, write a short "where I am / what's next" note at the end of the decision log, and suggest the engineer start a fresh session to continue rather than pushing through on a half-drained context.

## Step 8: End-of-Build Summary and Handoff

When the work is complete:

1. Run `cmake --build build && cd build && ctest --output-on-failure` one final time and read the output — don't declare done on "probably passes."
2. Produce a summary:

```markdown
## Build Summary: [Spec Title]

[One-paragraph summary of what was built.]

**Files changed:**
- [list]

**Acceptance criteria → test → code:**
| AC | Test | Code |
|---|---|---|
| AC-1: ... | tests/test_X.cpp:L | src/X.cpp:L |

**Decision log:** docs/decisions/epic-NN-spec-NN-[spec-slug]-decisions.md ([N] D entries, [N] AMEND entries)

**Build:** [PASS/FAIL]
**CTest:** [N passed / M failed / total]

**Deferred / follow-ups:** [list, or "none"]
```

3. If any acceptance criterion isn't satisfied, say so explicitly in the summary — don't hand off a partial build as if it were complete.
4. Hand off to the engineer: they read the summary and decision log, then run `/review` in a **fresh session** — never invoke `/review` yourself, since this session already wrote the code and isn't clean.
5. Leave the change unstaged/uncommitted for the engineer, unless they've explicitly asked you to commit.

## Decision Log Format

```markdown
## D-[n]: [Short question]

**When:** [ISO timestamp]
**Relates to:** [Spec section, e.g. AC-3, DD-1, or "CLAUDE.md section 3"]

**Question:** [the decision that needed making, as a question]

**Options considered:**
- [Option A]: [pro/con]
- [Option B]: [pro/con]

**Chosen:** [Option]
**Reason:** [why]
**Files affected:** [list]
```

Keep entries short — this is a log, not a design doc.

## Common Failure Modes

1. **The silent build.** Building the whole spec, then writing the decision log from memory at the end. It will miss most of what actually happened — a log reconstructed after the fact counts as no log.
2. **The scope-creep build.** Fixing a nearby thing "while you're there" that the spec didn't authorize. Log it as a decision and ask whether it belongs in this spec or a follow-up — don't just do it.
3. **The optimistic build.** Declaring done because tests "mostly" pass. Re-run the full suite and wait for it. If anything fails, fix it before handing off.
4. **The spec-drift build.** Deciding partway through that the spec is wrong and quietly building something else instead. If the spec seems wrong, say so — use Step 6's amendment path or stop and ask. Don't silently rewrite it in code.

## What "Done" Looks Like

1. Every acceptance criterion is satisfied, and the end-of-build summary's AC → test → code table shows where.
2. `cmake --build build` succeeds and `ctest` passes in full.
3. The decision log exists, has an entry for every material decision, and any spec amendments are recorded as `AMEND-n` entries.
4. The new unit follows `CLAUDE.md`'s registration steps exactly (or correctly used the header-only exception).
5. The end-of-build summary has been written and handed to the engineer, who will run `/review` in a fresh session.

If any of these isn't true, the build isn't done — don't hand it off.

## Important Rules

1. **Read the spec, `CLAUDE.md`, and the closest analog file before proposing a plan.** A plan that ignores existing conventions produces a diff `/review` will send back.
2. **Never write code before the engineer approves the plan.**
3. **Log decisions as they happen, not at the end.**
4. **Never weaken a test to make it pass, disable a failing test silently, or swallow an exception to make an error go away.**
5. **A spec amendment beyond a genuine clarification is a stop-and-ask, not something to decide solo.**
6. **Never invoke `/review` in this same session** — it must run clean.
7. **Never mark the spec `Implemented`/`Done` yourself** — that's the engineer's call, same as `Approved` is `/write-spec`'s.

## References

- `../write-spec/SKILL.md` — produces the spec this skill consumes
- `../review/SKILL.md` — evaluates the build's output next, in a clean session
- `../../../CLAUDE.md` — repo conventions this skill must not violate
