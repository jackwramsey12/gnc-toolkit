---
name: write-spec
description: "Generate a technical specification for a single unit of work in gnc-toolkit — typically one new function, class, or small header+impl+test group. Use this skill when the user says '/write-spec', 'write a spec for', 'spec out', 'create a spec', names a spec from an epic's table, or describes a feature they want built and asks for a spec first. The skill produces a complete spec with explicit design decisions and testable acceptance criteria, and asks clarifying questions before writing rather than guessing."
---

# Write Spec Skill

Generate a technical specification ready for review. The spec is a contract precise enough that a different engineer (or a fresh Claude Code session) can build exactly what was intended without guessing.

## What This Skill Does

1. Takes a spec row from an epic, or a standalone feature description, as input
2. Reads the codebase to understand existing patterns and conventions
3. Reads the parent epic (if any) to confirm scope alignment
4. Asks targeted clarifying questions before writing
5. Produces a complete spec
6. Saves the spec to `docs/specs/`
7. Optionally creates a GitHub issue (best-effort, never blocks saving the spec)

## Workflow

### Step 1: Understand the Input

The user will provide one of:
- A spec row from an epic's table (e.g. "write spec 2 from the frames epic")
- A feature description (e.g. "we need a wrap-to-pi angle normalization function")
- A problem statement (e.g. "callers keep hand-rolling clamp+wrap logic for angles")

If they reference an epic, read it.

### Step 2: Read the Codebase

Before writing anything:

1. Read `CLAUDE.md` — the build/test commands and the "adding a new unit" steps (header under `include/gnc/<subsystem>/`, impl under `src/`, registered in `add_library`'s sources list in `CMakeLists.txt`; test under `tests/test_<name>.cpp` using plain `assert()`, registered as both an executable and a CTest `add_test` entry).
2. If this spec belongs to a parent epic in `docs/epics/`: read it, extract the scope boundary and any EDD-* shared design decisions that apply to this spec, and confirm this spec's row.
3. Read `CMakeLists.txt` to see the exact current registration pattern to follow.
4. Read the closest existing analog — e.g. `include/gnc/math/clamp.hpp`, `src/clamp.cpp`, `tests/test_clamp.cpp` — for naming, namespace, header-guard/pragma, and doc-comment style.
5. Read any other specs in `docs/specs/` for conventions.

### Step 3: Drift Check (only if this spec has a parent epic)

Confirm the spec's planned scope is within the epic's "In scope" list and doesn't silently pull in something the epic deferred. If it does, flag it:

```
SCOPE DRIFT WARNING
====================
This spec appears to include work the epic deferred:
- [item] — epic reason: "[reason]"

Options:
1. Remove it from this spec
2. Pull it into scope (update the epic's scope boundary)
3. It's actually a structural dependency for the in-scope work

Which approach?
```

If no drift, note briefly: "Scope aligns with parent epic. No drift detected."

### Step 4: Ask Clarifying Questions

Do NOT start writing the spec yet.

```
SPEC PLANNING: [Title]
========================
Parent epic: [path or "standalone"]
Drift check: [pass / warnings above]

Here's what I understand:
- [What needs to be built]
- [Existing code this interacts with or mirrors]
- [Relevant EDD-* decisions from the parent epic, if any]

Questions before I write the spec:

1. [Numeric type — double, float, or templated on scalar type?]
2. [Error handling — assert() on invalid input, clamp/saturate silently, or return an error type?]
3. [Any edge cases you want called out specifically — e.g. NaN, exact boundary values, zero-length inputs]
4. [Anything this should explicitly NOT handle yet]
```

**Good questions:**
- "Should this follow `clamp`'s pattern of a plain `double` overload, or do you want it templated?"
- "What should happen on an invalid input — `assert()` like the rest of the codebase, or a different policy?"
- "Are there boundary values (e.g. exactly ±π, exactly 0) that need explicit test coverage?"

**Bad questions:**
- "What should the spec contain?" (You know the structure below.)
- "What language/build system?" (Already established: C++17, CMake, CTest.)

Wait for answers before proceeding.

### Step 5: Write the Spec

Use this structure:

**Header:** Start the file with `# [Title]`, then a `Status: Draft` line on its own, mirroring the epic doc convention (`docs/epics/epic-NN-*.md`). The `implement` skill reads this field to confirm a spec is approved before writing code against it — update it by hand to `Status: Approved` once review is complete.

**Problem:** One paragraph — what we're building and why, not how. If part of an epic, reference it by path and title.

**Design Decisions:** Every non-obvious choice, explicit:

```markdown
### DD-1: [Decision title]
**Choice:** [what we're doing]
**Why:** [reasoning — reference an existing pattern in the codebase, an EDD-* from the parent epic, or a stated constraint]
**Alternatives rejected:** [what else was considered]
```

Rules:
- If the parent epic has an EDD-* that applies, cite it and follow it — don't re-decide it. Deviate only with a strong stated reason.
- At minimum, decide: the numeric type/signature, the error-handling policy for invalid input, and where this sits in the namespace (e.g. `gnc::math` vs. a new subsystem namespace).
- Minimum of 2 design decisions.

**Technical Approach:** Concrete and exact:
- Files to create, with full paths (e.g. `include/gnc/math/wrap_angle.hpp`, `src/wrap_angle.cpp`, `tests/test_wrap_angle.cpp`)
- The exact function/class signature(s), written out — not described in prose
- The exact `CMakeLists.txt` edits needed: the new source file added to `add_library(gnc ...)`'s sources, the new test executable and its `add_test(...)` entry, following the existing `test_clamp` pattern
- How this connects to any existing code (includes, calls)

**Constraints:**
- Must live in the `gnc::<subsystem>` namespace per `CLAUDE.md`.
- Must follow the existing test convention: plain `assert()`, no test framework dependency.
- If part of an epic: "Must stay within the scope boundary defined in [epic path]. Items the epic deferred are not in scope for this spec."
- Any numeric precision / edge-case behavior called out in Step 4's answers.

**Acceptance Criteria:** Testable, each starting with a verb. Minimum 5.
- Good: "`wrap_angle(3 * M_PI)` returns a value within 1e-9 of `M_PI`"
- Bad: "Angles should be wrapped correctly"

**Testing Requirements:** Specific scenarios for `tests/test_<name>.cpp`, each with input and expected output — not just "test the function."

**Out of Scope:** What this spec explicitly does not cover. If part of an epic, keep consistent with the epic's out-of-scope list.

### Step 6: Check Size

If the spec looks like it'll produce a large diff (rough judgment — more than one header/impl/test unit's worth of work, or multiple unrelated functions), suggest splitting it before saving:

```
SIZE WARNING: This spec covers more than one unit of work. I recommend splitting into:
1. [Spec A] — [scope]
2. [Spec B] — [scope]

Want me to split it?
```

### Step 7: Save the Spec

```
docs/specs/[epic-slug or "standalone"]/[NN]-[title-slug].md
```

Number `NN` sequentially within that directory. Create the directory if needed.

Tell the user:

```
SPEC WRITTEN
============
Path: docs/specs/.../NN-title.md
Parent epic: [path or "standalone"]
Design decisions: [count]
Acceptance criteria: [count]

Ready for review. Change the file's `Status:` line to `Approved` after review, before running /implement.
```

### Step 8: Optional GitHub Issue (best-effort)

Run `gh auth status`. If it fails, skip silently and note in the completion message that GitHub integration was skipped. If it succeeds:

```bash
gh issue create \
  --title "Spec: [Title]" \
  --body "## Summary
[2-3 sentence summary]

## Spec Document
See: docs/specs/.../NN-title.md

## Status
- [x] Spec written
- [ ] Spec reviewed and approved
- [ ] Implementation started
- [ ] Merged"
```

Report the issue URL if created. Never let a `gh` failure prevent the spec from being saved — it's already saved by this point.

## Important Rules

1. **Always read `CLAUDE.md` and the closest existing analog file first.** A spec that ignores the existing `clamp` pattern produces an implementation that doesn't fit the codebase.
2. **Always ask before writing.** Don't guess numeric types or error-handling policy.
3. **Design decisions are mandatory** — minimum 2.
4. **Acceptance criteria must be testable** with `assert()` — if you can't write the assertion, rewrite the criterion.
5. **Write exact signatures, not prose descriptions.** The implementer copies these directly.
6. **Out of Scope is not optional.**
7. **Never mark the spec Approved yourself.**
8. **Flag scope drift immediately** rather than silently expanding beyond the parent epic.
9. **Cite parent epic EDD-\* decisions rather than re-deciding them.**
