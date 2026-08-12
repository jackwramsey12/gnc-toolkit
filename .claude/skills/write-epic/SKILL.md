---
name: write-epic
description: "Generate an epic overview grouping related specs for a gnc-toolkit subsystem or feature area. Use this skill when the user says '/write-epic', 'write an epic for', 'epic overview for', 'create an epic', or describes a body of work spanning multiple related functions/classes (e.g. 'we need a frames subsystem' or 'let's add attitude estimation'). The skill asks clarifying questions before writing rather than guessing."
---

# Write Epic Skill

Generate an epic overview ready for review. An epic groups several related specs (each spec being roughly one header + implementation + test unit, per `CLAUDE.md`'s "adding a new unit" workflow) under a shared goal.

## What This Skill Does

1. Identifies the target subsystem or feature area (e.g. `gnc::frames`, `gnc::control`, or a specific cluster of functionality within an existing subsystem like `gnc::math`)
2. Reads `CLAUDE.md` and the current codebase to see what already exists under `include/gnc/`, `src/`, `tests/`, `examples/`
3. Reads any existing epics in `docs/epics/` for conventions
4. Asks targeted clarifying questions before writing
5. Produces a complete epic overview
6. Saves the epic to `docs/epics/`

The epic is a coordination and scoping document. It defines the goal, scope boundary, shared design decisions, and spec sequencing. Implementation details (function signatures, exact files, edge-case handling) belong in child specs, never in the epic itself.

## When to Write an Epic vs. a Standalone Spec

An epic is appropriate when:
- Multiple specs (multiple functions/classes/units) contribute to one coherent capability
- Some specs depend on others existing first (e.g. a rotation-matrix type before a quaternion-to-matrix conversion)
- The work naturally spans more than one new header/impl/test unit

An epic is NOT appropriate when:
- The request is a single function or single small unit — go straight to `/write-spec`
- The specs involved are unrelated and just happen to be requested together

## Workflow

### Step 1: Identify the Scope

The user will provide one of:
- A subsystem name from the intended layout in `README.md` (`gnc::math`, `gnc::frames`, `gnc::navigation`, `gnc::guidance`, `gnc::control`)
- A feature description (e.g. "we need quaternion and DCM rotation utilities")

If the description spans more than one subsystem namespace, tell the user each subsystem's worth of work should probably be its own epic, and ask which to start with.

### Step 2: Read the Codebase and Conventions

Read, in order:

1. `CLAUDE.md` — the build/test commands, the `include/gnc/<subsystem>/` + `src/` + `tests/` layout, and the "adding a new unit" steps. This is the authoritative convention for how every spec in this epic must be structured.
2. `README.md` — the intended project structure section, to see where this subsystem fits in the long-term namespace layout and what its stated responsibilities are.
3. `CMakeLists.txt` — to see the current registration pattern for library sources, example executables, and test executables/`add_test` entries.
4. Existing headers/impls/tests under `include/gnc/`, `src/`, `tests/` that relate to this subsystem or that establish patterns worth following (naming, numeric types, namespace nesting).
5. Existing epics in `docs/epics/` and specs in `docs/specs/` for conventions and to avoid duplicating planned work.

### Step 3: Assess Current State

Before asking questions, summarize what you found:

```
EPIC SCOPING: [Subsystem/Feature]
==================================

Namespace: gnc::[subsystem]
Existing code in this area:
- [file] — [what it does, or "none yet"]

Related patterns already established elsewhere in the codebase:
- [e.g. "tests use plain assert(), one executable per unit, registered via add_test"]
- [e.g. "clamp uses double, not templated"]

Proposed spec breakdown:
- [Spec title 1] — [one-line scope]
- [Spec title 2] — [one-line scope]
- ...
```

### Step 4: Ask Clarifying Questions

Do NOT start writing the epic yet.

```
Questions before I write the epic:

1. [Question about numeric type conventions — double vs. templated on scalar type]
2. [Question about scope boundary — what's explicitly deferred to a later epic]
3. [Question about spec sequencing — does spec B depend on spec A's type existing first]
4. [Question about naming — does this follow an existing convention or introduce a new one]
```

**Good questions to ask:**
- "Should this use `double` throughout like `clamp`, or does this subsystem need to be templated on scalar type?"
- "I see this breaking into [N] specs: [list]. Does that match what you have in mind?"
- "Should [X] be deferred to a later epic, or is it structurally required for [Y] to work?"

**Bad questions to avoid:**
- "What should be in scope?" (Derive a proposal first; ask them to confirm/adjust it.)
- "What tech stack should I use?" (It's C++17 + CMake; you already know this from `CLAUDE.md`.)

Wait for answers before proceeding.

### Step 5: Write the Epic Overview

After getting answers, write the complete epic overview with these sections:

**Goal:** One paragraph — what this epic achieves and why it matters for the toolkit.

**Metadata block:**
```markdown
Subsystem: gnc::[name]
Namespace path: include/gnc/[name]/
Dependencies: [other epics/subsystems that must land first, or "none"]
```

**Specs Table:** Ordered by implementation sequence, dependencies noted, each spec scoped to roughly one header+impl+test unit (per `CLAUDE.md` convention) or a small tightly-related cluster:

```markdown
| # | Spec title | Depends on | Status |
|---|-----------|------------|--------|
| 1 | ... | — | Draft |
| 2 | ... | Spec 1 | Draft |
```

Rules for spec breakdown:
- Each spec should map to the "adding a new unit" workflow in `CLAUDE.md`: one header, one impl file, one test file, one CMake registration.
- Dependencies should flow one direction (no circular deps).
- The first spec should be independently valuable/testable even if later specs are delayed.

**Shared Design Decisions (EDD-\*):** Decisions applying across multiple child specs — numeric type choice, error-handling policy (assert vs. exception vs. clamped-silent), namespace nesting, header organization. Minimum 2. If you can't find any, the specs may not belong in the same epic.

```markdown
### EDD-1: [Decision title]
**Choice:** [what we're doing]
**Why:** [reasoning]
**Affects specs:** [which specs]
```

**Scope Boundary:**
```markdown
**In scope:**
- [bullet]

**Out of scope (deferred):**
- [item] — reason: [why]
```

**Acceptance Criteria:** Epic-level, integration-focused outcomes beyond the sum of specs (e.g. "A quaternion can be constructed, normalized, and converted to a DCM, and round-tripping produces the identity within 1e-9").

**Risks & Open Questions:** Anything unresolved that could affect multiple specs.

### Step 6: Save the Epic

```
docs/epics/epic-[NN]-[subsystem-or-feature-slug].md
```

Number `NN` sequentially by scanning existing files in `docs/epics/` (create the directory if it doesn't exist). Use kebab-case for the slug.

Tell the user:

```
EPIC OVERVIEW WRITTEN
======================
Path: docs/epics/epic-NN-slug.md
Subsystem: gnc::[name]
Specs identified: [count]
Shared design decisions: [count]

Next step: run /write-spec for each spec in the table above.
```

## Important Rules

1. **Every spec should be independently buildable and testable** per the `CLAUDE.md` unit workflow — no epic should require specs to be implemented out of the table's stated order without a noted dependency.
2. **Never invent architecture the codebase doesn't have.** There is no separate "module doc" or "Bridge doc" in this repo — the module's design authority is `README.md`'s intended structure section plus whatever the user tells you directly. Don't reference documents that don't exist.
3. **Always ask before writing.** Two minutes of clarification (numeric types, error-handling policy) saves rework across every child spec.
4. **Never put function signatures or file contents in the epic.** Those belong in child specs.
5. **Never mark the epic as Approved yourself.** Save it as `Status: Draft`.
6. **Shared design decisions are mandatory** — minimum 2. They're what separates an epic from a to-do list.
7. **Child specs must reference the epic** by path in their Problem section when you hand off to `/write-spec`.
