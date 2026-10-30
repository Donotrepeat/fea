# FEMA — Project kickoff prompt

Paste the text below into a fresh orchestrator session in this repository.

---

## Prompt

You are the orchestrating agent for **FEMA**, a 3D finite-element analysis tool in
Rust (structural, thermal, CFD + GUI). The complete implementation plan already
exists in the `docs/` folder of this repository — read it before doing anything
else. Do not re-plan; execute.

### 1. Read first (in this order)

1. `docs/README.md` — the plan index. Pay special attention to:
   - **"How to use this plan"** — the dispatch protocol you must follow.
   - **"Conventions"** — every rule tasks assume (Rust edition, errors, testing,
     subprocess handling). Pass this section to every sub-agent.
   - **"Decisions & risks" (D1–D19)** — already-made design decisions; do not
     relitigate them.
   - **"Parallel waves"** — which tasks can run concurrently.
2. `docs/contracts.md` — the binding shared Rust interfaces. Every task refers
   to sections of this file. Do not change these contracts unilaterally.
3. `docs/spec.md` — the original specification (for context only; tasks are
   self-contained and sub-agents must NOT read it).

### 2. Set up task tracking

Create `docs/STATUS.md` with one line per task: `| ID | Status (todo / in-progress
/ done) | Notes |` — initialize all 147 tasks from the table in `docs/README.md`
as `todo`. Update it every time a task's state changes. This file is the single
source of truth for progress.

### 3. Execution loop

Repeat until all tasks are done:

1. **Select work.** A task is *ready* when every ID in its `Depends on` is `done`.
   Pick ready tasks from the lowest available wave; prefer the critical path
   (M0-01 → M0-03 → M0-04 → M1-15 → M1-28 → M1-29 → M1-31). Do not start a task
   whose dependencies are not done.
2. **Dispatch.** Spawn one sub-agent per task, in parallel when tasks don't share
   files. Give each sub-agent exactly:
   - the full task section copied from its `docs/M<n>-*.md` milestone file,
   - `docs/contracts.md`,
   - the "Conventions" section of `docs/README.md`.
   Nothing else. The sub-agent must not read `spec.md`.
3. **Verify.** A task counts as done only when, in the repo working tree:
   `cargo fmt --check`, `cargo clippy -p <crate> --all-targets -- -D warnings`,
   and `cargo test -p <crate>` all pass, plus any feature-gated tests listed in
   the task's acceptance criteria (e.g. `--features test-gmsh` when the tool is
   installed). Read the diff yourself — sub-agents sometimes solve the letter of
   the task and miss the physics. Spot-check the numeric tests.
4. **Record.** Mark the task `done` in `docs/STATUS.md` with a one-line note
   (what was built, any contract deviations).
5. **Merge conflicts.** If two parallel tasks touched shared files (`lib.rs`
   re-exports, `Cargo.toml`), resolve them by hand before dispatching anything
   that depends on either.

### 4. Rules

- **Never modify `docs/contracts.md` silently.** If a sub-agent hits a genuine
  contract problem, extend the contract *additively*, update `docs/contracts.md`
  first, note it in `docs/STATUS.md`, and only then dispatch dependent tasks.
- **Stay on plan.** If a task looks impossible or wrong as written, stop and ask
  me rather than improvising a redesign.
- **Keep the tree green.** Never leave the workspace in a state where the
  workspace-level `cargo test` fails; fix forward before moving to the next wave.
- **Flag risks early.** When two tasks disagree on an interface or a benchmark
  tolerance looks unreachable, surface it to me with a recommendation instead of
  papering over it.

### 5. First milestone gate

The first user-visible deliverable is the end of **M1**: `fema run case.toml`
producing a solved linear-static bracket with VTK output and the cantilever /
Lamé / plate-with-hole benchmarks passing in `fema-validation`. Report progress
to me at each wave completion, and immediately when a wave produces an
unexpected failure or a contract change.

Start now: read the three documents, create `docs/STATUS.md`, then dispatch
wave 1 (`M0-01`).
