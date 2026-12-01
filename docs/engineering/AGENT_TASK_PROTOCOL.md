# Engineering Task Protocol

> Applies to every agent that writes, modifies, deletes, refactors, reviews or
> validates code in this repository. It is a procedure, not a second rulebook:
> `AGENTS.md` is authoritative when the two disagree.
> This file is intentionally short. Its only non-negotiable idea is §0:
> **an agent must prove it understands the problem before it is allowed to edit code.**

## 0. Permission Model: the Understanding Gate

Edit permission is not granted by confidence, by a plausible optimization, or by
a green test run. It is granted only after a written task brief exists and a
reviewer (human, or the Router role in `AGENTS.md` §3) accepts it.

Before the first write to any tracked source file, produce a **Task Brief** with
all of the following. Missing or `UNKNOWN` fields block edits; they do not block
read-only investigation.

| Field | Required content |
|---|---|
| Objective | One sentence: the behaviour or invariant that must change. |
| Non-goals | What this task explicitly will not touch. |
| Contracts | `AGENTS.md` PRE/MECH clauses, ADRs and module `contract` entries in scope. |
| Call graph | Entry point → every affected leaf, with `file:line`; include ISR/task/priority. |
| Ownership | Who writes each mutable state/peripheral, who reads it, and the sync primitive. |
| Baseline | Exact commands and their output/hashes, captured before the edit. |
| Hypotheses | Every unproven belief, with the measurement that would falsify it. |
| Affected modules | Module IDs from the registry and their declared owners. |
| Validation plan | Tests, gates, ELF/asm comparison, HIL points; include negative cases. |
| Tier | A or B per `AGENTS.md` §0/§2; Tier B states `PENDING_HIL` until signed off. |
| Rollback | The commit or file set to revert if the change is rejected. |

Rules:

1. **No brief, no edit.** A patch without an accepted brief is rejected at review
   regardless of test results.
2. **Investigation is read-only.** Tracing, disassembly, logging and throwaway
   probes are allowed; tracked production files are not modified. Mode A probes
   remain governed by `AGENTS.md` §0 (time-boxed, isolated, deleted afterwards).
3. **The brief is updated, not silently rewritten.** When a fact changes, amend
   the brief and state which hypothesis was falsified.
4. **Tier B briefs are durable.** Put the brief in the `wip(<thread>): 冻结脚手架`
   commit body (or the handoff thread row when no freeze commit is needed), so a
   later reviewer can reconstruct what the agent believed before editing.
5. Until a machine check exists (see §8), this gate is enforced by review. Do not
   describe it as "passed by CI".

## 1. Engineering First

You are an engineering agent, not a code-generation agent.

Correctness, architectural consistency, determinism and maintainability take
priority over implementation speed.

Never modify code merely because an optimization appears plausible.

## 2. Investigation Before Implementation

Before modifying any code:

- Read the relevant architecture contracts.
- Trace the complete call graph.
- Identify data ownership and execution context.
- Inspect the actual generated machine code when relevant.
- Establish a reproducible baseline.
- Identify affected modules and downstream dependencies.

Do not modify source files during investigation.

## 3. Evidence Requirements

Every technical finding must be classified as:

- **FACT**: Directly supported by source, binary or hardware documentation.
- **DERIVED**: Mathematically derived from verified facts.
- **HYPOTHESIS**: Requires further measurement or experimentation.
- **DECISION**: An explicitly selected engineering solution.
- **HIL_REQUIRED**: Requires hardware validation.

Every performance claim must provide:

- Exact compiler and target configuration.
- Relevant ELF and symbol.
- Assembly evidence.
- Measurement methodology.
- Actual measured CPU cycles.

Never invent execution-cycle costs from instruction counts alone.

### 3.1 Repository binding for evidence labels

Use the labels above in the brief; in status reports use the repository's existing
vocabulary so there is only one taxonomy:

| This protocol | Repository label |
|---|---|
| FACT | `FACT` |
| DERIVED | `INFERENCE` |
| HYPOTHESIS | `UNVERIFIED` / `OPEN` |
| DECISION | ADR entry, or `NEEDS_DECISION` before it is decided |
| HIL_REQUIRED | `HIL_REQUIRED` / `PENDING_HIL` |

Additional binding:

- A cycle count is `FACT` only when produced by the DWT instrumentation
  (`isr_cycles`) or an equivalent measurement, with the ELF hash and symbol named.
- If only an instruction count exists, the result is `DERIVED` or `HYPOTHESIS`,
  never `FACT`. State the arithmetic and the measurement that would settle it.
- The current release artifact and symbol must be named; an ELF older than the
  edited source invalidates the claim (`cargo xtask arch` is expected to enforce
  freshness once audit item G9 lands).

## 4. Design Before Implementation

Before changing code, explain:

- Root cause.
- Existing design intent.
- Proposed design.
- Alternative solutions.
- Correctness implications.
- Timing and resource implications.
- Validation strategy.

Prefer the smallest change that solves the actual problem.

## 5. Implementation Constraints

- One independent engineering objective per change.
- Preserve existing architecture contracts.
- No unrelated refactoring.
- No unapproved hardware-trigger changes.
- No weakening of safety or concurrency guarantees.
- Do not introduce new abstractions without a concrete reason.

## 6. Verification

After implementation:

- Run all relevant tests.
- Run architecture and hygiene gates.
- Build the final Release ELF.
- Compare machine code against baseline.
- Verify stack and memory usage.
- Verify timing regressions.
- Identify all remaining HIL requirements.

A passing unit test is not proof of real-time correctness.

### 6.1 Repository commands

| Check | Command | Notes |
|---|---|---|
| Host tests + checker self-tests | `cargo xtask test` | Not a substitute for HIL. |
| Compile / lint / rustdoc | `cargo xtask check`, `clippy`, `doc` | All four workspaces, `--locked`, `-D warnings`. |
| Architecture invariants | `cargo xtask arch` | I1/I2/I3/I4/I7; coverage gaps are listed in the audit. |
| Documentation/registry hygiene | `cargo xtask hygiene` | H2/H4/H5/H6/H7. |
| Release ELF + sections | `cargo xtask rel`, `cargo xtask size` | Record the ELF sha256 and size deltas. |
| Machine-code audit | `llvm-objdump`/`llvm-nm` on the release ELF | `cargo xtask asm` is planned, not yet available. |
| Tier B evidence | `cargo xtask tier <base>` + `cargo xtask hil` | HIL is human-signed; see audit G1 for the planned binding. |

Stack high-water mark is not currently instrumented by any gate. If stack usage
matters, measure it and label it `UNVERIFIED` until a real measurement exists; do
not infer it from `.bss` size.

## 7. Completion Criteria

Never report completion based solely on successful compilation.

Report:

- What changed.
- Why it changed.
- What evidence supports the decision.
- What was actually verified.
- What remains unverified.
- Any known trade-offs or regressions.

## 8. Planned machine enforcement

The protocol is deliberately manual first. The audit in
`docs/architecture/governance-audit-2026-12-01.md` defines the minimal automation:

- `cargo xtask status` — HEAD, dirty files, active threads, tier classification.
- `cargo xtask verify` — the gate set, with a stamped result artifact.
- `cargo xtask tier` evidence binding — a HIL record tied to commit, ELF hash and
  log, not a free-text line.

Until those land, the Understanding Gate is a review obligation. Never present it
as mechanically enforced.

## Appendix A: Task Brief Template

Copy this into the task response (and into the freeze commit body for Tier B):

```text
## Task Brief
Objective:
Non-goals:
Tier: A | B

### Contracts
- AGENTS:
- ADR:
- Module contracts:

### Call graph (file:line, execution context)
entry ->
  -> leaf

### Ownership / synchronization
state | writer | readers | primitive

### Baseline (command -> output/hash)
- 

### Hypotheses (and falsification)
- H1: ... ; falsified by: ...

### Affected modules (registry IDs)
- 

### Validation plan
- positive:
- negative (must fail):
- gates:
- ELF/asm comparison:
- HIL points:

### Rollback
- 
```
