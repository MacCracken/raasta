# Raasta — Claude Code Instructions

> **Core rule**: this file is **preferences, process, and procedures** — durable rules that change rarely. Volatile state
> (current version, port progress, test counts, consumers) lives in
> [`docs/development/state.md`](docs/development/state.md). Do not inline state here.

## Project Identity

**Raasta** (Urdu/Hindi: راستہ — path/way/route) — Navigation and pathfinding engine for the AGNOS ecosystem

- **Type**: Flat library (Cyrius), being ported from the Rust crate 1.1.0 as 2.0.0
- **License**: GPL-3.0-only
- **Language**: Cyrius. The toolchain is pinned in `cyrius.cyml` `[package].cyrius`
- **Version**: `VERSION` at the project root is the source of truth. Don't inline the number here
- **Functional spec**: raasta 1.1.0 (tag `1.1.0`), frozen at `rust-old/`. It says *what* to port: functions, types,
  constants, defaults, guards, messages and tests. It is read as text: never compiled or run, never edited, never
  re-released. The maintainer deletes it after 2.0
- **Reference**: accuracy, by two gates (ADR 006). The truth is an independent solver in exact arithmetic; the bits are the
  model's. A golden value is never what any implementation printed
- **Precision**: f32 data, f64 evaluation, one rounding where a value is stored or returned (ADR 007)
- **Plan of record**: [`docs/development/raasta-port-plan.md`](docs/development/raasta-port-plan.md), with the ADRs in
  [`docs/adr/`](docs/adr/)

## Consumers

kiran (game engine: NPC navigation, crowd movement), joshua (simulation: agent pathfinding), impetus (physics:
collision-aware steering), soorat (visualization structs). The current list and pins are in `state.md`. **Bridge and consumer
work waits** until the port, its audit and the repairs are done (D19, port plan §12).

**Depends on**: the Cyrius stdlib, and hisab for its f32 vector records and its exact orientation sign (D9).

## Development Reference

See [CONTRIBUTING.md](CONTRIBUTING.md) for the development process, the cleanliness check and coding standards, and
[`docs/architecture/`](docs/architecture/) for technical details.

## Porting rules

- **Everything ports, except the bridges, which wait** (D19). Every other Rust module, feature, test, benchmark and example
  gets a Cyrius counterpart or an ADR 005 row. Nothing from the roadmap's *Future* list folds into 2.0.0 (D17)
- **Accuracy wins a conflict** (D4). Where 1.1.0 misses what its documentation promises, has a wrong sign, drifts, or depends
  on where the map lies, the port does it right, and an ADR 005 row records both. A method 1.1.0 documents as approximate
  ports as it is, and is measured
- **The truth and the model come first.** Both are written in Python *before* the Cyrius twin. The truth answers the
  documented question by another method, never by Rust's formula
- **Transcribe searches and stateful code exactly**: same operation order, caps and termination tests. An algebraically
  equal rewrite is not a transcription; a change of method needs the truth gate's evidence
- **Every order is total and written down** (ADR 008): heap ties, hash-map walks, NaN keys
- **Never widen a parity class, and never raise the truth bound**, to make a row pass
- **Constants and tables are generated**, never typed by hand
- **One part at a time**, in the plan's milestone order (§7). Each verified part ends with a summary and a request to commit
  before the next part starts
- **Three targets at every part**: x86_64 ELF, x86_64 PE (wine) and aarch64 (qemu), with the same bits on each

## Cyrius rules

- **Enums are append-only** `RAASTA_*` integers, never renumbered, matched with an `_ =>` arm
- **`#must_use`** on all pure functions
- **No abort path in library code**: no `+?` / `-?` / `*?`, `assert_fatal`, `panic`, `unwrap` or `vec_push` in `src/`
- **Fallible functions** return a `RAASTA_ERR_*` code (`RAASTA_ERR_NONE` is 0), write results through out-pointers, and take
  `err: *RaastaError`, which may be 0, for the message. Whatever allocates is fallible (D11)
- **A negative count or index is refused**, everywhere
- **Names** (D5): `raasta_*` functions, `Raasta*` structs, `_raasta_*` private helpers, `RAASTA_*` constants
- **A cast from an address to a typed pointer is `#inline`**, and so is a heap's comparison: as a call it costs up to half of a
  hot loop (P1)
- No `src/` file includes another; the order is `[lib] modules` in `cyrius.cyml`
- A stdlib leaf joins the manifest with its first caller

### Float hygiene

- **Widen before arithmetic**: bind an f32 field to a `: f64` local first. `dx - b.x`, with an f64 and an f32, only warns, and
  computes on the raw bits
- The **left** operand types the operator: write `2.0 * x`, never `2 * x`
- Bind every call result to a typed local before using it in an operator or comparison. **A callback's result binds to the
  callback's own type**: an f32 from `callptr` bound to an f64 is raw bits, with no warning
- **Round once**: a value becomes f32 where it is stored or returned, and nowhere before. A running cost stays in f64
- **hisab** (D9): `HVec2f` and `HVec3f` for every stored or passed vector; `orient2d_sign` wherever a sign decides structure;
  any other hisab function only where that one call is the whole of what is stored or returned
- Wherever Rust writes `-x`, write unary minus on a typed float, never `0.0 - x`: the two differ in a zero's sign
- Never test a float for truth (`if (x)`): it tests bits, so −0.0 is true
- `f32::EPSILON` is 1.19e-7 wherever it is kept, never f64's
- No exponent form in literals; write them positionally
- Every float type diagnostic is a warning, not an error, and each one is a bug

## DO NOT

- **Do not commit or push** — the user handles all git operations (commit, push, tag); this includes `git add`, `git mv` and
  anything that stages
- **NEVER use `gh` CLI** — use `curl` to GitHub API only
- **Do not touch `rust-old/`** — it is frozen, read as text, and the maintainer's to delete
- **Do not add Rust to the tooling** — no cargo step, crate or binary in `scripts/` or the gates
- **Do not commit `tests/golden/`** (generated; its digests are committed) or `build/`
- Do not modify `lib/` (vendored by `cyrius deps`)
- Do not add unnecessary dependencies — keep it lean
- Do not skip benchmarks before claiming performance improvements
- **Do not update VERSION without explicit user permission**

## Documentation Structure

```
Root files (required):
  README.md          — status, features, consumers, license
  CHANGELOG.md       — per-version changes (Added/Changed/Fixed/Removed)
  CLAUDE.md          — this file (Claude Code behavior constraints)
  CONTRIBUTING.md    — development process, principles, PR workflow
  SECURITY.md        — supported versions, scope, reporting
  CODE_OF_CONDUCT.md — Contributor Covenant
  LICENSE            — GPL-3.0

docs/:
  development/raasta-port-plan.md — the port plan of record
  development/state.md            — live state: each part's status and checks
  development/roadmap.md          — completed, the port, backlog
  development/port-parity.md      — the probes' records and class F reports (from M0 part 2)
  development/rust-test-ledger.md — every Rust test, bench and example, and what ports it (generated)
  benchmarks-rust-v-cyrius.md     — the Rust record and the Cyrius twins
  architecture/overview.md        — module map, data flow, consumers
  audit/                          — audits, dated
  adr/NNN-title.md                — architectural decision records
  guides/                         — task-oriented how-tos
  examples/                       — runnable Cyrius examples (from M9)
rust-old/ — the Rust 1.1.0 crate, with its README and guides: the functional spec, read as text
```

ADRs follow [`docs/adr/template.md`](docs/adr/template.md).

## CHANGELOG Format

Follow [Keep a Changelog](https://keepachangelog.com/): `Added`, `Changed`, `Fixed`, `Removed`, `Security`, `Performance`.

- Every PR/commit that changes behavior gets a CHANGELOG entry
- Performance claims MUST include benchmark numbers
- Breaking changes get a **Breaking** section with migration guide
- Group by module when multiple changes in one release
- Link to ADR if a change was driven by an architectural decision
