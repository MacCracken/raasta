# raasta — Current State

> Refreshed every milestone part. `CLAUDE.md` is preferences, process and procedures (durable); this file is **state**
> (volatile).

## Version

**1.1.0** in `VERSION`, which stays there until the port's release milestone (M9) sets 2.0.0. The Rust crate 1.1.0 (tag
`1.1.0`, commit 8c66325, crates.io 2026-12-15) is the last Rust release and the port's functional spec.

## Port progress

The plan of record is [`raasta-port-plan.md`](raasta-port-plan.md); its decisions D1–D21 are in
[ADR 004](../adr/004-cyrius-port-rust-spec-accuracy-reference.md).

| Part | Status |
|---|---|
| M0 part 1: steps 0–3 (freeze, scaffold, documents, ADRs 004–009, manifest) | done 2026-12-22 |
| M0 part 2: the oracle core (`golden`, `rustsrc`, `spec_facts`, `gen`, `literals`); P1, P2, P3 | done 2026-12-22 |
| M0 part 3: the reference solvers of plan §3.1, each checked against a second method | done 2026-12-22, awaiting the maintainer's commit |
| M0 part 4: the model and the conflict sweep P4, which fixes the bound; P5, P6 | next |
| M0 part 5: `gates.sh`, surface parity, the test and upstream ledgers, planted faults; CI runs the gates | — |
| M1–M9 | — |

The split of M0 into parts follows falak's; the plan fixes only its steps. **P4 reports to the maintainer before any module is
written** (plan §5).

### M0 part 1, 2026-12-22

- **Step 0, the freeze**
  - 1.1.0 is tagged and published, and `main` differed from the tag only by documents. GitHub's tag tarball was compared with
    the local tag: they are equal.
  - The zugot recipe (`marketplace/raasta.cyml`) moved from 1.0.0 to 1.1.0, with the tag tarball's sha256
    `c306b73e4c20656230ee2b6701ffd5b05eb677b683e8666d391c603bdb274ec7`, and a line in zugot's CHANGELOG. zugot's validator
    passes on all 571 recipes.
  - The 2026-12-15T08:30:51Z record (55 benches, 5 of them not usable) is the Rust column of
    [`benchmarks-rust-v-cyrius.md`](../benchmarks-rust-v-cyrius.md).
- **Step 1, the scaffold**
  - `cargo clean` removed 4.8 GB of build output, then `cyrius port .` ran at 6.7.24. The three Rust scripts and
    `tarpaulin-report.json` were moved by hand.
  - **1.1.0's README and its two guides are frozen in `rust-old/` too.** The audits judge 1.1.0 by what they promise
    ("optimal", "any-angle").
  - Every file of `rust-old/` equals the tag's (58), but for two that are not in it: `LINES_OF_SOURCE.txt`, which the scaffold
    writes, and `benchmarks.md`, which 1.1.0's bench script wrote on this host and git ignores. No file of the tag is lost.
- **Step 2, the documents**
  - ADRs 004–009 are new; 002 and 003 carry an amendment for 2.0.0.
  - Writing ADR 008 corrected one thing the plan says loosely: of 1.1.0's 11 heap entries, HPA\*'s breaks ties by node id and
    D\* Lite's has a second key. The other nine compare by one value alone.
- **Step 3, the manifest**
  - `[deps.hisab]` is at tag 3.6.0, locked to commit `4b40cac`. `[deps] stdlib` holds only what the scaffold and hisab's
    bundle need.
  - `[lib]` is added with the first module (M1), and `[lib.parallel]` with `parallel` (M8).
- **Checks**, at 6.7.24: `deps --locked`, `build` on three targets, each program run, `test` and `test --bounds` on x86_64
  ELF, `test` on aarch64 (qemu) and PE (wine), `bench`, `fuzz --poison`, `fmt --check`, `lint`, `doc --check`, `vet` and
  `audit` pass with no warning. Three planted faults were caught: a wrong sign, a wrong distance, and an edited file in `lib/`.

### M0 part 2, 2026-12-22

- **The readers of the spec** (`rustsrc.py`, from falak 2.0.1) understand all 36 files: 477 facts are recorded. Their counts agree with the
  plan's where it has them (316 public functions, 68 structs, 9 enums, 68 serialized public types, 144 spans, 742 tests, 55 benches) and with plain
  searches of the text. One number of the plan was wrong: there are 351 float literals, not 340.
- **The corpus**: 4,016 rows in two modules, `math` and `text`. Generated, not committed; `digests.txt` is.
- **P1, P2 and P3 pass on three targets.** Results, costs, decisions and planted faults are in [`port-parity.md`](port-parity.md).
- **What changed for the modules**: casts to typed pointers are `#inline`; a callback's result binds to the callback's own type; an f32 in JSON is read from
  its text; a bitset word is read as unsigned; `null` in a grid's costs is infinity (ADR 005 row 24).

### M0 part 3, 2026-12-22

- **The solvers** (`scripts/oracle/truth/`): nine modules cover every family of plan §3.1. **Each is held to a second method**
  (`truth_check.py`): 20 checks, 77,654 cases, 0 failed; 59 of 59 planted faults caught.
- **34 answers the audits published come out again**, among them ORCA's S1, S2, S4 and S16 and string pulling's M3.
- **Seven readings** of what the documentation leaves open are listed in [`port-parity.md`](port-parity.md) for P4.
- No Cyrius source changed.

## Open questions

- **E9**, needed by M7: does `separation` push harder when a neighbour is closer? Proposed: as it is, with the sentence
  corrected (plan §3.4).

## Filed upstream

- **hisab**: L3, a small bundle for the f32 vectors and `orient2d_sign`; L4, component-wise `abs` (plan §10). Uncommitted in
  that repo. Neither blocks the port.

## Toolchain

- **Cyrius pin**: 6.7.24 (`cyrius.cyml` `[package].cyrius`)
- **Reference tooling**: Python 3.14 and MPFR 4.2.2 through ctypes; gcc from part 4 if the model needs it. No Rust.

## Source

- **Rust spec**: 25,768 lines at `rust-old/`, of which 9,719 are library code. Frozen.
- **Cyrius port**: the scaffold only (`src/main.cyr` and the test, bench and fuzz stubs).

## Tests

The scaffold's suite has 13 assertions. The Rust test ledger stands at 0 of 744 (732 unit, 10 integration, 2 doc); 14 of the
unit tests are the bridge's, which is held (D19).

## Dependencies

- **hisab** 3.6.0, the whole bundle
- stdlib: string, fmt, alloc, vec, str, syscalls, fnptr, result, math, ganita; for tests, assert and bench

A program that links hisab and calls none of it is 25,088 bytes on x86_64, 2,228,728 on aarch64 and 2,266,112 on PE: cyrius drops dead
code only from an x86_64 ELF file so far.

## Consumers

kiran and joshua (named as consumers, no local repository) and impetus 2.0.0 (does not name raasta yet). Consumer and bridge
work waits until the port, its audit and the repairs are done (plan §12).

## Next

M0 part 4: the port's own algorithms as a Python model, and P4, the conflict sweep: the truth gate over every function and its
edges. It fixes the bound for closed forms and reports to the maintainer before any module is written. Then P5 and P6.
