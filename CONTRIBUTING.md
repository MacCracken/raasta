# Contributing to Raasta

Raasta was ported from Rust to Cyrius in 2.0.0 ([port plan](docs/development/raasta-port-plan.md)). The Rust crate 1.1.0 is the
functional spec, by the facts recorded of it in `scripts/oracle/spec_facts.txt`. Its text is at the tag `1.1.0`; it is never compiled or run.

## Getting Started

```bash
git clone https://github.com/MacCracken/raasta.git
cd raasta
cyrius deps                             # vendors the pinned stdlib and hisab into lib/
cyrius build src/main.cyr build/raasta
python3 -I -B scripts/oracle/gen.py --write .   # the corpus that the suites replay; it is never committed
cyrius test
```

You need the Cyrius toolchain at the version pinned in `cyrius.cyml`. The reference tooling also needs Python 3 (standard
library only), MPFR (`libmpfr.so.6`) and gcc; the three-target runs need `qemu-aarch64` and `wine`. No Rust.

## Development Process

### P(-1): Scaffold Hardening

Run before any new features to establish a solid baseline.

0. Read the roadmap, the port plan, CHANGELOG, and open issues — know what was intended before auditing what was built
1. Test + benchmark sweep of existing code
2. Cleanliness check (see below)
3. Get baseline benchmarks
4. Internal deep review — gaps, optimizations, security, logging/errors, docs
5. External research — domain completeness, missing capabilities, best practices, world-class accuracy
6. Cleanliness check — must be clean after review
7. Additional tests/benchmarks from findings
8. Post-review benchmarks — prove the wins
9. Repeat if heavy

### Work Loop

1. Work phase — during the port, one part at a time in the plan's milestone order (§7)
2. Cleanliness check
3. Test + benchmark additions: truth rows, golden rows, step sequences, invariants, JSON and binary round trips, the Rust
   tests ported, bench twins
4. Run benchmarks, recorded against the Rust record (`docs/benchmarks-rust-v-cyrius.md`)
5. Internal review — performance, memory, security, throughput, correctness, and the surface against 1.1.0's
6. Cleanliness check — must be clean after review
7. Deeper tests/benchmarks from review observations
8. Run benchmarks again — prove the wins
9. If the review was heavy, return to step 5
10. Documentation — update CHANGELOG, `state.md`, roadmap, docs
11. Version check — `VERSION`, `cyrius.cyml` (`${file:VERSION}`) and the zugot recipe all in sync
12. Return to step 1

### Cleanliness Check

Every cycle requires a clean pass through all of these:

```bash
cyrius fmt --check <files>
cyrius lint <files>                     # exits 0 with warnings: read its output
cyrius vet src/main.cyr
cyrius doc --check <files>              # every public fn documented
cyrius build src/main.cyr build/raasta
cyrius test                             # must be warning-free, not just passing
cyrius test --bounds
cyrius bench
cyrius fuzz --poison
cyrius deps --locked
cyrius audit                            # never pipe it: you would read the last command's exit status
```

**`gates.sh` runs all of these, and the reference tooling's checks** ([scripts/oracle](scripts/oracle/README.md)). It needs Python 3.14, MPFR, qemu and
wine, and CI runs the same script:

```bash
bash scripts/gates.sh                   # everything; only this ends with "every gate passed"
bash scripts/gates.sh --only suites     # some groups, by comma: reference truth sweeps build suites probes hygiene last
bash scripts/gates.sh --without truth,sweeps    # all but the solvers and sweeps, which take most of the time
bash scripts/gates.sh --only build,suites,probes --on aarch64    # one platform alone: elf, aarch64 or pe
python3 -I -B scripts/gates_faults.py   # after a change to a gate: plants faults in copies, and each must be refused
```

One check by itself:

```bash
bash scripts/hygiene.sh
python3 -I -B scripts/surface_parity.py .              # --list says what each item of 1.1.0 becomes
python3 -I -B scripts/rust_test_ledger.py .            # writes the ledger; --check only compares
python3 -I -B scripts/upstream_ledger.py --check
python3 -I -B scripts/doc_links.py .
python3 -I -B scripts/doc_code.py .                    # the code and the manifests in the README and the guides
python3 -I -B scripts/oracle/spec_facts.py --check .
python3 -I -B scripts/oracle/gen.py --check .
python3 -I -B scripts/oracle/gen.py --digests .
python3 -I -B scripts/oracle/mpfr_ref.py --check .
python3 -I -B scripts/literals.py --check .
python3 -I -B scripts/oracle/truth_check.py --self-test
python3 -I -B scripts/oracle/sweep.py
python3 -I -B scripts/oracle/sweep.py --undo --first
python3 -I -B scripts/oracle/cr_verify.py --quick
bash scripts/probes/run.sh
```

The suites run on three targets, one at a time: x86_64 ELF, x86_64 PE (`cyrius test --win`, under wine) and aarch64
(`cyrius test --aarch64`, under qemu). Wine can lose output and still exit 0, so read the summary lines.

### Task Sizing

- **Low/Medium effort** — batch freely, multiple items per work loop cycle.
- **Large effort** — small bites only. Break into sub-tasks, verify each before moving on. Never batch large items together.
- **If unsure** — treat it as large. Smaller bites are always safer than overcommitting.

### Refactoring

- Refactor when the code tells you to — duplication, unclear boundaries, performance bottlenecks.
- Never refactor speculatively. Wait for the third instance before extracting an abstraction.
- Refactoring is part of the work loop, not a separate phase.
- Every refactor must pass the same cleanliness + benchmark gates as new code.

## Key Principles

- **Accuracy is the reference** (ADRs 004 and 006). Rust says what to port; the truth decides the value.
- **Never skip benchmarks.** Numbers don't lie. A claim of a speedup carries its numbers.
- **Tests + benchmarks are the way.** Minimum 80%+ coverage target.
- **Own the stack.** Vectors are hisab's (ADRs 002 and 007).
- **No magic.** Every operation is measurable, auditable, traceable.
- **Every order is specified** (ADR 008). The same input gives the same path on every target, every time.
- **No abort path in library code.** Every fallible operation returns a code.
- **Enums are append-only**, and pure functions are `#must_use`.
- **Arrays over hash maps.** Grid cells are indexed, not hashed.
- **Keep the dependency list lean.** A stdlib leaf joins with its first caller.

## DO NOTs

- Do not add unnecessary dependencies.
- Do not edit `lib/` or `scripts/oracle/spec_facts.txt`.
- Do not add Rust to the tooling.
- Do not skip benchmarks before claiming performance improvements.

## Code Style

- `cyrius fmt` decides the format.
- Every public function has a doc comment.
- Use clear, imperative-mood commit messages:
  ```
  add jump point search
  fix corner cutting in lazy theta*
  ```

## Testing

- All public API changes must include tests, in `.tcyr` suites named by topic, never by sequence.
- A test that ports Rust tests names them in its comment: `# rust src/grid.rs: find_path_straight, …`.
- Bug fixes require a regression test, shown to fail before the fix.
- Tests must validate against the reference or a value worked out by hand, not against what the code printed.

## Pull Request Process

1. **Fork and branch** — create a feature branch from `main`.
2. **Keep commits focused** — one logical change per commit.
3. **Write tests** — new features require tests; bug fixes require a regression test.
4. **Run the cleanliness check locally** before pushing.
5. **Open a PR** against `main` with a clear description of the change.
6. **Address review feedback** — maintainers may request changes before merging.

## License

By contributing, you agree that your contributions will be licensed under GPL-3.0-only.
