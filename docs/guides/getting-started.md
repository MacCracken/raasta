# Working on raasta

This guide covers building the tree, where things are, and adding a module. To use the library, read [Using raasta](usage.md) and the [migration guide](migration-2.0.md).

## Build

```sh
cyrius deps                              # vendors the pinned stdlib and hisab into lib/
cyrius build src/main.cyr build/raasta   # compile
python3 -I -B scripts/oracle/gen.py --write .   # write the corpus that the suites replay
cyrius test                              # run tests/*.tcyr
```

With `-D RAASTA_LOGGING`, a build has 1.1.0's spans, two lines for each on stderr. A program that calls `raasta_log_init` first shows them only when `RAASTA_LOG` asks for `info` or more. One that does not shows them always, but for the two that are at `trace`.

The corpus is generated and never committed, so a fresh checkout has none, and `tests/parity.tcyr` fails until it is written.

The [examples](../examples/) run as they are from the root of this repository:

```sh
cyrius build docs/examples/basic.cyr build/basic && ./build/basic
```

| Example | Shows |
|---|---|
| `basic` | a grid with walls, and a path over it |
| `navmesh` | a mesh baked from an outline, a path over it, and its bytes |
| `rvo_crowd` | eight agents who all want to go to the same place |
| `steering` | seek, arrive, an obstacle, and several made one |

Each prints its `.expected` file, which comes from the reference model, and the gates compare the two on three targets.

## Layout

- `src/main.cyr` — the scaffold binary; it links no library module.
- `src/<module>.cyr` — library modules, listed in dependency order in `cyrius.cyml` `[lib]`. No `src/` file includes another.
- `dist/` — the bundles that a program includes: `raasta.cyr`, or in its place `raasta-parallel.cyr`, which is the same with batches on
  several threads; and beside either `raasta-physics.cyr`, the bridge to impetus.
- `tests/` — suites (`.tcyr`), benchmarks (`.bcyr`) and fuzz harnesses (`.fcyr`).
- `scripts/oracle/spec_facts.txt` — what the Rust crate 1.1.0 has, recorded from its text (at the tag `1.1.0`): it said what to port. It is not the
  oracle: correct values come from the two gates ([ADR 006](../adr/006-two-gates-truth-and-bits.md)).

## Adding a module

1. Write its truth from the definition, and its Python model of the port's algorithm, before any Cyrius.
2. Run the truth gate on the model. A conflict changes the model and gets a row in
   [ADR 005](../adr/005-port-api-divergences.md).
3. Write `src/<module>.cyr` from the model and append it to `[lib]`, and to `[lib.parallel]` before `src/parallel.cyr`. A type with
   a JSON document gets a row in `tests/documents.cyr`, whose suite and fuzzer then damage it. Hygiene asks for both.
4. Port its Rust tests and benches, and add its golden rows, format round trips and range edges.
5. Run the cleanliness check in [CONTRIBUTING.md](../../CONTRIBUTING.md), then update `state.md` and the CHANGELOG.
