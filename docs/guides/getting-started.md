# Getting started with raasta

Raasta is mid-port from Rust to Cyrius. What has landed so far is the foundation the navigation modules stand on, and the 2D
grid with A\* and its variants. This guide covers building the tree, finding a first path, and adding a module. The Rust crate's guides are in [`rust-old/docs/guides/`](../../rust-old/docs/guides/).

## Build

```sh
cyrius deps                              # vendors the pinned stdlib and hisab into lib/
cyrius build src/main.cyr build/raasta   # compile
python3 -I -B scripts/oracle/gen.py --write .   # write the corpus that the suites replay
cyrius test                              # run tests/*.tcyr
```

With `-D RAASTA_LOGGING`, a build has 1.1.0's spans, and `RAASTA_LOG=info` shows them once the program calls `raasta_log_init`, which starts at `warn`.

The corpus is generated and never committed, so a fresh checkout has none, and `tests/parity.tcyr` fails until it is written.

## A first path

```cyrius
include "dist/raasta.cyr"

fn main(): i64 {
    alloc_init();
    var grid: RaastaNavGrid;
    var path: RaastaBuf;
    raasta_nav_grid_init(&grid, 0);                    # 0: memory from the freelist
    raasta_buf_init(&path, 0);
    var e = raasta_nav_grid_try_new(&grid, 8, 8, 1.0, 0);
    raasta_nav_grid_block_rect(&grid, 4, 0, 4, 6);     # a wall with a gap at its end
    var start = RaastaGridPos { 0, 0 };
    var goal = RaastaGridPos { 7, 0 };
    if (e == RAASTA_ERR_NONE) { e = raasta_nav_grid_find_path(&grid, &start, &goal, &path, 0); }
    print_num(path.len);                               # its cells, both ends counted; 0 when there is no path
    println("");
    raasta_buf_drop(&path);
    raasta_nav_grid_drop(&grid);
    return e;
}

var r = main();
sys_exit_group(r);
```

`path` holds `RaastaGridPos` records. A function that allocates returns a `RAASTA_ERR_*` code, and "no path" is no error.

## Layout

- `src/main.cyr` — the scaffold binary; it links no library module.
- `src/<module>.cyr` — library modules, listed in dependency order in `cyrius.cyml` `[lib]`. No `src/` file includes another.
- `dist/` — the bundles that a program includes, one of the two: `raasta.cyr`, or `raasta-parallel.cyr`, which is the same with batches on
  several threads.
- `tests/` — suites (`.tcyr`), benchmarks (`.bcyr`) and fuzz harnesses (`.fcyr`).
- `rust-old/` — the frozen Rust 1.1.0 crate: the functional spec, read as text. It says what to port. It is not the oracle:
  correct values come from the two gates ([ADR 006](../adr/006-two-gates-truth-and-bits.md)).

## Adding a module

1. Write its truth from the definition, and its Python model of the port's algorithm, before any Cyrius.
2. Run the truth gate on the model. A conflict changes the model and gets a row in
   [ADR 005](../adr/005-port-api-divergences.md).
3. Write `src/<module>.cyr` from the model and append it to `[lib]`, and to `[lib.parallel]` before `src/parallel.cyr`.
4. Port its Rust tests and benches, and add its golden rows, format round trips and range edges.
5. Run the cleanliness check in [CONTRIBUTING.md](../../CONTRIBUTING.md), then update `state.md` and the CHANGELOG.
