# raasta — Current State

> Refreshed every milestone part. `CLAUDE.md` is preferences, process and procedures (durable); this file is **state**
> (volatile).

## Version

**2.1.1** in `VERSION`, since 2026-12-30: `raasta_buf_append`, which kiran asked for. 2.1.0, tagged and released on 2026-12-28, is the bridges ([ADR 010](../adr/010-bridges.md)). 2.0.1, tagged and released on the same day, is the CI split, and the audit of 2.0.0 with its repairs. 2.0.0, of 2026-12-27, is the port of the Rust crate 1.1.0
(tag `1.1.0`, commit 8c66325, crates.io 2026-12-15), which is the last Rust release and the port's functional spec.

## Port progress

The plan of record is [`raasta-port-plan.md`](raasta-port-plan.md); its decisions D1–D21 are in
[ADR 004](../adr/004-cyrius-port-rust-spec-accuracy-reference.md).

| Part | Status |
|---|---|
| M0 part 1: steps 0–3 (freeze, scaffold, documents, ADRs 004–009, manifest) | done 2026-12-22 |
| M0 part 2: the oracle core (`golden`, `rustsrc`, `spec_facts`, `gen`, `literals`); P1, P2, P3 | done 2026-12-22 |
| M0 part 3: the reference solvers of plan §3.1, each checked against a second method | done 2026-12-22 |
| M0 part 4a: the model of the grid modules and their conflict sweep (P4) | done 2026-12-22 |
| M0 part 4b: the same for the navmeshes, string pulling and corridors, without a radius | done 2026-12-22 |
| M0 part 4c: what an agent's radius does: erosion, and string pulling round corners (E3) | done 2026-12-23 |
| M0 part 4d: 3D, tiled and layered navmeshes | done 2026-12-24 |
| M0 part 4e: steering, ORCA and crowds | done 2026-12-24 |
| M0 part 4f: baking and carving, and the closed forms' bound | done 2026-12-24 |
| M0 part 4g: P5 and P6 | done 2026-12-24 |
| M0 part 5: `gates.sh`, surface parity, the test and upstream ledgers, planted faults; CI runs the gates | done 2026-12-24 |
| M1 part 1: `constants`, `mathx`, `owned`, `heap`, `error`; the bundle; the replay of the corpus | done 2026-12-24 |
| M1 part 2: `json`, the error's JSON, `path` | done 2026-12-24 |
| M1 part 3: `logging` and spans, and the close of M1 | done 2026-12-24 |
| M2 part 1: `grid`: cells, storage, costs, places, areas, the nearest open cell, JSON | done 2026-12-24 |
| M2 part 2: `grid_search`: A\* and its variants, components, `RectSearch`; the bench twins of all of these | done 2026-12-24 |
| M2 part 3: `grid_jps` and `query` | done 2026-12-24 |
| M2 part 4: `grid_theta`, with line of sight | done 2026-12-24 |
| M2 part 5: `grid_flow` and `influence`, and the close of M2 | done 2026-12-24 |
| M3 part 1: `dstar` | done 2026-12-25 |
| M3 part 2: `incremental` and `batch` | done 2026-12-25 |
| M3 part 3: `hpa`, and the close of M3 | done 2026-12-25 |
| M4 part 1: `triangulate`, and the sign that the mesh modules share | done 2026-12-25 |
| M4 part 2: `mesh`: its polygons, baking, queries and formats | done 2026-12-25 |
| M4 part 3: `offmesh`, and `mesh_search` with six of the mesh's seven searches | done 2026-12-25 |
| M4 part 4: `mesh_carve` and `mesh_erode`: obstacles, paths round them, and the mesh for an agent with a radius | done 2026-12-25 |
| M4 part 5: `smooth`, `smooth_round` and `corridor`: strings, for a point and for a radius, and path corridors; and the close of M4 | done 2026-12-26 |
| M5 part 1: `mesh3d`: the mesh in space, its queries, paths and formats | done 2026-12-26 |
| M5 part 2: `tiled`: the mesh in tiles, what is joined, its paths and documents | done 2026-12-26 |
| M5 part 3: `multilayer`: the mesh in layers, its connections, paths and documents; and the close of M5 | done 2026-12-26 |
| M6: `region_mesh`, `collider_nav`, `heightfield` and `voxel`: meshes from colliders and from triangles, and volumes | done 2026-12-26 |
| M7: `steer`, `steer3d`, `blend`, `follow`, `agent`, `formation`, `rvo` and `crowd`: all that moves | done 2026-12-26 |
| M8: `parallel`, `debug_draw` and `soorat`: batches on several threads, debug drawing, and the overlays | done 2026-12-26 |
| M9: the integration and doc tests, the examples, the guides and the release files | done 2026-12-27 (b5c16dc). **M9 is complete** |
| `VERSION` 2.0.0, by the maintainer's word | done 2026-12-27 (a11c20d), tagged and released on the same day |
| 2.0.1: the audit of 2.0.0 and its repairs | done 2026-12-28 (10ad995, bea8f30), tagged and released on the same day |
| 2.1.0 part 1: `bridge`, 1.1.0's six conversions for impetus, jantu and pavan | done 2026-12-28 (5bcb757) |
| 2.1.0 part 2: `rust-old/` deleted; `dist/raasta-physics.cyr`: the outlines of impetus's colliders | done 2026-12-28 (ad9130b) |
| 2.1.0 part 3: `physics_walk`: agents, groups and crowds that walk as impetus's bodies | done 2026-12-28 (2094318) |
| 2.1.0, the close: the example `walker.cyr`, the bundle's benches, and the twins that waited for a quiet host | done 2026-12-28 (edf78bd) |
| `VERSION` 2.1.0, by the maintainer's word | done 2026-12-28 (04a9b90), tagged and released on the same day |
| 2.1.1: `raasta_buf_append`, the first thing that kiran's port asked for, in a patch by the maintainer's word | done 2026-12-30; the tag is the maintainer's |

The split of M0 to M4 into parts follows falak's; the plan fixes only its steps. Part 4 is taken a family at a time. **P4 reports to the maintainer before any module is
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

### M0 part 4a, 2026-12-22

- **The model** (`scripts/oracle/model/`): the port's own algorithms for the modules of M2 and M3.
- **The sweep** (`scripts/oracle/sweep.py`): 214,379 cases, 0 wrong under the port's rules. Each of the 18 repairs is needed: with one
  taken away answers go wrong, or for two of them routes get worse.
- **G1 to G18 are confirmed** (ADR 005 rows 23 and 25 to 36), and a search's bound is fixed (ADR 006). Three of the audit's repairs needed a
  correction of their own; see [`port-parity.md`](port-parity.md).
- **Five new conflicts** change a method or a meaning, and the maintainer accepted the proposals: E10 to E14.
- **A note for `gates.sh` (part 5)**: two of eight PE runs of `cr_verify.py` stopped inside wine, one with "Connection reset by peer", and were
  reported as failures. No value was wrong, and six runs with a wine prefix of their own all passed. Other work on this host shares the
  default prefix, which would explain it but is not proven. The gates should use their own.
- No Cyrius source changed.

### M0 part 4b, 2026-12-22

- **The model** of `triangulate`, `mesh`, `offmesh`, `smooth` and `corridor`, all but the radius: `model/plane.py`, `mesh.py`, `smooth.py`.
- **The sweep**, now one file for each family (`sweeps/`): 50,334 new cases, 0 wrong; 264,713 in all. Each of the 20 new repairs is needed.
- **21 of the audit's 29 findings are confirmed** (ADR 005 rows 43 to 51, and the measures of rows 17, 18 and 22), one of them by half. The rest
  belong to parts 4c and 4d.
- **Five new conflicts** change a method or a meaning, and the maintainer accepted the proposals: E15 to E19 (plan §3.4).
- **The search's bound holds on meshes only with centroids kept as an offset from a vertex** (ADR 006).
- No Cyrius source changed.

### M0 part 4c, 2026-12-23

- **The model** of `erode_navmesh`, and of `funnel_portals` and `smooth_path` with a radius: `model/erode.py`, `pull.py`.
- **The sweep** (`sweeps/radius.py`): 4,295 new cases, 0 wrong; 269,012 in all, with four added to the navmeshes'. Each of the 5 new repairs is needed: 43 with the others.
- **M1, M2, M4, M5 and the rest of M24 are confirmed** (ADR 005 rows 45 and 58 to 61), and two more conflicts are found (rows 62 and 63).
- **Four choices were put to the maintainer**: E20 to E23 (plan §3.4), taken as proposed on 2026-12-25.
- **82 of 86 planted faults are caught**; the other four change no answer that can be called wrong. New seeds found five mistakes of the model
  that no fault could show, each in one string or two among some 36,000 checks. They are repaired, and each has a fixed case.
- No Cyrius source changed.

### M0 part 4d, 2026-12-24

- **The model** of `mesh3d`, `tiled` and `multilayer`: `model/mesh3d.py`, `tiled.py`, `multilayer.py`. They share the flat mesh's search.
- **The sweep** (`sweeps/families.py`): 78,294 new cases, 0 wrong; 347,306 in all. Each of the 6 new repairs is needed: 49 with the others.
- **M10, M14, M15 and M19 are confirmed** (ADR 005 rows 68 to 71), and two more conflicts are found (rows 72 and 73). All 29 findings of the
  audit's `mesh.md` are settled now.
- **One choice** of what a mesh in space promises, and the maintainer accepted the proposal: E24 (plan §3.4).
- **146 of 151 planted faults are caught**; the other five change no answer.
- `sweep.py --undo` takes part of a rule's name, so that the rules can be tried side by side.
- No Cyrius source changed.

### M0 part 4e, 2026-12-24

- **The model** of `steer`, `steer3d`, `blend`, `follow`, `agent`, `formation`, `rvo` and `crowd`: `model/steer.py`, `agent.py`, `rvo.py`.
- **The sweep** (`sweeps/motion.py`): 76,222 new cases, 0 wrong; 423,528 in all. Each of the 9 new repairs is needed: 58 with the others.
- **S1 to S21 are settled**: confirmed (ADR 005 rows 75 to 85), but for S7, which is E9 and open, and S8, which is E7. S3's form, never
  prototyped before, works. Two more conflicts are found (rows 83 and 86), and no new choice.
- **139 of 141 planted faults are caught**; the other two take away fallbacks that never ran in 2.2 million problems.
- **The solvers** gained an agent's tick and a judge for ORCA's velocities: 103 planted faults, all caught.
- No Cyrius source changed.

### M0 part 4f, 2026-12-24

- **The model** of `region_mesh`, `collider_nav`, `heightfield` and `voxel`: `model/bake.py`, `voxel.py`. Carving was done in part 4b.
- **The sweep** (`sweeps/baking.py`): 25,157 new cases, 0 wrong; 469,508 in all. Each of the 13
  new repairs is needed: 71 with the others.
- **H1 to H12, K1 to K6, R1 and V1 to V5 are confirmed** (ADR 005 rows 87 to 101, and the measures of rows 20 and 21), and three more
  conflicts are found (rows 102 to 104).
- **Two choices** of what a step and a span are, and the maintainer accepted both proposals: E25 and E26 (plan §3.4).
- **The bound for the closed forms is fixed**: 2⁻⁴⁸ of the size of what goes in (ADR 006). At most 0.08 of it is used.
- **110 of 122 planted faults are caught**; the other 12 change no answer that can be called wrong.
- **The solvers** gained a check, `bakes`: 27 checks, 83,873 cases; 118 planted faults, all caught.
- No Cyrius source changed.

### M0 part 4g, 2026-12-24

- **P5** (`p5_orient.cyr`, `p5_model.py`): `orient2d_sign` gives the exact sign on 16,384 triples of eight kinds, alone and from eight threads, on
  three targets: 0 wrong. A loop decides most signs inline and calls it for the rest (ADR 007).
- **P6** (`p6_loops.cyr` and four files of loops, `p6_model.py`, `p6_report.py`): 61 inner loops of the 55 benches, each with the model's digest
  on three targets. The forecast is 0.2 to 7.5 times Rust's time, 2.4 at the median, over the 34 benches that are run whole; 6 more are
  counted, and 11 are measured in part.
- **`run.sh`** gates P1, P3, P5 and P6 in under half a minute; `run.sh --timing` takes P1's, P5's and P6's costs in about a minute, and says when the host was not quiet.
- **Planted faults**: 5 of 5 in P5; 8 of 12 in P6. The other four change nothing in the benches' scenes.
- With this P1 to P6 are all done. No Cyrius source in `src/` changed.

### M0 part 5, 2026-12-24

- **`scripts/gates.sh`** runs every check in seven groups: the reference, the truth gate, the build, the suites on three targets (plain and with
  `--bounds`), the probes, hygiene, and last and alone the benches, fuzzing, coverage and the audit. It verifies and never repairs, and skips by
  name what it cannot look at: until M1 brings a module, those are the bundle with its consumer, and coverage.
- **Surface parity** (`surface_parity.py`): 963 items of 1.1.0's public surface, each due when its module lands. `LANDED` in
  `scripts/oracle/milestones.py` is the one list a module's part edits.
- **The ledgers**: [`rust-test-ledger.md`](rust-test-ledger.md), generated, with 744 tests, 55 benches and 4 examples; and the upstream ledger of plan §10,
  held to the issues in `../hisab`.
- **Also new**: `hygiene.sh` (format, lint, comments, no abort path in `src/`) and `doc_links.py`. `sweep.py --undo --first` stops at each repair's first
  objection: 13 to 19 s in place of 231, with the same verdicts.
- **Planted faults** (`scripts/gates_faults.py`): 41 of 41 are refused, each by the step that is there for it, and nine sound copies pass, three of them
  with a made-up first module.
- **CI** runs the same script in two halves, one a runner. The workflow has not run yet: that takes a push.
- The gate has a wine prefix of its own, `build/wine`, as part 4a's note asked.
- **One choice** of how a type around one number is carried, and the maintainer accepted the proposal: it is that number, E27 (plan §3.4).
- **M0 is complete.** No Cyrius source in `src/` changed.

### M1 part 1, 2026-12-24

- **The first five modules**, 432 lines with their comments, and `dist/raasta.cyr`:
  - `constants`, generated: four of Rust's, each rounded once to f64. 1.1.0's own join with the modules that use them.
  - `mathx`: ganita's correctly rounded `sin`, `cos` and `hypot`, and Rust's `max`, `min` and `clamp`.
  - `owned`: a growable buffer from any Allocator, the freelist's by default. Growing, copying and dropping go back to the same one, and a refusal
    leaves the buffer as it was.
  - `heap`: the lowest cost first, then the lowest index (ADR 008). A NaN cost is refused. D\* Lite's and the batcher's entries come with M3.
  - `error`: seven codes, 1.1.0's three with Rust's text word for word. A message whose memory is refused is left empty (ADR 005 row 106).
- **The corpus** has 5,665 rows in five modules, and `tests/parity.tcyr` replays all of them at 0 ulp on three targets.
  **It must be written before `cyrius test`** (`gen.py --write .`), since it is never committed.
- `error.rs` is not in `LANDED` yet: its JSON comes with part 2. Three of its tests are ported.
- **The gates** now build the bundle and a consumer of it, and ask for coverage, all of which M0 had to skip. The suites and the last group write the
  corpus themselves.
- **Planted faults**: 50 of 52 in the modules; the other two change nothing. See [`port-parity.md`](port-parity.md).

### M1 part 2, 2026-12-24

- **Two more modules**, and a region in `owned`: memory that is given back whole, which is what bayan builds its tree in.
  - `json`: the parts that codecs are made of, by serde's rules, and `RaastaError`'s codec. It holds what has a caller now; the parts for booleans,
    f64, `Option`, strings and bitset words join with the first type that needs each.
  - `path`: requests, results and statuses. A result owns its waypoints, and its length is summed in f64.
- **The reader is modelled first** (`scripts/oracle/model/jsonread.py`), transcribed from serde_json, serde_derive and glam at the versions
  1.1.0 pins. It gives 2,167 rows of whole and damaged documents, and `path` 192 more: 8,024 in seven modules, all at 0 ulp on three targets.
- **Three differences** from 1.1.0's JSON (ADR 005 rows 107 to 109): an f32 is rounded once, where 1.1.0 reads at least one f32 of its own back as its
  neighbour; three kinds of document that 1.x never writes are refused; and the port's own error codes have no JSON.
- **`error.rs`, `path.rs` and `lib.rs` are in `LANDED`**: their whole surface and all 14 of their tests are ported. Of M1's surface the four
  items of `logging.rs` are left.
- **Planted faults**: 76 of 80 in the modules; the other four change no outcome. In the gate 43 of 43, one of them rewritten since the library
  had outgrown it. See [`port-parity.md`](port-parity.md).

### M1 part 3, 2026-12-24

- **`logging`**, compiled only with `-D RAASTA_LOGGING`: `raasta_log_init` and `raasta_log_init_with_level`, which read `RAASTA_LOG`, and what the
  modules call for 1.1.0's spans. A span is four lines at the top of its function, closed by a `defer` on every way out. The two functions have
  spans of their own, which their first call does not open: 1.1.0 has no subscriber to record it yet.
- **One level for the whole process**, where tracing's filters take one for each module, span or field (ADR 005 rows 110 and 111).
- **The golden module `logging`**: 550 rows, by the rules of tracing-subscriber 0.3.24's own source; 8,574 in all.
- **1.1.0's one event** is `heightfield`'s, so what writes it joins with that module, in M6.
- **The gates** also build a consumer with the spans, on three targets, and run it with a `RAASTA_LOG` that is read, one that is refused and `off`; and
  they run every suite with the spans compiled in: no result may change, and as many spans have to close as open.
- **Planted faults**: 45 of 47 in the module; the other two change nothing. In the gate 46 of 46. Their runner gives each worker a wine prefix of
  its own now: in a shared one, suites on PE lost their output. See [`port-parity.md`](port-parity.md).
- **One choice** of the level that `raasta_log_init` starts at, and the maintainer accepted the proposal: `warn`, E28 (plan §3.4).
- **M1 is complete**: 44 of 44 items of its surface and 14 of 14 of its tests. It has none of 1.1.0's benches.

### M2 part 1, 2026-12-24

- **`grid`**: `GridPos` and `NavGrid` without the searches. A grid owns a bit and an f32 for each cell, and keeps its least cost in step with every
  edit, as 1.1.0 does. A position's cell and a circle's cells are exact (rows 27 and 28), and the nearest open cell is the nearest of the whole map
  (row 29).
- **`json` gains** what a grid's document needs: counts up to 2⁶⁴, booleans, i32s, bitset words, and costs in which `null` is infinity (row 24).
- **Two small differences** are new (rows 112 and 113): a side of more than 2³¹ cells is refused, since such cells have no coordinate; and a circle
  round a point at infinity holds no cell.
- **The golden module `grid`**: 2,617 rows, and 82 of `as i32` in `math`; 11,273 in nine modules. The sweep of the grids has a new check of octile
  distances, and draws infinite centres and radii: 12,312 cases in the two, 0 wrong.
- **33 of `grid.rs`'s tests** are ported. The rest need the searches, so the file joins `LANDED` with M2's last part.
- **Planted faults**: 148 of 152 in the module; the other four change no result. The first round caught 132 of 154, which showed gaps in the
  suite and three pieces of code that did nothing. In the gate 46 of 46. See [`port-parity.md`](port-parity.md).

### M2 part 2, 2026-12-24

- **`grid_search`**: A\*, the partial, the weighted, the fringe and the bidirectional search, connected components, and `RectSearch`, which is
  private. **raasta finds its first paths.** All of them share one record, which `query`, the incremental search and HPA\* will use too.
- **Two small differences** are new (ADR 005 rows 114 and 115): "no path" is no error but a path without cells; and the partial search runs once,
  where 1.1.0 repeats its first search step for step. No new choice came up.
- **The golden module `grid_search`**: 2,151 rows; 13,424 in ten modules. A new sweep, `rectangles`, judges the search inside a rectangle on its own:
  23,261 cases, 0 wrong; 497,161 in all. Until now only HPA\*'s sweeps saw it.
- **The first spans outside `logging`**: six, so `logging` now comes before `grid` in the bundle, and a suite of a module with spans includes
  `src/logging.cyr`. The gate's run with the spans caught two suites that did not.
- **50 more of `grid.rs`'s tests** are ported, and **the first 11 bench twins** (`tests/grid.bcyr`). `tests/walks.cyr` holds 1.1.0's test helpers, a
  judge of steps and a solver without order or estimate, for the parts to come.
- **Speed**, timed again on a quiet host after the commit: 1.8 to 3.7 times Rust's record for a path, and level with it for connected components
  ([`benchmarks-rust-v-cyrius.md`](../benchmarks-rust-v-cyrius.md)). That is above P6's forecast for most of the paths. [`port-parity.md`](port-parity.md)
  has what was tried.
- **Planted faults**: 151 of 155 in the module; the other four change no answer. The first round caught 143, which showed six gaps in the suite, one in
  the golden rows, and a line that did nothing. In the gate 46 of 46. See [`port-parity.md`](port-parity.md).

### M2 part 3, 2026-12-24

- **`grid_jps`**: jump point search, where every cell costs 1 and steps may be diagonal; A\* elsewhere, as in 1.1.0. The model and four sweeps had it
  already, and 17 of 18 faults in the model are found by them; the other changes no answer.
- **`query`**: `GridPathQuery`, a record that a caller keeps, over the search that all of A\*'s variants share. The module is complete, so the gate now
  asks for its whole surface and all its tests.
- **One small difference** is new (ADR 005 row 116), and **one choice came up**: which searches get a form that takes the caller's record (E29: A\* alone, as in 1.1.0).
- **Golden rows**: 854 of jump points in `grid_search`, and the module `query` with 158, whose rows are several searches with one record; 14,436 in
  eleven modules.
- **17 more of `grid.rs`'s tests** are ported, all 9 of `query.rs`'s, and 4 bench twins.
- **Speed**: jump points take 1.3 to 2.6 times Rust's record, and a query 2.6 times. [`port-parity.md`](port-parity.md) says when jump points pay.
- **Planted faults**: 103 of 106 in the two modules; the other three change no answer. In the gate 46 of 46. See [`port-parity.md`](port-parity.md).

### M2 part 4, 2026-12-24

- **`grid_theta`**: line of sight, Theta\* and Lazy Theta\*, over the search that A\* uses. A leg costs its straight length on ground of cost 1 (E8),
  and elsewhere what the cells it runs through cost (E11): both were settled with the model. It brought up no choice and no new difference.
- **The model and the sweeps** had it all. 42 faults planted in the model: 32 give wrong answers, 6 make the routes worse, and the other four change
  nothing that is promised.
- **Golden rows**: 1,484 more in `grid_search`: 976 paths, sight from a cell to every other on 241 maps and 7 rows of pairs, and 260 rows of legs' costs;
  15,920 in eleven modules.
- **23 more of `grid.rs`'s tests** are ported, and 3 bench twins. The suite `grid_theta.tcyr`, a fifth fuzzer, and `tests/legs.cyr`, which defines sight
  and a leg's cost a second time, by the cells that a segment meets.
- **Speed**: in the record since M3 part 2. Other work kept the host busy (load 17 to 30, and the floor at 16 to 31 ns where a quiet host has 12), so
  the three twins waited for a quiet one. Within the same runs Theta\* takes 3.2 times what A\* does over open ground, Lazy Theta\* 1.7, and Theta\* among
  walls 2.0; in Rust's record that is 7.9, 2.1 and 3.5.
- **Planted faults**: 96 of 104 in the module; the other eight change no answer. In the gate 46 of 46. See [`port-parity.md`](port-parity.md).

### M2 part 5, 2026-12-24

- **`grid_flow`**: flow fields. The search that A\* uses runs backwards from the goal over the whole grid, and each cell gets the step to the cell
  before it. The field is a buffer that the caller keeps; memory that is refused leaves it as it was.
- **`influence`**: `InfluenceMap`, whole. A place's cell and a circle's cells come from `grid`'s own functions, so both modules agree on them, and decay
  runs in vector lanes, as P6 decided.
- **One choice was settled**: E29, A\* alone has a form that takes the caller's record. **No new difference**: ADR 005 row 37, on infinite cell sizes,
  covers an influence map's document too.
- **The truth has influence maps now**, in rationals, with a sweep of their own: 9,189 cases, 0 wrong; 506,350 in all. 33 faults planted in the model:
  32 are found, and the other changes no answer.
- **Golden rows**: 482 flow fields in `grid_search`, and the module `influence` with 896; 17,298 in twelve modules.
- **The last 7 of `grid.rs`'s tests** are ported, all 17 of `influence.rs`'s, and 4 bench twins. The suites `grid_flow.tcyr` and `influence.tcyr`, a sixth
  and a seventh fuzzer, and influence maps among the documents that `json.fcyr` damages.
- **Speed**: in the record since M3 part 2. The host was still busy, so these four twins waited beside Theta\*'s three. Within one run a flow field over 50 × 50
  cells takes 24 times what A\* takes across them; in Rust's record that is 30.
- **Planted faults**: 141 of 146 in the two modules and in what `grid` and `json` gained; the other five change no answer. In the gate 46 of 46. See
  [`port-parity.md`](port-parity.md). The gate's run with the spans caught `influence.tcyr` without the logging module, as it did two suites in part 2.
- **M2 is complete**: 89 of 89 items of its surface, 156 of 156 of its tests, and 22 of 22 of its benches.

### M3 part 1, 2026-12-25

- **`dstar`**: D\* Lite, whole: a search that is mended when cells change or the agent moves, computed whole or with the early stop. It keeps its costs in
  f64 and stops with a margin (row 31), takes a cell for settled only when its two costs are equal (row 32), and hands over to the grid's A\* where a step
  vanishes in a sum (row 42).
- **Memory is asked for before anything changes**, so a search that is refused it goes on from there when it is called again.
- **One small difference** is new (ADR 005 row 117): codes where 1.1.0 has `None`, and a grid of other sides is refused. No new choice came up.
- **The model** was tightened in four places before it was transcribed, and the sweep of the grids has a new part, `carried_off`: 508,154 cases in
  all, 0 wrong. 43 faults planted in the model: 37 are found, and the other six change no answer.
- **Golden rows**: the module `dstar` with 454, each a search through a script of changes and moves; 17,752 in thirteen modules.
- **All 19 of `dstar.rs`'s tests** are ported, and its 2 bench twins, beside one of the port's own that mends a search. The suite `dstar.tcyr`, and an eighth
  fuzzer.
- **Speed**: in the record since M3 part 2. The host was still busy, so nine twins waited for a quiet one. Within one run a closed cell is mended in a twentieth of
  the time that a new search takes.
- **Planted faults**: 150 of 161 in the module; the other eleven change no answer. In the gate 46 of 46, 44 of them in a first run and
  two once they named a module that has not landed. That run also met two time limits on a busy host, and the whole gate then passed. See
  [`port-parity.md`](port-parity.md).

### M3 part 2, 2026-12-25

- **`incremental`**: an A\* search that takes a budget of cells at each call. When it finds a path it asks whether each step of it can still be walked on
  the map as it is now, and starts again if not (E13).
- **`batch`**: requests for paths by urgency and then by arrival (rows 36 and 8), a few of them active at a time, each with an equal share of a frame's budget.
- **Memory is asked for before anything changes.** Where it is refused in the middle of a frame, the answers so far are good and every other
  request goes on at the next call. A path that was found and could not be told is looked at again, on the map as it is then.
- **Two small differences** are new (ADR 005 rows 118 and 119): codes where 1.1.0 has `None`, and a buffer of the caller's for a frame's answers. No new
  choice came up.
- **The model** was tightened in three places before it was transcribed, and the sweep of the batcher judges the order and the budget of each frame now:
  563,675 cases in all, 0 wrong. 51 faults planted in the model: 50 are found, and a golden row pins the other.
- **Golden rows**: `incremental` with 488 and `batch` with 580; 18,820 in fifteen modules.
- **All 28 of the two files' tests** are ported; neither has a bench. The suites `incremental.tcyr` and `batch.tcyr`, and a ninth fuzzer for both.
- **The nine bench twins that waited for a quiet host are timed**: 1.3 to 2.9 times Rust's record.
- **Planted faults**: 179 of 180 in the modules; the other changes no answer. The first round caught 168, which showed eleven gaps in the suites.
  In the gate 46 of 46, one of them once `gates_faults.py` counted the suites by itself. The whole gate passed. See [`port-parity.md`](port-parity.md).

### M3 part 3, 2026-12-25

- **`hpa`**: HPA\*. A grid is cut into square clusters, and a small graph is made of the places where one cluster leads into the next and of the ways
  between those inside each cluster. A path is looked for over the graph and then filled in cell by cell, so every search over cells stays inside one
  cluster, however large the grid is.
- **The four repairs** of plan §3 are in: the estimate minds cheap cells (row 33), an entrance is crossed where that costs least and ends at an infinite
  cost (row 34), each direction over weighted ground has a way of its own (row 35), and the grid's A\* is asked before the answer is "no path" (row 40).
  1.1.0 documents that a way opened after the build may be missed; the port misses none.
- **Two small differences** are new (ADR 005 rows 120 and 121): codes, with grids and clusters that do not belong to the graph refused, and no span for
  the A\* inside. No new choice came up.
- **The model** was read against 1.1.0 again before it was transcribed. Two checks and a search in it could change nothing, and are gone from it and from the port.
- **The sweeps** judge the clusters, the nodes and each edge of the graph now, beside the paths, and maps that change between clusters and graph:
  5,147 cases, 0 wrong. 45 faults planted in the model: 39 are found, golden rows pin four more, and two change no answer.
- **Golden rows**: `hpa` with 986; 19,806 in sixteen modules.
- **All 30 of `hpa.rs`'s tests** are ported, and its 2 bench twins. The suite `hpa.tcyr`, and a tenth fuzzer, which changes maps under graphs that are
  not made again.
- **Speed**: not in the record yet, for other work keeps the host busy (load 44 to 64): two twins wait for a quiet one. Within one run twenty paths over
  the graph take a thirty-seventh of what A\* takes for the same twenty, where Rust's record has a thirty-eighth.
- **Planted faults**: 245 of 252 in the module and in what `grid_search` gained; the other seven change no answer. The first round showed nineteen gaps in the suite,
  thirteen of them one: nothing asked whether a record's memory comes from its own allocator.
  In the gate 46 of 46. The whole gate passed. See [`port-parity.md`](port-parity.md).
- **M3 is complete**: 110 of 110 items of its surface, 77 of 77 of its tests, and 4 of 4 of its benches.

### M4 part 1, 2026-12-25

- **`triangulate`**: a simple outline cut into triangles by its ears, and triangles joined into convex polygons, which is what baking is made of.
- **`plane`** holds the exact sign that every module of a mesh decides by. What a float filter can decide is decided inline; zeros that need no arithmetic
  come next, and hisab's `orient2d_sign` has the rest (ADR 007).
- **Three small differences** are new (ADR 005 rows 122 to 124): codes and buffers in place of `Vec`s and a panic; an outline whose last three corners do
  not turn left is refused, as one that runs out of ears is (E19); and a joined polygon has to go round once. No new choice came up.
- **How it is done differs, and the answers do not**: a linked ring in place of a list that is shortened at every ear; the search for an ear gives up after
  one round without any, where 1.1.0 counts to the square of the corners; and a join is followed by a look at the new polygon's edges, not at all again.
- **The sweeps** have two new ones, `tangled` for outlines that may cross themselves and `heaps` for triangles that overlap, and joined polygons are held to
  what is promised of them: that no two of them could still be joined. 16,800 cases in the two, 0 wrong.
- **Golden rows**: `triangulate` with 3,346, of which 742 are signs; 23,152 in seventeen modules.
- **All 17 of `triangulate.rs`'s tests** are ported, and its bench twin. The suite `triangulate.tcyr`, and an eleventh fuzzer.
- **The literal checker had a hole**: a comment in the middle of `path.cyr` that began with `# own:` switched it off for the whole file. Only the header
  counts now. The file had no literal that it should have reported.
- **Speed**: not in the record yet, as with HPA\*'s twins: other work keeps the host busy (load 16 to 53).
- **Planted faults**: 165 of 180 in the two modules, and the other fifteen change no answer. In the model 30 of 34 are found by the sweeps; golden rows
  pin three more, and one changes nothing. In the gate 46 of 46. The whole gate passed. See [`port-parity.md`](port-parity.md).

### M4 part 2, 2026-12-25

- **`mesh`**: a mesh of convex polygons, baked from an outline or put together, in 1.1.0's bytes and JSON; which polygon holds a point, the nearest
  point, where a ray ends, a random point; costs, and an agent's factors and filter. Its searches, erosion and carving are parts 3 and 4.
- **How it is kept**: all corners in one block and all neighbours in another, and beside each polygon the rectangle around it and the area up to it. So most
  polygons are passed over by four comparisons, and a random point finds its polygon by halving.
- **Six small differences** are new (ADR 005 rows 125 to 130): how answers and refusals come out (three); `null` for a closed polygon's cost is read again; a
  polygon with a corner that is not finite holds nothing, and leaves the others alone; and random numbers are held to 0 to 1. No new choice came up.
- **The model had two of these wrong**, and was corrected first: one torn polygon took the nearest and the random point from a whole mesh. The sweep
  `odd_inputs` asks for both now.
- **Golden rows**: `mesh` with 4,047; 27,199 in eighteen modules. Each is asked of the mesh as it is read, of a copy, and of one put together a polygon at a time.
- **53 of `mesh.rs`'s tests** are ported, those that need no search, erosion or carving, and five bench twins. The suite `mesh.tcyr`, and a twelfth fuzzer.
- **Speed**: not in the record yet: other work keeps the host busy (load 8 to 31). Eight twins wait for a quiet one.
- **Planted faults**: 333 of 352 in what is new, and the other nineteen change no answer. In the model 36 of 57 are found by the sweeps; golden rows
  see sixteen more, and five change nothing. In the gate 46 of 46. The whole gate passed at the second run. See [`port-parity.md`](port-parity.md).

### M4 part 3, 2026-12-25

- **`offmesh`**: links that lead from one polygon to another without a border between them, one way or both, open or closed, and their registry, with 1.1.0's JSON.
- **`mesh_search`**: `find_path` and its `_partial`, `_with_costs`, `_filtered`, `_with_links` and `_on_layers` variants. `find_path_carved` comes with carving, in part 4.
- **One search for all six**, in the memory that the grid's searches use. An agent differs by what it may enter, what that costs it, and which links it knows. Where a
  point lies in several polygons the search starts in all of them, or ends in whichever is cheapest. A partial path is a second search from the same start, without a goal.
- **The middles are kept with the mesh**, beside each polygon's rectangle, as an offset from its first corner. A search works none out.
- **Four small differences** are new (ADR 005 rows 131 to 134): how answers and refusals come out (two); `null` for a closed link's cost is read again; and no path leads through a
  polygon without corners. No new choice came up.
- **The model was corrected first** in three things: its partial search stopped with an error at a polygon without corners; ids went on past the last `u32`; and a document's second
  factor for a polygon counted. The sweep `odd_inputs` asks for all three now. The sweeps of the meshes and of the families that inherit the search: 145,789 cases, 0 wrong.
- **Golden rows**: `offmesh` with 1,211 and `mesh_search` with 4,112; 32,522 in twenty modules.
- **The 7 tests of `offmesh.rs`** are ported and 28 of `mesh.rs`'s, all that look for a path but for those that carve or erode; and six bench twins. The suites `offmesh.tcyr` and
  `mesh_search.tcyr`, and a thirteenth fuzzer.
- **Speed**: not in the record yet: the host is still busy (load 14 to 25). Fourteen twins wait for a quiet one.
- **Planted faults**: 227 of 241 in what is new. Thirteen of the other fourteen change no answer; one, a partial search that goes on after a refused block, is not tested. In the model 32 of 53 are
  found by the sweeps; golden rows see seventeen more, and four change nothing. In the gate 46 of 46. The whole gate
  passed at the first run. See [`port-parity.md`](port-parity.md).

### M4 part 4, 2026-12-25

- **`mesh_carve`**: `RaastaObstacleCarver`, which knows the polygons that discs and rectangles block, with 1.1.0's JSON, and `find_path_carved`, the last of the mesh's seven searches. An obstacle
  blocks every polygon that it overlaps, and none that it only touches, by exact signs.
- **`mesh_erode`**: `erode_navmesh`, in a module of its own for its size. First it works out the mesh's ground: whom each polygon is joined with, the corners that belong together though they are a hair
  apart, and the walls, which are the parts of sides where no joined polygon lies. Then it takes a strip along every wall within the radius, also of walls in other rooms, and the ground
  round their ends. What is left of a polygon can be several, each convex (E20), and those that still share ground are neighbours. `smooth_path` will use the same walls (E22).
- **Five small differences** are new (ADR 005 rows 135 to 139): how answers and refusals come out; a door that only one side lists; a polygon that lists itself; polygons that are nowhere; and
  obstacles of no size. No new choice came up.
- **Two things were corrected on the way.** The port read past its list of walls, which adding a number of bytes to a typed pointer had caused: that steps whole records. And the model
  worked out again how a polygon is wound where the port knew it, which differed for polygons that cross themselves: it hands that on now.
- **Golden rows**: `mesh_carve` with 2,381 and `mesh_erode` with 2,322; 37,227 in twenty-two modules. The sweeps of the meshes and of the radius: 74,508 cases, 0 wrong.
- **14 of `mesh.rs`'s tests** are ported, all that were left but one that needs string pulling (`erode_keeps_portal_edges_connected`, part 5); and two bench twins. The suites `mesh_carve.tcyr` and
  `mesh_erode.tcyr`, and two more fuzzers. With this `mesh.rs` is whole, and in the list of modules that have landed.
- **Speed**: not in the record yet: the host is still busy (load 18 to 35). Sixteen twins wait for a quiet one. Erosion is the one to watch: about 185 µs for the bench's twenty polygons on the busy host, where 1.1.0
  took 3.6 µs for an answer that leaves no clearance (ADR 005 row 45).
- **Planted faults**: 297 of 343 in what is new; the other 46 change no answer that any row shows. In the model 60 of 96 are found by the
  sweeps; golden rows see twenty-nine more, and seven change nothing. In the gate 46 of 46. The whole gate passed at the first run. See [`port-parity.md`](port-parity.md).

### M4 part 5, and the close of M4, 2026-12-26

- **`smooth`**: `funnel_smooth`, `extract_portals`, and the shortest string through portals for an agent that is a point, by exact signs. **`smooth_round`**: the string for a radius, `funnel_portals`, in a
  module of its own. It bends round corners in arcs, runs through the middle where there is less room, and tells the distance that it keeps (E3, E21 to E23).
- **`corridor`**: `RaastaPathCorridor`, with 1.1.0's JSON: where an agent is on its path, what lies behind it, a new way for the whole or a part of it, a new goal, and `smooth_path`, which asks `mesh_erode` for
  the walls of the mesh.
- **Four differences** are new (ADR 005 rows 140 to 143): how answers and refusals come out; and three in corridors and portals: `replan_local` drops what no longer leads to the new way; it plans the whole way anew when the
  new part does not meet the rest, as on two floors; and nothing goes through what is nowhere. No new choice came up.
- **The two fuzzers found two faults of method**, in the port and its model alike: strings through bare portals with a wall on either side told more clearance than they kept, on 30 of 24,000 random
  sleeves, and one all but touched a wall; and polygons stayed behind an agent that did not lead to its way. Both are put right in the model first, and the truth and two new sweeps, `straits` and `pushed_back`, ask for them. See [`port-parity.md`](port-parity.md).
- **Golden rows**: `smooth` with 5,203 and `corridor` with 3,843; 46,273 in twenty-four modules. All sweeps: 589,800 cases, 0 wrong; without any one of the 75 repairs the truth objects.
- **All 20 tests of `smooth.rs`, all 20 of `corridor.rs`**, and the last of `mesh.rs`, are ported, and one bench twin. The suites `smooth.tcyr` and `corridor.tcyr`, and two more fuzzers.
- **Speed**: not in the record yet: the host is busy with other work (load 25 to 50). Seventeen twins wait for a quiet one. On the busy host `funnel_smooth` takes 0.4 to 0.6 µs for the bench's twenty waypoints, where 1.1.0 took 0.07. A
  string through 21 portals takes about 2 µs for a point and 34 µs with a radius, and one through a corridor of 20 polygons 0.3 to 0.4 ms, because it works out the walls of the whole mesh each time.
- **Planted faults**: every simple change of every line of the three modules this time, 1,582 of them: 1,435 are caught, and the other 147 change no answer that any row shows. Of 393 in the model the sweeps find 281, golden rows 50 more, and 62 change nothing. In the gate 46 of 46. See [`port-parity.md`](port-parity.md).
- **M4 is complete**: `triangulate.rs`, `offmesh.rs`, `mesh.rs`, `smooth.rs` and `corridor.rs` are ported whole, all 209 items of their surface.

### M5 part 1, 2026-12-26

- **`mesh3d`**: convex polygons in space and a mesh of them, in 1.1.0's `RNV3` bytes and JSON: which polygon a point is on, the height of the ground, a point put on it, a random point, and the cheapest path.
- **A search for every kind of mesh**: `mesh_search` has gained one that asks the mesh for the ways that lead on. `mesh3d` uses it, and `tiled` and `multilayer` are meant to. The flat mesh keeps its own, which is quicker.
- **No new choice came up.** How answers and refusals come out is ADR 005 row 144. Rows 128 to 130 and 134 of the flat mesh hold in space too, and the model was corrected for them first.
- **The fuzzer found a fault that the truth had excused**: a random point on a side at zero could be 10⁻¹⁷ off the mesh, in the flat mesh too, and `find_path` from it failed. The truth is strict now, and the model and both ports are right (row 54).
- **Golden rows**: `mesh3d` with 3,484, and `mesh` with 41 more; 49,798 in twenty-five modules. All sweeps: 594,850 cases, 0 wrong; without any one of the 76 repairs the truth objects.
- **All 29 of `mesh3d.rs`'s tests** are ported; it has no bench. The suite `mesh3d.tcyr`, and an eighteenth fuzzer.
- **Speed**: 1.1.0 has nothing to compare with. On the busy host `find_poly_at` takes 0.055 ms on 1,024 polygons, and a path from corner to corner 0.52 ms; the flat mesh takes 0.014 and 0.35.
- **Planted faults**: 886 of 945, and the other 59 change no answer that any row shows. In the model the sweeps find 152 of 183, golden rows six more, and 25 change nothing. In the gate 46 of 46, and it passed whole at the first run. See [`port-parity.md`](port-parity.md).

### M5 part 2, 2026-12-26

- **`tiled`**: a world in tiles that come and go: loaded, unloaded, baked again; joined over their borders, one by one or all at once; in which tile a position is; paths over all of them; and 1.1.0's JSON.
- **How it is kept**: the tiles by their place, and the polygons counted through all of them. A search makes the memory of a tile ready when it comes to it, so a short path costs the same in a world of
  any size, as 1.1.0 has it. A tile that is loaded, joined or unloaded goes over all polygons and joins once.
- **Nothing is half done**: a change that fails leaves the world as it was, also a tile that is baked again. Unloading needs no memory.
- **Two small differences** are new (ADR 005 rows 145 and 146): how answers and refusals come out, and a polygon that no path can go over is joined to nothing. No new choice came up.
- **The model was corrected first** in three things: middles of polygons without corners, joins of polygons that are nowhere or have another's id, and a tile's stored origin, which was rounded twice. The sweeps ask for all three.
- **Golden rows**: `tiled` with 914, most of them scripts of many steps; 50,712 in twenty-six modules. All sweeps: 600,458 cases, 0 wrong; without any one of the 77 repairs the truth objects.
- **All 21 of `tiled.rs`'s tests** are ported, and its two bench twins. The suite `tiled.tcyr`, and a nineteenth fuzzer.
- **Speed**: not in the record yet, as the host is busy (load 8 to 25). There the long path across 64 tiles took 0.23 ms, where 1.1.0 took 0.32, and the short one among 1,024 tiles 0.010 ms, where 1.1.0 took 0.0035.
- **Planted faults**: 673 of 721, and the other 48 change no answer. In the model the sweeps find 114 of 142, golden rows two more, and 26 change nothing. In the gate 46 of 46. See [`port-parity.md`](port-parity.md).

### M5 part 3, and the close of M5, 2026-12-26

- **`multilayer`**: meshes in layers that come and go, and the connections between them; paths over all of it, as polygons of layers; and 1.1.0's JSON, whose layers are an object with numbers for keys. The reader has its first such map.
- **How it is kept**: as `tiled` keeps its tiles. What the two share is in `mesh_search` now: polygons that are counted through several meshes, their links, and memory that is made ready mesh by mesh. 1.1.0 builds the graph of all layers for each path; here a path touches the layers that it comes to.
- **Three small differences** are new (ADR 005 rows 147 to 149): how answers and refusals come out; a connection leads over no polygon that is nowhere; and a key's digit may be written as an escape. No new choice came up.
- **The model was corrected first** for the second of these: a connection's cost does not depend on where its polygons are, so nothing kept a path from one without corners. `odd_families` asks for it.
- **Golden rows**: `multilayer` with 892; 51,604 in twenty-seven modules. All sweeps: 600,465 cases, 0 wrong; without any one of the 77 repairs the truth objects.
- **All 12 of `multilayer.rs`'s tests** are ported; it has no bench. The suite `multilayer.tcyr`, and a twentieth fuzzer.
- **Planted faults**: 434 of 457, and the other 23 change no answer. In the model the sweeps find 35 of 37, and two change nothing. In the gate 46 of 46. See [`port-parity.md`](port-parity.md).
- **M5 is complete**: `mesh3d.rs`, `tiled.rs` and `multilayer.rs` are ported whole, all 124 items of their surface, all 62 of their tests and both bench twins.

### M6, 2026-12-26

- **`collider_nav`**: the ground inside a boundary, in cells whose whole square is clear of discs, boxes and polygons that are grown by an agent's radius. **`heightfield`**: the triangles of a scene in columns of voxels, where one can stand, what an agent's height, radius and climb leave, and the mesh of it; each step of the way can be called
  by itself. **`region_mesh`**: the cells of both in regions and rectangles, and these as polygons with their neighbours. **`voxel`**: volumes for what flies or swims, and cheapest paths over 26 neighbours. All with 1.1.0's JSON.
- **P4's limits** are in the comments of the functions that they concern. A heightfield is read from 1.x's documents and written so that 1.x reads it: a span's exact `top` is one more key, and only where it says more than the voxels (E26).
- **1.1.0's one event** is there: under `-D RAASTA_LOGGING` a scene that is wound the wrong way round is warned of, in 1.1.0's words.
- **Three small differences** are new (ADR 005 rows 150 to 152), all of how answers and refusals come out. No new choice came up.
- **The model was corrected first** in four things, two of them wrong answers: a climb without end, and a grid of too many cells far from the origin. The sweeps ask for all four.
- **Golden rows**: `region_mesh` with 337, `collider_nav` with 765, `heightfield` with 1,700 and `voxel` with 1,749; 56,157 in thirty-one modules. All sweeps: 600,856 cases, 0 wrong; without any one of the 77 repairs the truth objects.
- **All 72 tests** of the four files are ported, and the three bench twins. Four suites, and three more fuzzers. One test pins a rule that the port replaces, `erode_walkable_matches_the_radius_window_rule`: it holds the new one (row 21).
- **Speed**: not in the record yet, as the host is busy (load 9 to 24). There the three bakes took 2.2 to 3.6 times 1.1.0's times.
- **Planted faults**: 1,889 of 2,023; one does not compile, and the other 133 change no answer. In the model the sweeps find 509 of 648, golden rows 63 more, and 76 change nothing. In the gate 46 of 46. See [`port-parity.md`](port-parity.md).
- **M6 is complete**: all 98 items of its surface, all 72 of its tests and its three bench twins.

### M7, 2026-12-26

- **`steer`** and **`steer3d`**: to a point, away from it and arriving at it; in the plane also pursuit, evasion, wandering, flocks and obstacles. **`blend`**: several outputs made one. **`follow`** and **`agent`**: along a path, past obstacles. **`formation`**: places round a leader. **`rvo`**: ORCA for a group. **`crowd`**: the same, slower where many
  stand close together. All with 1.1.0's JSON; a position that adds up is an f64 there too.
- **E9 is decided**: a neighbour pushes the harder the nearer it is, with `max_force·(1 − distance/radius)`, and all together with `max_force` at most. The maintainer chose it, and the formula among three, before the port began. Truth, model and sweeps had it first (ADR 005 row 153).
- **Seven differences** are new (rows 153 to 159): E9, how answers and refusals come out, spans, and a force that is no number.
- **The model was corrected first**, in three answers that were wrong: an agent whose speed limit is very high or infinite went through walls and other agents; the slots of a leader whose direction in a file is (0, 0) all lay on the leader; and an agent that nothing pushes, with a `max_force` below 0, got a NaN force. The sweep `without_limit` is new.
- **P4's limits** are in the comments of the functions that they concern, and one more: two agents that come exactly head on along an axis stop face to face. So they do in 1.1.0; it lies in the method, and a hundredth of a degree is enough for them to pass.
- **Golden rows**: `steer` with 2,124, `steer3d` with 532, `blend` with 830, `follow` with 433, `agent` with 541, `formation` with 878, `rvo` with 2,183 and `crowd` with 1,062; 64,744 in 39 modules. The first replay agreed on every one. All sweeps: 603,317 cases, 0 wrong; without any one of the 78 repairs the truth objects.
- **All 145 tests** of the eight files are ported, and the nine bench twins, the last of the 55. Six suites, and two more fuzzers.
- **Speed**: not in the record yet, as the host is busy (load 8 to 20). There ORCA for 20 agents took 2.9 times 1.1.0's time, for 100 agents 5 times, and the small calls 5 to 9 times.
- **Planted faults**: 1,434 of 1,509; three do not compile, and the other 72 change no answer. In the model the sweeps find 332 of 398, golden rows 29 more, 34 change nothing and three do not compile. In the gate 46 of 46. See [`port-parity.md`](port-parity.md).
- **M7 is complete**: all 176 items of its surface, all 145 of its tests and its nine bench twins.

### M8, 2026-12-26

- **`parallel`**: many requests at once over one grid or mesh, by A\*, jump points, Theta\* or a function of the caller's, and many flow fields. The caller says how many threads work, his own among them; whoever is free takes the next request. **`debug_draw`**: meshes, paths, flow fields and grids as coloured lines and points. **`soorat`**: a mesh, a path, a flow field, a crowd and clusters as records for a renderer. The last two with 1.1.0's JSON.
- **An answer does not depend on the number of threads.** Each thread searches in memory of its own and writes to the request's own place. The suite and the fuzzer hold every answer to the search made by itself, with 1 to 64 threads.
- **The parallel bundle holds the whole library**, and is included in place of the other. D6 had it hold `parallel` alone, but a bundle has to compile by itself, and `cyrius distlib` holds it to that (ADR 003). Who does not want threads still carries none.
- **sakshi's one stack of spans** was the open question. A batch has one span, its threads open none, and with the spans compiled in the caller's own function is called on his thread alone (row 162).
- **Six differences** are new (rows 160 to 165): how answers and refusals come out, spans, and drawings that go on from the cells themselves instead of from middles that are rounded already.
- **Golden rows**: `debug_draw` with 813, `soorat` with 1,072 and `parallel` with 456; 67,085 in 42 modules. The first replay agreed on every one, once it read cells rightly. The truth of drawings is new, with a second method, and so are three sweeps: 688,635 cases in all, 0 wrong.
- **All 32 tests** of the three files are ported; 1.1.0 has no bench for them. Three suites, and two more fuzzers.
- **Planted faults**: 646 of 666, and the other 20 change no answer. In the model the sweeps find 33 of 37; the other four are in what computes as 1.1.0 does. In the gate 49 of 49. See [`port-parity.md`](port-parity.md).
- **M8 is complete**: all 101 items of its surface and all 32 of its tests. **With it every module of 1.1.0 is ported but the bridge**, which is held (D19).

### M9, 2026-12-27

- **Tests**: `integration.tcyr` has 1.1.0's ten integration tests and the code of its documentation, on the bundle and by public names alone.
- **Examples**: 1.1.0's four, in `docs/examples/`. `scripts/oracle/emit/examples.py` writes what each prints from the model, and the gate compares it on three targets.
- **Guides**: [migrating from 1.x](../guides/migration-2.0.md), written from the register, and [using raasta](../guides/usage.md), in the place of 1.1.0's usage guide. `scripts/doc_code.py` builds and runs all 15 pieces of code in the README and the guides, and builds the three manifests there as projects of their own.
- **A consumer names hisab first.** The first try as a consumer did not build: `cyrius deps` brings hisab along, but behind raasta, whose records need it in front. See [`port-parity.md`](port-parity.md).
- **The release workflow** is falak's: the source tarball, both bundles with their sidecars, and `SHA256SUMS`; a tag that is not `VERSION`, or without a section in the CHANGELOG, is refused.
- **Complete**: the gate asks for the whole surface (951 of 951 items, and the bridge's 12 held), all 730 tests that are not the bridge's, all 55 bench twins and all four examples.
- **In the gate** 53 of 53 planted faults are caught, four of them new.
- **M9 is complete.** `VERSION` followed on the same day, by the maintainer's word: "Set VERSION to 2.0.0, date the changelog, rebuild both bundles".

### After the release, 2026-12-27

- **2.0.0 is released**: tagged at a11c20d, and the release workflow published it.
- **CI is split by platform**, at the maintainer's word. One job ran all three platforms, the probes, the benches and the fuzzers one after another, and took up to 16 minutes. Now seven jobs run at once, each with only the tools that it needs: Linux x86_64, Linux aarch64 (qemu), Windows (wine), the reference and hygiene, the solvers, the sweeps, and the benches, fuzzers and
  coverage. `gates.sh --on <platform>` runs one platform alone, with ELF's plain run beside it, since the others' answers are held to it. `gates.sh --plan` says what would run, and hygiene holds the jobs of `ci.yml` to the whole of it. Together they run the 94 steps that one run has.

### The audit of 2.0.0, 2026-12-27 and 28

- **The record** is [`docs/audit/2026-12-27-audit-2.0.0.md`](../audit/2026-12-27-audit-2.0.0.md): 63 rows of faults, where each came from and how it was repaired. What the repairs were tried with, and what limits stay, is in [`port-parity.md`](port-parity.md), *The audit of 2.0.0*.
- **Four rounds**: fifteen auditors over the release, eight hunters over the merged repairs, eight strangers over the second round's, and one closing look that held the finished tree against 2.0.0. Each repair went into the truth and the model first, and has a test that fails without it.
- **The maintainer decided four changes of meaning** (ADR 005 rows 177, 178, 179 and 185). Rows 166 to 187 are new.
- **The corpus** has 76,254 rows, 9,169 of them new, and the gate 94 steps.
- **`VERSION` 2.0.1**, by the maintainer's word on 2026-12-28, "Set 2.0.1", after the audit and its repairs were committed (10ad995). The tag is the maintainer's.

## Open questions

- Whether the heightfield baker shall refuse slopes that are too steep where the floor goes on beneath them (ADR 005 row 87). Refusing them also refuses some kerbs and stairs with leaning faces.

## Filed upstream

- **Not filed**: cyrius reads a file's include only at the last place that names it at top level, against its guide ([`port-parity.md`](port-parity.md), M9). It is why a consumer has to name hisab first.
- **hisab**: L3, a small bundle for the f32 vectors and `orient2d_sign`; L4, component-wise `abs` (plan §10). Uncommitted in
  that repo. Neither blocks the port.

## Toolchain

- **Cyrius pin**: 6.7.24 (`cyrius.cyml` `[package].cyrius`)
- **Reference tooling**: Python 3.14 and MPFR 4.2.2 through ctypes; gcc from part 4 if the model needs it. No Rust.

## Source

- **Rust spec**: 478 facts in `scripts/oracle/spec_facts.txt`, frozen. The crate had 25,768 lines, of which 9,719 were library code; `rust-old/` was deleted on 2026-12-28, by the maintainer's word, and its text is at the tag `1.1.0`.
- **Cyrius port**: `constants`, `mathx`, `owned`, `heap`, `error`, `json`, `path`, `grid`, `grid_search`, `grid_jps`, `grid_theta`, `grid_flow`, `query`, `influence`, `dstar`, `incremental`, `batch`, `hpa`, `plane`, `triangulate`, `offmesh`, `mesh`, `mesh_search`, `mesh_carve`, `mesh_erode`, `smooth`, `smooth_round`, `corridor`, `mesh3d`, `tiled`, `multilayer`, `region_mesh`, `collider_nav`, `heightfield`, `voxel`, `steer`, `steer3d`, `blend`, `follow`, `agent`, `formation`, `rvo`, `crowd`, `debug_draw`, `soorat`, `bridge` and `logging`, in `dist/raasta.cyr`; the same and `parallel` in `dist/raasta-parallel.cyr`; `physics` and `physics_walk` in `dist/raasta-physics.cyr`; and `src/main.cyr`, the scaffold's entry.

## Tests

Forty-five suites: `raasta.tcyr` (hisab's f32 vectors and exact sign, 13 assertions), `parity.tcyr` (77,146 golden rows), `foundation.tcyr` (memory, the
heap and errors, 112), `json.tcyr` (refusals, and memory that runs out, 115), `documents.tcyr` (what every type's JSON reader and writer leave behind when they refuse, 228), `path.tcyr` (66), `grid.tcyr` (193), `grid_search.tcyr` (10,732, jump points among them), `grid_theta.tcyr` (1,989), `grid_flow.tcyr` (580), `query.tcyr` (171), `influence.tcyr` (103), `dstar.tcyr` (4,272), `incremental.tcyr` (4,328), `batch.tcyr` (525), `hpa.tcyr` (211), `triangulate.tcyr` (120), `mesh.tcyr` (541), `offmesh.tcyr` (207), `mesh_search.tcyr` (394), `mesh_carve.tcyr` (699), `mesh_erode.tcyr` (1,325), `smooth.tcyr` (1,212), `corridor.tcyr` (3,229), `mesh3d.tcyr` (528), `tiled.tcyr` (4,212), `multilayer.tcyr` (505), `region_mesh.tcyr` (106), `collider_nav.tcyr` (276), `heightfield.tcyr` (1,522), `voxel.tcyr` (181), `steer.tcyr` (340), `blend.tcyr` (69), `agent.tcyr` (417), `formation.tcyr` (218), `rvo.tcyr` (9,507), `crowd.tcyr` (171), `debug_draw.tcyr` (111), `soorat.tcyr` (236), `parallel.tcyr` (303), `bridge.tcyr` (44), `physics.tcyr` (1,149 golden rows and 322 assertions, with impetus's bundle), `physics_walk.tcyr` (964 golden rows, and worlds with a floor, a slope, a wall, a pillar and a crowd, with the same), `integration.tcyr` (35, on the bundle) and `logging.tcyr` (550 golden rows and 108 assertions). `raasta.fcyr` fuzzes the foundation with memory that
runs out, `json.fcyr` damages 45,000 documents of all 61 types, `grid.fcyr` keeps 1,500 grids beside a plain list of their cells, and `grid_search.fcyr` puts every search over 4,000 grids to a plain solver, and every jump over 1,000 of them to 1.1.0's definition. `grid_theta.fcyr` does the same for sight, legs and the paths at any angle over 4,000 more. `grid_flow.fcyr` holds the fields over 6,000 grids to least costs found by trying every step, and `influence.fcyr` keeps 3,000 maps
beside a plain list of their values. `dstar.fcyr` changes 3,000 grids under an agent that moves, some of them with a door that opens and shuts or a cell that is cheap for a while, and holds each path and step to a plain solver, the queue to some entries a cell, and the early stop to the least cost that the grid has now. `batch.fcyr` runs 900 rounds of searches and batches over maps that change,
with memory that runs out, and holds each answer to a plain solver. `hpa.fcyr` asks for paths over 1,300 graphs while their maps change, and holds each to what can be walked now. `triangulate.fcyr` cuts 12,000 outlines, simple and tangled, and joins
heaps of triangles, with memory that runs out, and holds the areas and the convexity to whole numbers. `mesh.fcyr` asks 4,000 meshes of rectangles for points and rays that whole numbers know, bakes
2,000 stars, and writes, damages and reads every mesh as bytes or as a document, with memory that runs out. `mesh_search.fcyr` asks for 20,000 paths over 5,000 boards of squares, some closed or broken, by all six searches,
and holds each to the least costs that it finds by trying every step until none gets cheaper. `mesh_carve.fcyr` puts obstacles over 3,000 meshes and takes them out again, and holds what they block to
whole numbers and each path to one that a filter gives. `mesh_erode.fcyr` erodes 1,200 plans of rooms, some with slivers between them and some whose rooms have each their own corners, a step from the others', and measures how far what is left is from every wall, whether each step that was there still is, and whether each two pieces of its path have a portal; and 1,200 pairs of rooms that do not quite meet, which are one floor when the door between them is wide enough and two when it is not. `smooth.fcyr` pulls strings through 12,000 random sleeves and as many heaps of portals of any bits, and judges in whole numbers
that a point's string is the shortest, and that an agent's keeps the distance that it tells. `corridor.fcyr` moves, pushes and turns agents on 1,200 boards of squares whose doors open and close, and holds every corridor to be a chain, and every string to keep off the walls.
`mesh3d.fcyr` asks 4,000 grounds of level tiles, ramps and walls, on one floor or two, for points, heights, random points and paths, judges them in whole numbers and by trying every step, and writes, damages and reads each. `tiled.fcyr` changes 700 worlds of nine tiles, with memory that runs out, keeps a table of what is joined beside them, and holds every path to the cheapest. `multilayer.fcyr` does so for 900 meshes of up to five layers, whose connections it keeps in a list of its own.
`collider_nav.fcyr` bakes 2,500 boundaries with colliders on half cells, and `heightfield.fcyr` 1,500 scenes of floors, ceilings, walls, boxes and ramps, whole and step by step, with memory that runs out: whole numbers say what each column holds and which cell is in which mesh. `voxel.fcyr` changes 700 volumes and holds each path to the cheapest.
`motion.fcyr` runs 3,000 rounds of pushes, blends, walks, places and bridges on whole numbers, with right triangles for the distances, gives the bridges any bits at all, and damages documents of eight types. `crowd.fcyr` steps 420 groups of up to 25 agents, finds each one's neighbours again by looking at all, and holds each velocity, and 8,400 more for random half-planes, against its rivals.
`physics.fcyr` puts 900 solids into worlds of impetus's, and asks its rays from 60 places each whether the outline covers the place where a plumb line meets the solid; and gives 900 hulls their points in two orders, with memory that runs out. `physics_walk.fcyr` walks 150 crowds or lone agents through yards with walls, crates and blows, with memory that runs out, and holds every body to what a step promises; moves 150 crowds on free ground by 64ths of a second and holds each place to raasta's own, to the bit; and puts a body that is nowhere among 150 groups.
`draw.fcyr` draws on 700 grids and measures each arrow and square, goes on in colours that the drawing holds itself, holds clusters and what joins them to a walk over all cells, and damages 4,200 documents of six types. `parallel.fcyr` works on 2,400 batches of up to 48 requests with 1 to 9 threads, a third of them with memory that runs out, and holds each answer to the search made by itself.
`raasta.bcyr` times the heap and a buffer, and `grid.bcyr`, `influence.bcyr`, `dstar.bcyr`, `hpa.bcyr`, `triangulate.bcyr`, `mesh.bcyr`, `mesh_search.bcyr`, `mesh_carve.bcyr`, `mesh_erode.bcyr`, `smooth.bcyr`, `tiled.bcyr`, `bake.bcyr` and `motion.bcyr` hold the bench twins. `physics.bcyr` times the bundle on impetus.

The Rust test ledger stands at 744 of 744 (732 unit, 10 integration, 2 doc), and all 963 public items are carried. All 55 benches have their twins, and all four examples their counterparts; `walker.cyr` is a fifth, the port's own.

### 2.1.0 part 1, 2026-12-28

- **`src/bridge.cyr`**: six functions, in both bundles, and `docs/guides/bridges.md`. Its choices are in [ADR 010](../adr/010-bridges.md), its differences from 1.1.0 rows 188 to 190.
- **The truth** (`truth/bridge.py`) goes by the ends of each line that the documentation gives; a second method in decimals holds it, and 10 of 10 planted faults are caught.
- **The sweep** (`sweeps/bridges.py`): 14,428 cases, 0 wrong, at most 0.05 of the closed forms' bound used. Each of the 3 repairs is needed.
- **The golden module** `bridge`: 1,441 rows. Eight other seeds of it were replayed too. **No other module's digest changed** but that of `constants`, which has π now: what 2.0.1 answers is as it was.
- **Planted faults**: 129 in the port and the model, 124 caught. The other five change nothing: two comparisons with a number that is no f32, a 0 that stays 0, and two in how 1.1.0 is imitated.
- **With the libraries themselves**: the guide's recipes were run in one program with impetus 2.1.0, jantu 2.2.0 and pavan 2.1.1.
- **The gate**: every group passes, on three targets; the sweeps have 931,382 cases, 0 wrong, and 100 of 100 repairs are needed. Of its 83 planted faults and sound copies 17 were run
  through the whole gate, and 12 more by the one check that has to object to each: all are as they must be. The other 54 were not run again: they are for groups whose scripts did not change. One
  that takes a module out of a bundle had to be written anew, since `bridge` stands where it cut.

### 2.1.0 part 2, 2026-12-28

- **`rust-old/` is deleted**, by the maintainer's word. The record of its facts was compared with its text a last time, 478 facts and 0 different; the corpus that is made from the record is the
  same to the byte. `spec_facts.txt` is frozen by its sha256, and the parser, 741 lines, went too.
- **`src/physics.cyr`**, `dist/raasta-physics.cyr`: `raasta_physics_outline`. Its choices are in [ADR 010](../adr/010-bridges.md).
- **The truth** (`truth/outline.py`) cuts a solid's edges in fractions, and finds a capsule's reach to 200 bits. A second method holds it: 7,578 cases, 16 of 16 planted faults caught.
- **The sweeps** `solids`, `capsules` and `odd_outlines`: 1,122 cases, 0 wrong, and 2,192 with other seeds.
- **impetus itself agrees**: 900 solids and 54,000 plumb lines in the fuzzer, with five seeds.
- **The golden module** `outline`: 1,149 rows, bit-identical on three targets. The digests of all other modules are as they were.
- **Planted faults**: 804 in the port and the model. 71 went unseen at first; nine kinds of them were gaps in the tests and are closed, two showed code that nothing needed, which is gone, and the
  rest change no answer. In the gate two are new, and one is written anew.
- **The gate**: every group passes, on three targets; the sweeps have 932,504 cases, 0 wrong, 100 of 100 repairs are needed, and 170 of 170 faults in the solvers are caught. Of its own planted
  faults those were run that look at the bundles, the modules' lists and the record, each by the one check that has to object to it.

### 2.1.0 part 3, 2026-12-28

- **`src/physics_walk.cyr`**, in `dist/raasta-physics.cyr`: `raasta_physics_agent_step`, `_rvo_step`, `_crowd_step` and `_walk`. Its choices, with the probes that they rest on, are in [ADR 010](../adr/010-bridges.md).
- **The truth** (`truth/walk.py`) is the nearest velocity within a disc, in exact arithmetic. A second method that looks about on the disc holds it: 24,000 cases, 5 of 5 planted faults caught.
- **The sweeps** `grips`, `on_free_ground`, `paths_of_bodies` and `odd_walks` hold the model to it, and a crowd of bodies on free ground to raasta's own.
- **The golden module** `walk`: 964 rows, in which a world of impetus's moves the bodies between the steps. The digests of all other modules are as they were.
- **impetus itself**: on a floor, against a wall and a pillar, on a slope, hit from the side, and 16 people for 4 s, each where raasta alone has it to within 10⁻⁶ m.
- **Planted faults**: 187 in the port and the model. The first round showed that nothing held a refused body to what it was; it is closed. Four are left, each a first value that is always overwritten.
- **The gate**: every group passes, on three targets; the sweeps have 940,859 cases, 0 wrong, 100 of 100 repairs are needed, and 175 of 175 faults in the solvers are caught. Of its own planted
  faults those were run that look at the bundles and the modules' lists, each by the one check that has to object to it.

### 2.1.0, the close, 2026-12-28

- **`VERSION` 2.1.0**, by the maintainer's word, "Set 2.1.0", after the close was committed (edf78bd). With it the roadmap was made anew, by their word too: only open work, as releases from 2.2.x on.
- **`docs/examples/walker.cyr`**: somebody who walks round a crate as a body of impetus's and is hit on the way. The reference model says what it prints; no number of it is near a tie, and the program printed the same at its first run.
- **`tests/physics.bcyr`**: what the bundle costs. Being bodies takes less than 3 % of a step of 100 agents.
- **The thirty-one bench twins that waited for a quiet host are timed**: 0.6 to 7.6 times Rust's record, and 40 times for `erode_navmesh_20`, which does other work. Every twin has a figure now.
- **The gate**: every group passes, on three targets, `walker.cyr` too; the sweeps have 940,859 cases, 0 wrong, 100 of 100 repairs are needed, and 175 of 175 faults in the solvers are caught.

### 2.1.1, 2026-12-30

- **`raasta_buf_append`**: elements into a list of a program's own, checked, with an error's text; before, only the private `_raasta_buf_append` could do it, and kiran called that. What is appended may lie in the list itself, whose block moves when it grows. `foundation.tcyr` holds it, 91 to 112 assertions, and the guide's example runs in the gate.
- **The gate**: every group passes, on three targets; the sweeps have 940,859 cases, 0 wrong, 100 of 100 repairs are needed, and 175 of 175 faults in the solvers are caught. The first whole run stopped at a line of the new test that was too long, and at this change's place in the test ledger. Both are mended, and `reference`, `hygiene`, the audit and the changed suite passed after that.

## Dependencies

- **hisab** 3.6.0, the whole bundle
- **impetus** 2.1.0, its 3D bundle: for `dist/raasta-physics.cyr` alone, optional, behind the feature `physics`
- stdlib: string, fmt, alloc, vec, str, syscalls, fnptr, result, math, ganita, float_text, freelist, bayan; with `-D RAASTA_LOGGING` also sakshi and io; for tests, assert, bench and thread; `dist/raasta-parallel.cyr` alone asks for thread

A program that links hisab and calls none of it is 25,088 bytes on x86_64, 2,228,728 on aarch64 and 2,266,112 on PE: cyrius drops dead
code only from an x86_64 ELF file so far.

## Consumers

kiran (1.1.0, still Rust: its port waited for 2.1.0, and `nav.rs` uses none of the bridges), joshua (named as a consumer, no local repository), and impetus 2.1.0
(does not name raasta, and need not: ADR 010). The bridges are done, so their work can begin.

## Next

**The tag `2.1.1`**, which is the maintainer's. 2.1.0 is released: its files are what the tag holds, a new project with the guide's manifest builds and walks on it, and the zugot recipe and the AGNOS pages have it. **Next are kiran, joshua and soorat**, the roadmap's 2.2.x.

Floors above each other are `multilayer`'s: `RaastaPathCorridor` works on one mesh, whose polygons are taken to lie side by side (row 142).

What is left to do is in the [roadmap](roadmap.md), by release.
