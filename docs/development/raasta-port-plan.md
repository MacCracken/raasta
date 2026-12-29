# raasta Rust → Cyrius port plan

> **ACCEPTED, 2026-12-21**: the maintainer took D1–D21 (§0.2) and E1–E8 (§3.4) as proposed. Drafted 2026-12-20, and reviewed
> 2026-12-21 against hisab 3.6.0 and cyrius 6.7.24 (§14). **M0 began on 2026-12-22**; [`state.md`](state.md) says how far it is.
> Nothing upstream holds any milestone. E9 was found afterwards, and decided on 2026-12-26. E10–E14 were accepted on 2026-12-22, and E15–E19 on 2026-12-23. E20–E23
> were found on 2026-12-23 and accepted on 2026-12-25. E24 to E27 were found and accepted on 2026-12-24. So were E28 and E29.
>
> **The goal**, in the maintainer's words (2026-12-20): "Rust is taken as functionality and features - accuracy is the
> oracle. Moving away from Rust do not make oracles in that language. Bridges can be held until after primary port
> process."
>
> **Two references, each with its own job:**
> - **Functionality** comes from Rust **1.1.0**, kept in `rust-old/` and read as text. It says which functions, types,
>   constants, defaults, guards, messages and tests exist. Nothing compiles, runs, links or edits it.
> - **Correct values** come from accuracy. No golden value is "what Rust printed". Where the two disagree, accuracy
>   wins, the port repairs it, and the divergence register (ADR 005) records it.

| Thing | Value | Source |
|---|---|---|
| Rust source (spec) | raasta **1.1.0** (tag `1.1.0`, commit 8c66325; `main` has added only documents since)<br>• **9,719** library code lines (no tests, comments or blanks) in 35 files. The largest: `grid` 1,519, `mesh` 1,323, `heightfield` 699, `hpa` 550, `mesh3d` 523, `tiled` 480, `rvo` 464<br>• **316** public functions and methods; 68 public structs; 9 public enums<br>• **68** public serde types<br>• 3 features: `soorat-compat` (empty), `logging`, `parallel` | `Cargo.toml`, `src/`; counted 2026-12-20 over the non-test part of each file |
| Rust tests | **744**: 732 unit, 10 integration, 2 doc. 4 examples | `#[test]` counts; the total is `rust-old/docs/guides/testing.md`'s. Not re-run for this plan |
| Rust's math | **f32 on glam `Vec2` / `Vec3`**, with f64 in `heightfield` and one line of `formation`. Few transcendentals: `cos` 4, `sin` 2, `hypot` 1, `sqrt` 7 | pattern counts over the same text |
| Rust's text and formats | JSON through serde; two binary formats, `RNAV` (v2, reads v1) and `RNV3`; one error type with three messages | `mesh.rs`, `mesh3d.rs`, `error.rs` |
| Rust's state | No globals. 11 hand-written `Ord` impls for heap entries; hash maps in `mesh`, `multilayer`, `tiled`, `triangulate`, `rvo`, `hpa` and `crowd` | `src/` |
| Rust benchmark record | **55 criterion benches**, 2026-12-15T08:30:51Z. The record says commit `af87051`, the parent of the code it measured (8c66325).<br>**5 are not usable baselines**: `steer_seek` and `steer_arrive` (under 1 ns, folded away), `dstar_replan_50x50` (it never replans), and the two `influence_*` rows (one map, never reset) | `bench-history.csv`, `benches/benchmarks.rs` |
| Cyrius toolchain | **6.7.24**, the current release | `cyrius --version` |
| AGNOS dependencies | hisab 1.4 (Rust), used for glam's vector types alone. The port takes hisab **3.6.0** (D9) | `Cargo.toml` |
| Dependents | kiran, joshua and impetus are named as consumers. kiran and joshua have no local repo. impetus 2.0.0 (Cyrius) does not name raasta; jantu 2.1 has two conversions for it and no dependency. The zugot recipe still names 1.0.0 as a `rust-crate` | `~/Repos`, 2026-12-20 |
| Tooling on this host | Python 3.14 with MPFR (`libmpfr`), gcc, wine, `qemu-aarch64` | checked 2026-12-20 |
| Target | raasta **2.0.0** in Cyrius | this document |

---

## 0. Decisions

### 0.1 Carried from the sibling ports (already the maintainer's rules)

- **Rust 1.1.0 is the last Rust release**, and the spec is frozen. A defect is fixed in the port, never in Rust.
- **No Rust in the tooling, from day one.** Generators, models, ledgers and probes are Python and C.
- **Everything ports**, except the bridges, which wait (D19). Any other item leaves the 2.0 scope only for a reason
  written in the divergence register.
- **Three targets at every milestone**: x86_64 ELF, x86_64 PE (wine) and aarch64 (qemu), with the same bits on each.
- **The range-edge sweep happens inside each milestone**, not as an audit afterwards.
- **Use only what the pin vendors.** An upstream gap gets a local stand-in marked `UPSTREAM(Ln)` and a ledger row (§10).
  It never blocks the port.
- **Performance is measured, not gated.** The Rust column is 1.1.0's recorded run.
- **The maintainer does all git.** Each verified part ends with a summary and a request to commit. `VERSION` changes
  only with the maintainer's word.

### 0.2 Accepted by the maintainer, 2026-12-21

**D1, D3, D4, D9 and D12 are the ones particular to raasta.** The rest follow falak and tara.

| # | Question | Accepted | Not chosen |
|---|---|---|---|
| D1 | **Version and precision** | **2.0.0, one tier: f32 data, f64 evaluation.** Records, JSON and binary files keep 1.1.0's f32. Every formula widens its inputs, runs in f64 and rounds once where a value is stored or returned. This is soorat's accepted rule.<br>**One exception: state that adds up from tick to tick is kept in f64**, which means the positions of `Agent` and `RvoAgent`. An f32 position swallows small steps however exactly they are computed (§3.2). Their JSON then carries f64 digits, which 1.x still reads. Measured (§3.2): the sign of a near-collinear orientation test is wrong in up to 58 % of a scene in f32, and in none of 300,000 rows in f64. | **f32 evaluation, then an f64 tier** (jantu, sharira, bhava): it keeps the errors of §3.3 in 2.0.0.<br>**f64 everywhere**: it doubles every mesh and grid, and changes the JSON and binary documents. If a consumer needs f64 coordinates, cyrius's generics now take `f32` and `f64`, so it can be added later. |
| D2 | The golden corpus in git | **Generated, not committed**; its sha256 digests are committed and gated. | Commit it: path and crowd rows are large and churn. |
| D3 | **The oracle** | **Two gates** (§3.1).<br>• **Truth**: an independent Python reference that answers the same *question* by the plainest correct method, in exact arithmetic: Dijkstra over costs a + b√2, the taut string through a corridor, the ORCA optimum by enumeration, areas in rationals.<br>• **Bits**: a Python model of the port's own algorithm, against the port, bit for bit on three targets. | The bits gate alone: it would pass a search that returns a path which is not the shortest. |
| D4 | **What "accuracy wins" covers** | **Repaired in 2.0.0:** a result that misses what its documentation promises (the shortest path, the exact area); a predicate with the wrong sign; a sum that drifts; a threshold that depends on where the map lies.<br>**Ported as it is, and measured:** a method documented as approximate (HPA\*, Lazy Theta\*, polygon-graph paths, first-order pursuit, sampled wander). | Replace the approximate methods: that is new functionality, and parity with 1.1.0 could no longer prove the port. |
| D5 | Names | `raasta_*` functions, `Raasta*` structs, `_raasta_*` private helpers, `RAASTA_*` constants. No Cyrius file under `~/Repos` uses any of them (checked 2026-12-20). | `rst_`: `RST_` has 182 uses. |
| D6 | Features → bundles | **`dist/raasta.cyr`** holds everything that needs no thread, soorat structs included: dead-code elimination drops what a consumer never calls. **`dist/raasta-parallel.cyr`** is the same library with `parallel`, and stands in its place, so that only its users carry `lib/thread.cyr` (`parallel` alone could not be compiled as a bundle: ADR 003, 2026-12-26). `logging` becomes `-D RAASTA_LOGGING`. | One bundle: every consumer would vendor threads. |
| D7 | JSON and binary | **Hand-written JSON codecs on bayan, byte-compatible with 1.x both ways**, with 1.1.0's validation on read (its `try_from` and `from` forms) and its defaulted field. `RNAV` v1 and v2 and `RNV3` read and write the same bytes. | `#derive` JSON. Since cyrius 6.7.23 it has validated reads and serde_json's float text, but (tried on 6.7.24, 2026-12-21) its reader takes a missing field, or a value of the wrong type, as 0, where serde refuses both; it has no `Vec<f32>`, which `NavGrid`'s costs are; and hisab's vector records carry no codec. |
| D8 | Errors | `RAASTA_ERR_*` codes, append-only: 1.1.0's three variants in order, then the port's own (`OUT_OF_MEMORY`, `DESERIALIZE`, `INVALID_PARAMETER`). A `RaastaError` record holds the code and the payload. Display text matches 1.1.0 byte for byte. | Codes with no text. |
| D9 | **Vectors, and hisab** | **hisab 3.6.0 is the source.** It has both things raasta filed for (§10): f32 vectors as records, with no allocation (L1), and the exact orientation sign (L2). What is called, and where:<br>• **`HVec2f` and `HVec3f`** hold every vector that is stored or passed;<br>• **`orient2d_sign`** decides wherever a sign decides structure;<br>• **any other hisab function** only where that one call is the whole of what is stored or returned: a distance returned, a direction normalized;<br>• **every other formula** runs on f64 locals and rounds once (D1). A running cost stays in f64, so no f32 distance is added to it.<br>The reason is that hisab rounds each operation to f32. Of 1,000,000 random cases in ±100, a `hvec2f_sub` and then a `hvec2f_length` differ from one rounding in 20 %, and two `hvec2f_sub` and then a `hvec2f_perp_dot` in 42 %; `hvec2f_distance` alone, in none.<br>Vectors are passed by pointer, results through out-pointers. `triangulate_polygon` is a candidate for M4: it was exact on every valid outline tried. ADR 002 ("hisab types") stands. | **hisab's function for every operation**: the extra roundings, and the cost (§9).<br>**raasta's own records**, as four siblings carry: hisab has them now. |
| D10 | Closures | A callback is `cb(ctx, …)` called through `callptr`, with as many parameters as it needs: six arrive right on all three targets (2026-12-21). | Capturing closures: at most three parameters on Windows, and five elsewhere. |
| D11 | Memory | Owned record arrays with fallible growth, `_init`, `_drop` and `_clone`. Whatever allocates returns a code. A search takes its scratch from a query record the caller can reuse, as `GridPathQuery` does today. | `vec.cyr`: it aborts when memory runs out. |
| D12 | **Order** | **Every order is total and written down.** Heap entries compare by cost and then by index, so equal-cost paths are the same on every target. A hash map whose order can be seen becomes a sorted array or an insertion-ordered one. A NaN key has a stated place. Where 1.1.0's choice was random or unspecified, the register says what the port chose. | Rust's heap order between ties: it is an accident of `BinaryHeap`'s layout. |
| D13 | Correctly rounded math | ganita's `_cr` tier: `sin`, `cos`, `sincos` and `hypot` cover every call raasta makes. `sqrt` is the hardware's. | — |
| D14 | Logging | sakshi under `#ifdef RAASTA_LOGGING`: 1.1.0's 144 spans (142 at info, 2 at trace) and its one warning. `RAASTA_LOG` keeps its name, and the default was to stay `info`: it is `warn` since E28. | — |
| D15 | Freeze the spec's facts at M0 | `spec_facts.py` records every constant, signature, default and test name, so `rust-old/` can be deleted after 2.0 without breaking a script. | — |
| D16 | `Debug`, `PartialEq`, `Clone` | `_eq` for the 26 public `PartialEq` derives; struct copies, or `_clone` for owners. `Debug` is not carried: JSON is the text form. | — |
| D17 | The roadmap's *Future* list | **None of it folds into 2.0.0** (SIMD RVO, tile LOD, predictive avoidance, events, WebAssembly, C bindings). | — |
| D18 | Order of work | Dependency order, grids first (§7). No consumer waits for a part. | — |
| D19 | **Bridges** | **Held until after the port, its audit and its repairs**, by the maintainer's word. `bridge.rs` (6 functions, 14 tests) keeps its ledger rows, marked *held*, and lands in 2.1.0. The soorat structs are data, with no other library in them, and port at M8. | Port `bridge.rs` with the rest, as falak did. |
| D20 | Rust users meanwhile | crates.io keeps `raasta = "1"`. The zugot recipe moves from 1.0.0 to 1.1.0 now, and to the bundle at 2.0.0. | — |
| D21 | Pin, ADRs, start | **cyrius 6.7.24**, the current release and falak's pin. `f32` became a return type, a constant's type and a literal's in 6.7.23 (§1.2), and hisab 3.6.0 returns `f32`, so nothing older will do. The pin follows cyrius's releases through the port. New ADRs continue at **004**. M0 begins when the maintainer says so. | 6.7.18, with the older siblings: it refuses `fn f(): f32`. |

---

## 1. References and the language

### 1.1 Porting models

- **falak 2.1.1** is the template: the newest port, on the same pin, with the two gates. Its `scripts/oracle/` core,
  `gates.sh`, `literals.py`, `surface_parity.py`, `rust_test_ledger.py`, `upstream_ledger.py`, `owned.cyr`, `json.cyr`
  and `logging.cyr` are copied and re-pointed.
  - **`owned.cyr` from 2.1.1 and nothing older.** Up to 2.1.0 a buffer's capacity counted elements and not bytes, so one
    buffer used for two kinds of element was written past its end. `tests/buffers.tcyr`, which fills one buffer from every such
    function after every other, comes too.
  - **The readers of Rust text from 2.0.1**: `rustsrc.py`, `spec_facts.py`, and the `spec-facts` line of `gates.sh`. falak
    removed its `rust-old/` in 2.1.0, and the parser with it. The readers have the same names at both tags.
- **soorat** for f32 data evaluated in f64 and rounded once (its ADR 0003).
- **impetus** for stateful stepping, flat memory after warm-up, and a step that allocates nothing (its ADR 0012).
- **bhava** for specified orders in place of hash maps, and for small audits after the release.
- **vidya** (`content/cyrius/field_notes/language/*.cyml`), read before each milestone's first module.

**Lessons adopted from the start:** the row writer refuses a row without outputs; planted faults run on every milestone;
every JSON reader is fuzzed; a negative count is an error everywhere; and, from falak's audit, the truth gate draws the
last places of each range, since four of its faults came in with its own accuracy repairs.

### 1.2 Language review: Cyrius 6.7.24 against raasta's Rust surface

Rows marked † ran on 2026-12-20 on x86_64 ELF, aarch64 (qemu) and PE (wine), in a scratch program. P1 is the gated probe:
66 checks since 2026-12-22, all pass on the three ([port-parity.md](port-parity.md)).

| # | raasta needs | Cyrius | Handling |
|---|---|---|---|
| 1 | f32 fields, parameters, returns, constants | typed throughout since 6.7.23; a record of two f32 is 8 bytes † | — |
| 2 | f32 in, f64 evaluation, one rounding out | an f32 stored in an f64 widens exactly; an f64 stored in an f32 rounds once † | D1. Every float warning is an error in the gates |
| 3 | 351 float literals, 11 with an exponent | no exponent form | written positionally, held to the spec by `literals.py` |
| 4 | heap entries with their own `Ord` | packed records in an owned array, and a comparison function † | one heap for each entry shape; D12 |
| 5 | closures: walkability, cost and algorithm choice | `callptr` with a context † | D10 |
| 6 | bitset walkability | `u64` operations; `>>` is logical † | — |
| 7 | `as i32` / `as usize` casts (over 200) | saturating casts in `math.cyr` † | range checks at entry; Rust's saturation where it can be seen |
| 8 | rayon | `lib/thread.cyr`; four threads filling one array gave the same bits on three targets † | fixed workers that claim indices; results in request order; serial where `THREADS_CONCURRENT` is 0 |
| 9 | hash maps and sets | `hashmap.cyr` has a seeded order | D12 |
| 10 | f32 text as serde_json writes it | `fmt_f32_serde_buf` in `lib/float_text.cyr` † | D7 |
| 11 | `Option<T>`, tuples past three values | one-word `Option`; at most three returns | presence flag and out-pointer |

---

## 2. What is different about raasta

- **The answers are mostly choices, not numbers.** A path is a list of cells. Its truth is "no shorter path exists",
  which a formula cannot check; another solver can. So the truth gate is made of reference solvers (§3.1).
- **Ties are everywhere.** Uniform grids have many equally short paths. The port must pick the same one on every target,
  and the truth gate must accept any of them while the bits gate pins one (D12).
- **Predicates decide structure.** One wrong sign in an orientation test changes a triangulation, not a last digit.
- **Stateful steps.** D\* Lite, incremental search, carving, crowds and corridors change under the caller. Their rows
  are sequences: the state after each step, bit for bit.
- **f32 on glam.** falak and tara had f64 and no dependency. D1 and D9 answer for both.
- **The largest port of the two-gate kind**: 9,719 lines and 744 tests, against falak's 5,155 and 403.

---

## 3. Accuracy

### 3.1 The two gates

1. **Truth** (`scripts/oracle/truth/`). For each function, the question its documentation states, answered by the
   plainest correct method in exact arithmetic. It is written from the definition, never from Rust's text.

   | Family | Reference |
   |---|---|
   | grid searches | Dijkstra with costs kept as integers a + b√2, and as rationals times 1 and √2 where cells have costs; line of sight by exact rational intersection |
   | D\* Lite, incremental | the same Dijkstra, run afresh after each change |
   | approximate searches (HPA\*, Theta\*, Lazy Theta\*) | the path is valid, its stated cost is its own, and its excess over the optimum is measured |
   | triangulation, merging, erosion, carving, baking | areas and containment in rationals; every polygon convex; no overlap |
   | string pulling | the shortest path through the same portals, by exact visibility |
   | navmesh searches | Dijkstra over the same graph and costs |
   | ORCA | the half-planes from the published definition; the optimum by trying every vertex and edge in 256-bit MPFR |
   | closed forms (steering, formation, influence) | the formula in MPFR on the same f32 inputs, rounded once |

   - A closed form must be within one half-ulp of f32 of the exact value, plus what f64 evaluation can move. **P4 fixes
     that bound once**, from the whole library. It is never raised for one function.
   - A search must return a cost equal to the reference's, compared exactly, unless its documentation says it is
     approximate.
   - A row outside is a **conflict**, and accuracy wins: the model changes, then the port, and ADR 005 gets a row.
2. **Bits** (`scripts/oracle/model/`). The port's own algorithm in Python: f64 evaluation, one rounding, the same orders
   and caps. The port must match it at 0 ulp, with the same choices, on three targets. A call to hisab is modelled by hisab's own
   contract, the f32 nearest the exact value, which on a rounding midpoint is not the f64 value rounded once.

**Who wins:** what the function's documentation and its published algorithm promise; then the exact mathematics; then
Rust 1.1.0, for everything else (signatures, guards, defaults, messages, and the choice of method).

### 3.2 Measured for D1

Sign of the orientation of three f32 points, against exact rationals; 60,000 rows a scene; numpy's binary32 and Python's
binary64; 2026-12-20. No Rust ran.

| Scene | f32 wrong | f64 wrong |
|---|---:|---:|
| near-collinear, map 100, edges 10 | 3,378 | 0 |
| near-collinear, map 10⁴, edges 10 | 30 | 0 |
| near-collinear, map 10⁶, edges 10 | 0 | 0 |
| near-collinear, exponents −40 to 20 | 34,783 | 0 |
| a point near the origin on a long edge | 1,965 | 0 |

This is evidence, not proof, and a counterexample exists: (2⁻⁴⁰, 0), (2²⁰, 2²⁰), (−2²⁰, −2²⁰) are not collinear, and plain f64 says
they are, on three targets. So a predicate whose sign decides structure takes hisab's exact one (§10, L2). Adding up 10,000 diagonal steps of √2 gives **14,141.167** in f32, where the
length is 14,142.136.

Walking: `position += velocity · dt` at 60 ticks a second, metres moved. Evaluating in f64 does not help while the record is
f32, which is why D1 has its exception.

| Start, speed, ticks | True | f32 | f64, stored in f32 | f64 state |
|---|---:|---:|---:|---:|
| 0, 1 m/s, 216,000 | 3,600 | 3,597.207 | 3,597.207 | 3,600.000 |
| 10,000, 0.02 m/s, 36,000 | 12 | **0** | **0** | 12.000 |
| 100,000, 0.2 m/s, 36,000 | 120 | **0** | **0** | 120.000 |
| 100,000, 1 m/s, 36,000 | 600 | 562.500 | 562.500 | 600.000 |

### 3.3 The conflicts found so far

Four read-only audits of 1.1.0's text, 2026-12-20, with every number from a Python or C transcription against exact
arithmetic. The full lists, with the porter's notes, are in
[`docs/audit/2026-12-20-accuracy-of-1.1.0/`](../audit/2026-12-20-accuracy-of-1.1.0/); the ids below are theirs. The findings that
shape a decision were read again in the source for this plan. **P4 repeats all of it in the truth gate**, so the list will change.

**92 findings in all.** Most are cured by f64 alone. Those that are not are the ones to watch: G1, G9, S1 to S5, H9, and every
choice in §3.4.

**Grids** ([grid.md](../audit/2026-12-20-accuracy-of-1.1.0/grid.md), G1–G18). The searches themselves are right: A\*, JPS,
bidirectional and fringe gave a least-cost path on all of 31,918 small maps. What fails is the arithmetic, and a few definitions.

| # | Where | What 1.1.0 does | Measured | The accurate form |
|---|---|---|---|---|
| G1 | D\* Lite, `compute_path_lazy` | stops on an exact comparison of rounded keys | after 91,709 changes, 474 times it gives a step where **no path exists**, 254 times a longer route (worst +28.8 %). f64 alone still fails | f64, and a stop with a margin: 0 failures in 246,525 |
| G2 | HPA\*, the search between clusters | its estimate ignores cells cheaper than 1 | up to **74 %** longer than its own graph allows | the grid's own heuristic |
| G3 | HPA\*, entrances | takes the middle cell whatever it costs | **no path** where one exists, beside a cell of infinite cost | the cheapest pair; infinite cost is a wall |
| G4, G5, G16 | every search's running cost | adds up in f32 | past 2²⁴ a step of 1 adds nothing: A\* 36.0 where 27.2 is best, `path()` finds none. On plain unit maps of about 1,000 steps the drift picks the longer of two close routes | f64 |
| G6 | Theta\*, Lazy Theta\* | charges a straight shortcut its grid length | longer than the straight-line form on 734 of 1,143 maps | **choice E8** |
| G7, G8 | `nearest_walkable` | tries corners first; looks only as far as the map is wide | not the nearest for 10,771 of 19,598 points; none found from far outside | least true distance; the whole map |
| G9–G11 | `world_to_grid` | f32 quotient; NaN is cell 0 | −0.3 at a cell size of 0.1 is cell −3, not −4; 22 % of random positions within 10⁶ are wrong. f64 does not cure every edge | the quotient checked by its remainder; NaN refused. *P4: for an f32 position the f64 quotient alone is right up to cell 2²⁸; beyond, the sign of the distance to the cell's edge decides. The audit's form is wrong just below 0: it puts −1.4·10⁻⁴⁵ in cell 0* |
| G12–G15, G17, G18 | circles, path lengths, partial paths, small costs, HPA\*'s return edges | sign, f32 sums, a fixed threshold, one direction cached | a radius of −0.1 marks a cell; 14,141.17 for 14,142.14 | as each row of the audit says |
| — | `PathBatcher` | equal priorities have no order | ten requests start in the order 0, 2, 6, 9, 8, 5, 7, 4, 1, 3, with Rust's heap modelled from memory | first come, first served (D12) |
| — | JSON of an infinite cost, which the documentation allows | writes `null`, and refuses to read it | by reading | the same bytes written; `null` read back as infinity |

For this plan, the causes of G1 to G3, G6 and G7 were read in the source, and the drift, the loss past 2²⁴ and the −0.3 cell were
measured again. The rates are the audit's.

**Navmesh** ([mesh.md](../audit/2026-12-20-accuracy-of-1.1.0/mesh.md), M1–M29)

| # | Where | What 1.1.0 does | Measured | The accurate form |
|---|---|---|---|---|
| — | `merge_convex`, and `bake` through it | walks a randomly seeded `HashMap` | **one outline, baked twice, can give two meshes**: a plus shape gave 4 decompositions, of 3 or 4 polygons | edges in ascending order (D12) |
| M1 | `erode_navmesh` | keeps the whole of an edge that touches a neighbour anywhere | a 10 m room beside a corridor: clearance **0** at any radius | the wall parts of an edge are cut, the shared part is not |
| M2, M4, M5 | erosion and string pulling round a corner | ignores walls across a portal; moves portal ends along the portal; squeezes a narrow portal to its middle | clearance 0.707 for a radius of 1; broken in 87 % of random sleeves | **choice E3**; its form is E20 to E23 |
| M3 | `extract_portals` | takes the first overlap of two edges, not the whole | 19.698 where the shortest path is 18 | the union of the overlaps |
| M6 | `contains_point` | f32 sign | a point on a shared edge is in neither polygon in 3 to 4 % | f64 sign: 0 of 120,000 |
| M7 | `raycast` | judges each edge alone | a ray at a vertex leaves unseen in 1.6 to 3.1 % | one side test per vertex |
| M8, M9 | `find_path_partial` | "closest" by centroid; ignores polygon costs | ends 46 away where 1 is reachable | distance to the polygon; costs charged |
| M11 | `centroid` | the mean of the vertices | (7.14, 5) for a square whose centroid is (5, 5) | **choice E1** |
| M12 | `ObstacleCarver` | blocks a polygon only if its centroid is covered | a path crosses the whole obstacle | **choice E2** |
| M13 | `funnel_portals` | repeats a waypoint | in 20 to 78 % of sleeves | pushed once |
| M16 | areas, by a sum not moved to the origin | f32 | a unit square at 10⁴ has area **0**, at 10⁶ −65,536; erosion, portals and triangulation follow it | first vertex subtracted, f64 |
| M17–M26 | fixed thresholds (1e-4, 1.2e-7) | depend on the map's scale and place | a shared edge 3,000 long is missed in 15.6 %; small triangles "contain nothing" | exact zero, or relative |

**Motion** ([motion.md](../audit/2026-12-20-accuracy-of-1.1.0/motion.md), S1–S21)

| # | Where | What 1.1.0 does | Measured | The accurate form |
|---|---|---|---|---|
| S1, S2, S4 | ORCA's linear programs | call near-parallel planes infeasible, as RVO2 does | full speed in the wrong direction; violation 2.161 where 0.156 is possible | planes as normal and offset, no threshold: prototyped, at most 1.1e-12 off on 100,000 sets; modelled in P4 |
| S3 | the infeasible case | several answers are equally good; list order picks | an agent squeezed from both sides darts 2 m/s one way | the one nearest the preferred velocity: modelled in P4 |
| S5 | positions of `Agent` and `RvoAgent` | add small steps in f32 | §3.2 | f64 state (D1) |
| S6 | `avoid_obstacles` | a box test, documented as a ray | full force for an obstacle the ray misses | the ray |
| S7 | `separation` | divides its own weighting out | the same force at 0.1 m and 4.9 m, documented as stronger when closer | **choice E9** |
| S9–S13, S17 | blending, formations, crowds | fixed thresholds; no checks | a weight of 1e-8 gives no force; a zero cell size puts the whole crowd in one cell | relative tests; refused |
| S16 | speed limit | f32 | 53 m/s over a limit of 2 on an adversarial set | f64: at most 1.1e-6 |

**Baking** ([bake.md](../audit/2026-12-20-accuracy-of-1.1.0/bake.md), H heightfield, K colliders, V voxels)

| # | Where | What 1.1.0 does | Measured | The accurate form |
|---|---|---|---|---|
| H1 | a riser on a cell boundary | blocks the floor beside it | a step of 0.5 m refused with a climb of 0.9 | Recast's rule for low obstacles |
| H2 | `erode_walkable` | counts whole cells | clearance 0.312 for a radius of 0.6, the defaults | distance to the cell's square: **choice E5** |
| H3 | climb | whole voxels | 0.99 m connects and 0.81 m does not, at 0.9 | the exact height kept beside the voxel: **choice E5** |
| H4–H6 | slope test | f32 cosine; no check on the limit | 1.2 % of exact 45° ramps refused at 45°; **a NaN limit makes everything walkable** | f64; upward faces only; NaN refused |
| H7, H12 | u16 heights, grid sizes | saturate; unchecked allocation | floors at 700 m and 900 m connect | wider integers; a stated limit |
| K1–K3 | `navmesh_from_colliders` | tests cell centres | **a 0.4 m wall vanishes at a cell size of 0.5** | **choice E4** |
| V1, V2 | `world_to_voxel` | f32 quotient; NaN is voxel 0 | 1,692 of 4,001 multiples of 0.1 in the neighbouring voxel | floor corrected by comparison; refused |

**Measured and found good:** the funnel itself (24,000 sleeves), A\* on the polygon graph (600 meshes), ORCA's half-planes
(300,000 pairs), conservative rasterisation, the cell-to-rectangle decomposition, and every voxel search tried (1,055).

**A trap for the port.** `f32::EPSILON` stays 1.19e-7 where it is kept at all. Written as f64's epsilon, `alignment` gives full
force in a flock that is already aligned, in 3,204 of 5,000 cases.

### 3.4 Choices accuracy does not settle, accepted by the maintainer, 2026-12-21

Two texts of 1.1.0 disagree, a test pins the present rule, or the repair changes what a consumer sees. Each one that changes what a
consumer sees gets a row in ADR 005 and a line in the migration guide.

| # | Question | Accepted | Not chosen |
|---|---|---|---|
| E1 | What is a polygon's centroid? It feeds every navmesh cost | **The area centroid**, as the name says. Some paths change | the mean of the vertices, under its own name |
| E2 | When does a carved obstacle block a polygon? One comment says overlap, another says centroid | **When they overlap.** A small obstacle can then block a large polygon | when it covers the centroid |
| E3 | Does a path keep its distance from walls and corners? | **Yes.** Erosion and string pulling keep the radius from every wall, also across portals. Arcs become short segments on the safe side. A portal too narrow is **reported**, with the path still returned | keep the present shrinking, and document it as approximate |
| E4 | When is a cell clear of colliders? | **When its whole square is**, and lies inside the boundary. Thin walls always block; polygon counts change | by its centre, with the error documented: up to 0.71 of a cell |
| E5 | Heightfield erosion and climb | **Distances in world units**, to the cell's square and between exact heights. Replaces a rule one test pins | whole cells and voxels, documented |
| E6 | Does walking to an off-mesh link cost anything? Its two end points are never read | **Yes**: the walk to its start and from its end is charged | free, as now |
| E7 | Behaviour that is simple but does what it says: `evade` at equal speed gives no force; `Agent` reaches one waypoint a tick; `max_force` acts as a second speed limit | **Ported as it is**, and documented. Better forms come in 2.x | change it in 2.0.0 |
| E8 | How long is a Theta\* shortcut? The documentation says "any-angle", but the code charges the grid length | **Its straight-line length**, as the published algorithm does. Routes get shorter, and turn at other cells | the grid length, documented |
| E9 | Does `separation` push harder when a neighbour is closer? The documentation says so, but the total is always `max_force`: closeness only weighs the direction among several neighbours | **Yes** (2026-12-26). Each neighbour pushes with `max_force·(1 − distance/radius)`; the pushes add up, to `max_force` at most. Of three formulas the maintainer took the one that is steady at the radius and where neighbours balance | as it is, with the sentence corrected, which was proposed; the nearest neighbour alone deciding the size; the inverse square, with one more argument |

**Found by P4 on the grids, and accepted by the maintainer, 2026-12-22.** Each changes a method or a meaning. The model has
the accepted form, and 1.1.0's as an option. The measured differences are rows 38 to 42 of [ADR 005](../adr/005-port-api-divergences.md).

| # | Question | Accepted | Not chosen |
|---|---|---|---|
| E10 | `connected_components` promises that cells with one id reach each other. Does a cell of infinite cost join its neighbours? | **No: it has an id of its own**, as nothing can walk into it. A search that *starts* on such a cell can succeed though the ids differ, and the documentation says so | as now, and the promise is corrected |
| E11 | What does a Theta\* leg cost on weighted ground? E8 settled its length, not this | **The cost of each cell it runs through, times the length inside.** A leg to the next cell then costs what a grid step does, and an infinite cost is never crossed | the mean cost along Bresenham's line, as the audit proposed |
| E12 | HPA\*'s graph can miss a way that exists: when the one cell chosen for an entrance has closed or been cut off, or where only a diagonal step passes an infinite cost | **Ask the grid's A\* before answering "no path".** Only a search that fails costs more: as much as A\*. Over a graph that is out of date each piece that is cut costs such a search as well | keep the false "no path", and document it |
| E13 | A search spread over frames can end on a path over cells that have closed since | **Check the path when it is found, and start again if it no longer stands** | document that the map must not change |
| E14 | D\* Lite relies on every step adding to the cost. From about 2⁵³ times a step's cost, f32::MAX among them, it adds nothing | **Notice it, and answer by the grid's A\*** | refuse such costs, or document the limit |

**Found by P4 on the navmeshes, and accepted by the maintainer, 2026-12-23.** Each changes a method or a meaning. The model has the
accepted form, and 1.1.0's as an option. The measured differences are rows 53 to 57 of [ADR 005](../adr/005-port-api-divergences.md).

| # | Question | Accepted | Not chosen |
|---|---|---|---|
| E15 | A point on the border of several polygons: where does a search start and end? String pulling turns at corners, so its waypoints are such points. 1.1.0 takes the polygon of the lowest index | **In any of them; the cheapest whole path decides.** It counts the walk from the point to each polygon's middle. A polygon that holds both points is the whole path. A point inside one polygon costs nothing more | the lowest index, and document that a path from a corner may take a detour or not be found |
| E16 | `closest_point` and `random_point` return a point "on the navmesh". Rounded to f32, it often lies just outside, and `find_path` from it fails | **Round to the nearest f32 point that the mesh holds** | round to nearest, and document that the result may be off the mesh by an f32's last place |
| E17 | `replan_local` joins a new piece to the rest of the corridor. The new piece can run through polygons of the rest, and the corridor then visits them twice | **Cut the loop**: leave the new piece where it first meets the rest | join as now, and document it |
| E18 | `set_goal` to a goal without a path returns `false`, but keeps the new goal beside the old polygons. The corridor's string then ends outside its last polygon | **Leave the corridor as it was**, its goal included | as now, and document that a failed call spoils the corridor |
| E19 | `triangulate` and `bake` ask for a simple outline. One that touches or crosses itself can run out of ears: two squares joined at a corner give **half a mesh without a word**, and a hole on a slit gives none | **Report it**: `RAASTA_ERR_INVALID_PARAMETER` and no triangles. The ear cutter knows when it is stuck, so this costs nothing. An outline that crosses itself and still has ears to cut is not noticed | return the part that was cut, as now |

**Found by P4 on the radius, 2026-12-23, and accepted by the maintainer, 2026-12-25.** E3 says what a radius does; these say in what form it comes
out. The model has the accepted form. The measured differences are rows 58 to 67 of [ADR 005](../adr/005-port-api-divergences.md).

| # | Question | Accepted | Not chosen |
|---|---|---|---|
| E20 | Ground that keeps its distance from walls is not convex: corners cut arcs out of it, and a wall's end can split it. What does `erode_navmesh` return for a polygon like that? | **Several convex polygons, with new ids in a row**, each with the cost and layer of the one it comes from. 1.1.0 already gives new ids when a polygon vanishes | the largest convex piece alone. One polygon stays one, and good ground is given up, doors among it |
| E21 | How is a portal too narrow for the agent reported, when the path comes back as well? | **As the clearance the string really keeps**, through an out-pointer that may be 0. It equals the radius when there is room, so one comparison answers the question, and otherwise it says how large an agent would fit. It is 0 without a radius or without a string | an error code or a flag beside the path, which does not say how much is missing |
| E22 | `funnel_portals` is given portals and no mesh, `smooth_path` has the mesh. Do both treat the sides of the corridor as walls? | **`smooth_path` uses the mesh's real walls**; `funnel_portals` takes the sides for walls, as it cannot know better | both by the portals: one algorithm and less code, but 16 of 244 corridors then seem to have room and do not, and 40 have room and are called too narrow |
| E23 | How finely are arcs divided? More segments keep more ground and make more polygons | **At most 22.5° each**: 1.96 % of the radius is given away at most, so a door closes for good between 2 and 2.04 radii | 45°: 3 polygons in 10 fewer, 8.2 % given away, and doors close between 2 and 2.16 radii |

**Found by P4 on the meshes in space, and accepted by the maintainer, 2026-12-24.** The audit had left it open (M10, "Decision"). The model
has the accepted form, and the foot alone as an option. The measured differences are rows 68 to 74 of [ADR 005](../adr/005-port-api-divergences.md).

| # | Question | Proposed | Otherwise |
|---|---|---|---|
| E24 | Which polygon of a mesh in space is a point on? `find_poly_at` promises those whose plane the point projects onto, at right angles. `sample_height` and `snap_to_surface` go straight down. Above a ridge no slope has the point's foot, so an agent there is on no polygon and has no path, even one that `snap_to_surface` has just put on the ground and that rounding to f32 left a hair above it | **Either way counts**: a polygon that has the point's foot, or one that the point is straight above or below. Of these the one nearest to the point wins. Whatever `snap_to_surface` returns is then on the mesh. `contains_point_projected` stays the foot alone, as it is documented | the foot alone, as documented, and say that a point above a ridge is on no polygon |

**Found by P4 on baking, and accepted by the maintainer, 2026-12-24.** Both follow from repairs that were accepted before, H1 and E5, and settle what
the repair means for a caller. The model has the accepted form, and 1.1.0's as an option. The measured differences are rows 87 and 88 of
[ADR 005](../adr/005-port-api-divergences.md).

| # | Question | Accepted | Not chosen |
|---|---|---|---|
| E25 | A riser on the side of a cell is in the floor's cell too. When is the top of such a cell walkable? 1.1.0 asks for a walkable triangle within one voxel, and so refuses steps that `max_climb` allows, depending on where they lie | **When a walkable triangle comes within `max_climb` of the top, and the top is not a ceiling.** Recast's rasterizer favours the walkable mark in the same way. A curb or a thin wall that is lower than the climb is then stepped over. `mark_walkable_from_triangles` is not told the climb, so it stays as it is, and `mark_walkable_from_triangles_climb` stands beside it, as `erode_walkable_climb` stands beside `erode_walkable`; the bake uses it | as now, and document that a riser may close a step. Or add the climb to the one function, which changes its signature |
| E26 | E5 needs the exact height of each floor. `HeightSpan` has only whole voxels, and so has its JSON | **A third number in the span, `top`, in voxels and f64.** It is written to JSON as one more key, which 1.x skips when it reads, and only where it is not the voxel's upper edge: a document of 1.x keeps its bytes. Without the key it is that edge | keep it out of the JSON. The bytes are then those of 1.x always, but a heightfield that is saved, loaded and baked can join other steps than before |

**Found by the surface gate, and accepted by the maintainer, 2026-12-24.** M3 has the first such types (`hpa`, `batch`).
It is row 105 of [ADR 005](../adr/005-port-api-divergences.md), and `surface_parity.py` asks for the accepted form.

| # | Question | Accepted | Not chosen |
|---|---|---|---|
| E27 | Seven of 1.1.0's types are a struct around one `u32`: `NavPolyId`, `CarvedObstacleId`, `OffMeshLinkId`, `LayerId`, `AbstractNodeId`, `PathRequestId` and `RequestPriority`. Rust's compiler keeps them apart at no cost. What are they in Cyrius? | **The number itself**, an i64 argument, field or array element. Nothing is allocated or read through a pointer in the search loops, and the JSON is already a bare number. The compiler does not notice when a layer's number is passed for a polygon's; argument names and range checks have to | a struct with one field for each. Every id in a path, a neighbour list or a heap entry then goes by address, through seven types that hold nothing else |

**Found by writing `logging`, and accepted by the maintainer, 2026-12-24.** It is part of row 111 of [ADR 005](../adr/005-port-api-divergences.md).

| # | Question | Accepted | Not chosen |
|---|---|---|---|
| E28 | What does `raasta_log_init()` show when `RAASTA_LOG` is unset? D14 kept 1.1.0's `info`, and 142 of the 144 spans are at info. 1.1.0 prints no line for a span: at `info` its user sees the one warning. sakshi prints two for each, so the port's user sees two lines a call: 21.5 MB for 200,000 calls, and 2.2 µs a call into `/dev/null` where a span that is filtered out takes 0.03 | **Start at `warn`.** The user then sees what 1.1.0's sees, and `RAASTA_LOG=info` asks for the spans | `info`, as D14 had it |

**Found by writing `query`, and accepted by the maintainer, 2026-12-24.** Row 7 of [ADR 005](../adr/005-port-api-divergences.md) says it.

| # | Question | Accepted | Not chosen |
|---|---|---|---|
| E29 | Which searches get a form that takes the caller's query record? D11 and row 7 of ADR 005 read as if each did. 1.1.0 has it for A\* alone, `GridPathQuery::find_path`. Measured across a 50 × 50 grid, it saves 5 % of a call (19,994 ns against 21,085): most of what a search spends is not on memory | **A\* alone, as in 1.1.0**, and row 7 says so. Another form can be added later without breaking anything | one for each search over a grid that lands in M2, and for the meshes' in M4 |

---

## 4. Scope

### 4.1 Everything, by milestone

| Milestone | Rust modules | Code lines | Unit tests | Cyrius module(s) |
|---|---|---:|---:|---|
| M1 | `error`, `logging`, `path`, `lib` *(plus math, memory, heap and JSON parts)* | 187 | 14 | `constants` (generated), `mathx`, `owned`, `heap`, `error`, `json`, `logging`, `path` |
| M2 | `grid`, `query`, `influence` | 1,858 | 156 | `grid`, `grid_search`, `grid_jps`, `grid_theta`, `grid_flow`, `query`, `influence` |
| M3 | `dstar`, `incremental`, `hpa`, `batch` | 1,361 | 77 | one each |
| M4 | `triangulate`, `offmesh`, `mesh`, `smooth`, `corridor` | 2,053 | 160 | `plane`, `triangulate`, `offmesh`, `mesh`, `mesh_search`, `mesh_carve`, `mesh_erode`, `smooth`, `smooth_round`, `corridor` |
| M5 | `mesh3d`, `tiled`, `multilayer` | 1,231 | 62 | one each |
| M6 | `region_mesh`, `collider_nav`, `heightfield`, `voxel` | 1,405 | 72 | one each |
| M7 | `steer`, `steer3d`, `blend`, `follow`, `agent`, `formation`, `rvo`, `crowd` | 1,191 | 145 | one each |
| M8 | `parallel`, `debug_draw`, `integration/soorat`, `integration/mod` | 377 | 32 | `parallel`, `debug_draw`, `soorat` |
| M9 | `tests/integration.rs`, doc tests, 4 examples | — | 10 integration, 2 doc | `docs/examples/*.cyr` with `.expected` |
| held (D19) | `bridge` | 56 | 14 | `bridge`, in 2.1.0 |

**Totals:** 9,719 lines; 732 + 10 + 2 = 744 tests, 14 of them held; 55 benches. Each module's JSON codecs, `_eq`, truth
rows and range-edge rows land in that module's part.

### 4.2 API changes (the seed of ADR 005)

| # | Rust 1.1.0 | Cyrius 2.0.0 |
|---|---|---|
| 1 | methods, `new`, `Default` | `raasta_<type>_<method>(p, …)`, `raasta_<type>_new(out, …)` |
| 2 | `Result<T, NavError>`, `Option<T>` | a `RAASTA_ERR_*` code or a presence flag, the result through an out-pointer |
| 3 | glam `Vec2`, `Vec3` from hisab | hisab's `HVec2f`, `HVec3f` (D9) |
| 4 | f32 arithmetic | f64, rounded once (D1) |
| 5 | closures and generics over them | `cb(ctx, …)` (D10) |
| 6 | `Vec`, `String`, builders | owned arrays with `_init`, `_drop` and `_clone`; a refused allocation is a code |
| 7 | searches that allocate scratch on each call | the same, and a form that takes the caller's query record |
| 8 | `HashMap` order, ties in `BinaryHeap` | specified (D12) |
| 9 | enums | `RAASTA_*` integers, append-only. A number that is no member is refused |
| 10 | counts and sizes as `usize` or `u32` | a negative value, or one past the Rust type's range, is `INVALID_PARAMETER` |
| 11 | rayon's global pool | workers started for the call (D6) |
| 12 | the §3.3 conflicts | repaired: one row each, with both values |
| 13 | `Debug` text | not carried |

### 4.3 Not carried

Rust mechanics only: `#[inline]`, lifetimes, derives (D16), the `Send + Sync` assertions. The dependencies serde, rayon,
tracing, tracing-subscriber and criterion.

---

## 5. M0: prep

0. **Freeze the spec.** 1.1.0 is tagged, and `main` is at the tag. Move the zugot recipe to 1.1.0 (D20).
1. **Scaffold.** `cargo clean` first: `target/` is 4.7 GB and `cyrius port` would move it. Then `cyrius port .`. The dry
   run on 2026-12-20 showed that it keeps `CLAUDE.md`, `VERSION` and the roadmap, moves the Rust tree and both workflows
   to `rust-old/`, and leaves the three Rust `scripts/` and `tarpaulin-report.json` to move by hand.
2. **Documents.** `CLAUDE.md` takes the Cyrius rules, as falak's. New ADRs: **004** the port and D1–D21; **005** the
   divergence register; **006** the two gates; **007** f32 data and f64 evaluation, on hisab's
   vectors (002 stands); **008** specified orders; **009** JSON and binary formats compatible with 1.x. `VERSION` stays 1.1.0
   until M9.
3. **`cyrius.cyml`**: pin 6.7.24, `version = "${file:VERSION}"`, `dce = true`, `[lib]` and `[lib.parallel]`, and
   `[deps.hisab]` at tag 3.6.0 with `modules = ["dist/hisab.cyr"]`. It is a production dependency, so a consumer's own
   `cyrius deps` brings it. **The whole bundle, not single modules**: `cyrius deps` resolves hisab once for a program, so if raasta named
   six modules and came first, a library that needs the rest would not build (tried 2026-12-21 on 6.7.24). By the maintainer's word cyrius
   6.8.0 repairs this; the port is not on it, and tries it again when the pin moves there. An application that wants the small size names
   the modules itself (§10, L3). A stdlib leaf joins with its first caller.
4. **The oracle**: falak's core re-pointed (§1.1 says which tag), plus the reference solvers of §3.1, `spec_facts.txt` and `gates.sh`.
5. **Probes**, each a script with a recorded result in `docs/development/port-parity.md`:

   | # | Question |
   |---|---|
   | P1 | Do the forms marked † in §1.2 still hold on three targets, as a gated suite? What do records cost against locals in the A\* loop and the ORCA loop? |
   | P2 | Is ganita's `_cr` tier correct over raasta's arguments, on three targets? |
   | P3 | Do 1.x documents, JSON and binary, read back and write the same bytes? |
   | P4 | **The conflict sweep**: the truth gate over every function and its edges. Fixes the bound, confirms or drops what is open in §3.3, and finds the rest |
   | P5 | What does hisab's exact orientation cost in raasta's loops, and does it hold from several threads? |
   | P6 | What will it cost? The 55 benches' inner loops, timed alone on a quiet host |
6. **Verify the scaffold**: a trivial suite runs on three targets, and `gates.sh` is green and fails on planted faults.

**P4 reports before any module is written.** A conflict that changes an API or a method goes to the maintainer first.

---

## 6. Parity policy

### 6.1 Classes

| Class | Tolerance | Examples |
|---|---|---|
| **A, exact** | identical bits, codes and bytes | constants; validation and messages; JSON and binary files; cells, polygon ids and their order; casts |
| **B, arithmetic** | 0 ulp | costs, distances, areas, steering forces, half-planes |
| **C, transcendental** | 0 ulp | formation angles, the slope limit, wander |
| **S, search** | the same path, cost and status | every A\*, JPS, Theta\*, D\* Lite and HPA\* row |
| **T, stepped** | every step, bit for bit | RVO and crowds, incremental search, corridors, carving, followers |
| **V, truth** | §3.1, on the model | every function of B, C, S and T |
| **F, measured** | not gated | the excess of approximate paths; distance from 1.1.0's f32 values |

- A zero carries the reference's sign in every class.
- **Never widen a class, and never raise the bound, to make a row pass.**
- **Test every branch point on both sides.** raasta's own: start equal to goal; a start or goal that is blocked or off
  the map; 1×1, 1×n and empty maps; corner cutting; cell edges and negative coordinates; collinear and repeated
  vertices; points on an edge and on a vertex; agents that touch, overlap or coincide; zero, negative and NaN radii,
  costs, speeds and dt; sizes whose product overflows.

### 6.2 Functional parity with Rust, without running Rust

- **Surface parity**: every public item has a counterpart or a register row. Gated for each module from the part that lists it in
  `scripts/oracle/milestones.py`, and for all of them at M9.
- **The test ledger**: 730 of 744 at M9, and the 14 of `bridge` marked *held*. A Rust test whose expected value came
  from something §3.3 repairs keeps its scenario and takes the oracle's value.
- **Invariants**, in the model and the port: every returned path is connected and walkable; its cost is the sum of its
  steps; every exact search gives the same cost on the same map; a path reversed costs the same on a uniform map; baking
  conserves area; merging conserves area and convexity; two ORCA agents that both obey do not collide within the horizon.

---

## 7. Milestones

**Every milestone ends with the full gate run**: build, `distlib --all --check`, `cyrius test` and `test --bounds` on three
targets, the golden and literal checks, surface parity, the ledger, `vet`, `lint`, `fmt --check`, `doc --check`, coverage
at 80 % or more, the fuzzers under `--poison`, planted faults, benches, the CHANGELOG and `state.md`.

| Milestone | Key work |
|---|---|
| **M0** | §5 |
| **M1 Foundation** | hisab's vector records (D9), owned memory, the heap, errors with Rust's text, JSON parts, logging |
| **M2 Grids** | storage, coordinates and codecs; A\* and its variants; JPS; Theta\* and Lazy Theta\*; flow fields; influence maps |
| **M3 Dynamic grids** | D\* Lite, incremental search, HPA\*, the batcher |
| **M4 Navmesh** | triangulation and merging; the mesh, its search, erosion and carving; string pulling; corridors |
| **M5 Mesh families** | 3D, tiled and layered meshes |
| **M6 Bakers** | regions, colliders, heightfields, voxels |
| **M7 Motion** | steering, blending, following, formations; ORCA and crowds |
| **M8 Around the core** | threads, debug drawing, the soorat structs |
| **M9 Release 2.0.0** | the ledger; 4 examples; 55 bench twins; `docs/guides/migration-2.0.md`; `VERSION` with the maintainer's word; the release workflow, the zugot recipe and the agnosticos page |

**Order:** M0 → M1 → M2 → M3, then M4 → M5 and M6, then M7, then M8 and M9. M4 and M7 need only M1, so either can move up
if a consumer asks.

**Size.** falak planned 22 to 26 verified parts for 5,155 lines. At the same size of part, raasta is **41 to 49**.

---

## 8. Rust → Cyrius mapping

| Rust | Cyrius |
|---|---|
| `Vec2::new(x, y)`, `a - b` | an `HVec2f`, or two typed f64 locals inside a formula (D9) |
| `a.perp_dot(b)`, `a.dot(b)` | f64 on widened components; `orient2d_sign` on the three points where the sign decides structure |
| `a.distance(b)`, `v.length()` | hisab's, where that is the value returned; f64 locals where it joins a cost or a longer formula |
| `v.normalize_or_zero()` | `hvec2f_normalize_or_zero` where that is the value stored; inside a formula `_raasta_normalize_or_zero`, in f64. Neither length can overflow |
| `BinaryHeap<OpenEntry>` | `RaastaHeap` with the entry's own total order |
| `HashMap<K, V>` | a sorted or insertion-ordered array (D12) |
| `Vec<u64>` walkability | an owned `u64` array |
| `x as i32` | the saturating cast, where 1.1.0's saturation can be seen |
| `par_iter().map().collect()` | workers that claim indices and write into their own slot |
| `#[instrument]` | `#ifdef RAASTA_LOGGING` span enter and exit |
| `#[must_use]`, `#[non_exhaustive]` | `#must_use`; append-only members with a `_ =>` arm |
| `#[test]`, criterion | a `.tcyr` row named by topic; a `.bcyr` twin |

---

## 9. Performance expectations

- The siblings measured their ports at about 2 to 24 times Rust's time. Their cost was mostly correctly rounded
  transcendentals, and raasta has almost none. Its cost is memory layout, the heap and calls. **P6's forecast
  (2026-12-24): 0.2 to 7.5 times Rust's time over the 34 benches that could be run whole, 2.4 at the median**; the grid searches take 1.5 to 3.3.
  The table is in [`port-parity.md`](port-parity.md). It leaves out the checks of arguments and the building of results.
- D1 adds a conversion for each operand read and each result stored. In the A\* loop it costs nothing that shows, and 1.04 times in ORCA's.
- hisab's functions cost more than the plain formula. `hvec2f_distance` takes about 43 ns, and the same in f64 about 7 (2026-12-21,
  x86_64, on a busy host; hisab's own record says 43.6 and 5.0). `orient2d_sign` takes 17.7 ns where its filter decides and 359 ns
  in its expansion, by hisab's record; P5 has 22.0 and 374.3. **A loop decides inline what a float filter can, then the zeros that need no
  arithmetic, and calls it for the rest** (ADR 007): 1.06 times the plain form in a mesh search, where a call for each sign costs 1.5.
- **The watch list**: triangulation, `blend_weighted`, `avoid_obstacles`, paths on a mesh, erosion, `rvo` steps at high agent counts, the
  512×512 searches, and baking.
- Speed is never gated.

---

## 10. Upstream ledger

Each target's open and archived issues and its CHANGELOG are checked before anything is filed. **Nothing upstream blocks the port**
(checked 2026-12-21 on hisab 3.6.0 and cyrius 6.7.24). hisab's triangulation is exact on the outlines 1.1.0 gets wrong (2026-12-20).

**What hisab weighs** (2026-12-21, `dce = true`, bytes; cyrius drops dead code from an x86_64 ELF file, and its roadmap has aarch64
next and then PE):

| A program that | x86_64 ELF | aarch64 | PE |
|---|---:|---:|---:|
| prints one line | 16,880 | 852,456 | 816,640 |
| takes one `hvec2f_distance` | 33,280 | 2,621,944 | 2,671,104 |
| calls `orient2d_sign` | 41,504 | 2,621,976 | 2,670,080 |

Compiling the first takes 0.25 s and the second 0.71 s.

| # | Upstream | Request | Existing issue | Stand-in | Status |
|---|---|---|---|---|---|
| L1 | hisab | f32 vectors as records, with no allocation; `Vec2` first; each operation in f64 and rounded once | `hisab/docs/development/issues/archived/2026-12-02-no-f32-value-type-vector-tier.md`, from sharira; raasta's needs added 2026-12-20 | none needed | **closed in 3.6.0**: `HVec2f`, `HVec3f`, `hvec2f_*`, `hvec3f_*`. They cover every vector operation 1.1.0 uses but one, the component-wise `abs` of a normal in `mesh3d` (L4). Each result is the f32 nearest the exact value, which is stricter than what was asked |
| L2 | hisab | the exact sign of a 2D orientation as a public function, safe on several threads | `hisab/docs/development/issues/archived/2026-12-20-exact-orientation-sign-is-private.md`, filed for raasta | none needed | **closed in 3.6.0**: `orient2d_sign`. It gives the right sign for §3.2's counterexample on three targets, and refuses a NaN. That it holds from several threads was hisab's measurement, and P5 confirms it on three targets |
| L3 | hisab | a small bundle with the f32 vectors and `orient2d_sign` alone, for the 1.8 MB above | `hisab/docs/development/issues/2026-12-21-no-small-bundle-for-the-f32-vectors-and-orient2d-sign.md`, filed for raasta | none needed | **open, for later; blocks nothing.** An application can name the seven modules in its own `[deps.hisab]` today (six until M8's colours asked for `vecglam`): 1,704,896 bytes on aarch64 for a path over a grid, where the bundle gives 3,343,296. The migration guide has the manifest, and the gate builds it |
| L4 | hisab | component-wise `abs` for the value-type vectors | `hisab/docs/development/issues/2026-12-21-no-component-wise-abs-for-value-type-vectors.md`, filed for raasta | three scalar `abs` in `mesh3d`, marked `UPSTREAM(L4)` | **open, for later; blocks nothing** |

---

## 11. Risks

| Risk | Handling |
|---|---|
| The reference and the port share a misreading | the truth is written from definitions and answers the question by another method; the ported tests are independent |
| A repair changes which path a consumer sees | each is a register row and a line of the migration guide; 1.x stays on crates.io |
| Exact references are slow in Python | small maps for exhaustive rows, and a few large ones; the C compiler is there if a solver needs it |
| f64 predicates are still wrong somewhere | hisab's exact sign wherever a sign decides structure (L2) |
| Threads differ between targets | results are written by index, and the suite compares them with the serial run on all three |
| The port is long | one part at a time, each verified and committed before the next |

---

## 12. After 2.0.0

1. **2.0.x, audit and repairs**, as every sibling needed. `rust-old/` went on 2026-12-28, by the maintainer's word.
2. **2.1.0, bridges** (D19): `bridge.rs`'s conversions for impetus, jantu and pavan first, each checked against what its
   Cyrius sibling now offers. Then a bundle on impetus, by the maintainer's word of 2026-12-28 ([ADR 010](../adr/010-bridges.md)).
3. **Consumer corrections**: kiran and joshua when they have a Cyrius repository, soorat for the visualization structs.
4. **Then the roadmap's *Future* list** (D17), on demand. Since 2.1.0 the [roadmap](roadmap.md) has it as releases from 2.2.x on, this list's third point among them.

---

## 13. Tracking

`docs/development/state.md` (each part's status and gate output), `port-parity.md` (probes, row counts, class F reports),
`rust-test-ledger.md` (generated), `docs/benchmarks-rust-v-cyrius.md`, and a 2.0.0 CHANGELOG entry built up by milestone
with a **Breaking** section.

---

## 14. Decision record

- **2026-12-28**: the maintainer: "Set 2.1.0", and "Also update the roadmap; remove completed work and re-organize remaining open work into 2.2.x - 2.x.x releases". Done: `VERSION`, the date in the CHANGELOG, the tags in the documents, all three bundles, and [the roadmap](roadmap.md). The tag, the zugot recipe and the AGNOS pages follow.
- **2026-12-28**: 2.1.0's third part is done: agents, groups and crowds that walk as impetus's bodies, in the same bundle. It brought up no choice for the maintainer; those within it are in
  [ADR 010](../adr/010-bridges.md).
- **2026-12-28**: 2.1.0's second part is done: `dist/raasta-physics.cyr` with `raasta_physics_outline`. It brought up no choice for the maintainer; those within it are in
  [ADR 010](../adr/010-bridges.md).
- **2026-12-28**: the maintainer: "you can remove rust-old as apart of 2.1.0 work". Done, after a last comparison of the record with its text: 478 facts, 0 different. Every file of it is at the tag `1.1.0`; the parser
  that read it is at the tag `2.0.1`.
- **2026-12-28**: 2.1.0 is worked out ([ADR 010](../adr/010-bridges.md)), and the maintainer: "Both", for the six conversions and a bundle on impetus. Its first part is done: `bridge`, with which every test
  and every public item of 1.1.0 is carried. Its differences from 1.1.0 are rows 188 to 190. The zugot recipe and the table in agnosticos have 2.0.1.
- **2026-12-28**: the maintainer: "Set 2.0.1". Done: `VERSION`, the date in the CHANGELOG, both bundles. It holds the CI split, and the audit of §12 with its repairs ([the record](../audit/2026-12-27-audit-2.0.0.md)). The tag, the zugot recipe and the agnosticos page follow, and then the bridges.
- **2026-12-27**: 2.0.0 is tagged and released. By the maintainer's word CI runs a job for each platform now, where one job ran them all.
- **2026-12-27**: the maintainer: "Set VERSION to 2.0.0, date the changelog, rebuild both bundles". Done. The tag, the zugot recipe and the agnosticos page follow, and then the audit.
- **2026-12-27**: the maintainer: "Do step 1, then stop: M9". M9 is done but for `VERSION`: the integration and doc tests, the four examples, the migration and usage guides, and the release workflow. A consumer
  has to name hisab before raasta in its manifest, for a defect of the compiler's ([`port-parity.md`](port-parity.md)).
- **2026-12-26**: the maintainer: "Do step 1, then stop: M8". M8 is done, in one part: batches on several threads, debug drawing and the overlays. It brought up no choice of method. Its differences from
  1.1.0 are rows 160 to 165. D6 is amended: the parallel bundle holds the whole library, since a bundle has to compile by itself.
- **2026-12-26**: the maintainer: "Do step 1, then stop: M7", and on E9: "Push harder when close", by the formula "Add up, linear". M7 is done, in one part: steering, blending, following, agents, formations, ORCA
  and crowds. Its differences from 1.1.0 are rows 153 to 159, beside rows 75 to 86 of P4. Three answers of the model were wrong and are corrected ([`port-parity.md`](port-parity.md)).
- **2026-12-26**: the maintainer: "Do step 1, then stop: M6". M6 is done, in one part: cells made into polygons, colliders, heightfields and voxel volumes. It brought up no choice. Its
  differences from 1.1.0 are rows 150 to 152, how answers and refusals come out, beside rows 87 to 104 of P4. Two answers of the model were wrong and are corrected ([`port-parity.md`](port-parity.md)).
- **2026-12-26**: M5's third part is done, and with it M5: the mesh in layers. It brought up no choice. Its differences from 1.1.0 are rows 147, how answers and refusals come out;
  148, that no connection leads over a polygon that is nowhere, which P4's model did not know; and 149, the keys of its document. The three modules share the search of `mesh_search`.
- **2026-12-26**: M5's second part is done: the mesh in tiles. It brought up no choice. Its differences from 1.1.0 are rows 145, how answers and refusals come out, and
  146: a polygon that no path can go over is joined to nothing. The origin that a tile stores was rounded twice in P4's model; it is the nearest f32 now (row 69).
- **2026-12-26**: M5's first part is done: the mesh in space. It brought up no choice. Its search is shared, in `mesh_search`, for the tiled and the
  layered mesh to use. Its fuzzer found random points a hair off the ground beside a side at zero, in the flat mesh too, which the truth had excused as the tips of needles
  (ADR 005 row 54, [`port-parity.md`](port-parity.md)). Its differences from 1.1.0 in how answers come out are row 144.
- **2026-12-26**: M4's fifth part is done, and with it M4: waypoints, portals and strings, the string for an agent with a radius in a module of its
  own, `smooth_round`, and path corridors. It brought up no choice, but two rules of `replan_local` that 1.1.0 breaks (ADR 005 rows 141 and 142), and a gap in P4's method
  for `funnel_portals`, which the truth had not asked about: sleeves with a wall on either side ([`port-parity.md`](port-parity.md)). Its differences from 1.1.0 are rows 140 to 143.
- **2026-12-25**: M4's fourth part is done: obstacles and `find_path_carved`, and erosion, which is a module of its own, `mesh_erode`, for its
  size. It works out a mesh's walls, and `smooth_path` will ask it for them (E22). It brought up no choice. Its differences from 1.1.0 are
  ADR 005 rows 135 to 139. With it `mesh.rs` is whole.
- **2026-12-25**: M4's third part is done: off-mesh links, and the six searches over a mesh. It brought up no choice. Its differences from
  1.1.0 are ADR 005 rows 131 to 134.
- **2026-12-25**: M4's second part is done: the mesh, with its polygons, baking, queries and formats. It brought up no choice. Its
  differences from 1.1.0 are ADR 005 rows 125 to 130.
- **2026-12-25**: M4's first part is done: triangulation, and the exact sign that the mesh modules share. It brought up no choice. Its
  differences from 1.1.0 are ADR 005 rows 122 to 124.
- **2026-12-25**: M4 is taken in five parts: `triangulate`; `mesh`, with its polygons, baking, queries and formats; `offmesh` and the searches; erosion
  and carving; string pulling and corridors, with the milestone's close.
- **2026-12-25**: the maintainer: "Take all as proposed", to E20–E23.
- **2026-12-25**: M3 is done: its surface is carried whole, 110 items, its 77 tests are ported and its 4 benches have their twins. The third part, HPA\*,
  brought up no choice. M4 needs the maintainer's answers to E20 to E23.
- **2026-12-25**: M3's second part is done: the incremental search and the batcher. It brought up no choice. The nine bench twins that waited for a quiet
  host are timed.
- **2026-12-25**: M3 is taken in three parts: D\* Lite; the incremental search and the batcher; HPA\*, with the milestone's close. The first is done, and
  brought up no choice.
- **2026-12-24**: M2 is done: its surface is carried whole, 89 items, its 156 tests are ported and its 22 benches have their twins. The fifth part, flow
  fields and influence maps, brought up no choice.
- **2026-12-24**: the maintainer took E29 as proposed: "A is fine".
- **2026-12-24**: M2's fourth part is done: line of sight, Theta\* and Lazy Theta\*. It brought up no choice.
- **2026-12-24**: M2's third part is done: jump point search, and `query`, which is the first module of M2 that is complete. It brought up one choice, put
  to the maintainer (E29).
- **2026-12-24**: M2's second part is done: A\* and its variants, connected components and the search inside a rectangle, with the first 11 bench
  twins. It brought up no choice.
- **2026-12-24**: M2 is taken in five parts: the grid itself; A\* and its variants, with the bench twins; JPS and `query`; Theta\*; flow fields and
  influence maps. The first is done, and brought up no choice.
- **2026-12-24**: the maintainer: "Accept E28", as proposed.
- **2026-12-24**: M1 is done: its surface is carried whole, 44 items, and its 14 tests are ported. Writing `logging` brought up one choice, put to
  the maintainer (E28).
- **2026-12-24**: M1 is taken in three parts, as falak took it: memory, the heap and errors; JSON and `path`; logging and the milestone's close. The first is
  done, and brought up no choice.
- **2026-12-24**: the maintainer: "Accept E27", as proposed.
- **2026-12-24**: M0 is done. `gates.sh` is green and refuses 41 planted faults, each by the step that is there for it, and CI runs it. The surface
  gate brought up one choice, put to the maintainer (E27).
- **2026-12-24**: P5 and P6 are done, and with them the probes. hisab's exact sign holds from several threads; D1 and D9 stand; the port is
  forecast at 2.4 times Rust's time at the median. What they decide is how loops are written, so nothing is put to the maintainer.
- **2026-12-24**: the maintainer: "Accept both", E25 and E26 as proposed.
- **2026-12-24**: P4 is done for baking and voxels: H1 to H12, K1 to K6, R1 and V1 to V5 are confirmed, and two choices are put to the maintainer
  (E25 and E26). The bound for the closed forms is fixed, at 2⁻⁴⁸ (ADR 006). With that P4 has judged every module; only P5 and P6 are left of the probes.
- **2026-12-24**: P4 is done for steering, ORCA and crowds: S1 to S21 are settled, all but S7 (E9), and no new choice came up. S3's form, which
  was not prototyped, works: a second search over the same planes, eased by what they must be broken by.
- **2026-12-24**: the maintainer: "Accept E24", as proposed.
- **2026-12-24**: P4 is done for the meshes in space, in tiles and in layers: M10, M14, M15 and M19 are confirmed, two more conflicts are
  found, and one choice is put to the maintainer (E24).
- **2026-12-23**: P4 is done for the radius (E3): M1, M2, M4, M5 and the erosion half of M24 are confirmed, two more conflicts are found, and
  four choices are put to the maintainer (E20 to E23).
- **2026-12-23**: the maintainer: "Accept all", to E15–E19 as proposed.
- **2026-12-22**: P4 is done for the navmeshes, string pulling and corridors, for an agent without a radius: 10 rows of ADR 005 are confirmed,
  and five choices are put to the maintainer (E15 to E19). Part 4 is split further: 4c the radius (E3), 4d 3D, tiled and layered meshes,
  4e steering, ORCA and crowds, 4f baking and carving with the closed forms' bound, 4g P5 and P6.
- **2026-12-22**: the maintainer: "Accept all", to E10–E14 as proposed.
- **2026-12-22**: P4 is done for the grids: 14 rows of ADR 005 are confirmed, and five choices are put to the maintainer (E10 to E14). Part 4 of
  M0 is taken one family at a time.
- **2026-12-22**: the maintainer: "lets begin the porting process". M0 began. Two details differ from §5 as written: 1.1.0's README and its two
  guides are frozen in `rust-old/` too, because they hold promises the truth gate is judged by; and `[lib]` joins `cyrius.cyml` with the
  first module, as falak's did.
- **2026-12-21**: the maintainer: "file the hisab items for later repair". L3 and L4 are filed in hisab. Neither holds a milestone.
- **2026-12-21**: the maintainer: "Accept all", to D1–D21 and E1–E8 as proposed. M0 waits for its own word (D21), and so does filing L3.
  Checking the audit notes for choices not listed found one: S7, which this plan had settled against the audit's suggestion. It is E9, open.
- **2026-12-21**: the maintainer asked for a review against the latest hisab and cyrius 6.7.24, and then for its corrections to be made here.
  hisab 3.6.0 closes L1 and L2, so M1 waits for nothing. D9 says where hisab's functions are called and where f64 is; D7 keeps its answer
  for another reason; D10 loses its limit of three parameters; the template is falak 2.1.1, for its repair of `owned.cyr`; §10 has
  hisab's weight on each target, and L3. The 92 findings of §3.3 and the evidence for E1–E8 were not checked again.
- **2026-12-20**: the maintainer: "note hisab will be update to latest cyrius 6.7.24", then "lets file any issues with hisab that need to
  be repaired before port work can begin, if not already filed". L1 was filed already, and raasta's needs were added to it; L2 is new. D9
  now takes hisab as the source, where this draft first proposed raasta's own records.
- **2026-12-20**: the maintainer set the goal (quoted at the top). The draft of this plan followed.
