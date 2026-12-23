# Port parity: the probes' records

What was measured, how, and what it decided. The probes are listed in [plan §5 step 5](raasta-port-plan.md). The worst truth
rows and the class F reports join as modules land.

## P1 — the language forms, and what records cost (2026-12-22, cyrius 6.7.24)

**Forms** (`scripts/probes/p1_lang.cyr`): 66 checks on raw bits, 0 failed, with the same output on x86_64 ELF, aarch64 (qemu)
and PE (wine). They cover every † row of plan §1.2: f32 fields, parameters, returns, constants and globals; packed 8-byte
vectors, alone and inside records; exact widening and one rounding, for literals too; Rust's saturating casts; callbacks of up
to six parameters with a context they write to; a bitset with its top bit in use; serde_json's text of an f32; presence flags
with out-pointers; and an enum's `_ =>` arm. Two results come from loops and are held to a Python model
(`p1_model.py`): the order in which a heap of (cost, index) gives up 2,000 entries, most of them tied, and an array that four
threads fill by claiming indices.

**Three facts that shape the modules:**

- **A callback's float is bound to a variable of the callback's own type.** Through a pointer the compiler does not know the
  callee, so `var c: f64 = callptr(cb, …)` of an f32 callback takes the f32's raw bits, **in silence**. Every other mix of
  widths found so far warns.
- **A pointer to a function is called with `callptr`.** `cb(…)` is an undefined function.
- **The cast from an address to a typed pointer is a call unless it is `#inline`.** `fn as_half(p): *P1Half { return p; }` is
  how a record in an array is reached, so it runs once an iteration. Reading an f32 field compiles to the same instructions as
  a raw `load32`.

**Costs** (`scripts/probes/p1_layout.cyr`, `run.sh --timing`): fifteen processes on one pinned core, 150 alternating rounds
each. A ratio is the median over the rounds of a form's time against the raw form's in the same round. The load average was
between 2 and 6 on 16 threads, from other work on the host; P6 times the real loops.

| Shape | Form | Least, ns | Against raw |
|---|---|---:|---:|
| A\* on a 64 × 64 grid, a cell expanded | raw loads and locals | 250.7 | 1.00 |
| | heap entries as records, with a comparison function | 381.2 | 1.52 |
| | the same, casts and comparison `#inline` | 270.7 | 1.08 |
| | raw, with walkability through a callback | 272.9 | 1.09 |
| ORCA's line loop, a pair of lines | raw loads and locals | 8.76 | 1.00 |
| | half-planes as records | 11.99 | 1.37 |
| | the same, the cast `#inline` | 8.81 | 1.13 |
| | records, and two helper functions | 15.46 | 1.76 |

Every form of a shape gave the same bits. The inlined ORCA form is not steady: in three runs with the host busier its
median ratio was 1.27 to 1.38, while its least time stayed within 1.05 to 1.13 of the raw one. The cause was not looked for.

**Decisions.** Typed records everywhere, with `#inline` on the casts to them and on a heap's comparison. Helper functions stay out of the innermost
loops, or are `#inline`. Raw loads are kept for a loop that P6 shows needs them. D10's callbacks stand: one costs about a
tenth of an A\* expansion.

## P2 — the correctly rounded functions (2026-12-22, ganita in cyrius 6.7.24, MPFR 4.2.2)

`scripts/oracle/cr_verify.py`, the full run: **1,637,047 arguments on each of the three targets, 0 mismatches**, and the same
bits on every target.

| Function | Arguments a target | What calls it |
|---|---:|---|
| `ganita_f64_sin_cr` | 410,015 | wander, a formation's circle |
| `ganita_f64_cos_cr` | 410,015 | the same, a wedge, the slope limit |
| `ganita_f64_sincos_cr` | 410,015 | the pairs above, in one call |
| `ganita_f64_hypot_cr` | 407,002 | the flow field's directions |

- These four are every transcendental 1.1.0 calls (the reader's `fn_calls`). `sqrt` is the hardware's, and correctly rounded.
- The arguments: 4,096 places round a formation's circle, in f64 and as 1.1.0's f32 had them; slope and wedge angles; wander
  angles over one turn and grown to 10⁵; any f32; the f32 and the f64 nearest to multiples of π/2; every pair of steps from −40 to 40, and any
  i32 pair; every binade; and the specials, NaN payloads among them.
- `--self-test` changes the last bit of some results and requires each function to report it. **The first version of that test
  changed results in a range too narrow to hold any**, and passed without testing anything; it is fixed, and all four report.

## P3 — 1.x's documents and files (2026-12-22, bayan in cyrius 6.7.24)

`scripts/probes/p3_files.py`: **53,370 cases on each of the three targets, 0 differ.**

| Part | Cases | Held to |
|---|---:|---|
| the model's float text | 25,837 | serde_json's own output, recorded in bayan's fixtures with zmij 1.0.23, which 1.1.0 locks. Not run on the targets |
| JSON documents of all 69 types 1.1.0 serializes, parsed and written again | 357 | the model, byte for byte |
| leaves of the wrong kind, refused | 8 | — |
| f32 texts written; read back | 23,492; 23,435 | the model; the value itself |
| f64 texts written | 4,528 | the model |
| `RNAV` 1 and 2 and `RNV3` files, whole, cut short and damaged | 1,550 | the model of `to_bytes` and `from_bytes`; 1,134 are refused, as 1.1.0 refuses them |

**What it settles for the codecs (D7):**

- **An f32 is read from its text, with `f32_parse_n` over the span bayan keeps.** Through `bayan_json_v_float` it rounds twice: `7.038531e-26`,
  a binary32's own shortest text, comes back one unit high. It is the one such value among the probe's 23,435, so random tests would
  not find it. The probe carries it.
- **A bitset word is read with `bayan_json_v_uint`.** A grid that is open everywhere writes `18446744073709551615`, and
  `bayan_json_v_int` gives 0 for it, which is a grid of walls.
- **An infinite cost**: 1.1.0 allows one, writes it as `null`, and serde refuses `null` for an f32, so 1.1.0 cannot read its own document. The port
  writes the same `null` and reads it as infinity (ADR 005 row 24). It is unambiguous: a grid or a volume never holds a NaN cost.
- **A tile map is an array of pairs in order of (x, y)**, and a layer map is an object whose keys are numbers in quotes. The
  second is in hash order in 1.x; the port sorts it (ADR 008).
- **`RNAV` version 1 comes back as version 2 with layer 0**, and bytes after the last polygon are ignored, as in 1.1.0.

**What it does not cover.** The codecs themselves: missing fields, the checks on loading, and 1.1.0's repair of what is derived
are M1 onward. And it cannot see whether a count is checked *before* memory is taken for it: with that check loosened the
answers are the same, because the file runs out. M5's codec needs a test that measures the allocation.

## The reference solvers (M0 part 3, 2026-12-22)

`scripts/oracle/truth/` holds the truth gate's solvers, `scripts/oracle/truth_check.py` a second method for each: **20 checks,
77,654 cases, 0 failed**, in 15 to 35 seconds. Each random check also passed on at least 24 seeds of its own. No Rust ran, and no
solver uses 1.1.0's formula.

| Solver | Second method | Cases |
|---|---|---:|
| sums of square roots, and grid costs as integers | 200 decimal digits; equal sums in other words; sums that cancel to 10⁻⁶⁰; the convergents of √2 | 9,000 |
| 256-bit numbers | rationals, and Taylor series in decimals | 3,200 |
| least costs on grids and volumes | every path on small maps, relaxation on larger ones | 5,390 |
| the judges of paths, partial paths, flow fields and components | paths built from first steps, then spoiled; union-find | 600 |
| line of sight, any-angle paths | the cells between a segment's crossings with the grid lines; all pairs joined through every third cell | 42,489 |
| cells and circles | a position against its cell's borders; whole numbers of its last place | 8,150 |
| triangulations and convex parts | polygons cut by ears, then spoiled; points counted against the outline's turns | 360 |
| overlap, distances, nearest points, rays | the area in common; the best direction that separates; the right angle at the foot | 960 |
| neighbours, walls, polygon erosion | the cells of a random plan; two erosions known beforehand | 48 |
| navmesh, tiled and layered searches | every simple path in 256 bits; one ground as a mesh, as tiles and as layers | 1,067 |
| string pulling | a lower bound from the duals, equal to the length within 10⁻¹¹ | 360 |
| string pulling with a radius | the same search round 36-sided rings, a little outside and a little inside | 32 |
| the proof of such a string | other orders of corners, none of which it may accept | 1,081 |
| ORCA's half-planes | the velocity obstacle by its definition, in rationals | 280 |
| ORCA's velocity | multipliers that prove it; any order of planes; 1,000 velocities tried | 300 |
| the closed forms | what each must satisfy, in 110 decimal digits | 480 |
| polygons in space | right angles and triple products, with no projection | 500 |
| triangles in columns, slopes, erosion | clipped edges and corners; the angle itself | 2,159 |
| colliders, cells and cell meshes | separating directions; sampled points; meshes laid here, then spoiled | 1,164 |
| the solvers together | answers the audits of 2026-12-20 published, from programs that are not kept | 34 |

**The hardest was a string with a radius.** `rounded_path` proves its own answer, and the proof was unsound twice. It accepted a
string wound once too often round a corner (37.0 where 15.4 is right), then one that ran round behind the last portal (45.4 for
14.8). The rings found the first, and handing the proof false strings the second. Two stricter forms then refused right
answers. It now asks that each piece of the path lie in its own convex part of the sleeve, and that each corner it bends round
be on the border of that ground. Offered 26,111 orders of corners on 640 sleeves, it took only the solver's own string.

**Readings.** Where the documentation leaves a case open, the solvers take the reading below. P4 confirms each or brings it to
the maintainer.

| Question | Reading |
|---|---|
| the width of a sleeve (E3) | only the portals are known, so the sleeve's sides count as walls: a passage from a corner to the opposite side may be too narrow, as well as a portal |
| an off-mesh link (E6) | the walk to it and from it costs what the polygon walked in costs |
| polygons that touch (E2) | they do not overlap |
| a ray along an edge | it meets the edge at its ends, as 1.1.0 skips parallel edges |
| tiles whose edges meet within 5 % of a tile | exactly 5 % is within it |
| a negative padding | it has a meaning for a circle only |
| `separation` with no push left | below 2⁻²³ it is zero |

## Planted faults, M0 part 3

`truth_check.py --self-test` first requires every check to pass, then plants 59 faults in copies of the solvers, one at a
time: **59 of 59 are caught**. The first run caught 46 of 53. Six misses were gaps in the checks, now closed; the seventh fault
changed no answer, for an f64 quotient of two f32s never crosses a whole number, and was replaced. One run said 56 of 56 while a
check was failing with nothing planted, which is why the checks must now pass first.

## Planted faults, M0 part 2

Each was put into a scratch copy or a generated driver, and removed.

| Where | Faults | Caught |
|---|---|---|
| the spec and its record | a constant changed; a test file edited; a recorded fact missing | 3 of 3 |
| the corpus | one bit of a golden row, looked for by `gen --check`, `--digests` and MPFR; a stray file | 4 of 4 |
| `literals.py` | a literal ten times too small, and the 14 cases of its self-test | all |
| P1 | ties broken by the greater index; an f32 callback bound to an f64; a sum kept in f32; `0.0 - x` for `-x` | 4 of 4 |
| P2 | a last bit changed in each function | 4 of 4 |
| P3 | an f32 read through an f64; a u64 read as an i64; version 1 read with a layer; a count checked loosely | 3 of 4: the last changes no answer, see above |
| P3's self-test | a wrong byte in each of the five parts | 5 of 5 |
