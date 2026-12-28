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
loops, or are `#inline`. Raw loads were to be kept for a loop that P6 shows needs them, and P6 kept none. D10's callbacks stand: one costs about a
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
| the width of a sleeve (E3) | only the portals are known, so the sleeve's sides count as walls: a passage from a corner to the opposite side may be too narrow, as well as a portal. Part 4c kept it for `funnel_portals`; `smooth_path` knows the real walls (E22) |
| an off-mesh link (E6) | the walk to it and from it costs what the polygon walked in costs |
| polygons that touch (E2) | they do not overlap |
| a ray along an edge | it meets the edge at its ends, as 1.1.0 skips parallel edges |
| tiles whose edges meet within 5 % of a tile | exactly 5 % is within it |
| a negative padding | it has a meaning for a circle only |
| `separation` with no push left | below 2⁻²³ it is zero |

## P4 — the conflict sweep, the grids (M0 part 4a, 2026-12-22)

`scripts/oracle/model/` holds the port's own algorithms for `grid`, `query`, `path`, `influence`, `dstar`, `incremental`, `hpa` and
`batch`. `scripts/oracle/sweep.py` puts their answers to the solvers of `truth/`: **214,379 cases, 0 wrong**, in ten to thirty
seconds; four other seeds gave none either.

**How a finding is confirmed.** Each repair is a named rule of the model (`model/rules.py`) that can be switched off. `sweep.py --undo`
switches off one at a time, and answers have to go wrong, or for two of them (E8, G3's cheapest crossing) routes get worse: **18 of 18 are needed.** `--rust` switches off all of them, which is 1.1.0's
arithmetic and rules; about 18,300 of its 212,000 answers are wrong. The cases seek out edges, so that is no rate for a real map.

**The audits' findings G1 to G18 are all confirmed**, with the differences in [ADR 005](../adr/005-port-api-divergences.md) rows 23 and 25 to 36. Three
needed more than the audit said:

- **G9**: the audit's repaired cell of a position is itself wrong just below 0, where a remainder rounds up to the whole cell size. The
  sign of the distance to the cell's edge is right everywhere. And for f32 positions the plain f64 quotient is already right up to
  cell 2²⁸, so the check is only for cells beyond.
- **G3**: ending an entrance at an infinite cost does not make HPA\* complete, as the audit has it. A diagonal step can pass
  between two such cells where no entrance is left (E12).
- **G4**: f64 moves the limit at which D\* Lite breaks, and does not remove it (E14).

**New, found by no audit**: the five choices E10 to E14 (plan §3.4), and what an infinite weight or cell size means (row 37).

**Measured, for the documentation the modules will carry:**

| What | Measured |
|---|---|
| Theta\* and Lazy Theta\* on unit maps up to 12 × 12 | 0.5 % longer than the shortest any-angle path on average, 18 % at worst |
| E8 on 81 maps of 40 × 40, a fifth of the cells closed | 1.1.0's Theta\* path is longer on 35 and shorter on 12: 0.3 % longer on average. Lazy Theta\*: 41 and 14, 0.5 % |
| HPA\* on unit maps up to 14 × 14 | 6.7 % longer than the best on average, 3 times at worst. On weighted ground there is no bound |
| fringe search on 60 × 60, against A\*'s expansions | 8 to 12 visits for each on unit cost, 80 to 100 on costs of ¼, ½, 1 and 3. The same in f32. 1.1.0 calls it more cache-friendly than A\*; it is far more work |
| costs of 10³⁰ beside 1 | the path is legal, and dearest where it must be; past such a cell f64 no longer tells short from long. An infinite cost keeps every search out of a cell, but makes no wall: paths pass between two that touch at a corner, and sight goes through. To close a cell, set it not walkable |

**What it does not cover.** The bits: no row of the corpus comes from the model yet, each module's part writes them. Constructors,
refusals, messages and JSON of these modules are in their own parts too (M2, M3).

**Changed in the solvers**: the judge of a flow field returns by how much an arrow is worse; components are parted by infinite costs;
and an any-angle path is measured over the ground it runs through. Each has a second method. `truth_check.py`: 20 checks, 78,294 cases, 62 of
62 planted faults caught.

## P4 — the conflict sweep, the navmeshes (M0 part 4b, 2026-12-22)

`model/plane.py`, `mesh.py` and `smooth.py` hold the port's own algorithms for `triangulate`, `mesh`, `offmesh`, `smooth` and `corridor`:
everything but what an agent's radius does, which is part 4c. `sweeps/mesh.py` judges them: **50,334 cases, 0 wrong**, and none at three
other seeds. With the grids it is 264,713 cases in about a minute. The scenes are stars, staircases, combs, spirals and needles, and plans
of rooms with doors in the middle of walls; up to 10⁶ from the origin, and from 10⁻⁵ to 10⁴ in size. Points lie inside, on corners, on
sides, a hair beside them and off the mesh.

**Each of the 20 new repairs is needed** (`--undo`): 38 with the grids'. As 1.1.0 computes, about 11,000 of 50,200 answers are wrong; the
cases seek out edges, so that is no rate for a real map.

**The audit's findings.** M3, M6 to M9, M11 to M13, M16 to M18, M20 to M23 and M25 to M29 are confirmed, and M24 for `random_point`
([ADR 005](../adr/005-port-api-divergences.md) rows 17, 18, 22 and 43 to 51). Its published examples come out again under 1.1.0's rules,
and right under the port's. M1, M2, M4, M5 and the erosion half of M24 are part 4c; M10, M14, M15 and M19 are 4d. Two needed more than the
audit said:

- **M16**: coordinates moved to the polygon's first vertex are not enough. The centroid itself must not be moved back, or f64 loses at
  10⁶ what decides between two close ways, and the search's bound breaks (ADR 006).
- **M28**: in f64 the squared distances to all points of a mesh are equal when seen from 10²⁰ away. The two are subtracted instead.

**New, found by no audit**: the choices E15 to E19 (plan §3.4, rows 53 to 57), since accepted; that `merge_convex`
can join a fan of triangles into a polygon that is not convex (row 52); and that a corner rounded to f32 leaves a long slanted side it
stood on by more than 10⁻⁴, from about 1,000 units out (row 47).

**Readings** of part 3 that this sweep used and found consistent: the walk to an off-mesh link costs what the polygon walked in costs;
polygons and obstacles that only touch do not overlap; a ray along an edge meets it at its ends.

**Measured, for the documentation the modules will carry:**

| What | Measured |
|---|---|
| the string through `find_path`'s corridor, against the shortest way over the mesh | not the shortest for 17 of 330, 0.3 % longer on average and 19 % at worst. The search goes by the middles of polygons, so there is no bound |
| `replan_local`, against a whole new plan | longer in 3 of 651, by 36 % at worst |
| E1, area centroids | another path on 5 of 893 plans of rooms, on none of 667 baked outlines |

**For M4**, limits of 1.1.0 that the port keeps and has to document: a corridor over an off-mesh link has no portals, and its string goes by
way of the polygons' centroids, through walls too; a carver's list of blocked polygons is as old as the last obstacle added or removed;
`funnel_smooth` knows no walls; an outline that crosses itself may still have ears to cut, and is then not noticed.

**Changed in the solvers**: a polygon of infinite cost can be left; paths between points, their ends on borders, and partial paths have
judges of their own; so has whether an outline is simple. Each has a second method. `truth_check.py`: 22 checks, 81,462 cases, 71 of 71
planted faults caught.

**A correction to part 4a**: an assertion in the grids' sweep, that A\* and jump-point search agree, never ran, because it asked whether the
rules were the same object, and the worker processes have copies. It runs now, and holds on all its cases.

## P4 — the conflict sweep, the radius (M0 part 4c, 2026-12-23)

`model/erode.py` holds the port's `erode_navmesh`, and `model/pull.py` its `funnel_portals` and `smooth_path` for an agent with a radius
(E3). `sweeps/radius.py` judges them: **4,295 cases, 0 wrong**, and none at 19 other seeds, or 59 for `smooth_path`. With the grids and
the navmeshes, which got four more cases, it is 269,012 cases in about a minute. As 1.1.0 computes, 1,148 of 3,329 answers are wrong; the
cases seek out walls and narrow places, so that is no rate for a real map. **Each of the 5 new repairs is needed** (`--undo`).

**How it works.**

- **Erosion** takes from each polygon a strip along every wall within the radius, whichever polygon has it, and a fan at every corner the
  ground turns round. What remains is cut into convex pieces, and pieces that make a convex polygon together are joined again.
- **The string** starts as the funnel, with circles for the ends of portals and tangents for directions. It is then pulled taut: a corner
  it does not press on is left out, and one it goes into is put in, also the end of a wall beside the corridor. Where the way is narrower
  than twice the radius the circles are smaller, and the string runs through the middle.
- **The clearance** of `smooth_path` is measured on the finished string, against the walls of the mesh: those near its cells, or all of them, whatever floor they are on, when the agent or the goal lies outside its polygon.

**The audit's findings.** M1, M2, M4 and M5 are confirmed, and the half of M24 that part 4b left ([ADR 005](../adr/005-port-api-divergences.md)
rows 45 and 58 to 61). The published examples come out right.

**New, found by no audit**: `smooth_path` takes portals for walls and does not see the walls beside its corridor (row 62), and eroded
polygons keep neighbours that they no longer meet (row 63). Four choices were the maintainer's, E20 to E23 (plan §3.4, rows 64 to 67), and are taken as proposed.

**What the sweep asks.** Of an eroded mesh: that every piece is convex, on the old ground and off every wall by the radius; that no more
is lost than the arcs explain; and that pieces list each other exactly where they meet. Of a string: that it stays in its corridor, keeps
the clearance it claims, claims as much as the narrowest place allows, is as short as the solver's, and is the same from the goal back to
the start. The meshes are plans of rooms, long streets, halls with pillars, and baked outlines: turned, moved to 10⁶, 10⁻⁵ in size, or
with corners that miss each other by a hair.

**For M4**, limits that the port has to document:

- What is narrower than 10⁻⁴ is neither a wall nor a gap, because the borders of a mesh may be that far apart: two polygons that are joined
  have a border wherever they are so near, also with a shut room or a closed sliver between them. A mesh not much larger than that must have
  its corners meet exactly, each with a corner and none in the middle of a neighbour's side, and no place so narrow between two polygons that
  are joined; then it is eroded exactly.
- A radius smaller than the looseness of a mesh has no effect that can be told from it. A clearance that falls short by no more than the
  looseness counts as the radius.
- A string's arcs stand outside the circles by up to 1.96 % of the radius, so it is longer than the shortest by up to that share of its
  arcs.
- An agent that already stands nearer to a wall than its radius gets a string whose clearance is no more than where it stands.

**Changed in the solvers**: a string can be asked for among all the walls of a mesh, and not only through portals; the narrowest place of a
sleeve can be asked for; an eroded mesh is judged with doors that are shut and with an allowance for loose corners. `truth_check.py`:
24 checks, 81,582 cases, 81 of 81 planted faults caught.

## P4 — the conflict sweep, meshes in space, in tiles and in layers (M0 part 4d, 2026-12-24)

`model/mesh3d.py`, `tiled.py` and `multilayer.py` hold the port's own algorithms for `mesh3d`, `tiled` and `multilayer`. The search is the
flat mesh's: `model/mesh.py` was split so that all four share it, and gives the same answers as before on all its cases.
`sweeps/families.py` judges them: **78,294 cases, 0 wrong**, and none at 16 other seeds. With the others it is 347,306 cases. As 1.1.0
computes, 23,186 of 77,498 answers are wrong; the cases seek out creases, borders and far places, so that is no rate for a real map. **Each of
the 6 new repairs is needed** (`--undo`): 49 with the others. So are 11 of the older ones, by these modules alone.

**How it works.**

- **In space** everything of a polygon is taken from its first vertex, in f64. Two tests say whether a point is on it: straight above or below,
  by exact signs on the ground plan; and its foot, at right angles to the plane. No exact sign of hisab's decides the second, so a number that
  f64 cannot tell from 0 counts as 0 there. What f64 may be off by is stated for each side, from the two factors and the products each is made
  of, and the sweep holds it to the exact value on corners of any scale.
- **In tiles** nothing is moved to world coordinates before it is returned. A position goes into a tile's coordinates by one rounding, which may
  not take it across the border. The distance of two centroids is taken from the farther one's side, with whole tiles between.
- **In layers** a connection costs what it says. The bound of the search takes in connections that are cheaper than the ground they pass over.

**The audit's findings.** M10, M14, M15 and M19 are confirmed ([ADR 005](../adr/005-port-api-divergences.md) rows 68 to 71). Two needed more
than the audit said:

- **M14**: it proposed to correct the quotient by the tiles' stored origins. Those are rounded themselves. The sign of x − k·size decides, as
  for grids (row 27).
- **M15**: trying the neighbour when a position is on the border is not enough. A tile's ground may reach over its border, so the tiles about it
  are asked whenever its own tile has no polygon with the position inside.

**New, found by no audit**: a connection between layers leads into closed ground (row 72), and the order of the connections between tiles tells
what was loaded when (row 73). One choice was the maintainer's, E24 (plan §3.4, row 74), since accepted.

**Measured, for the documentation the modules will carry:**

| What | Measured |
|---|---|
| the tile that has both points is searched by itself first, as documented, against the cheapest path over all tiles | dearer for 137 of 8,430 at cost 1 everywhere, half of them by 19 % or more, and 3.6 times as dear at worst. With costs near 0 beside it there is no bound |

**For M5**, limits that the port has to document, and notes for the modules:

- A side within 5 % of a tile of the border counts as on it, as 1.1.0 documents. So ground thinner than that along a border is passed over by
  the polygon behind it, **even where its cost is infinite**: in 350 of 11,775 random worlds, which have such strips on purpose.
- Ground that reaches over its tile's border by more than a whole tile is not found from there.
- In space a point that is outside a polygon by no more than f64's noise counts as on its side: 10⁻¹¹ at coordinates of 5·10⁴. On the ground plan
  the signs are exact.
- A random point at the tip of a needle may be on no polygon, where none of the f32 points about it is. It is within an f32 step of the ground.
- A failed bake in `rebake_tile` should leave the tile as it was (as E18 and E19 have it). A tile size that is not positive and finite is refused.
- A connection's f32 cost stays in the JSON, but the search takes the f64 distance. Layers are written in the order of their ids. `null` for a
  polygon's infinite cost is read as for grids (row 24).
- A polygon whose id is not its index can be neither entered nor left, as in a flat mesh; that holds across tiles and layers too.

`mesh3d` has the ones that concern it since M5 part 1, in its comments. The others are for `tiled` and `multilayer`.

**Changed in the solvers**: the centroid of a polygon in space, the polygons a point is on, and paths over ground in space, over tiles and over
layers have judges of their own, with the near tile or layer first; and nothing leads into ground of infinite cost. Each has a second method.
`truth_check.py`: 25 checks, 81,986 cases, 93 of 93 planted faults caught.

## P4 — the conflict sweep, steering, ORCA and crowds (M0 part 4e, 2026-12-24)

`model/steer.py` holds the port's own algorithms for `steer`, `steer3d` and `blend`, `agent.py` those for `follow`, `agent` and `formation`,
and `rvo.py` those for `rvo` and `crowd`. `sweeps/motion.py` judges them: **76,222 cases, 0 wrong**, and none at six other seeds of all of it,
nor at nine more of the velocities and the crowds. With the other families it is 423,528 cases. As 1.1.0 computes, 33,101 of 74,186 answers are
wrong; the cases seek out far places and planes that are almost parallel, so that is no rate for a real game. **Each of the 9 new repairs is
needed** (`--undo`): 58 with the others. So are 4 of the older ones, by these modules alone.

**How it works.**

- **Steering** takes everything from the agent, never by way of the world: a target is where it is from the agent. So the answer does not depend
  on where the map lies.
- **A half-plane** is a unit normal and an offset. The search has RVO2's steps. Two planes are parallel when their normals
  agree, or are opposite, to within 2⁻⁴⁸, which is what rounding may leave between equal ones, and no others are: where f64 cannot tell, either
  answer breaks the planes by no more than f64 is off. When no velocity keeps to all planes, the one that breaks them least is found as RVO2
  does. A second search then takes the nearest to the preferred, with every plane eased by that much and 2⁻³⁰ of its own size: of its offset and
  the velocity, or of the speed limit where that is less.
- **An agent** moves by the f32 velocity that a caller can read, and its position is an f64.
- Two fallbacks remain in the search, for an answer that rounding might deny. In 2.2 million problems neither ran.

**The audit's findings.** S1 to S6 and S9 to S21 are confirmed ([ADR 005](../adr/005-port-api-divergences.md) rows 75 to 85). S7 is the choice
E9, and the model has it as proposed: one neighbour at 0.1 m, 1 m or 4.9 m gives a push of `max_force`. S8 is E7: `evade` is as it was.

**New, found by no audit**: a formation read from a file may have a `forward` of any length (row 86), and a time step that is not finite
destroys every position (row 83).

**Measured, for the documentation the modules will carry:**

| What | Measured |
|---|---|
| walks of 20 m past one to three rocks, 900 worlds, `max_speed` 3 and `max_force` 10 | with the ray 879 arrive, and 58 go into a rock, by 0.53 m at most. With 1.1.0's box 865 and 32, by 0.11 m |
| the same with `max_force` 3 | all arrive with either. With the ray 144 go into a rock, with the box 208 |
| 60 agents that all go to one spot, 4 s | the port is over the speed limit by 7·10⁻⁸ m/s, 1.1.0 by 0.49 |

So **the documented ray lets a fast-turning agent clip rocks more often than the box did**, and a slow-turning one less often. An `Agent` is a
point; who needs room adds it to the obstacles' radii.

**For M7**, limits that the port has to document, and notes for the modules:

- Rocks can hold an agent off: with `max_force` 10, 21 of the 900 had not arrived after 30 s with the ray, and 35 with the box.
- Of two obstacles that the ray enters at the same distance the first in the list counts, also when the agent is inside both.
- Two agents that would meet on one spot just as the horizon ends have no shortest way out. They take a leg of the obstacle, the right one when
  dead ahead, as RVO2 does.
- The order of a hash cell's agents decides only the bits: in 2,400 random velocities no answer moved with it by more than 1 mm/s.
- A density cell needs the sign of x − k·size only from k = 2²⁹ on. Below, the border is an exact f64, and the quotient does not round up to it.
- `separation` returns a mean push of 2⁻²³ or less as it is, as 1.1.0 does: neighbours that balance each other give next to nothing.
- A slot on a circle takes the bits of its index in reverse, as a u64. From index 2 on the top bit can be set, so an i64 of them is
  negative: the port has to turn it into an f64 without its sign.
- Radii below 0 are not refused, as in 1.1.0; a NaN radius makes an agent nobody's neighbour.

**Changed in the solvers**: an agent's tick, and a judge for a velocity among half-planes, which says how much too fast it is, how much more it
breaks them than it must, and how much farther it is. Each has a second method. `truth_check.py`: 26 checks, 82,486 cases, 103 of 103
planted faults caught.

## P4 — the conflict sweep, baking and voxels (M0 part 4f, 2026-12-24)

`model/bake.py` holds the port's own algorithms for `region_mesh`, `collider_nav` and `heightfield`, and `model/voxel.py` those for `voxel`.
`sweeps/baking.py` judges them: **25,157 cases, 0 wrong**, and none at four other seeds. With the other families it is 469,508 cases.
As 1.1.0 computes, 4,147 of 23,700 are wrong. **Each of the 13 new repairs is needed** (`--undo`): 71 with the others. So are 7 of the older
ones, by these modules alone. Carving (E2) was already modelled and judged in part 4b.

**How it works.**

- **A heightfield** is filled as in 1.1.0: each triangle is cut to the cells in f64, counted from the grid's corner. New is that a span keeps its
  exact top. Steps, climbs, erosion and the air over a floor go by that, and the whole voxels serve only to say what is solid and where the air ends.
- **A cell against a collider** is a square against a shape, by their distance. The square is taken 10⁻⁴ of a cell smaller on each side: 100 cells
  of 0.1 are not 10 in f32, and a box drawn along a side would close the cells beyond it. A wall without a thickness on a side does close the cells on both, since 2.0.1, but only where both are clear otherwise (ADR 005 row 177).
- **The mesh of cells** is 1.1.0's, step for step. Which cells belong together is decided by whole numbers, so only its corners are rounded.

**The audit's findings.** All 24 are confirmed ([ADR 005](../adr/005-port-api-divergences.md) rows 20, 21 and 87 to 101). H1 and H3 left a
choice each, E25 and E26 (plan §3.4), since accepted.

**New, found by no audit**: a slope limit below 0 or past π is read through its cosine (row 89); the lowest floor of a scene counts one voxel too
high (row 88); a NaN collider, and a box whose corners are the wrong way round, can block cells (row 104).

**Held against 1.1.0's own tests**: 18 scenes from the tests of `heightfield.rs` (walls, stairs, cliffs, boxes, ceilings, holes) were run through the
model, and all come out as the tests say, with the repairs and without. So neither E25 nor E26 changes one. The rule that E5 replaces
has a test of its own, `erode_walkable_matches_the_radius_window_rule`. M6 ports it with the new rule.

**Measured, for the documentation the modules will carry:**

| What | Measured |
|---|---|
| how much of the ground an exact radius costs: 120 bakes, cells of 0.3, a box on a floor | the mesh begins at 1.00 to 1.69 radii from the box, 1.17 on average, as whole cells are kept or not. 1.1.0's begins at 0.16 to 1.09 |
| walls of 0.05 to 0.45 m across a room, cells of 0.5 | none is walked through; with 1.1.0 96 of 200 are |

**For M6**, limits that the port has to document, and notes for the modules:

- A curb or a thin wall that is no higher than `max_climb` is stepped over, wherever it stands (E25).
- The JSON of a span gets the key `top` (E26). `model/jsontext.py` knows 1.x's keys only, so M6 adds it there first, and tests three documents: one of
  1.x, one with the key, and one whose tops are all voxel edges, which must have 1.x's bytes.
- One surface a cell: the lowest walkable one. A floor below another hides it, as in 1.1.0.
- What a triangle reaches over the side of a cell by less than 10⁻⁴ of it may count or not. A wall that stands on a side is in both cells.
- Cells smaller than the step between two f32s where the map lies have corners that fall together, and their polygons have no area.
- `mark_walkable_from_triangles` needs all triangles in one call, with the same slope for all.
- A cell is open or not by its whole square, so a doorway needs its width and up to one cell more.

**The bound for the closed forms** is fixed at 2⁻⁴⁸ ([ADR 006](../adr/006-two-gates-truth-and-bits.md)). Before, the sweeps of the navmeshes and of
motion had allowances of their own, from 2⁻⁴⁰ to 2⁻⁵⁰. All judge by the one number now, and the values are compared before they are stored, where
f32 would hide what f64 did. `sweep.py` prints the share of the bound that each form uses:

| Closed forms | At most, of the bound |
|---|---|
| seek, flee, arrive, in the plane and in space; `steer_to_slot` | 0.06 |
| pursuit, evade, wander, cohesion, alignment, `avoid_obstacles` | 0.03 |
| separation | 0.04 |
| blends | 0.02 |
| centroids; normals in space | 0.07 |
| distances of two centroids, in the plane, in space and over a tile's border | 0.08 |
| the distance over 26 neighbours | 0.07 |

**Changed in the solvers**: squares larger or smaller than a cell, negative radii, what a triangle fills in voxels, which tops can be stood on,
erosion with a climb, and meshes whose cells are not all linked. Each has a second method. `truth_check.py`: 27 checks, 83,873 cases,
118 of 118 planted faults caught.

## P5 — the exact orientation sign (M0 part 4g, 2026-12-24, hisab 3.6.0)

**Does it hold from several threads?** Yes. `scripts/probes/p5_orient.cyr` takes the sign of 16,384 triples alone, and then four times more
with eight threads at once: 81,920 signs on each of the three targets, **0 differ** from `p5_model.py`, which decides the same triples in
fractions. NaN and ±∞ are refused in each of the six places. The control gives the threads one scratch in common, and wrong signs appear at once:
128 to 154 of 65,536 on x86_64 ELF, 2,868 to 3,136 on aarch64 (qemu) and 120 to 159 on PE (wine), three runs of each.

The triples are of eight kinds, 2,048 of each, so that every tier of the function decides more than 1,000:

| Triples | Filter | Certificate | Expansion | Integers | A plain f64 is wrong for |
|---|---:|---:|---:|---:|---:|
| within ±1024 | 2,048 | | | | 0 |
| corners of cells | | 2,048 | | | 0 |
| put on a line, f32 | 2,048 | | | | 0 |
| scales far apart, f32 | 2 | | 2,046 | | 2,039 |
| a far map | 1,351 | 697 | | | 0 |
| beyond f32 | | | | 2,048 | 2,048 |
| put on a line, f64 | 394 | | 1,654 | | 616 |
| products below f64 | | | | 2,048 | 2,016 |
| **ns a call** | **22.0** | **93.0** | **374.3** | **3,171.8** | |

**What does it cost in the loops?** A call for each sign makes a containment test 3.5 to 6.5 times as long, and a whole mesh search 1.5 times. The
form below brings that to 1.2 to 1.7, and to 1.06 for the search. ns for the loop, and how many times the plain f64 form, which can be
wrong:

| Loop | Signs | Left by the filter | Plain f64 | The form chosen | The filter alone | A call for each |
|---|---:|---:|---:|---:|---:|---:|
| containment, a round polygon | 1,070 | 0 | 7,089 | 8,346 (1.18) | 8,263 (1.17) | 24,645 (3.48) |
| containment, polygons on cells | 224 | 68 | 1,688 | 2,791 (1.65) | 8,967 (5.31) | 11,014 (6.53) |
| triangulation, a round polygon | 477 | 0 | 3,493 | 4,927 (1.41) | 5,060 (1.45) | 11,970 (3.43) |
| triangulation, a polygon on cells | 481 | 41 | 3,558 | 5,438 (1.53) | 9,065 (2.55) | 15,027 (4.22) |
| string pulling, round | 145 | 50 | 1,443 | 2,246 (1.56) | 6,562 (4.55) | 7,622 (5.28) |
| string pulling, on cells | 129 | 38 | 1,190 | 1,829 (1.54) | 5,120 (4.30) | 6,154 (5.17) |
| mesh search, 10 polygons | 35 | 0 | 1,118 | 1,181 (1.06) | 1,194 (1.07) | 1,759 (1.57) |
| mesh search, 100 | 305 | 0 | 10,718 | 11,334 (1.06) | 11,410 (1.06) | 15,758 (1.47) |
| mesh search, 500 | 1,505 | 0 | 52,720 | 55,706 (1.06) | 55,857 (1.06) | 77,248 (1.47) |
| mesh search, 1,000 | 3,005 | 0 | 104,913 | 110,974 (1.06) | 111,114 (1.06) | 153,828 (1.47) |

**Decision: the form for every sign in a loop** (`scripts/probes/p5_sign.cyr`, the default form):

1. The two products and their difference in f64, `#inline`. Where the difference is more than 2⁻⁵⁰ of the sum of the products' sizes, plus the
   least normal number, its sign is right. The least normal covers products that lose their digits below f64's range.
2. What is left is first asked for the zeros that need no arithmetic: three points on one upright or level line, or two that are equal. Meshes
   made of cells are full of these, and without this step they cost the call: 5.3 times instead of 1.7 for containment.
3. The rest goes to `orient2d_sign`.

It gives the exact sign on all 16,384 triples on three targets. In the benches' scenes no sign gets as far as the call.

## P6 — what the port will cost (M0 part 4g, 2026-12-24, cyrius 6.7.24)

`scripts/probes/p6_loops.cyr` holds the inner loops of the 55 benches on the benches' own scenes: the port's algorithms, with every repair, as
the model has them. Each of its 61 loops gives the same digest as the model on x86_64 ELF, aarch64 (qemu) and PE (wine), so what is timed is the
real work.

**How it was timed** (`run.sh --timing`): fifteen processes of each program in turn, on one pinned core of a Ryzen 7 5800H; a figure is the least of
the fifteen, less the floor of 2.9 ns a call. One thread of other work ran on the host. The median process is 1.06 times the least at
the median loop and 1.08 at the worst, and P1's A\* loop took 250.4 ns where 250.7 is on record. Two earlier runs, on a busier host, are not used.

**The forecast.** Of the 34 benches that are run whole and have a usable Rust time, the port takes **0.2 to 7.5 times Rust's, and 2.4 at the
median**. The benches that search a grid take 1.5 to 3.3. How to read it:

- *run* is the bench's whole work in one loop. *Counted* is a price for each step, measured in another loop, times the steps the model counts.
  Held to loops that are run, those prices give 0.76 to 1.00 of the real time, so a counted row is likely to be low.
- *part* leaves out what the row names, so its figure is a lower limit and no forecast. `steer_seek` is the exception: it is timed by `arrive`,
  which does more.
- No row has the checks of arguments, nor the building of the result. The Rust column is criterion's estimate from another day,
  and the forecast is a least time, which also makes it look a little better than it is.
- ¹ and ² are the unusable baselines of [the benchmark record](../benchmarks-rust-v-cyrius.md).

| Bench | Rust 1.1.0 | Forecast | Times Rust | How |
|---|---:|---:|---:|---|
| `grid_astar_10x10` | 1,099 | 2,030 | 1.8 | run |
| `grid_astar_50x50` | 5,652 | 13,754 | 2.4 | run |
| `grid_astar_100x100` | 12,782 | 31,358 | 2.5 | run |
| `grid_astar_50x50_obstacles` | 35,027 | 84,943 | 2.4 | run |
| `jps_50x50` | 13,673 | 43,883 | 3.2 | run |
| `jps_100x100` | 52,261 | 172,003 | 3.3 | run |
| `jps_50x50_obstacles` | 10,278 | 22,421 | 2.2 | run |
| `theta_50x50` | 44,595 | 81,206 | 1.8 | run |
| `theta_50x50_obstacles` | 121,440 | 212,393 | 1.7 | run |
| `flow_field_20x20` | 21,078 | 38,292 | 1.8 | run |
| `flow_field_50x50` | 168,580 | 314,703 | 1.9 | run |
| `navmesh_path_10_polys` | 424 | 1,181 | 2.8 | run |
| `navmesh_path_100_polys` | 2,537 | 11,334 | 4.5 | run |
| `navmesh_path_500_polys` | 13,131 | 55,706 | 4.2 | run |
| `navmesh_path_1000_polys` | 29,097 | 110,974 | 3.8 | run |
| `navmesh_bake_square` | 1,426 | 134 | 0.1 | part: the table of edges is left out |
| `navmesh_bake_l_shape` | 2,486 | 591 | 0.2 | part: the table of edges is left out |
| `triangulate_20gon` | 661 | 4,927 | 7.5 | run |
| `funnel_smooth_20_points` | 69.0 | 283 | 4.1 | run |
| `steer_seek` | folded | 23.1 | — | part: `arrive`, which does more |
| `steer_arrive` | folded | 23.1 | — | run |
| `avoid_obstacles_10` | 22.6 | 132 | 5.8 | run |
| `agent_tick` | 33.1 | 41.5 | 1.3 | run |
| `rvo_step_20_agents` | 8,732 | 16,289 | 1.9 | run |
| `crowd_step_20_agents` | 9,612 | 16,289 | 1.7 | part: the density cells are left out |
| `grid_astar_batch_100` | 821,090 | 1,878,240 | 2.3 | run |
| `hpa_200x200_batch20` | 1,526,000 | 3,194,799 | 2.1 | counted: cells, steps checked, nodes |
| `hpa_build_200x200` | 5,192,500 | 7,655,355 | 1.5 | counted: cells |
| `astar_200x200_batch20` | 58,492,000 | 133,080,509 | 2.3 | run |
| `lazy_theta_50x50` | 11,622 | 23,852 | 2.1 | counted: cells, sights |
| `bidirectional_50x50` | 6,892 | 14,709 | 2.1 | counted: cells |
| `fringe_50x50` | 7,709 | 13,754 | 1.8 | counted: cells |
| `weighted_astar_50x50_w2` | 7,391 | 15,277 | 2.1 | run |
| `connected_components_50x50` | 146,590 | 111,926 | 0.8 | run |
| `query_object_50x50` | 7,628 | 13,754 | 1.8 | run |
| `dstar_compute_50x50` | 2,512,400 | 3,819,568 | 1.5 | run |
| `dstar_replan_50x50` ¹ | 2,233,000 | 3,787,825 | 1.7 | run |
| `navmesh_path_costs_100` | 2,682 | 11,334 | 4.2 | run |
| `navmesh_path_filtered_100` | 3,477 | 11,334 | 3.3 | run |
| `navmesh_path_carved_100` | 2,871 | 11,334 | 3.9 | run |
| `navmesh_to_bytes_100` | 1,648 | 2,054 | 1.2 | run |
| `navmesh_from_bytes_100` | 10,930 | 2,513 | 0.2 | run |
| `navmesh_random_point` | 18.1 | 131 | 7.2 | part: three passes over four corners |
| `erode_navmesh_20` | 3,621 | 69,405 | 19.2 | part: signs and cuts of another method |
| `rvo_step_100_agents` | 126,070 | 457,612 | 3.6 | run |
| `blend_weighted_8` | 8.2 | 52.3 | 6.4 | run |
| `formation_slots_20` | 143 | 344 | 2.4 | run |
| `influence_stamp_circle` ² | 610 | 1,905 | 3.1 | run |
| `influence_decay_100x100` ² | 733 | 1,877 | 2.6 | run |
| `collider_nav_20x20` | 28,682 | 135,415 | 4.7 | part: the polygons are left out |
| `heightfield_bake_20x20` | 139,810 | 162,073 | 1.2 | part: spans and polygons are left out |
| `heightfield_bake_obstacles` | 278,960 | 607,365 | 2.2 | part: spans, erosion and polygons are left out |
| `tiled_path_8x8_tiles_long` | 323,770 | 114,074 | 0.4 | part: polygons and signs; finding a tile is left out |
| `tiled_path_32x32_tiles_short` | 3,532 | 9,156 | 2.6 | part: the same |
| `partial_path_50x50_blocked` | 274,800 | 733,448 | 2.7 | counted: every cell twice |

**What it decides**, all of it in how the port is written, and none of it in what it answers:

- **D1 stands** (f32 data, f64 evaluation). A\* that runs in f64 is no slower than the same in f32: 0.83 times on the open grid and 0.88 in the maze. The
  cause was not looked for. ORCA's pair loop takes 1.24 times as long when its planes are kept in f32, and 1.04 when they are kept in f64,
  as the port keeps them.
- **Records with `#inline` casts stay everywhere**, as P1 has them. No loop is kept in raw loads.
- **Search buffers are filled in vector lanes** from 256 words up: 15,277 ns for the costs and the marks
  of a 200 × 200 grid, against 46,438 a word at a time.
- **Influence maps decay in vector lanes** (`f32v_mul`): 1,877 ns for 10,000 cells against 17,737. The product of two f32s is exact in f64, so this is the
  same single rounding, and the digests are equal.
- **A collider's border asks whether an edge touches a cell**, not how far away it is: 98,500 ns against 511,398. The distance is needed only for
  an agent with a radius.

**The watch list for the modules**: `triangulate` (7.5), `blend_weighted` (6.4), `avoid_obstacles` (5.8), paths on a mesh (2.8 to 4.5), `rvo_step`
with 100 agents (3.6), and erosion, whose method is another one: 19 times already for its signs and cuts.

**A trap found on the way**: `f32_from(n)` narrows the bits of an f64. Given an integer it returns 0, and nothing warns. An integer becomes an f32
by `f32_from_i64(n)`, bound to a variable of type f32. The model's digests showed it in two loops.

## The audit of 2.0.0 (2026-12-27)

What the repairs of the audit were tried with and what limits stay, part by part. The findings and what became of each are in the [audit's record](../audit/2026-12-27-audit-2.0.0.md). Times were taken on a
busy host, both builds in turn: they compare, and are no figures for the [benchmarks](../benchmarks-rust-v-cyrius.md). `2.0.0` is the released tree; counts of 1.1.0 are the model's with 1.1.0's rules.

### Strings of a point, and corridors

**The string of a point along walls (2.0.1).** Two auditors found that the funnel takes an end on the line of its other side for one that has crossed. The string then turned at whichever end was held, which can be the far end of a door in the wall's line. P4 had not seen it: its plans move the walls by random amounts, so that two doors seldom lie on one line, and `strung` finds one case only at seed 7. Both auditors tried a repair. Judged by an exact shortest string over ends of portals, on 20,000 sleeves of convex whole-number cells, 2.0.0 was wrong 962 times, the first repair 24 times and the second 771 times; what they missed were agents on their own door and ends on its line. The rule that is in has two halves. An end on the other side's line has not crossed it when both lie ahead, nor when the funnel is half a turn wide; and once both ends lie ahead on one line, the string turns at the nearer. It gave 0 wrong on every kind of way that does not turn back: triangles, convex cells, flat cells, portals that are there twice or have no width, rooms with shut doors, and ends on sides, on corners and on their own door's line. A simpler rule, in which only a strict crossing counts, is as exact on these, but passed portals by far more often where portals belong to nothing. The new sweep `aligned` holds the rule: 0 wrong at nine seeds, 184 of 5,184 without it. On 36,005 strings over meshes that the model bakes from whole-number outlines, 40 % of them with an agent that has been moved, 0 are too long, where 207 were. A reviewer's own judge, written without a look at this one, found 0 wrong on 49,800 sleeves and 45,000 strings over baked meshes. The truth's own solver was held to its second method, a bound from below, on 3,002 such sleeves with no difference, and `truth_check.py` asks some of them each time. `judge_line` had taken a detour from a place to itself for right, since it divides by a length of 0; it does not any more.

**A wall that stands at an angle (2.0.1).** A second hunter turned the house of the far door by each tenth of a degree. The string went to the door's far end at 1,892 of 3,600 angles, where 2.0.0 had 1,900. On such a floor the corners of one wall are on a line only as far as f32 can tell. So an end of a door can lie a hair behind the door before it, the way turns back by that hair, and exact signs follow it. Baked floors have this too, in about one of 4,100 random worlds. No sweep had seen it, since `aligned` has whole numbers only.

The funnel now takes what is within a hair of a line for on it, but only on a way on which some end lies on the wrong side of the portal before or behind it. All other ways keep exact signs. With a hair everywhere the string gets too long on ordinary floors 10⁶ from the origin: a verifier counted 7, 6 and 4 wrong of about 525 in `strung`.

How wide the hair has to be was tried over rooms of whole numbers turned by an angle, in several places and sizes, against the exact shortest string of the floor before it was turned. What rounding can make, 2 · 2⁻²³ of the largest coordinate, is enough where rounding alone moves corners, but left 232 of 5,004 strings too long where the corners of neighbours are up to some 8·10⁻⁵ apart. 10⁻⁴, by which borders may be apart, was right there, and left 164 of 3,002 too long in rooms 10⁻⁴ large. The most that the way itself turns back by tells the scale, but other ends can be off by more: 4, 8 and 16 times as much left 6, 3 and 4 of 40,000, and 64 times left none. So the hair is 64 times that, at least what rounding can make and at most the slack of borders.

A first form chose the nearer of two ends by a sign that is right only on one line exactly. The sweep found that when the gaps lay along one axis of the floor alone; the nearer end is told by its distance now.

The new sweep `at_an_angle` gives 0 wrong at 67 seeds, of which the last sixty hold 191,352 strings. Without the rule `line_by_hair` 190 of 6,912 strings of `smooth_path` are too long. Doors in one wall with hairs of mixed sizes: 0 of 60,000, and 25,649 without the rule. Round 1,037 gentle curves of 5 to 24 portals that turn back by a hair somewhere, the string was never longer than the shortest by more than 0.4 hairs, and passed no portal by more than about one; longer curves showed more (below).

The hair is worked out once for a way, and only when a sign is so near that it could matter. Through 40 portals, before and after: 2.38 and 2.26 µs straight on, 3.20 and 3.11 with a bend at each, 19.1 and 17.4 on a curve, 2.61 and 2.54 along a straight wall, 3.21 and 5.04 along a turned one. The whole of `raasta_path_corridor_smooth_path` through 40 rooms takes 30.5 and 30.4 µs along a straight wall, 28.1 and 30.0 along a turned one.

**In front of a door, round long bends, and through narrow strips (2.0.1).** A third look found three faults that the hair had brought in. No sweep had seen them: agents stood on whole numbers only, no curve had more than 24 portals, and no portal lay nearer to the next than a hair. For an agent half a hair to a hair and a half in front of a door, that door is almost half a turn wide, and the string went to its far end and back: 23,474 of 150,407 strings through a house at every angle, where 2.0.0 had 73,121. A new end that was wider by less than a hair took the place of the last one, so that hairs added up: along a road of 4,000 pieces round a bend of the radius 10,000 the string went 7.7 deep into the wall. And an end within a hair of the bend lay on every line, so that through strips narrower than that the string hopped along the wall, 39.98 long where 28.28 is right.

Five rules mend them, all of them only for a way with a hair. An end on the line of the other side has come over only at the bend itself. An end that is wider by less than a hair leaves the last one where it is. A portal or an end within the hair of the string makes no bend. The first portal behind a bend counts as on one line also when it is seen from behind by up to two hairs, one for what the string may be short of the portal before it and one for what the way turns back by. And where the near end of a later door would leave out the door at which the line began, the string goes by that one first. To make both strings, by the hair and by exact signs, and keep the better was tried and is worse: a way can need the hair at one end and have a long bend at the other, and 14 of 958 made-up ways stayed too long.

The new sweeps `in_a_door` and `long_bends` give 0 wrong at ten seeds; at four of them the model as it was had 15 of 19,648 and 164 of 2,368 wrong. The truth of the bends is told from the corners of the inner wall alone. Of 20,000 random ways through doors in one wall 0 are too long and 1 passes a portal by, where 41 and 51 were, and 9,374 are too long by exact signs. The hardest test is 5,681 ways with a hair, put together of strips, bends, corners and doors from one hair up: 7 are too long and 11 pass a portal by more than a hair, where 45 and 644 were, and 830 and 106 by exact signs. Seventy-two single changes of the new lines were tried against the golden rows, the suites and the fuzzer: 60 are caught, and of the other twelve ten only change the time, or an answer where two numbers are equal to the last bit, and two change nothing that was found.

Through 40 portals the string takes as long as before or less, in µs before and after: 2.27 and 2.27 straight on, 3.19 and 2.38 with a bend at each, 17.6 and 16.9 on a curve, 2.59 and 2.61 along a wall, 5.10 and 5.10 along a turned one, 8.76 and 8.57 through doors in a turned wall. A curve of 10,000 portals that turns back by a hair takes 104 ms again, as one that does not (102), where the string that cut its corners took 23.

**The last leg (2.0.1).** A second reviewer handed `raasta_funnel_portals` a last portal that has a width. The goal is its left end then, and can lie to the left of the funnel. A portal further on would show that by its right end and turn the string, but none comes, and 1.1.0 and 2.0.0 went straight on, through a wall if need be. No sweep had seen it, since every one of them ends in a portal without a width, as `raasta_extract_portals` makes it. The first cure tried was the goal once more as a portal of no width behind the last. The truth found nothing wrong with it on ways that do not turn back. But of the 98 golden rows that it changed, all of portals that belong to nothing, 69 were strings that came to every portal already, and each of these got longer. The rule that is in asks first whether the straight leg really passes by the portal that holds the funnel's left side, with exact signs, and only then turns at that portal's left end. It changes 31 rows, whose strings all passed a portal by before; 28 of them now come to all, 9 as the shortest. On ways that do not turn back both forms are exact: `aligned` and `sleeves` now ask for strings to a portal's left end, from a point and from a portal with a width, with 0 wrong at five seeds, and 445 of 4,203 and 54 of 4,289 wrong without the rule. The reviewer's judge, on 6,000 other strips, finds 0 of 2,997 with a wide last portal that pass one by, where 2.0.0 has 301. The rule holds for a goal without a width too, which only a way that turns back can bring beside the funnel: of 8,000 lists of portals thrown anywhere 1,269 strings pass a portal by, where 2.0.0 had 1,702.

**Room for the string, and its time (2.0.1).** The new rules can turn at an end of the last portal too, which the old one never did. So a string through n portals of which the first and the last have a width can have n + 2 points: one end of the first, a bend at each, and the last one's left end. The first form of the repair kept room for n + 1 and wrote 8 bytes past a new block. Suite and fuzzer had not seen it, since both used one buffer again and again, which had grown before; a reviewer did, by counting points. The suite now has such a string in a new buffer, and the fuzzer begins each case of any portals with one. The form is rare: 13 of 120,000 random lists. The first form also took about a third longer where a string bends at every portal, for behind a bend it asked two exact signs whose answer is always 0. They are left out now, by the address of the end. Through 40 portals, for 2.0.0 and the last form: 3.58 and 3.26 us with a bend at each; 3.49 and 3.21 us with two up and two down in turn; 3.77 and 2.69 us for doors in one wall; 2.63 and 2.67 us straight on; 1,000 portals on a curve 21.1 and 21.2 ms (middle of 9 runs, the builds in turn). To compare coordinates in place of addresses was as fast at the bends, and about 5 % slower on a curve of 1,000 portals.

**A corridor that leads back (2.0.1).** `replan_local` kept what lies behind the agent whenever the new way began in its polygon, also when that way went back through it. The sweeps and the fuzzer had looked for repeats only from the agent's place on. They look at the whole corridor now, and the sweep `turned_round` shuts the polygon ahead of an agent on its way: without the rule 91 of 595 corridors have a polygon twice. The fuzzer did not reach the case until its agent walked on before the square ahead shut. A reviewer found that no check saw it when the polygon in which the new way begins was forgotten, which shows only in a corridor that was laid through one polygon twice; the suite has one now.

**Limits that stay.** A way that turns back through a portal by more than a hair has a string that can be longer than the shortest, or that passes a portal by. A search makes ways that turn back by a hair only, where rounding or a gap between polygons has moved a corner, and these are allowed for (above); `raasta_path_corridor_new` and a document can bring in others. On a way with such a hair the string can pass a portal by about as much, at most 0.0001 or a few steps of f32, however many portals there are. Where its rooms are only a few hairs wide, or it runs along a wall only a few hairs off, it can also be longer by some hairs or leave out a door in that wall. Over boards of rooms about 30 % of such ways got the shortest string, and none missed a border in 24,000 tried (counted before the rule for the last leg). The same holds for an agent beyond the first border of its corridor. The funnel starts again behind each bend, so n portals on one gentle curve cost n * n / 2 steps. Where a door lies on the line of the way, the string can have a waypoint at its near end although it goes straight on there; it is as long as before (about 3 in 1,000 whole-number sleeves).

**Planted faults.** Forty-one simple changes of the lines for walls and corridors, each alone, against both suites, the golden rows and both fuzzers: 34 were caught, and the other seven change no answer. Three only ask for a sign that is known to be 0, one sets a field that is written again before it is read, two are tests that decide nothing beside another one, and one is a look that only saves time. A reviewer's own set found the one fault of the corridor that was missed, which is caught now. Thirteen changes of the lines for the last leg, against the suite of `smooth`, the golden rows and its fuzzer: 11 were caught. Of the other two one is a test that only saves time, and one leaves out a place that is written again before it is read.

### An agent's radius

**An agent's radius, for 2.0.1** (`mesh_erode`, and the borders in `plane`). Five faults that only 2.0.0 has, and two running times. Strings with a radius use the same ground, and the mesh family the same borders; both were judged again.

*Slivers.* `raasta_nav_mesh_bake` leaves a needle between two rooms whenever three corners that belong on one line are a hair off it as f32s. Erosion rightly keeps nothing thinner than 2⁻²¹ of the largest coordinate where a wall takes ground. But it asked only the polygons that a polygon lists itself, so the rooms on the two sides of a needle lost each other: 20 of 720 angles of a hall with a room on its side, 56 of 720 at ten times the size, and 26, 21 and 21 of 3,000 random turned floors at three seeds. A piece now goes on from door to door over what was too thin to keep: each door has to lead on where the one before does, and the polygon before it has to list the next. A closed sliver is not passed, nor one on a layer that is neither of the two pieces'. Where part of a sliver is kept, that part is the way. All of these counts were 0 then.

*Corners of slivers that were made one.* Corners of joined polygons that are a hair apart are made one before anything else, since a mesh may be that loose. The first repair let only the ends of two sides with a common border be joined. A review showed that this is not enough: a sliver beside a room can have a second side within 10⁻⁴ of the room's, and joining those ends lays another sliver flat, whose neighbours then have a wall. 736 of 3,185 random strips of five or more triangles were still cut, and the radius was taken along an open door. Now two corners stay apart when any polygon that has one of them would lose a side by it, or its area, or turn over, or cross itself, wherever that polygon is; asking only the polygons beside the two left 278 of the 3,185. In 12,000 random strips none is cut. A crack has no polygon in it and is closed as before. But where a needle keeps two corners apart that belong together, a wall a few steps of f32 long stays between them, and at an inner corner that took the radius away: see *Corners that stay apart*.

*A strip lost on both sides.* Each of two polygons can lose a strip as thin as f32 can tell on its side of their border, and what is left of the two is then two hairs apart, not one. It takes corners that are there twice, a few steps of f32 apart: 3 of 9,000 such floors after the first repair, 361 with 2.0.0, none of 6,000 now. Pieces may be two hairs apart where neither meets any of the other's polygon, and never farther than the radius, since a wall parts them by twice that. Two hairs everywhere was tried and taken back: it linked over a gap that is a wall when the radius is less than a hair, and it added links where pieces were connected already, over which no string goes.

*A wall without length.* An outline that comes back to its first corner by a sum such as −0.6 + 0.2 + 0.2 + 0.2 has two corners 5.6·10⁻¹⁷ apart. Less the polygon's first corner they are one f64, the wall's direction was 0/0, and it took nothing. Directions are taken from the corners as they are stored, which f64 can always tell apart. The model divided by zero there, so no row had asked.

*Sides at an angle.* Two of them could pass for a border when every end was within 10⁻⁴ of the other's line, because the part was measured between points of two lines. Beyond what rounding explains it is measured along the longer side. The first try measured it so always, and that dropped links between pieces far from the origin that do meet; it was taken back. Triangles round a point were eroded as they are and 2¹⁴ times as large, where 10⁻⁴ is nothing: 63 of 1,410 came out differently with 2.0.0's model, and 0 of 1,177 now.

*Time.* Pieces of one polygon were joined again from the first pair after each join. Now only the new piece is tried again, with those before it first, which gives the same order; and boxes are compared before anything else. A hall with 400 doors narrower than the agent takes 0.3 s and not 9.2 s, one with 1,000 rooms 1.1 s and not 8.5 s, with the same results.

**What the sweep asks now.** `slivers` erodes floors of cells at any angle as they are baked; rooms with strips of one to four rows of slivers between them, rectangles or triangles cut at random, some closed, on a layer of their own or behind a shut door; floors with a corner that is there twice but for 2⁻⁴⁸ to 2⁻⁶⁰, or most of whose corners are there twice a few steps of f32 apart; and three floors that were found cut. `smallest` erodes triangles round a point that reach 10⁻⁴ to 3·10⁻⁴. The truth asks in whole numbers that the radius is kept; that pieces are joined where the ground is, also over slivers, and nowhere through a wall; that a straight step over open ground, clear of all walls, has a way, and on baked floors a string; and that nobody gets to what was shut off. No sweep had asked whether a floor stays one: pieces were compared only when their polygons listed each other. With 2.0.0's model 233 of 1,383 cases of `slivers` are wrong and three of its sixteen parts end in a division by zero; 3 of 380 of `smallest` are wrong, and 2 of 526 of `odd_radii`. After the first repair 76 of 1,646 of `slivers` were. Now 0 are, at four seeds: 6,529 cases of `slivers`, 1,525 of `smallest`, 2,685 of `eroded`, 7,127 of `walled`, 2,095 of `odd_radii`, 8,190 of `rounded` and 12,160 of `straits`; at one seed 0 of 73,361 of the mesh family.

Three things in the truth were changed on the way. A link has to be there only where polygons one after the other have a side in common at that place, not where they are merely near each other. All lines along which two pieces meet are looked at, not only the longest. And pieces of two polygons that list each other may be four roundings apart instead of two, because each side may lose two, but beyond two only when no wall is between them.

`smallest` passes over a mesh in which two joined polygons have a gap narrower than 10⁻⁴, or one's corner in the middle of the other's side: about half of what it draws. A sweep that looks away can hide a fault, so those were judged too. Of 395 at four seeds 3 are wrong. The two that were traced have a corner in the middle of a side and are right 2¹⁴ times as large. `slivers` shuts no door in a strip whose triangles have corners in the rooms' sides: of 240 strips with such doors among them 6 kept less than the radius from one. Both are the first limit below.

**Planted faults**: 51 of 53 in the new lines are caught by the golden rows or the suite. The other two change no answer: whether a way over slivers may come back to the polygon it started from, and whether it asks again where it was.

*Corners that stay apart.* Polygons may have each their own copy of a corner. Two copies are not made one when a needle would be spoiled by it, or when a side or a part of the border is so short that a quarter of it is less than their distance. Then a wall a few steps of f32 long stands between them, and it can lead anywhere. At an inner corner of the outline the walls turned left twice where the ground turns right once, so nothing was taken round the corner: the ground reached it, for any radius. The needle came with the first repair; the short part of a border is 2.0.0's own. Erosion now looks past walls that are only a step. It takes the first clockwise of the longer walls that begin as near to the corner, and turns to that one or to the step, whichever is farther round. Where there is no longer wall it takes half a circle. Where the step's own end takes the ground already, nothing is changed. Following the walls one by one was tried first and still lost 4 of 479 random floors: walls can go round a tiny hole, or have a gap between them.

Counts, for 2.0.0, for the first repair and now: 0, 23 and 0 of 84 placings of a needle at a corner; 123, 123 and 0 of 546 placings of a corner in the middle of a side; 6, 11 and 0 of 692 floors cut at random with corners a step off; 5, 8 and 1 of 2,500 baked floors whose corners were moved by up to 2·10⁻⁵, the last by 0.0002.

*The side of a border.* Two slivers side by side seem to meet on both sides, since their outer sides are within 10⁻⁴ of each other too. The exact border counts. Where none is exact the longest was taken, and that could be the outer one: a wall went through the open floor, or a portal was the wrong way round. Now it is asked at the middle of the longest part whether the first polygon lies on its own side of the second, and if not, the longest part that runs back is taken. A distance measured from the sides was tried and taken back: against a short side that leans it chose wrongly. Where only the tips of two needles cross, over a few steps of f32, neither side is more theirs, and the choice was rounding: a short wall stood in open ground on 1,321 of 2,595 floors made that way, and on 2 of 3,500 baked and eroded ones. There both sides count: 9 of 2,595, and neither of the two. A portal takes its direction from the longest part of a border. It took it from the first, which can be the short end of a sliver, and was then a few steps wide. Of 7,463 pairs of polygons with loose corners 416 borders were far off, 48 after the first of the two changes and 15 now; those are needles thinner than their corners are off. 24 of 120 halls with two slivers were cut in two by 2.0.0, 8 after the first repair, none now.

*What the sweep asks.* `own_corners` makes floors in whole numbers of a step: cells at one of a few angles, cut into convex parts with corners beside an inner corner, or beside the line on which a wall goes on, some of them in the middle of a neighbour's side. Then every polygon's corners are moved by up to three steps, and the truth is asked with the corners where they belong. The radius has to be kept, but for the looseness; pieces thinner than that are left out, for nobody can stand on them. Rows of two to four slivers are asked for the borders of each two polygons, for the radius, for one floor and for what is shut. Two fixed floors are those that were found. At five seeds 0 of 7,685 cases are wrong; at the first, 297 of 1,530 with 2.0.0's model and 243 with that of the first repair. Sides about as long as borders may be apart are not drawn; the limits below say why. The radius family has 0 wrong of 34,929 cases at three seeds, the mesh family 0 of 115,595 at one.

*Speed.* No change that can be measured: `erode_navmesh_20` 181 µs before and 180 after, a string by the walls of a mesh 259 and 262, least of three runs in turn. 300 slivers side by side with loose corners take 0.8 s where they took 0.03, because the floor is no longer lost and has 278 pieces instead of 2; the new search is 8 % of that.

*Planted faults*: 39 of 41 in the new lines are caught by the suites or the golden rows. The other two change no answer: which of two parallel walls is taken, and a test for a turn of a little less than none, which a cut leaves whole anyway.

*Borders that are a gap.* Two polygons have a border where their sides are within 10⁻⁴ of each other, so nothing was taken there. But pieces were linked only within a hair, which is far less unless corners had to be made one: 2⁻²¹ of the largest coordinate. Corners opposite each other are made one, and that widened the hair. A corner in the middle of a side is not. So two rooms 2·10⁻⁶ apart, one of them shorter, were one floor in the mesh and two after erosion, in 2.0.0 too. Now every border tells how far apart its sides are, and pieces of its two polygons may be as far apart as that and a hair on either side, never farther than the radius, since a wall parts them by twice that. Where the gap is wider than a hair this is asked of all pieces, for a side that leans can meet one piece and be 8·10⁻⁵ from the next. Allowing 10⁻⁴ everywhere was tried by the reviewer: it linked pieces of meshes no larger than that which do not touch.

The way over slivers that were too thin to keep needed the same gap, at the door into a sliver and at the one out of it, and a hair more for a strip that a piece has lost. And two pieces of one polygon can have lost two strips side by side: they were 1.01 to 1.09 hairs apart, and a whole room was cut off from a door twenty times as wide as the agent. They may be two hairs apart now, where the polygon has lost such a strip. But only where no piece that is left meets both: a strip hardly thicker than a hair can be kept, and the two pieces beside it listed each other past it. Nothing was cut or shut by that, for the way over the strip was there too. The sweep `slivers` refused it on one floor in 128, once other scenes had moved its draws.

Counts, for 2.0.0, before this and now. Two rooms and a door, corners off by up to 10⁻⁶, 3·10⁻⁶, 10⁻⁵ and 3·10⁻⁵, 4,000 floors each: 13, 0 and 0 cut; 404, 91 and 0; 1,404, 776 and 23; 2,083, 1,711 and 61. Those that were looked at among the last have a radius of 10⁻⁴ or less, or leave 2·10⁻⁴ of the door or less. One to three slivers between two rooms, 4,500 floors: 2,127, 318 and 85 cut; with slivers at least three times as wide as corners are off 58 before, and none now. No floor that was whole before is cut.

*Which way a polygon is wound.* It was the turn at its lowest corner, which is exact for a polygon that does not cross itself. A needle that is baked and whose corners are then off by a step can cross itself at its tip, and there its lowest corner can lie. All of it, 0.02 wide, counted as wound the other way: it had walls all round, no portals, and an obstacle over it did not block it. 2.0.0 made that corner one with its neighbour in erosion and asked again; since the first repair it stays. Now the area tells it, and the lowest corner only where rounding could turn the area's sign: 2⁻⁵⁰ of the products for each corner. For a polygon that does not cross itself the two are the same. The triangulator keeps the lowest corner, so no baked mesh changes. Of 4,000 open doors with corners off by a step of their own 105 were shut in 2.0.0, 6 before this and none now; by a step of the mesh's largest coordinate 103, 26 and 4 of 3,948.

*What the sweep asks.* `not_quite` draws rooms in a row with doors between some of them, each moved along the row by up to four tenths of what a border may be apart, with corners opposite each other often or hardly ever; two rooms with one to three slivers three to eight times as wide as their corners are off; and rows of rooms baked at an angle, each corner off by up to a step, in whose doors needles lie. The truth asks with the polygons where they belong whether the radius is kept, whether the floor is one, whether what is shut stays shut, and of each door whether it can be gone through. A piece thinner than the mesh is loose need not keep the radius: a wedge as thin as a gap can stay beside a wall, in 2.0.0 too. At seed 0 the model before this has 24 of 1,318 cases wrong, and now 0 of 6,594 are at five seeds. The radius family has 0 wrong of 120,568 cases at four seeds, the mesh family 0 of 159,266 at one.

*Speed.* No change that can be measured: `erode_navmesh_20` 187 µs before and 178 after, a string by the walls of a mesh 243 and 236, least of three runs in turn. A hall with 150 doors, 1,201 pieces: 50 ms before and after; where the doors are a gap away 51 and 60, for there it has links to find that it had not.

*Planted faults*: 34 of 42 in the new lines are caught by the golden rows or the suites. Of the others four only save time or ask for what cannot be, and four change no answer that any row shows: the last gap instead of the widest of a border in two parts, the gap told by the other polygon, a hair more at a piece's own side, and the gap at a door where one has been before.

*Strings over slivers.* Since the first repair of erosion, pieces on the two sides of a sliver that was too thin to keep list each other. They can be farther apart than borders may be, so `raasta_extract_portals` found no portal, and the string went by the polygons' middles. Over 3,000 open floors cut by crossing slivers that was so for 1,515 of 17,799 paths. 624 of the paths that had a string in 2.0.0 had lost it; the ways were up to 22 times as long, and three went through a wall. It happened on baked floors too, and in 2.0.0.

Now, where two polygons that follow each other have no border and the first lists the second, sides that are farther apart count as well: up to three times erosion's hair, which is 2⁻²¹ of the largest coordinate, or 10⁻⁴ where that is more. Two pieces can each have lost a strip of a hair, with a sliver of a hair between them. Measured by the number of polygons between the two pieces, the gap was at most 4.1 of f32's epsilon for none or one, 7.2 for two, and 10.8 for three; three hairs are 12. Rows of more slivers can be wider, without a bound, and stay without a portal.

*Two things a review found in the first form of this.* It took the largest coordinate of the two pieces. But erosion drops a sliver by its farthest corner, and a mesh that is loose anywhere has one hair for all of it. One sliver that ran from the origin to 4,000 still cost every string over it, 4,014 long where 2 is right. So two that are farther apart than their own three hairs are held against the whole mesh. There only sides up to three times as far apart as the nearest ones count, for at a million a hair is half a unit. The first form also asked at three, two and one hair. A border has to be longer than its sides may be apart, so a door of 1.9 hairs with a gap of 1.2 had none. Now all that is allowed is asked for, and if there is none, the distance at which the two come nearest to each other over more than that. Asking for the nearest sides first was tried too: it gave parts of doors, with strings up to 4.4 times as long.

Now 10 of 17,800 paths go by the middles, all past gaps of 3.15 to 3.7 hairs, and no string of 2.0.0 is lost; none goes through a wall or comes nearer to one than the radius. In rooms of size 1 at (4000, 1000), where a radius is 10 to 210 hairs, it was 1,479 of 8,882 paths and is 2. On 7,200 baked floors, 1,200 of which reach from the origin to some 30,000, it was 71 of 56,787 and is none. The ends of such a portal are corners of the two polygons. They leave either by up to 1.41 times what is allowed in 12,000 pairs made for it.

*What the sweep asks.* `past_slivers` compares a point's string with the exact shortest way over the floor before slivers cut it. It has rooms in a row with up to three slivers in each door, rooms on both sides of one sliver that reaches up to 100,000 out, and rooms near the origin of a mesh that is loose far out. Without corners the string has to be as long as that way. Beside a corner a 16th more is allowed, for the search goes by the middles of the pieces there, and without any sliver too it made a string longer by up to 2.6 % in some 2,000. Doors that are 1.5 to 4 hairs wider than the agent need a string wherever two pieces lie along each other over more than they are apart. At seven seeds 0 of 4,648 cases are wrong; without the repair 373 of 678 at the first. `slivers`, `own_corners` and `smallest` ask for strings where slivers are wide or corners loose too, and have none wrong at four seeds.

*Thin walls far out.* Nothing in an eroded mesh tells a wall from the door beside it. Where a wall and twice the radius are less than three hairs together, the portal spans the wall. It takes a radius below one and a half hairs, as 0.3 is beyond 420,000. Two rooms at 1,000,000 with a wall of 0.4375 and a radius of 0.3 are such a case: the string goes straight through the wall, where the way by the middles did too.

*With a radius* such a place is shut, since the mesh's walls stand on both sides of it. The string is then that of a point, with a clearance of 0; before, it was the way by the middles, also with 0.

*Speed.* 19 portals take 17.1 µs before and 17.3 after, and 21.3 when each is over a gap.

*Planted faults*: 49 of 54 in the new lines are caught by the suites or the golden rows. The other five change no answer: two ask again where the answer is there or memory was refused already, two look for the mesh's largest coordinate more often than once, and one leaves out a margin that only borders found before need.

**Limits that stay.**

- What is narrower than 10⁻⁴ is neither a wall nor a gap. Two polygons that list each other have a border wherever they are that near, also past a shut door or a closed sliver. A mesh hardly larger than that is eroded exactly only when every corner meets a corner and no two joined polygons leave so narrow a place between them. An agent whose radius is no larger than 10⁻⁴ can find two polygons parted that do not quite meet: 66 of 421 such floors with corners off by up to 3·10⁻⁵.
- A door is sure to stay open only when what the radius leaves of it is wider than two or three hairs: a hair is 2⁻²¹ of the largest coordinate, or four times what corners were moved by to make them one, up to 10⁻⁴. Of 3,948 doors with corners a step off 4 are shut that should be open, all of them 0.00015 wide; and one of 0.0005 in a wall of 0.0001, with corners off by eight steps, is shut that 2.0.0 kept open.
- A side about as long as that, from a third of 10⁻⁴ to three times it, is taken for a border or not by chance when the polygons' corners are off too: 6 of 5,417 random floors lost the radius from a corner so.
- Where the corners of polygons are off by about as much as a sliver between them is wide, or more, its two sides cannot be told apart. Ground beside it can be lost, and the floor can be cut there: 85 of 4,500 random floors, all with slivers no more than twice as wide as corners were off.
- A polygon that crosses itself at its tip is wound as its area is, but it is still not convex there: a point in it is not found, and a small obstacle inside it may not block it.
- Two corners become one only when they are no farther apart than a quarter of the shortest side of the two polygons, wherever that side is. Otherwise a wall a step long stays between them, and in the middle of an open floor it takes ground within the radius: four rooms round a point, one of them with its corner a step off and a side of 5·10⁻⁶ elsewhere. As in 2.0.0. A polygon that has both copies next to each other does lose the side between them, where the border that ends there is on the far side of it: raasta's own eroded floors have such corners.
- Rooms on the two sides of a sliver that is on a third layer do not meet.
- Pieces that list each other have no portal where they are more than three hairs apart (3·10⁻⁴, or 3·2⁻²¹ of the largest coordinate of the mesh), or no longer beside each other than they are apart. The string then goes by the polygons' middles, which can lead through a wall. Erosion passes rows of slivers of any width: it is so for 10 of 17,800 paths over floors cut by hand-made slivers, 2 of 8,882 in small rooms far out, 9 of 13,435 pairs of pieces that list each other over such slivers, and none of 56,787 paths over baked floors. Nor is there one past a sliver that reached farther out than all that is left of the mesh.
- For a radius of a few hairs erosion also joins a piece to what lies behind a sliver past a strip that it has kept, up to a hair and a half wide, and below one and a half hairs it can join two rooms at a door that is too narrow. Such pieces are up to four hairs apart, have no portal, and the way by the middles can go through the wall between them. For a radius of 0.3 the second begins at a coordinate of about 420,000.
- A wall between two pieces that list each other counts as open to a point's string where the wall and twice the radius are less than three hairs together, for nothing in an eroded mesh tells it from the door beside it. That takes a radius below one and a half hairs too.
- A string with a radius over pieces that are farther apart than borders may be is that of a point, with a clearance of 0: to the walls of the mesh such a place is shut.
- At a few hundred thousand from the origin a radius below 2⁻²¹ of that cannot be told from nothing, and such a floor can still be cut.
- The time grows with the square of the pieces of one polygon.

### The string of an agent with a radius

**The string of an agent with a radius (2.0.1).** Four auditors found that strings could leave their corridor, tell a clearance that they did not keep, or take minutes. The design was settled in the model first and is transcribed here: each corner and leg knows its cell, turns are counted by the gates, legs and arcs are held against the ends of walls that they see, and the room at an end is worked out once, nearest obstacle first. While porting, six things were changed in that model.
- A corner sees through all gates of a straight line without walking them (no string changed).
- The end of a gate that is no wall's does not limit what a corner sees.
- A wall seen from behind, on which the point lies, does not hide it.
- An end that reaches beyond both ends of an arc is tried at both places.
- A tolerance for half a turn by the looseness of the mesh was tried and taken out again. It broke 3 of 18 cases of the committed sweep `odd radii` at every seed. Comparing port and model could not show that, since both had it.
- The whole string is measured when the agent or the goal is outside its polygon.

**What made it fast.** A reviewer found two shapes that still grew with the cube of the corridor's length, a hall of thin slabs with ample room (24 s for 1,000 polygons) and a fan round one corner (9 s), and a mesh of 1,024 rooms with doors that took 80 s for a radius of 1000. For each end of a wall, all points on its own side were asked one after the other whether the string goes between, and each question walked the whole line through the middle. The port now differs from the model in how it finds the same answer. In both, each point is asked for in its own cells, so that the answer for one does not hang on which others were asked for.
- The line through the middle has a tree of boxes. A box is passed over when it lies beside the line asked about, or wholly on one side of it by more than rounding can say.
- A point is not listed when that holds for all of the middle.
- An end of a wall first gets a bound for its room: half the way to an end of a gate that lies opposite. The search would ask for that same point, between the same cells, so it can find no more room.
- An end that is too far from the way to narrow a circle is not worked out for it.

Boxes about groups of 16 walls were tried as well. They saved 10 to 20 % on the largest meshes at best and were taken out again. Asking first whether a wall hides an end was tried too. It made halls whose slabs are not all level about twice as slow, since a hidden end is asked for again and again.

**How it was judged.** The committed sweeps gained `alternating`, `wider` and `awkward`, the last with the auditors' own scenes. With the final code 0 are wrong of 25,316, 25,295, 25,217, 25,236 and 25,288 at seeds 0, 1, 2, 3 and 57, and of 27,311 and 27,361 at seeds 57 and 10 with the other repairs in place; 5 of 5 rules are still needed. The sweep's own judge was changed where it objected to right answers: ends that two portals share, and a piece that lies in the room before or behind. A string shorter than the solver's stays wrong; that bound had been loosened for a while and nothing needed it. A second judge, written apart from the sweeps, objected to 12 of 22,964 answers, all in its fixed cases. That is its own slip: it asks from one side only whether two rooms share a side. With the question put from both sides none is left. The reviewer asked it for 110,300 more: 5 objections to how a string leans or how long it is, and none to a string that is surely wrong.

The faster search was held against the build before it on 127,432 answers of fresh ways (mazes of rooms for agents of any size, thin rooms, laps round a pillar, bare portals and the judge's families) and against the model on 21,155: 0 differ in a bit. 248 simple faults were planted in the new lines. Two changed answers that no golden row showed, and each has a row now. The others that no row shows changed no answer on some 3,300 more. They cost time, or touch only the allowance for rounding, how much room is reserved, or how a refusal is handed on.

**The string for an agent with a radius, looked at once more.** Two reviewers found that on baked and eroded floors about one way in a hundred gave an agent wider than the way no taut string, that a room behind the hall's wall bent the string on turned floors, that a wall a step of f32 long could stand in open ground, and that the model's answer for one point hung on which others were asked for. The cells in which a leg leaves a circle and comes to the next are found by where its ends lie. Circles about points a hair apart are one. The room at a wall's end counts what the walls lead on to. An unfinished string is not handed out: one for a narrower agent is asked for, up to eight times. Two copies of a corner become one also where a polygon has both, if the side between them would stand in open ground. While checking, a second cause of such walls was found, in the rule for the side of a border: where two needles' tips cross by a few steps, both sides count now.

**How it was judged.** Final code: the `radius` sweeps have 0 wrong of 37,368, 37,392, 37,299 and 37,199 cases at seeds 0 to 3, and the `mesh` sweeps 0 of 159,578 and 160,489 at seeds 0 and 1. Parity: 73,286 of 73,286 rows on x86_64 and aarch64. Of 142,129 strings on eight kinds of floors none is told less than before this correction, and of 23,788 on eroded floors none less than by 2.0.0.

**What it costs**, in instructions against the code before this correction, and before the last change to src/plane.cyr: 1.000 to 1.018 times on ordinary meshes, 1.01 to 1.03 for fans and zigzags, 1.04 to 1.11 for rooms with doors.

**Two corners that were cut, found by the last look.** The count of turns by the gates, new in 2.0.1, dropped a corner in two cases that 2.0.0 had right. Neither was ever released.

The first: between a gate and the end of a leg it held the way round to be sure, as it is from one gate to the next. But where that gate ends far from the corner, the leg can end on either side of where the string crosses it, and a turn of 175 degrees was read as one of 185 the other way. It showed over two boxes of different height below a wall that hangs: 4,843 of 80,310 such worlds with room for the agent, and 10 of 95,511 ways through houses at any angle; at worst 44 % of the radius was kept. The way is sure there now only where the gate ends in the corner's circle, where the corner lies on the gate or between the two points but for rounding, and where the leg's end is outside its cell. Each of the four has a golden row that changes without it.

The second: two gates on one line that meet at a corner of which each polygon has its own copy are half a turn apart, and rounding could make that a turn back: 21 of 4,000 strings from door to door round the end of a wall.

The sweep `walled` has the boxes and `worn` the two doors. With the model as it was, 8, 7, 13 and 10 cases of the one and 2, 6, 12 and 4 of the other are wrong at seeds 0 to 3, and none now. The whole family `radius` has 0 wrong of 43,700, 43,728, 43,596 and 43,544. Now 0 of the 80,310 worlds and of 95,080 ways through turned houses are told less than by 2.0.0. For the string through floors the time is the same: 1.002 and 1.009 times that before, for agents of the houses' own size and three times that.

A trial that took the place where the leg itself crosses the gate was dropped: it left 6 of the 80,310, and made a whole turn too many where a way goes back through one door.

**Limits that stay.** The time grows with the polygons that are left times the walls within the radius: 2.3 to 2.6 s for a radius of 1000 and a corridor of 125 on 4,096 rooms with doors. A way whose middle goes to and fro across a long line of sight at every cell could still ask more. Halls of slabs that are up to 2 higher or lower than each other do not show it: 1.0 to 1.6 s for 1,000 polygons, four times as much for each doubling. In ways narrower than the agent, where circles about several corners lie over each other, now and then no taut string is found. Where the cells are known, one is then asked for a narrower agent, up to eight times, and the clearance is what that keeps. If none will do it is the point's string, with clearance 0. Of the 12 odd answers among 4,032,000 on random corridors 10 are right now, and two tell a little less than there is: 2.4284 of 2.441, and 1.0959 to 1.282 of 1.2893. A way that turns back through a portal, and portals that are no way, are outside what the functions promise. The walls of the mesh are worked out on each call.

### The searches, the nearest point and obstacles

**The nearest of several places, told exactly.** Four faults of 2.0.0 had one cause: which place is nearest was decided on points that f64 had rounded. From 2^55 away along both axes, the nearest point of a triangle with sides of 4 was the end of its long side. Of two rooms exactly as near to a goal a partial path could take the dearer, and `closest_point` the second. A disc could block a side that it only touches. A tolerance does not serve all of them: room for rounding that is wide enough for ties swallows real differences from far away, 64 of 480 cases of `far_beside` in a skeptic's trial. So a place is now a point and the side it lies on. f64 decides where its own rounding cannot matter, and whole numbers decide the rest: a square of a distance is a fraction of products of coordinates, and two of them compare by products of six coordinates, 1,810 bits at most for any f32.

**How it was measured.** Two new sweeps, `far_square` and `as_near`: points square to slanted sides up to 2^120 of their lengths away, and polygons turned and mirrored about the point so that they are exactly as near, some with a corner moved by one step of f32. `judge_closest` asks for the place now, and not only for the distance; the distance alone is right from far away whatever the place. With the rule undone, `far_square` has 167 to 188 of 880 closest points wrong at eight seeds, `as_near` 238 to 273 of 3,200 cases at four, and the new rule none. The first form of `far_square` had only corners that are eighths, whose products f64 mostly holds, and so did not see it when f64 was trusted for a place that it has no digits for. Now a quarter of its meshes have corners with all the digits of an f32, and another quarter a side that runs as two small whole numbers, to which an f32 point can be square from any distance. Without that clause 358 of 15,000 such points are wrong. The largest error of the f64 filter that 450,000 random cases found is 0.09 of the room it is given. The port was held to Python's fractions on 420,000 random cases on x86_64 and 30,000 on aarch64, places, comparisons and discs, with subnormal and largest numbers among them: none differ. The room for the whole numbers on the stack is held by a check of its own, which counts the words that the largest numbers take, and by two triangles of the largest and the least f32.

**Many obstacles.** Each add and removal held every polygon against every obstacle. The obstacles are sorted now along a curve through the plane and put in a tree of rectangles. An order along one axis alone was tried by a skeptic and is faster where obstacles lie evenly (1.9 ms for the 500th, against 4.4 to 4.7), but it falls back to all of them on an upright street or beside a wall as long as the mesh, where the tree takes 0.7 and 5.5 ms.

**Small meshes.** Both changes pay from about a hundred polygons on. Least of 14 turns, both builds in turn: `closest_point` on 1 polygon 191 to 200 ns in 2.0.0 and 240 to 243 ns now, on 9 polygons 1.0 to 1.2 µs and 0.4 to 1.1, on 100 polygons 10.0 to 10.4 µs and 2.2 to 6.0, on 900 polygons 88 to 90 µs and 18 to 32. The 16th disc that is added on 1 polygon 1.7 µs and 3.8, on 9 polygons 3.4 to 4.2 and 5.3 to 6.5, on 100 polygons 22 to 24 and 14 to 18, on 900 polygons 178 to 183 and 44 to 60. A partial path towards a goal far away along the diagonal of a level board takes up to 1.3 times as long on 9 polygons (3.1 µs for 2.4) and 1.2 times on 100, and is as fast as before on 900; most others are faster.

**Limits that stay.** Each add still looks at every polygon, for the mesh may be another one. An f32 point nearer to a side's end than 2^-46 of the mesh's largest coordinate may be given as that end. From far away a place is worked out to 2^-30 of its side, which is less than an f32 tells of a number as large as the side; a coordinate of the place that is close to 0 can show it: on a triangle of size 1 seen from 5·10^5 away one is 9·10^-12 off, some 600 steps of f32 so near to 0, as in 2.0.0. `far_square` leaves such meshes out. From about 10^20 away `closest_point` takes up to 1.9 times as long as before, since no polygon's bounds can be passed over. One obstacle alone takes a fifth to a third longer than before.

**Planted faults.** 300 of the 838 simple changes of the new lines in `src/`, taken at random: 243 caught by the suites, the corpus or the fuzzers, 3 do not compile, 54 change no answer that a row shows. Most of those 54 only cost time (the order of the tree, bounds that are looser, a wider room). Some make the filter's room smaller, which its margin covers; the rest move a place by less than 2^-46 of the mesh. One of them showed a gap in the suite, rounding behind whole digits of zeros, which has a check now; another showed that places a hair beside an end were not asked for, and they are now. The 300 ran before a last change in where the agent's factor is clamped. A reviewer found three more that nothing saw: the clause for far places left out, no room in the reach by which polygons are passed over, and too little room for the whole numbers. All three are caught now. Half the room in that reach, and a clause of 2^-24 for 2^-30, still change no answer that a row shows.

### Triangulation, meshes and random points

**The flat mesh, the mesh in space and the merging, for 2.0.1.**

*A ray from beside a wall.* An exact sign says whether a side is ahead of a ray, but the distance to it is an f64. When a wall runs beside an axis by a hair, as after a turn by a right angle in f32, or passes zero by one on a slope, a start on it lies nearer than f64 can tell; the distance then came out as 0 or less, and the wall was dropped. The sweep `beside_walls` turns rooms by one, two and three right angles, and stands others on a slope of 1 in a power of two with a corner 2⁻⁴⁰ to 2⁻⁷⁰ from zero. It starts rays on their walls and asks `plane.ray_hit`: 535 of 15,840 were wrong, and none is now, for twenty seeds. The two kinds of room find different halves of the fault: beside a turned wall the distance comes out below 0, beside a slanted one at 0 exactly (448 of the 535). With 1.1.0's rules 1,964 of 10,800 rays pass through a turned wall, and 2,469 of 10,800 through a slanted one. The point met is the f32 nearest to the true one, and can be the start.

*A ray along a wall.* On which hand of a wall a ray starts is an exact sign. That the ray crosses the wall is not: along a wall the two signs that say so are what rounding leaves. The repair above, as first made, took every such wall for one just ahead, so that a ray along the line of a wall behind it could end on that wall: at (−125, −216.5) from a start beside (0, 0), where (50, 86.6) is right. A point that comes out behind the start counts as just ahead only when the ray leads towards the wall, which is a third sign in f64. When it leads away, the ray runs along the wall and meets it at its ends. When all three signs agree, the point can still be anywhere on the wall's line: a square of 1 by 1, turned by a right angle about (0, 0) and cut in two along a diagonal, has that diagonal 3·10⁻¹⁷ ahead of its middle, and a ray from there along it ended at (−0.667, 0.333), a third of a unit behind (−0.5, 0.5). So a point that counts as just ahead is given as the start itself, which lies between that point and the wall. The sweep `along_walls` casts rays from hit to hit along the walls of boards that were turned about a corner at zero or a hair off it, along walls of whole numbers on a line through zero, from f32 points of that line near zero or a hair beside it, and along the walls and diagonals of squares that were turned by right angles and cut in two, from their middle or from anywhere on them. It asks that no ray ends behind its start by more than the rounding to f32, and that one from inside a room meets something when f64 has corners of that room on both sides of it. Of 15,840 rays 25 to 31 were wrong at each of four seeds, and none is at eight. The third sign alone, without the ends, let one of 15,840 out of its room at each of two seeds. With the ends, but with the point as f64 has it, 16, 12, 20 and 15 of 23,760 rays, the cut squares among them, end behind their start at four seeds; with the start in its place none does at eight. Judged in whole numbers, 21 of 9.5 million rays on random boards ended more than a tenth of a room behind their start, and 2,509 by more than f32 rounds. None does now, and none that was right before, or in 2.0.0, is wrong. Of 48,000 such rays 75 that 2.0.0 had right were wrong by the first form of the repair and none is now, and 46 that it had wrong are right.

*Ground without area.* In space the share of random points went by the sum of the triangles' areas, and all else by their signed sum. It is the signed sum everywhere now. The sweep `folded` lays thin polygons so far out that f32 has one side of them only, and rings that run there and back. It found a second fault: over four or more points the signed sum need not be 0 in f64, and what is left passed for a direction in which nearly every point has its foot on the polygon. A sum below 2⁻⁴⁹ of its products counts as 0 now, as in the rest of the file. The largest rest seen was 0.6·2⁻⁵³ of the products, for rings of up to ten corners. In the flat mesh the same rest gave such a ring random points (2,580 of 60,000). There a bound alone would not do: the thinnest triangle that f32 has, 24 million long and half a unit large, has a sum of 2⁻⁴⁹ of its products too, and holds its corners. So the bound (2⁻⁴⁶ of the box about the polygon, for each corner) only says when to ask, and exact signs answer: in a ring that runs there and back every triangle of the fan has its opposite, in a convex polygon none turns against another. The sweep `folded_flat` has both. For ways of up to 5,000 corners the largest rest was a thousandth of the bound.

*Joining triangles.* Two repairs were tried on ten shapes. To remember which edges were refused was the faster on a comb, but goes by a rule that holds only while every triangle has an area, and one flat triangle brought the cube back (61 s at 8,000 corners). To remember where each edge begins, and to ask the two corners where the outlines meet before anything else, is quadratic on all ten, and needs no such rule. 260,000 random merges have the same digest before and after, and so have 450,000 of another program. Triangles that overlap, thrown on a heap by hand, could still take cubic time; no caller in the library makes such.

*The least cost of a mesh* is counted as on the grid. Costs that all differ still take a look through the mesh whenever the least one rises.

*Limits that stay.* Where a ray meets a side is worked out in f64. Over 42,656 sides, with coordinates from 1 to some 10³¹, the point was off by at most 1.7·2⁻⁵³ of the side's length or the largest coordinate, divided by the sine of the angle between ray and side. On a side of 10¹² that is a few ten-thousandths, on one of 10¹⁶ some units. A point that this puts behind the ray's start is given as the start. Of two sides that are nearer to each other than that either may be the one that is met. 2.0.0 dropped a side whose point came out at the start or behind it, which on such grounds was at times the right answer by luck. Of 2,400 rays beside sides whose corners are whole numbers up to 27 times 2ᵏ, those that were right within 0.001 in 2.0.0 and are not now are 0 up to 2⁴⁸, 16 at 2⁵², 107 at 2⁵⁴ and 174 at 2⁶⁰; 2.0.0 has 739, 731, 831 and 951 of them wrong at 2⁴⁸, 2⁵², 2⁵⁴ and 2⁶⁰. Taking the distance as a ratio of two cross products from the start, in that case alone, about halves the number and does not remove it (9, 58 and 94), so the method was kept. Up to 2⁴⁴ none of these rays got worse at any of three seeds, and at 2⁴⁸ one did at one of them. The third sign for rays along walls changes none of these numbers: run again with another seed, those that were right in 2.0.0 and are not now are 0 up to 2⁴⁸, 19 at 2⁵², 97 at 2⁵⁴ and 173 at 2⁶⁰, with it and without it. Nor does giving the start for a point behind it: with that seed they are the same, and with a third one 1 at 2⁴⁸, 12 at 2⁵², 88 at 2⁵⁴ and 170 at 2⁶⁰, both ways.

The middle of a flat crooked ring that runs there and back can be anywhere, as its area is a rest of rounding; it is no convex polygon, holds nothing and gets no random point. On which side of a ray a corner lies is a sign in f64, not an exact one: a ray along a wall that is aimed at a corner 2⁻⁴⁰ to 2⁻⁷⁰ from zero, and passes it by less than f64 can tell, may meet that corner or not (29 to 47 of 15,840 rays when the sweep aimed at such corners too), and one from inside a room may leave it there and meet nothing. Where f64 cannot tell a ray from one along a wall, the point met can be any point of that wall, up to its whole length away, and a wall that the ray passes by less than f64 can tell may be met or missed. The bound above, divided by the sine of the angle, covers the point. `beside_walls` aims across the room instead, and `along_walls` counts such rays without a limit. Of 24,000 rays along the walls of turned boards 364 end at another wall, at none, or more than 10⁻⁴ of a room from the right place, by up to 0.92 of a room on the boards (401 in 2.0.0), and so do 1,443 of 24,000 along walls of whole numbers beside zero (1,452). Of 18,421 of these rays that start inside a room 20 meet nothing (37 in 2.0.0). A ray that f64 has cross a wall which it only runs along can end at its start, though the exact one goes on: 70 of 96,000 along the walls and diagonals of turned squares, and 3 of 2.4 million on random boards. On those squares 584 of 96,000 rays end elsewhere in all, and 654 in 2.0.0, which has none right that is wrong now. Times were taken on a busy host, as the least of several runs in turn.

### Grids

**Legs and steps that cost the same.** Along a row, a column or a diagonal a Theta\* leg costs exactly what the steps do, over any ground, and rounding decided which was taken. The margin is 2⁻⁴⁸, ADR 006's bound for closed forms. The sweep `straight_ways` asks for goals in sight over ground as cheap as any on the map, and for maps of one row with any costs: the ends have to be the path. With the repair 0 of 642 to 670 cases are wrong, at seven seeds; without it 43 to 67 of about 215 maps and 6 to 15 of about 110 rows at each. The sweep would not notice a margin that is too wide: with 2⁻²⁰ it finds nothing, so the suite pins the constant's bits.

**One leg is not promised wherever the goal is in sight.** Past a closed cell a search can come to the goal by a cell beside the line, and on ground of cost 1 it does so for some goals in sight: of maps with one cell in twenty closed, 102 of 3,196 by Theta\* and 211 by Lazy Theta\*; with one in ten 87 and 156 of 1,854; with one in five 70 and 87 of 756. These paths are up to 34 % longer than the leg. With nothing closed it is 0 of 5,915. The sweep `any_angle` prints how much longer they are, without a limit, for it is no promise.

**What stays**: a cell where nothing turns, round closed cells and where costs differ on the way, since only the cell before is tried as the start of a leg. On maps of 40 × 40, before and after:

| Ground | Theta\*, paths with such a cell | Lazy Theta\* |
|---|---|---|
| open, four areas of cost 3 | 19 of 300, then 0 | 19, then 0 |
| those, and 15 % closed | 18 of 226, then 12 | 29, then 25 |
| open, 15 % of the cells cost 1 to 5 | 56 of 300, then 29 | 56, then 29 |
| 15 % closed, all cost 1 | 7 of 228, then 7 | 25, then 25 |

**Other paths change with the margin too**, for the search takes another way from the first leg on that it judges otherwise. Of 45,836 paths over nine kinds of ground with several costs, on maps of 8 to 28 cells a side, 4,166 differ. 192 of them are dearer than before, by up to 3.8 %, and 216 cheaper, by up to 2.6 %; the others cost the same. Paths with a cell where nothing turns fell from 5,719 to 2,129. Theta\* promises no least cost, so nothing is broken by that.

**The margin alone cost time**: 1 to 4 % on weighted ground, for legs get longer and a leg's cost is counted cell by cell. A way that is known to come from the same cell is that leg already, so it is not counted again, which is the same to the bit. With both, against 2.0.0: 0.59 to 0.64 times as long with whole areas of cost 3, 0.92 to 0.97 with dear cells here and there, the same where every cell costs 1, and 1.00 to 1.04 where every cell may have another cost. A single map can take longer when the search takes another way: one took 18 to 25 % more, with 527 cells closed for 456.

**Goals far off the grid.** The octile distance from any cell falls by √2 when the goal moves one cell along both axes and stays beyond the grid on both, and by 1 when it moves along the axis that is the longer one for every cell. So the goal is drawn in by whole cells and every estimate falls by one number. Where the path ends can change too, for of cells as near the goal the one that A\* closes first counts, and the lost bits could choose another. Against an A\* in whole numbers, over 62,369 random partial paths to goals off the grid, 2.0.0 ends at a wrong one of several cells as near in 27, and the repaired model in none. The sweep `far_ties` asks for this: it closes the cell below the goal, so that two cells are as near, and judges by the exact costs which one is closed first. 0 of 554 to 571 are wrong at each of seven seeds, and without the repair 4 to 9. In the sweep `far_goals`, over costs that differ by 10⁻⁶ to 2·10⁻⁵, 0 of 2,520 paths are dearer than the exact least; without the repair 9, by up to 1.2·10⁻⁷, and 6 to 11 at other seeds. So few would not show a fault in one half of the function: with the half for the rows left out the sweep found nothing. It therefore judges the drawn-in goal too, in whole numbers. From every cell the way has to get shorter by as many steps along the longer axis as from any other, and by as many along the shorter, and the goal has to be as near as that allows. Nine faults in the halves of the function give 448 to 1,023 wrong cases each. 40 golden rows ask for goals past one side alone, turned and mirrored in eight ways: over costs that differ by 2⁻²³, round a bend where the nearest cell is not the one below the goal, and where two cells are as near.

**The least cost of a grid** is looked for once after a rectangle. Threads share a grid, so no search may write to it, and a loop over single writes stays as slow as it was where costs below 1 all differ. For a volume there is no call for a box.

**When jump points pay.** The time of jump points as a share of A\*'s, by the thread's processor time, the least of two runs in turn up to 400 cells a side and one run beyond, 60 and 16 pairs of cells, two seeds, on a host with a load of 20 to 55. Between cells taken at random:

| Ground | 50 a side | 100 | 200 | 400 | 800 | 1,600 |
|---|---|---|---|---|---|---|
| open | 0.85 to 0.99 | 1.9 to 2.0 | 1.0 to 1.5 | 0.60 to 0.65 | 0.43 to 0.67 | 0.34 to 0.46 |
| one single cell in 2,000 closed | 0.74 to 0.91 | 0.97 to 1.35 | 0.72 to 0.88 | 0.41 to 0.47 | 0.47 to 0.70 | 1.4 to 1.6 |
| one in 1,000 | 0.69 to 0.91 | 0.83 to 1.06 | 0.70 to 0.81 | 0.45 to 0.49 | 0.65 to 1.00 | 1.6 to 1.8 |
| one in 500 | 0.59 to 0.71 | 0.77 to 0.97 | 0.66 to 0.75 | 0.55 | 0.82 to 1.16 | 1.4 |
| one in 200 | 0.49 to 0.54 | 0.73 to 0.81 | 0.68 to 0.72 | 0.63 | 0.78 to 0.93 | 0.90 |
| 1 % | 0.50 | 0.64 to 0.73 | 0.65 to 0.70 | 0.61 | 0.67 to 0.70 | 0.65 to 0.68 |
| 2, 10 and 25 % | 0.50 to 0.63 | 0.49 to 0.61 | 0.63 to 0.69 | 0.57 to 0.64 | 0.57 to 0.63 | 0.50 to 0.58 |
| corridors one cell wide, without loops | 0.50 to 0.58 | 0.50 to 0.55 | 0.57 to 0.59 | 0.55 to 0.59 | 0.52 | |
| corridors one cell wide, with loops | 0.62 to 0.66 | 0.57 to 0.59 | 0.62 to 0.64 | 0.60 to 0.62 | 0.55 | |
| corridors of two cells, with loops | 0.43 | 0.43 | 0.52 | 0.52 | | |
| corridors of two cells, without loops | 0.22 | 0.21 | 0.27 | 0.28 | 0.26 | |
| corridors of three and five cells, without loops | 0.09 to 0.11 | 0.06 to 0.10 | 0.10 to 0.15 | 0.10 to 0.15 | 0.08 to 0.13 | |
| rooms of 25 × 25 with doors | 0.20 | 0.11 | 0.22 | 0.22 | 0.14 to 0.17 | 0.09 to 0.11 |
| rooms of 100 × 100 | | | 0.25 | 0.16 to 0.19 | 0.10 to 0.12 | 0.07 |
| the benches' walls | 0.22 | 0.17 | 0.29 | 0.29 | 0.22 | 0.17 |
| one wall with a door | 0.24 to 0.30 | 0.18 to 0.24 | 0.42 | 0.22 | 0.16 to 0.26 | 0.11 to 0.13 |
| houses of 20 × 20, one for every 100 × 100 | 0.83 to 1.00 | 0.89 to 1.01 | 0.72 to 0.83 | 0.37 to 0.53 | 0.28 to 0.34 | 0.19 to 0.26 |

The five rows on corridors are the second reviewer's, from 30 and 40 pairs of cells and one or two seeds; the two of one cell have 24 pairs of the repairer's among them.

From a corner to the middle of a far side, a goal that is far off every row, column and diagonal of the start:

| Ground | 50 a side | 100 | 200 | 400 | 800 | 1,600 |
|---|---|---|---|---|---|---|
| open | 0.40 | 0.45 | 0.17 | 0.17 | 0.15 | 0.13 |
| one single cell in 2,000 closed | 0.40 to 0.44 | 0.48 | 0.24 to 0.27 | 0.28 to 0.31 | 1.2 to 1.5 | 4.5 to 4.6 |
| one in 1,000 | 0.37 to 0.40 | 0.40 to 0.48 | 0.22 | 0.49 to 0.52 | 1.9 to 2.1 | 4.4 to 4.7 |
| one in 500 | 0.45 to 0.71 | 0.54 to 0.81 | 0.20 to 0.25 | 0.87 to 0.90 | 2.2 | 3.1 |
| one in 200 | 0.61 to 0.68 | 0.58 | 0.20 to 0.24 | 1.0 | 1.5 | 1.6 |
| 1 % | 0.52 to 0.59 | 0.41 | 0.27 to 0.35 | 0.82 to 0.88 | 1.0 | 1.0 to 1.1 |
| 2, 10 and 25 % | 0.45 to 0.59 | 0.45 to 0.56 | 0.34 to 0.58 | 0.58 to 0.67 | 0.59 to 0.72 | 0.54 to 0.76 |

So a few single cells closed on a large grid are the worst ground for jump points, far worse than none at all. Over open ground the goal decides, at sides of 50 to 1,600: from corner to corner 1.0 to 4.2 times as long as A\*, to a goal within a tenth of the side 2.6 to 7.2, about along a row 2.5 to 3.9, about along a diagonal 2.0 to 3.3. With one cell in 1,000 closed, from corner to corner 0.9 to 3.7 times.

**The two others against A\***. The fringe search between random cells, 24 pairs up to 200 cells a side, 12 at 400 and 8 at 800, two seeds:

| Fringe search | 50 a side | 100 | 200 | 400 | 800 |
|---|---|---|---|---|---|
| open | 1.0 | 0.7 | 0.75 to 0.90 | 0.55 to 1.5 | 0.95 to 1.05 |
| 25 % closed | 2.1 to 2.3 | 2.4 to 3.9 | 4.5 to 4.7 | 6.5 to 11 | 11 to 16 |
| rooms of 25 × 25 | 1.6 to 2.3 | 2.6 to 3.9 | 3.6 to 4.1 | 6.2 to 7.8 | 14 to 16 |
| the benches' walls | 1.8 to 2.0 | 1.9 | 1.8 | 1.7 | 1.8 |
| costs of 1 to 5 | 11 | 21 to 22 | 37 to 45 | 78 to 81 | 127 to 133 |
| another cost in every cell | 16 to 18 | 33 | 56 to 65 | 111 to 113 | 188 |

Rooms of 100 × 100 take it up to 22 times as long at 800 a side, and open ground from corner to corner up to 2.5 times.

The search from both ends as a share of A\*'s time, up to 24 pairs at a time and 4 to 8 on the two largest, two seeds and more:

| From both ends | 50 a side | 100 | 200 | 400 | 800 | 1,600 |
|---|---|---|---|---|---|---|
| open, random cells | 1.1 to 1.3 | 1.1 to 1.5 | 1.4 to 1.5 | 0.9 to 1.5 | 1.1 to 2.2 | 1.5 to 1.7 |
| open, from corner to corner | 1.2 to 1.3 | 1.3 | 1.5 | 1.8 | 1.9 to 2.1 | 2.0 |
| open, from a corner to the middle of a far side | 0.60 to 0.66 | 0.39 to 0.43 | 0.66 to 0.68 | 1.4 to 1.5 | 2.3 to 2.4 | 2.8 to 2.9 |
| 1 % closed, the same goal | 0.60 to 0.63 | 0.42 to 0.44 | 0.66 to 0.68 | 1.5 | 2.3 | 2.8 |
| 25 % closed, the same goal | 2.6 | 2.4 | 2.5 | 2.7 to 2.8 | 2.8 to 3.0 | 2.9 |
| rooms of 25 × 25, the same goal | 0.39 | 2.1 | 2.9 | 2.8 to 3.0 | 3.0 to 3.4 | 2.9 to 3.3 |
| corridors one cell wide, without loops, the same goal | 2.9 | 2.8 to 2.9 | 2.8 | 2.8 to 2.9 | 2.8 to 3.0 | 2.8 to 3.0 |
| costs of 1 to 5, the same goal | 2.8 | 2.8 | 2.8 | 2.8 to 2.9 | 2.7 to 2.9 | 2.8 to 3.2 |
| another cost in every cell, random cells | 2.4 to 2.6 | 2.4 to 2.5 | 2.4 to 2.5 | 2.2 to 2.6 | 2.6 to 2.9 | 2.8 |

What is above 3.1 was measured at a load of over 30. Asked again at a load of 6, the same kinds of ground took 2.7 to 3.1. `tests/grid.bcyr` has four benches beside the twins that ask A\* and jump points for 40 random pairs on 400 × 400 cells.

**Planted faults**, by the state of the first review: 23 in the lines that changed, each judged by the suite, the fuzzer with its memory poisoned, and the golden rows. 20 are caught. The three that are left change no answer: the known leg worked out again, in two ways, and the grid weighed after every rectangle. Of the 13 in the draw-in, 11 fail the golden rows; the other two only leave the goal one cell farther off or nearer, which the suite sees and no answer shows. Four of them were planted again after the second review. Two that only the golden rows had caught, a known way that is taken for the leg though it comes from the cell beside the leg's start, or from anywhere, now fail the suite too.

### D\* Lite's keys and its queue (2.0.1)

**What was wrong.** D\* Lite's authors prove that one search settles no cell more than twice. That holds for exact numbers. On open ground of one cost the estimate is exact, so along every way that leads towards the start the key of a cell equals that of the cell it hangs on, and the sums in f64 put the one or the other first. Where the goal is cut off, or a way round is much longer, the cells that lose their way then count each other's costs up in turns. Random doors on open maps, by the model: of 60 on 32 × 32 cells 33 came to the cap of 4 settlements a cell, of 60 on 40 × 40 51, and of 60 on 64 × 64 59. The sweeps had asked for `not capped` all along, on maps of 14 cells a side at the most, where it does not happen. By 1.1.0's rules 175 of 360 such searches settle a cell more than twice, but only 5 of 180 doors bring it to the cap; since the port gives up there for good, it lost more by it. (Those doors were drawn by a script of the repair's own. The sweep `doors` has its own cases, and its figures are the ones in ADR 005.)

**The factor.** The estimate is multiplied by 1 − 2⁻¹². Nine factors were tried on seven kinds of map, 32 and 64 cells a side, whole and with the early stop, on ground of 1 with a tenth of the cells or the door alone up to 10¹⁵ times as dear. Searches that came to the cap:

| the dear cells cost | all of the estimate | 1 − 2⁻³⁰ | 1 − 2⁻²⁰ | 1 − 2⁻¹⁶ | 1 − 2⁻¹⁴ | 1 − 2⁻¹² | 1 − 2⁻¹⁰ |
|---|---:|---:|---:|---:|---:|---:|---:|
| the same (1,400 searches) | 255 | 0 | 0 | 0 | 0 | 0 | 0 |
| 10⁹ (600) | 140 | 131 | 0 | 0 | 0 | 0 | 0 |
| 10¹⁰ (600) | 157 | 157 | 0 | 0 | 0 | 0 | 0 |
| 10¹² (600) | 294 | 294 | 284 | 6 | 0 | 0 | 0 |
| 10¹³ (600) | 200 | 200 | 202 | 144 | 6 | 0 | 0 |
| 10¹⁴ (600) | 38 | 38 | 38 | 38 | 38 | 40 | 38 |

**How far it holds.** The table flatters: those ways cross few dear cells, and the sums over ground of 1 round kindly. What counts is the cost of the whole way beside the cheapest step, and the limit follows from the numbers. Two keys lie 2⁻¹² of a step apart, and a cost is rounded by 2⁻⁵³ of itself at the most. So no order is turned until a way costs 2⁴¹, or 2.2·10¹², times the cheapest step. What the start has moved is added to both keys and can make them equal but not turn them, and of equal keys the lower cost comes first; after 20,000,000 moves, and with ground that got ten million times cheaper afterwards, no cell was settled twice. The limit is sharp. On ground of 0.949946, whose sums round down the most just past it, a goal of 2.2·10¹² times the ground was clean over 216 computations, and one of 2.35·10¹² settled cells up to 9 times in 96 of 216. On ground of 0.51 a goal of 5·10¹² made all of 24 maps give up. Over seven other kinds of ground no goal of up to 4·10¹² did any harm. On ground of 1 with all dear beyond the door, or with a way that winds over dear cells, the first searches gave up where the way cost 10¹⁴ to 2·10¹⁴. The grid's A\* answers there, as E14 has it.

**What the early stop pays.** Over maps of one cost with random ends, 64 to 2,048 cells a side, open and with 15 % closed, 1 − 2⁻¹² settles as many cells as 1 − 2⁻³⁰ up to 512 a side, and one in 850 more above; both settle up to a quarter fewer than the whole estimate, whose ties cost work. There are worse cases. From corner to corner of an open map of 2,048 × 2,048 it settles 2,750 cells for 2,048, and between two other pairs of far ends 8.5 and 4.2 % more. Over costs from 1 to 1.0001 on 512 × 512 it settles 2.9 % more over eight ways, and 9.8 % for one of them; over costs from 1 to 1.001 on 2,048 × 2,048 2.3 %. On open ground of one cost the same eight ways take 132,403 cells where the whole estimate took 204,460. From 1 − 2⁻⁸ on it shows everywhere.

**The margin of the early stop stays.** With the shorter estimate no sweep objected any more when the margin was taken away: the estimate parts what the margin was for. It is still needed where a way costs so much that a step is a few units of the last place of the sum. One goal in three of `lazy_replans` costs 9·10¹⁴ now, and without the margin 13 to 20 of some 3,500 steps are wrong. The strip of the suite, on which an agent shows the same, has such a goal too.

**The queue.** The early stop leaves entries of cells that lie past the start, and each change of such a cell adds some. When a change finds more than two entries for each cell and 64 besides, the queue is made anew. With 2 for each cell alone, 31 golden rows fail; with the 64, one old row changed. It was tried at the start of each computation as well: nothing could tell the difference, since only a change unsettles cells, so it is not there. Between two changes computing adds entries, by the grid and not by the time in use: over 600 maps of 24 to 83 cells a side, with weighted ground, changes and leaps of the start, the queue reached 7.5 entries of 24 bytes a cell. Its block, which grows by doubling and is kept, reached 14.6.

**What got slower.** A search that has given up mends nothing, and 2.0.0 gave up at the first door. Now each change of the door is mended. 400 turns on 64 × 64 cells with a door that changes at every fifth take 589 to 718 ms with the whole computation, and took 228 to 236. With the early stop they take 24 ms, and took 33 to 34.

**The gates.** The sweep `doors` has 32 to 128 cells a side, whole and with the early stop, on ground of 1, of 0.1 and of 0.949827; a tenth of the cells, all beyond the wall, or the goal alone is dear, so that ways cost up to 2·10¹² times the cheapest step. It holds each search to two settlements a cell, and finds an estimate that is only 2⁻¹³ short on five seeds of six. `far_changes` holds the queue to the cells of the map over 700 changes. The rules `dstar_short` and `dstar_tidy` take the two repairs back, and the truth objects to each. Ten of the 454 old golden rows changed, each only in how many entries the queue has; 26 are new, and one of them is the first that comes to the cap. Of 14 faults planted in the two repairs and the margin, 13 are caught by the golden rows; the other left out a call that is gone. The reviewer planted 15 more with the old order in the batcher, and found the same: the one that is left asks for room before the queue is made anew, which changes no answer.

**The least cost rises again.** The estimate is the distance times the grid's least cost. The search took that cost over when it fell, for an estimate must not be too long, and never when it rose. So one cell that was cheap for a single turn left the estimate short until the search was made anew. No answer was wrong, and no sweep asked how far an early stop goes. By counters in the search loop, over 200 turns of a wall that shuts and opens on 256 × 256 cells: 7,424 cells are settled where no cell was ever cheap, 129,972 after one had cost 0.5 once, and 213,616 after a cost of 0. With the repair the last two are 7,292 and 7,374.

To raise the cost needs no entry made anew. A key that was made with a lower one is only too low, and the loop puts such an entry back when it comes up. But a rise makes the next fall dear, for then every entry is made anew. So the cost rises only when the start is not settled or the queue is empty. Where 122,000 entries wait and a cell far off goes between 0.5 and 1 with nothing else to do, 200 turns take 9 ms, and 828 ms when it always rises.

**A limit.** Where such a queue waits, the cheap cell comes and goes at every turn and the way changes at every turn as well, each fall makes the whole queue anew: 200 turns take 938 ms, and took 60. A cost that falls a little at every turn costs that much with or without the repair (1.7 s over the same queue). To weigh the cells saved against the length of the queue would take one more field in the record.

**The gate.** The sweep `cheap_spells` lets a cell or a road be cheap for a while on maps of up to 24 cells a side, while cells open and close and the start moves. Besides the steps and the paths it judges the work: an early stop may settle a cell only if what the way from it costs, now or before, and the least that is left to walk to it come to no more than the best way. That follows from the order of the keys, and is judged with the exact costs. With the repair none of 2,557 early stops on four seeds breaks it, and without it 267 do; by 1.1.0's rules it is 69 of the 645 on the first seed. The rule `dstar_rise` takes the repair back. Two of the 480 old golden rows changed, each only in how many entries the queue has, and 32 are new. Four faults planted in the new line are all caught.

**HPA\* over a graph that is out of date, and the batcher's queue**, are as they were. The heads of `hpa.cyr` and `batch.cyr` say what they cost.

### The bakers

**The bakers, repaired for 2.0.1.** The audit found that two comparisons had been left out of the allowance of a 10⁻⁴th (row 93): how many columns a heightfield has, and whether a floor lies below it. Both were in 1.1.0 too. The sweep that should have seen them, `whole_triangles`, set the width and depth by hand and laid the lowest corner on the very f32 of the floor. Now it takes the constructor's own count and moves the corner by one f32: with the old model 355 of 1,320 heightfields have a column or row too many and 3 of 823 triangles are lost, with the new one none, at five seeds. 40 golden rows changed. Each loses the column, the row or both that began less than a 10⁻⁴th of a cell before the end (17, 14 and 9 of them), and every other column has the same spans and the same ground.

A limit stays: more than about 1,000 cells from (0, 0) the f32s of two corners can be off by more than the allowance. Of random pieces of 16 to 64 cells, in cells of 0.05 to 1.95 by hundredths, none is wrong up to 1,000 cells out, 5.4 % are up to 3,000 and 23 % up to 10,000. Before it was 48 % in each range, and 41 to 45 % by 1.1.0's formula.

Where the sides of an outline cross a row was sorted by insertion as the crossings came, which takes the square of their number when they come from right to left. They are gathered now and put in order by merging the runs that are there, a falling one turned round first, with room for a second f64 for each corner. 2,000 corners over 1000 by 1000 cells, on a quiet machine: 7.25 s before and 0.10 s after, and from left to right 0.12 and 0.10 s. The numbers are the same, so no cell changes. The fuzzer has boundaries like a skyline for it, judged by whole numbers.

**What a cell covered in part costs** is said in the comments now, and the suite pins it. By brute force up to 1.00 cells of a radius are lost along a straight edge, and without a radius the mesh stands out by up to 1.414. A gap is closed when no whole cell fits into it: up to 2 cells along the grid and 2.12 at 45°. At the foot of a slope too steep to walk as much is lost as at an edge, and where the floor goes on beneath the slope also as much as that takes to rise by two voxels: with the default sizes 2.27 cells at 46°, where the bound is 2.29.

**Three answers change a meaning, and the maintainer chose them**: walls on a line of the grid, headroom, and ramps in tenths. Each has a rule in `rules.py` (`walls_between`, `exact_room`, `slope_snapped`), and the truth objects without it.

The rule for walls was chosen so that the promise can be proved. Say two cells side by side are both open after it, and a collider has a length. Then it reaches into neither of their two squares nor into the gap between them, so nothing lies between the middle of the one and that of the other. The truth asks just that, by the distance from that segment to each collider. Only a post, or something shorter than about three 10⁻⁴ths of a cell in the corner between four cells, is passed. A bounding box that is thin along an axis, which was tried first, is not enough: a wall aslant by a hair more, or the thin end of a wedge, is in the gap over a part of its length only.

Headroom goes from a floor's exact top to the lower edge of the ceiling's voxel. In random scenes a ceiling had to hang up to 1.88 voxels higher than `agent_height` before, and up to 0.98 now. Two limits stay. Farther than some 700 voxels from a height of 0 the f32s of a scene are off by more than the allowance, and just enough air can be refused again: 0.7 % between 800 and 1,000 voxels, 22 % between 1,700 and 3,000. And what hangs no more than a voxel above a floor is one solid with it, so that the floor stays ground for an agent of any height. That was so before, too.

The allowance for slopes is 5·10⁻⁵ of a radian, at 45° a 10⁻⁴th of the run. Within 1,000 of the origin the f32s of a ramp of 45° in tenths, twentieths or hundredths, at least 2 long, are steeper by 2.3·10⁻⁵ at most, of 1.8 million that were tried. With 10⁻⁵ some 1.2 % of ramps would still be refused within 900 and 6 % within 1,500; with 5·10⁻⁵ none are up to 1,500, and about 2 % within 5,000.

**Planted faults**: of 39 changes of the new lines 8 were not caught at first. One was a gap, an upright box as thin as a hair, and has a check now; four were in lines or an argument that did nothing, which are gone; three change no answer. A reviewer planted 58 more, of which 13 were not caught. Eleven of these change no answer. The other two were gaps: the line that turns a falling side round, which now has wedges with their tip on a line, and the size of the slope's allowance, which now has two ramps far from the origin and a check of the limit itself. 13 further changes in these places are all caught.

**What headroom takes away.** A column has one ground, the lowest surface that can be walked. So since a floor is ground from just enough air on, it hides a deck, a bridge or a ramp above it up to a voxel sooner than in 2.0.0. In 260 random scenes, a deck with ramps across a floor that goes on beneath, with five pairs of agent and voxel and any place and heading, the model was asked with 1.1.0's rules, with only `exact_room` undone, and as it is. With just enough air beneath, or up to a voxel more, 143 of 143 ways are there by the first two and none by the third; lower decks keep 55 of 55 in all three, higher ones 0 of 62. All of it agrees with a rule in whole numbers: the way is there while the voxel in which the deck begins is less above the floor than the agent is high, and before it was one voxel more. Two ways out were tried on decks of 2.0, 2.1, 2.5 and 3.0. With the floor cut out beneath deck and ramps 48 of 48 ways are there, and as many with a sheet that faces down under both. A sheet under the deck alone does it at 2.0 and 2.1, and in 0 of 24 scenes at 2.5 and 3.0, where the ramps are hidden too. The sweep `odd_bakes`, nine golden rows and the suite hold the scene.

**A passage between two walls without thickness.** With no radius each such wall on a line of the grid closes the cell on its inner side too, so two cells between them are none, and three are one. With a radius two cells and twice the radius are enough there as elsewhere, for each wall closes as many cells as the radius reaches into. The suite holds passages of one, two and three cells.

### Motion

**Motion, 2.0.1.** Five faults, and why the gates had let them pass. The truth's own `agent_tick` had 1.1.0's threshold on the square of the speed, and could not be asked about a limit that is not finite. The tolerance of `without_limit` held the distance of the farthest plane, which is just what the fault went by. A golden row held a NaN in place. And no suite gave a record a part of itself as the position.

The truth has no threshold now but the one that is documented, and says what an agent does under a limit that is not finite. `ticks` walks on maps in units of 1 and of 10⁻⁴, half the agents already on their way with a rock up to two seconds ahead, a quarter of them with one or both limits not finite. Without the repairs 308 of 19,200 forces are wrong for slow agents, and 1,386 of 18,079 for such limits, with 39 positions nowhere. `without_limit` puts a harmless plane 10³ to 10¹² away beside the others in 60 % of its cases, and allows 2⁻²³ of the best velocity and 2⁻³⁰ of that and of the least violation. The old model has 70, 76, 77 and 65 of 360 wrong at four seeds, the new one none at seven. All of motion: 156,696, 156,612, 158,969, 157,615 and 157,444 cases at the seeds 0 to 4, 0 wrong, and each of the 18 rules that motion needs is objected to when it is taken back. Four rules are new: `slow_pushed`, `force_finite`, `force_unlimited` and `index_held`.

The fuzzer `motion` walks every random walk a second time in units 2¹⁴ times as large. All its numbers scale without rounding, so the way has to be the same to the last bit. That finds a threshold on anything but the speed itself, and found the old one at once. Two walks of a thousand differ for a good reason: held off between rocks they come to forces below 2⁻²³, which move nobody. Walks that get near that are left out.

**What the easing of the planes changed.** 28 of the recorded answers of `solve_velocity` are others than in 2.0.0, all where no velocity keeps to every plane. Most differ in a last digit. Between planes that are almost parallel the answer moves farther, by 0.6 under a limit of 7.3 and by 3.9 under one of 10⁹. Held against the exact solver every new answer is within what rounding allows; one of the old ones was at 2.3 times that.

**What limits stay.** A `max_force` that is a NaN keeps no agent from what is in its way: the push has no size, so the agent stops for a tick, and stands, and what stands meets nothing, so it goes on. One of +∞ counts as the greatest f32: of 300 walks past one to three rocks 67 go into one, by 0.19 m at most, and 63 have not arrived after 30 s, nearly all of which never do ([ADR 005](../adr/005-port-api-divergences.md) row 185). The steering functions still give infinities and NaN for such a speed or force; they keep no state. A force of 2⁻²³ or less moves nobody, in any unit. A crowd still looks 20 horizons far. And the push does not ask where a path ends: of 400 goals 5 m away with a rock of 0.5 to 1.5 m beside them, at 1.4 m/s and a threshold of 1 cm, 289 are reached, and round the others the agent still goes about, 0.17 m off, after 150 s. That was so in metres before. On a map in kilometres, where slow agents were not pushed, all 400 were reached in 2.0.0, and 289 now.

**Speed.** Least times on a busy host, released build and this one in turn. A tick of an agent that stands takes 47 to 51 ns, and now 52 to 54; beside five rocks 50 to 54, and 55 to 59. The 3 to 5 ns are the question whether the force is finite. It is asked by one sum and one comparison, and one that stands is not held against the obstacles, since it meets none: without that second test a tick beside five rocks took 76 to 79 ns. An agent that moves takes as long as before: 134 to 136 and 134 to 143 ns without rocks, 264 to 268 and 261 to 280 ns past five. A squeezed step of 100 agents takes 0.96 to 1.04 ms, and 1.01 to 1.04 before.

**Half-planes that say the same (2.0.1).** The second hunt found that the search for the best velocity took what rounding leaves between two equal normals for a direction. Normals (1, 1) and (3, 3) differ in their last bit once f64 has brought them to length 1. Two things went wrong. On the line of one wall, the other one's slope was some 10⁻¹⁷ and what it was short of some 10⁻¹⁶, and their quotient became an end of the stretch that is allowed. And where nothing keeps to every wall, the second of two equal walls seemed to be broken by more than the first, so the search began on the wrong side of their bisector and lost the best velocity. No sweep had asked: `some_planes` never draws parallel normals whose units differ in f64.

Two normals within 2⁻⁴⁸ of each other, or of being opposite, are now parallel. A wall counts as more broken than the others only when it is so by 2⁻⁴⁸ of its offset and the velocity. Both numbers are the one by which the search already judges a wall to be broken, and the first may not be larger than that: with 2⁻⁴⁰, 11 of 480 pairs of walls that are 2⁻³⁵ to 2⁻⁴⁷ of a radian apart have wrong answers, and with 2⁻⁴⁴ 3 of them. The hunt had proposed to take no bisector of two normals within 2⁻⁴⁰. That mends equal walls, but of lines 2⁻³² to 2⁻⁴⁰ apart that are broken by as much, 287 of 10,924 were still broken by more than f32's rounding, by up to 2·10⁻⁴. With the margin none of 60,000 are.

`speeds` and `without_limit` now draw walls on whole numbers that are given again, turned round, or almost alike, and lines that tie. On the old model, seeds 0 to 3, 11 to 17 of 480 answers are wrong for walls given again, 25 to 41 of 480 for walls back to back, 12 to 18 of 480 for lines that tie, and without a limit 33 to 40 of 240 back to back. On the model of that repair none were, at five seeds of all of motion; what these draws could not see is told below. The bound for walls without a limit has 2⁻⁴⁸ of the numbers that go in added, since the best velocity there can be exactly 0, whose size allows nothing.

**What that left (2.0.1).** A review of the repair found two faults more, and mending them showed a third.

Two walls back to back through rest, and one across: the answer stayed at rest, 4.12 from the preferred velocity where 2.36 is possible. The last search eases each line by its own size and that of the least broken velocity, both some 10⁻¹⁵ there, and ended at a speed of about 2, where rounding is more than that. The later searches now know a velocity that keeps to all lines. Where a line seems to leave nothing, they go on from where the way from that velocity crosses it. Of 200,000 agents between two that touch them, with a third ahead, 652 stood still, 9,777 with 2.0.0, and none now.

One wall given by several points: its offset was off by the last digits of the point, which can lie far along the wall. It is divided last now, so it is off by its own last digits. And a line is taken up only when it is broken by more than all before it; before, it was held against the last one taken up. A wider margin would have mended that as well, but it spoils a few lines that are almost parallel when there is no limit.

A narrow wedge: walls through one point can leave one that rounding takes for nothing. When another wall cut the point off, the search went on into the wedge as far as the limit let it: to (9.68, −2.50) where (4.72, −4.11) is best, and without a limit to 3·10³⁸. 2.0.0 has this too, and 1.1.0's rules do not. The search now ends where the last line is just kept.

The sweeps had missed all this. `again` repeats a wall by the very same point, `back` has two walls only, and no draw had a wedge. `often`, `across` and `corner` ask for them, and so do lines that are off by up to 2⁻⁴⁶. On the model before, seeds 0 to 3, `solve_velocity` is wrong in 25 to 35 of 480, 14 to 26 of 480 and 6 to 9 of 480; on the new one in none, at four seeds of all of motion. The bound in `speeds` now goes by how far a wall is from rest, not by its point. The fuzzer's rivals may break the lines by as much as the answer does, and so it sees the first fault.

Of 2,571 golden rows 15 change: eleven in their last digits, and four between walls that are almost alike, by 2·10⁻⁶ to 0.02. 344 are new.

The velocities of 100 agents in a packed step take as long as before. Twelve walls that leave nothing take 5 to 6 % longer to solve. An agent beside two neighbours that are on one spot but for the last bits of an f64 can still get another velocity than beside one: in 29 of 22,288 squeezed scenes the second takes the other leg of its obstacle, so its half-plane really is another. In all 29 the answer breaks the lines by the least there is.

### Tiles and layers

**Worlds in tiles and layers, 2.0.1.** Two auditors found that a document whose tiles or layers are not in rising order took time that grew with the square of their number, since each went to its sorted place at once and moved all later records. 1.1.0 writes tiles in order and layers in the order of a HashMap; 1.0.0 wrote its tiles so too, and other tools may write any order. The entries are now appended as they come, sorted once by coordinates or number and then by their place in the document, and of equal ones the last stays. A heap sort in place was chosen over a merge: it needs no memory, so a read has no new way to fail, and its time has a bound for every order. Measured in CPU time, one run each on a busy machine: 32,768 tiles take 173 ms in order, 229 ms mixed and 222 ms last first, where 2.0.0 took 180 ms, 13.0 s and 25.4 s; 40,000 layers take 49, 118 and 110 ms, where it took 50 ms, 18.3 s and 35.8 s.

What a later entry replaces is held until all are read. A document that names one tile 2,000 times asks for 8,002 blocks, as in 2.0.0, but has up to 6,002 of them live, where 2.0.0 had 5. That is no more than a document of the same length holds whose tiles are all different, and nothing of it is left afterwards.

**What a change of one tile costs.** Every load, bake, join and unload numbers all polygons and makes the index of all joins anew, as 1.1.0's `reindex` goes over all of them. A tile's own joins are now found in their order and merged into the others in place, which nearly halves the time of a join in large worlds: 6.8 to 4.2 ms at 6,400 tiles of one polygon, 2.9 to 1.4 ms at 1,024 of 16, 37.6 to 20.5 ms at 784 of 400 polygons with 120,960 joins (the least of eight programs in turn, each the least of fifteen). A load takes 12 to 15 % less, since the joins are no longer copied, and an unload is as before. What is left is the index: 15 of the 20 ms of that last join. So a world made tile by tile still takes time that grows with the square of its tiles: 1,024 tiles of 16 polygons take about 50 ms when they are joined once at the end, and 1.3 to 1.4 s when each is joined as it comes (1.9 s in 2.0.0). An index made only when a search asks for it, or changed in place, was not tried: it would let a search write to the world and ask for memory there, which is the maintainer's choice.

A connection between layers costs 1.4 µs on average, but the call at which the lists double copies them all: 15.8 ms at the 524,288th.

**A tile put over one from a document** kept the corner that the document gave. The model could not show it, for it wrote k·size always; it now keeps what a document says until another mesh is put there. 27 of the 44 new rows fail on 2.0.0, all of them by the corner alone.

**The model and the port did not agree** on a document whose joins lead to a tile that is not there. When one is loaded in that place the port joins it to nothing, as its comment says, and the model kept the joins, as 1.1.0 does. No row and no fuzzer asked. The port's answer stays, since the ids in such a join say nothing about the polygons that come later. The model follows by the rule `joined_when_asked`, and `tile_paths` holds it to the joins that the truth finds: without the rule 106 of 252 worlds are wrong.

**Planted faults**: 32 by hand in what is new; 26 are caught by the suites or the tiles' fuzzer. The other six change no answer: a record copied onto itself (two), a list sorted though the read has failed (two), a sort of what is in order, and a heap begun one place too far. A reviewer planted 31 of his own, of which 27 are caught and four change no answer. He also played 8,999 random scripts of tiles and 5,999 of layers on the old library and the new one side by side: they differ in nothing but the corners of replaced tiles.

A tile that is baked in such a place is joined at once to those beside it, in 2.0.0 too, at a cost made afresh and not the document's. The 44 golden rows of documents in no order hold both: 20 change when a baked tile is joined to nothing, 20 when a loaded one is joined at once, and 8 when the document's waiting joins stay.

### Drawing, threads and logging

**Drawings, batches and the log, after 2.0.0.** Three faults that only the port had, and two sentences that promised too much. No model changes and no golden row does.

A colour that lies in the drawing was read after the drawing's block had been freed. The plain heap hides it most of the time, because a freed block keeps its bytes until it is used again: in a test of 58 calls in a row 18 gave wrong colours for three of the five functions and none for the other two, and past 256 KB the block is unmapped and the program ends. Under poison all five show it. The colour is copied before room is made. Written in place this costs nothing that can be measured (least of 14 rounds: navmesh 197 ns a call before and 195 after, a path of two points 59 and 59); as a function of its own it cost 5 to 8 ns on that path. A colour of 0 is left alone, so that one in which nothing is drawn may still be missing, as in 2.0.0. An allocator that unmaps each freed block at once, with 21,000 random drawings in colours of their own and 1,293 refusals, finds no late read. Two limits stay, and the comments state them. Waypoints that lie in the drawing are not allowed. And a drawing that is refused memory adds nothing but may have moved what is there, so the address of a colour in it has to be taken anew, as with the polygons of a mesh.

**The rest of the library was looked through for the same two mistakes.** For arguments that are read after something was freed or overwritten, the bodies of the public functions that take a pointer beside a record or buffer which they change were read, and a program compared calls whose input lies in what they replace with the same call on a copy, for functions that no earlier check had tried so: batches whose requests are a path of the last batch, with the freelist by default and by name; D\* Lite's start and next step; the mesh searches with costs, links, a filter and a carver; a mesh in space; a mesh eroded into itself; a tile that is baked again, joined and unloaded by its own place and outline; an agent, a follower and steering in space that write over their own input. 7,548 comparisons under poison, 0 differ. What reading found besides belongs to other parts and is repaired there. For flags held against 1, every comparison with 1 in `src/` was read, three times by different readers: the batch by jump points was the only one on a field that a caller sets to any number.

**Threads and address space.** 64 paths over 300 by 300 cells, five batches at each setting, three runs: under `ulimit -v 270000` every batch with 4 workers or more is refused memory, at 290000 with 16 or more, at 330000 with 64, and at 360000 most with 64. One worker was never refused. That is a limit which stays: the library does not try again by itself, since a caller's own search would then be called twice for some requests.

**A refused RAASTA_LOG** was tested only as far as the environment of the suite's own process went, and the gates run the suites without the variable: a warning at every default, or none at all, passed. The part of the first call that decides is now a private function of the value and the default, and the suite gives it a refused value at each of the six defaults.

**Planted faults** in the changed lines: 22 of 22 are caught by the three suites, with RAASTA_LOG unset. The planted fault of the gate that leaves a span open named a line that has changed; it was brought up to date and is caught.

### The gates and the suites

**What a refusal leaves behind (2.0.1).** The audit made each reader of a JSON document write its record although it refuses, and each function that takes `err` lose it. Three readers and thirty-five functions got past every suite and fuzzer. The library was right; nothing held it to that. `tests/documents.cyr` is now a table of the 61 types that have a reader, with 75 documents, each just as the type's writer writes it: the model read and wrote every one of them to the same bytes. One judge looks at a read: the record byte for byte, what it owns by writing it out again, the number of live blocks, the code and the reason, and for a document that is read, the bytes behind the record and a second reading of what is written. A reader that had little memory and does not say so has to do what it does with enough. The suite `documents.tcyr` gives it each document whole, cut off at every byte, without each token, with another token in the place of each name and value, and with memory refused after each number of blocks, all that follow or only one: 14,560 reads, 13,355 of them refused, 507 for want of memory. It writes each value with room for every number of its bytes, 5,354 times. With compiling that takes 1.7 s on x86_64. `json.fcyr` gives the judge 45,000 more, damaged at random, and every struct by position, in 5.0 s against 4.7 s for the fuzzer that it replaces.

**Planted faults.** In one build with a switch, 471 changes of single lines in the 61 readers. All 61 that lose their error, all 19 that always write and all 61 that keep what they read of a refused document are caught by the suite, and the same 141 by the fuzzer. 42 of the 471 get past the suite: they change which documents are taken, what a value is, or a word of a message. The golden rows catch 27 of them, and the suites of `grid`, `heightfield`, `influence`, `voxel` and `json` ten more. The last five make a guard always true that only saves work after a refusal, and change no answer. A review found what the first version did not see: of 22 places where a reader could swallow a refusal of memory it caught 5, and it now catches 22; of 174 faults in the writers' handling of errors 13 got past it, for a short document fitted into the smallest block without any allocation, and now none does. Of 332 faults in `json`, `path`, `grid` and `influence` the old fuzzer catches 158 and the new one 226. Three are caught by the old one alone, and the new suite catches those. The ten functions beside the readers have a line each in their own suites, and each of the ten without its error is caught.

**The gates.** Ten things are refused now, each with a planted fault in `gates_faults.py`: a module that neither bundle has, a reader without a row in the table, a table that is not all filled, a reader of bytes that no fuzzer calls, a program that uses the table with the counting of blocks off, `result_unwrap` and its like in `src/`, an example without an `.expected` file, a ported test that no program calls, a golden module that the replay leaves out, and a table in `scripts/oracle/README.md` that is not the corpus's. Five plants more show that the suite and the fuzzer see a reader that writes, is silent, takes half a document or loses blocks, and a writer that is silent.

**Limits.** The ledger sees that a function is called from somewhere in its program, not that the call is reached: a suite that returns early still passes, for the number of its assertions is held to nothing. The judge knows what a refusal must leave, not which documents must be refused: that stays with the golden rows, which hold damaged documents of every type.

**Two promises that a gate holds now (2.0.1).** SECURITY.md says that no function of raasta calls itself. That was true of the release, and a repair for walls without a thickness brought in one that did, one call deep. It swaps the two ends of the segment now, as the model does: 300,000 random segments, 142,129 of them downwards, give the same marks both ways, and no golden row changes. `hygiene.sh` builds the graph of the calls by name and refuses a ring of one or of several. The first version of the rule let two functions that call each other through, since it threw away the lines in which `tsort` names them; the planted fault showed it. The next one missed a call whose bracket stands on the line after the name, which the formatter allows; the two are put together first now, and the 13,255 calls of `src/` stay the same. Calls through pointers are not seen by the rule. They were looked at by hand: what `far` and `ways` point to in a search over tiles, layers or a mesh in space leads to no ring.

**A download that fails has to fail its step.** The release's step that installs Cyrius fed `curl` into a shell under `set -e` alone. Its real text was run with `bash -e` against a server on the same machine: a 503, once or always, ended with 0 and nothing installed, and an answer cut off half way ended with 0 after half of the script. CI's step had pipefail and retries and said the error, but it too ran half of a script that broke off. Both download the file first now: one failure is made good by the next try, a lasting one ends with curl's code (22 or 18), and nothing is run. Pipefail stays for the line that reads the pin: without it a manifest that has none gives an empty version and exit 0. `hygiene.sh` refuses a workflow that pipes `curl` or `wget` into another command, or that within one line gives a shell what they print, as in `sh -c "$(curl …)"`, `eval "$(curl …)"` or `bash <(curl …)`. Under `bash -e` each of these ended with 0 as well, after a 503 with nothing run and after an answer cut off half way with half of the script run. A download that goes into a file or a variable first ends with curl's code, and nothing is run. Six planted faults in `gates_faults.py` stand for this rule and the one on recursion, and the group hygiene has 23.

### The guides

**The guides against the code (2.0.1).** Both guides, the README, SECURITY.md and getting-started were read sentence by sentence against the comments, ADR 005 and 1.1.0's text, and most claims on behaviour were put to a program. The findings of the audit were confirmed again, and the reading found more: ADR 005 row 23 called maps open that had a fifth of their cells closed; the example for a point on a border named the wrong case; the manifest for small programs lacked the `dce = true` that its figures need; and what `raasta_log_init` does for a program that never calls it was told the wrong way round.

**A sentence drawn from one kind of scene is wrong as often as not.** Three reviews found a dozen that a program or two had seemed to prove, and other scenes refuted. An agent that wants to stand and is squeezed from two sides stays only when both come exactly evenly: 0 of 1,000 moved then, at any angle, and 1,000 of 1,000 with one of the two a thousandth farther off, by up to 1.7 m. Two agents that come head on stop when each is the other's mirror image to the last bit, along an axis or a diagonal (0 of 300 pass each). Along any other line rounding makes them differ, and all pass. The words on steep faces were measured twice on floors that end at the foot of the face, and were wrong for floors that go on beneath an object. So the guide now gives the rule for a single cell, and that was judged for every cell.

**When a cell of a heightfield is ground.** When a surface that can be walked lies in it, if only in part, unless something in the same cell rises more than `max_climb` above the highest point that the surface has there, or hangs too low over it. A judge in Python cut every triangle to every cell by a method of its own and compared the rule with the library at radius 0: 0 exceptions in 1,187,615 cells of 3,000 scenes, with faces of 20 to 90 degrees, any cell, voxel, climb and heading, a floor at any height in a voxel that ends at the foot or goes on beneath; 40,948 more cells were left out as a matter of a hair. One can step to the next cell when the highest points in the two are no more than `max_climb` apart: 0 of 1,400 faces disagree.

**What follows from it.** All on the released library, with scenes made and judged in Python. *Edges.* An agent's radius is kept from the first cell that has nothing of the floor. Along an edge up to one cell of it is lost (9,000 floors, 3,200 platforms), and up to 1.93 in the corner of a square hole. Without a radius the mesh stands out by up to a cell along the grid and 1.41 cells aslant. *Holes.* One is seen exactly when a whole cell lies in it: 0 exceptions in 12,000 holes and pits. The widest that was not seen was 1.93 cells across along the grid and 2.78 turned; 2 and 2.83 are the limits by reasoning. *Upright walls.* On level ground no way leads over one that is higher than the climb (0 of 5,600 sides of boxes and walls that stand alone), one leads over every lower one, and the whole radius is kept from the foot (2,800 scenes). The cells along the top of a box's side are ground at the height of the top. In a dip a wall's height counts from the highest ground in the cell: one 1.1 climbs high is crossed at 300 of 300 places, one of 1.3 at 1 and one of 1.6 at none. Beside a ramp whose upright side is higher than the climb the radius is not always kept, because the agent's circle reaches the ground on top by way of the ramp: in 38 of 100 scenes at 44 degrees, 16 at 25 and none at 15. *Steep slopes, the radius.* What begins less than one voxel above a floor, or two where the floor lies on a voxel's edge, is one span with it. So at the foot up to a cell of the radius is lost, and where the floor goes on beneath the slope as much more as that takes to rise by two voxels: over 3,200 scenes never more than 1.00 cells above that with a radius of 2 cells, and 1.41 without one. With the default settings that is 2.27 cells at 46 degrees, 2.10 at 50 and 1.70 at 60, and at the corners of an object with four such sides up to 3.22 at 46. *Steep slopes, walked over.* With the default settings and a climb of 0.9, ways up at 100 places, where the floor ends at the foot and where it goes on: 46 degrees and 0.7 high 0 and 100, 0.8 high 0 and 98, 0.9 high 0 and 35; 50 degrees and 1.0 high 0 and 22; 60 degrees and 1.0 high 5 and 74; 80 degrees and 1.2 high 77 and 83; 85 degrees and 1.5 high 44 and 34, 1.75 high 6 and 3. None is climbed that is higher than two climbs (0 of 800). A lean of a ten-thousandth over the whole height is enough at 564 of 1,000 places where the face stands about a line of the grid. By 1.1.0's rules in the model, of 30 places with the floor beneath, 0 are climbed at 46 degrees and 0.7 high where the port climbs 30, 0 against 30 at 60 degrees and 0.9, and 3 against 28 at 80 degrees and 1.1: most of it came with the low steps of row 87. *Hollow boxes.* A floor that goes on beneath a box higher inside than `agent_height` is the ground there, and hides the box's top: with a ramp to the top a way led onto it in 900 of 900 scenes up to `agent_height`, and in 0 of 900 from two voxels above it on. Since headroom is counted from the exact top (row 178) there is none from just enough air on. *Air.* A ceiling had to hang up to two voxels higher than `agent_height`, and has to hang up to one higher since row 178, and over a slope higher by as much more as that rises within one cell: 1,800 of 1,800 passages were open at two voxels and that rise, and 41 of 300 steep ones without that rise. A sheet that faces down no more than a voxel above a floor leaves it ground (200 of 200), and a higher one does not until there is air enough.

**Measured for the other words.** Doors between colliders, 200 places on the grid for each width and cells of 0.5: in a wall along the grid a door of two cells is open in all of them, one of 1.8 cells in 162; in slanted walls, thin or 3 thick, at 9 to 45 degrees, the width that is always enough grows from 2.4 to 3 cells; two radii are added. Outlines: of 24,000 random ones on whole numbers from 0 to 4 the model cuts 5,851, of which 256 cross themselves and have triangles that overlap, by an exact test in fractions; no simple one had any. `null` in a document: of the 411 numbers in 75 documents of every type 12 are read as infinity when they are made `null`, all of them costs of cells, voxels and polygons or a factor, and 399 are refused; links, joins between tiles and connections between layers read it too. Damage: of 7,146 documents with one digit changed 6,682 are read, and of the bytes of a mesh with one bit turned about four fifths, for there is no checksum; of 5,278 documents and 284 byte strings that were cut short none is. Tiles joined one by one against once at the end, by user time: with 2.0.0's library 24 to 25 times as long for 1,600 tiles and 29 to 30 times for 6,400, with 2.0.1's 21 to 23 and 25 times; the time grows with the square of the tiles. What the searches take beside A\* is under *Grids*. The host was busy, so the times of searches are ratios and no baselines.

**Recursion.** A call graph over the functions of `src/` has no ring, not through the pointers that a search over tiles, layers or a mesh in space is given either, and `hygiene.sh` refuses one among the calls by name; bayan's parser has one, and is stopped at 128 levels: documents of ten million brackets are refused with a code.

**Limits that stay**, and are said in the guides now: what the cells of a heightfield take, as above; an outline that crosses itself may be cut. Two more ended with 2.0.1: a wall without thickness on a line of the grid blocked nothing for the collider baker (row 177), and a limit of 45 degrees refused 366 of 1,200 ramps of 45 degrees written in tenths (row 179).

## The release, M9

**A consumer's first try failed.** Every suite and the gate's own consumer build in this repository, whose manifest names hisab, and so none had seen it: a project that names raasta alone does not build. `cyrius deps` resolves hisab, since raasta's manifest asks for it, and `cyrius build` puts it before the program, but behind raasta, and `struct field type 'HVec2f' is
declared after its use`. An `include "lib/hisab.cyr"` in the bundle does not help, and that is a defect of the compiler's. Its guide says that a second include of the same file is skipped. But when a file that is included includes another, and the program itself includes that other one further down, it is the *first* that is skipped. In three files:

```
lib/zed.cyr     struct Zed { x: f32; }
lib/uses.cyr    include "lib/zed.cyr"
                struct Uses { z: Zed; }
the program     include "lib/uses.cyr"
                include "lib/zed.cyr"
```

`cycc` says that `Zed` is declared after its use, in 6.7.5 to 6.7.9 and in 6.7.24; without the program's own second line it builds. So a consumer names hisab before raasta, as badal's users do, and every manifest in the documents does so. `scripts/doc_code.py` builds each of them as a project, and its self-test has one in the wrong order,
which must fail: when that self-test complains, the compiler is repaired, and the advice can go.

**Two more claims were wrong when they were tried.** The plan has six modules of hisab that a consumer can name in place of its bundle. M8's colours are `HVec4f`s, so `vecglam` is needed too, and the leaf `ganita`. With them a path over a grid takes 1,704,896 bytes on aarch64 where the bundle gives 3,343,296, and 1,723,904 on PE where it gives 3,377,152. The gate builds that manifest too.

**The examples** print what 1.1.0's print, line for line, with the port's answers. In `navmesh` the start lies on the border of the two polygons of an L, and so the path has one polygon, the one that holds the goal too (row 53).

**Every literal of the spec is accounted for.** `literals.py --complete` names 29 that appear in no ported file. Each was read: they are thresholds that register rows take away (45, 47, 69, 77, 90, 93 and 165 among them), or stand in a function that all modules share, or are generated constants.

**The gate** passed on the finished tree, on x86_64, PE (wine) and aarch64 (qemu): 688,635 sweep cases with 0 wrong, each of the 78 repairs needed, 128 of 128 faults in the solvers caught, and 53 of 53 in the gate itself.

## Around the core, M8

**What had no truth yet.** P4 had looked at the lengths along a path and at nothing else of these modules. So the truth came first here too: the edges of cells as exact rationals, arrows at 256 bits, the rectangle of a cluster from the cells that are in it, and what joins two from every step over their border. Its second method works in decimals and from the clusters' corners.
Then the model, and three sweeps, `drawn_grids`, `overlays` and `odd_drawings`: 85,318 cases, 0 wrong, nor at four other seeds. As 1.1.0 computes, 21,610 are not the rounded ones, all by the last digits of an f32 but for the middles of polygons (E1) and the borders of infinite cost (row 34).

**The first replay agreed on every row** of the three modules, once two slips of the replay itself were gone: a cell is two i32s and not two words, and a copy through an address without a type copies one word. Eight other seeds of the generators, 18,544 rows, are all alike.

**A bundle of `parallel` alone cannot be.** `cyrius distlib` compiles each bundle by itself, and refuses one whose types are in another. So the parallel bundle is the library with one module more, and hygiene holds its list to the first one's.

**Threads.** A call starts them, works along, and joins them. A request is taken by one atomic step, in order, and who has taken one ends it. So of the requests that fail the first in the list is always among those that were tried, and it is the one that is told. What a thread needs it has itself; only the freelist is shared, which has its own lock.
Memory from an owner that the caller names is asked for by his thread alone. The suite counts the threads that are inside at once: as many as were asked for, no more than there are requests, and never more than 64.

**The fuzzers.** `draw.fcyr` measures: the length of each arrow and its direction, each corner of a square, each cell against its cluster's rectangle. `parallel.fcyr` makes each search again by itself. With their own seeds and twelve others each they find nothing.

**Speed.** 1.1.0 has no bench for these modules. On the busy host (load 13 to 20), by the fastest of twelve runs, 64 paths over a maze of 50 by 50 take 17.9 ms with one thread, 9.6 with two, 5.7 with four and 4.0 with eight; over one of 250 by 250 412, 218, 129 and 81 ms, and 61 with sixteen.
On a map of 10 by 10 two threads take 0.60 ms where one takes 1.05, and eight 0.80: a thread costs some 30 µs to start.

**Wine.** Three `cyrius test --win` at once, in one wine prefix, cut each other off: a run stopped in its middle and still ended with 0, in 18 of 23 rounds. It is not the threads, for `debug_draw`'s suite was cut off too, and 166 runs of the program itself, side by side, were all whole. The wine server that the first command starts ends with that command, and takes the others along; with one that was
started before them 33 of 33 were whole. The gate gives each part a prefix of its own, as it did already.

**Planted faults: 646 of 666 are caught** in the three modules and in what `path`, `mesh` and `grid_flow` gained: every simple change of every line. The 20 that are left change no answer. Two more were missed here: `raasta_debug_line_from_json` and `raasta_debug_point_from_json` could write their record although they refuse a document, and no suite saw it. `documents.tcyr` holds every reader to that since 2.0.1. The 20:

- eight take away a trace span, which `surface_parity.py` asks for;
- three move an address by nothing, as the field that they reach is the first;
- two are about threads that would have nothing to do, or that the system refuses, and one copies what need not be copied;
- the other six take away a quick look, or set a number that is at its limit to that limit.

The first round left 55 of 670. **Some twenty were gaps**, and are closed: how many threads work; memory that is refused to an owner's copy; a new record over memory that held something, and a copy that fails half-way; the origin of a flow field; half a line behind another text; and edges and pairs in a document that have three members. Two lines did nothing, and are gone.

**Do the sweeps see a fault?** Of 37 in the model 33, now that one asks for a plain path too. The other four are in the branch that computes as 1.1.0 does.

**The gate** looks at both bundles now: that they are current, and that a program which includes the parallel one gets six paths from three threads, on each target. It objected at the first run, to three things. That very program did not compile. Three zeros in `debug_draw` had no reason beside them. And the ledger had the line numbers of suites that were changed after it was written. None was
in the library. All else passed on x86_64, PE (wine) and aarch64 (qemu), and the groups that look at what changed passed at the second run. 688,635 sweep cases with 0 wrong, each of the 78 repairs needed, 128 of 128 faults in the solvers caught, and 49 of 49 in the gate itself, three of them new. One had lost its meaning, since
it named a module that had not landed: it takes the marker off a ported test now.

## Motion, M7

**E9 was decided first.** 1.1.0's documentation says that closer neighbours push harder, and its code pushes with all of `max_force` at any distance. The maintainer chose the documentation, and of three formulas the linear one: each neighbour pushes with `max_force·(1 − distance/radius)`, and the pushes add up, to `max_force` at most. It is steady where a
neighbour crosses the radius and where neighbours balance each other, needs no new argument, and passes 1.1.0's four tests. The truth has it with square roots at 256 bits, and its check in decimals. With 1.1.0's formula 2,402 of 4,160 pushes are wrong.

**The model was corrected in three answers**, all of which P4 had let pass because no sweep asked:

- **A speed limit that is no limit.** What rounding may do to a velocity was reckoned as a part of the speed limit. With 10⁶ m/s an agent squeezed from two sides drifted, and from 10¹⁸ on, or with an infinite limit, it went through walls and through other agents. 1.1.0 keeps to a wall there, and gives a NaN when it is squeezed. Now it goes by the velocities
  at hand. And where no way along a line is better than another the search takes the nearest place, not the farthest. The sweep `without_limit` asks for limits from 10³ to infinity: the old form has 201 of 360 wrong, the new one none, nor at three other seeds. (Its tolerance held the distance of the farthest plane, so it did not see that such a plane loosened the others; see 2.0.1.)
- **A leader without a direction**, which only a file or a caller's own hand can give: all slots lay on the leader. The truth had +x, as `update_leader` does, and so has the model now (row 86).
- **A NaN force**, for an agent that nothing pushes and whose `max_force` is below 0 (row 159).

**The first replay agreed on every row** of the eight modules, 8,042 of them; 8,583 are there now, with the cells of a crowd far from the origin. What has a state goes through its copy or its document between two ticks of a row, so both have to hold all that counts.

**How `rvo` finds neighbours.** 1.1.0 has a hash map of cells, whose order is no order. The port sorts the agents by row, column and index in one list, and looks each row up by halving. Little changes from tick to tick, so the sort merges the runs that are there. The order is the model's (ADR 008), and nothing is allocated after the first step.

**Other seeds found a fault of the port** that the corpus and the planted faults had not. P4 had noted that the cell of a position needs the exact sign only from 2²⁹ cells on. But a coordinate of −5·10⁻³²⁴ divided by 3.3 is 0, and so it was in cell 0 and not in −1. The port asks for the sign everywhere now, as the model does, and three rows ask beside 0. Then 24
other seeds of the eight generators, 206,109 rows, are all alike.

**Exactly head on.** Two agents that come along an axis, each the other's mirror image to the last bit, stop face to face, and four at a crossing do too. 1.1.0 does the same: neither has a side to choose. Turned by 0.01° they pass. The documentation of the step says so.

**The fuzzers.** `motion.fcyr` judges by whole numbers: distances come from right triangles with whole sides, so pushes, blends, slots and the place where a ray enters a rock are exact. `crowd.fcyr` finds each agent's neighbours again and holds its velocity against rivals: points round it, the foot on each line, each corner of two. None may keep to the
lines better, or as well and be nearer to what is wanted. With their own seeds and 24 others they find nothing.

**Speed.** On the busy host, by the fastest runs: a step of ORCA for 20 agents in 25 µs, where 1.1.0 took 8.7, and for 100 agents in 635 µs, against 126; a crowd's step in 27 µs, against 9.6; `avoid_obstacles_10` in 202 ns, against 23; an agent's tick in 198 ns, against 33, with the copy that it is one of; `blend_weighted_8` in 63 ns, against 8.2; twenty slots in 703 ns, against 143. P6's bare loops, on the same core in the same minutes, took 20 µs, 534 µs, 152 ns and 60 ns for the four that it has. The figures for the record wait for a quiet host.

**Planted faults: 1,434 of 1,509 are caught** in the eight modules and in what `json` gained: every simple change of every line. Three do not compile. The 72 that are left change no answer that any row shows:

- 25 take away a trace span, which `surface_parity.py` asks for;
- five move an address by nothing, as the field that they reach is the first;
- two leave out a 0 where the stack happens to hold one;
- the rest move a tie, or take away a quick look before an exact one.

The first round left 109 of 1,513. **About thirty were gaps**, and are closed: what is written where there is nothing to say; a point for an obstacle, and an agent that does not look ahead; a speed of just 2⁻¹² along both axes; places that give their memory back when a shape becomes another; half a document behind another text; a radius without end at a slant; and the column of a crowd's cell far out,
which the golden rows show by itself now. One line did nothing, and is gone. Thirty-eight faults make a loop endless or a run too long, and were read one by one.

**Do the sweeps see a fault?** Of 398 in the model 332 are found by a share of each sweep, and golden rows see 29 more. Three do not compile, and 34 change nothing: ties, and switches between the port's rules and 1.1.0's.

**The gate** passed at the first run, on x86_64, PE (wine) and aarch64 (qemu): 603,317 sweep cases with 0 wrong, each of the 78 repairs needed, 120 of 120 faults in the solvers caught, and 46 of 46 in the gate itself. The cell of a crowd beside 0 was corrected while it ran, so the groups that look at code and tests were run again on the final code, and passed.

## The bakers and voxel volumes, M6

**The model was corrected first**, in two answers that were wrong and two that were not asked about:

- **A climb without end** let one stand on the top of a wall where no slope that can be walked is near: the model compared −∞ with −∞. The port had it right at the first replay, and one golden row showed the difference. The sweep `columns` asks for that climb now, and with the old
  model it finds 102 columns wrong of 1,886.
- **A grid of too many cells** became the heightfield of one column, as 1.1.0's documentation has it, "from which nothing is baked". That holds for a whole bake near the origin alone (one that the caller makes with `raasta_heightfield_new` and fills has a cell of ground there, wherever it lies): farther out the spare cell round the scene is less than the step between two f32s, and the one column has ground in it. A floor
  from 1,000 to 2,000 in cells of 10⁻⁶ gave a polygon without area. A whole bake gives the empty mesh now.
- A polygon collider with a corner at infinity blocks nothing, as one with a NaN does (ADR 005 row 104); and a volume from a file keeps a cell size below 2⁻²³, as 1.1.0 does.

**The method of the port differs from the model's in three places**, each of which leaves every answer as it is, and golden rows and whole numbers hold them to that. The middle of a row is asked once which sides of the outline cross it, for all of its cells. A rectangle finds its
neighbours by going round it, where the model sorts rectangles by their sides. And erosion looks at runs of ground in a row: a disc is clear when each of its rows can be walked along and so can the column through its middle; only where that fails are its cells gone over one by one.

The first replay agreed on every row of `region_mesh` and `collider_nav`, and on all of `heightfield` but the one above, once the replay read indices rightly. In `voxel` a missing pair of parentheses kept steps from going down or left: `&` does not bind tighter than `|` in Cyrius.

**The fuzzers judge by whole numbers.** Scenes and colliders lie on half cells and half voxels, and cells of 0.1, 0.3 or 0.7 are off by a hair as f32s, so every rule about what only touches is asked all the time. With their own seeds and 46 to 90 others they found no wrong answer. One question was wrongly put: whether a box
that a radius below 0 leaves without a width still blocks. By the f32s that are given it is a line or nothing at all, and the port, the model and the truth all judge by these (row 97). Twenty-four other seeds of the generators, 94,872 rows, are all alike too.

**Speed.** On the busy host, by the fastest runs: `collider_nav_20x20` in 0.079 ms, where 1.1.0 took 0.029; `heightfield_bake_20x20` in 0.31, against 0.14; `heightfield_bake_obstacles` in 1.02, against 0.28. The first form took half as long again. What is left is cutting triangles to cells, twice, as 1.1.0 does.

**Planted faults: 1,889 of 2,023 are caught** in the four modules and in what `json` and `logging` gained, by the golden rows, the suites and the fuzzers: every simple change of every line. An untouched copy passes. One does not compile, and the 133 that are left change no answer that any row shows:

- most move a tie, or take away a quick look before an exact one, a hint, or a check that is made again elsewhere;
- nine take away a trace span, which `surface_parity.py` asks for;
- some give the sign of a zero, the room that is asked for beyond what is needed, or the spare column at the edge of a whole bake's grid, which nothing stands in. `raasta_heightfield_new` over a part of a world had one there that ground stood in, until 2.0.1.

The first round left 196 of 2,030. **Some twenty were gaps**, and are closed: records made over memory that held something; an index equal to the count, in each of its three places; a copy of a heightfield without spans when there is no memory; the last voxel met exactly; triangles too far away for their cell to have a number;
a row with a hundred and twenty neighbours; a polygon with three sides to one side of a point; the reasons that refusals give; and documents cut off when memory runs out. Seven lines did nothing, and are gone.


**Do the sweeps see a fault?** 648, made in the same way in the model without 1.1.0's own branches: 509 are found by a share of each sweep, and golden rows see 63 more, most of them rectangles that cover the ground but are cut smaller than they need be. Seventy-six change nothing: ties, quick looks, and steps that are made again.

**The gate** objected twice at the first run, both times to the tests. A bench expected 21 polygons round its colliders, where the port and the model have 19. And the step that runs every suite with the spans compiled in took 1.1.0's own warning for a difference and for a warning of the compiler: it knows that one line now, and the test of it moved to
`logging.tcyr`, which always has the spans. All else passed on x86_64, PE (wine) and aarch64 (qemu), and the groups that look at what changed passed at the second run. 600,856 sweep cases with 0 wrong, each of the 77 repairs needed, and 46 of 46 planted faults caught.

## Meshes in layers, M5 part 3

**The model was corrected first.** A path goes over no polygon that is nowhere, for want of corners or with one that is no number. In a flat mesh, in space and over tiles its distance sees to that, which is no number either. A connection between layers costs what it says, and so led up to such a polygon and on
from it (ADR 005 row 148). The model asks for the polygon itself now, and the port does the same.

**The reference reader learnt maps** whose keys are numbers, from serde_json 1.0.157's `MapKey`: the digits between the quotes, as they stand. The port reads a key after its string has been decoded, and so takes a digit that is written as an escape too (row 149).

The first replay agreed on 890 of 892 rows. The other two asked a mesh with a connection of the cost -∞ for its ways, and then the one that its document gives. JSON has no number for -∞, so the connection is `null` there and comes back closed, as row 128 has it for polygons. The replay does not ask for that now.

**The suite found one difference of order**, which no answer shows: a connection from a polygon to itself was linked the other way round when it was added than when it came from a document. It leads nowhere, and has no links now. **The fuzzer found nothing**, with its own seed and 46 others, nor did other golden rows:
twelve other seeds of the generators, 9,996 rows, all alike. Its first form hardly ever found a way over a connection, which its own count of the kinds of path showed.

**What `tiled` and `multilayer` share** was moved to `mesh_search` before the second was written. `tiled`'s suite, rows and fuzzer pass as before, and the faults planted in what moved are caught by the tests of both.

**Planted faults: 434 of 457 are caught** in `multilayer`, in what `mesh_search` gained, and in what changed in `tiled`: every simple change of every line. An untouched copy passes. The 23 that are left change no answer:

- eleven take away a quick look before an exact one, a hint, or a check that is made again elsewhere;
- five add an offset of 0 the other way, and three move a tie;
- two add the same number to every way, one goes on after an error that is reported anyway, and one takes away the trace span.

The first round left 25 of 459, with one gap among them, which is closed: the document of a polygon whose layer or id is no 32-bit count.

**Do the sweeps see a fault?** 37, made in the same way in the model: 35 are found, and two change nothing.

**The gate** objected once at the first run, to two words in a comment of the new fuzzer that read like a deferral. All else passed on x86_64, PE (wine) and aarch64 (qemu). With the comment put right the groups that look at that file, and the planted faults of the one
that had objected, were run again and passed. 600,465 sweep cases with 0 wrong, each of the 77 repairs needed, and 46 of 46 planted faults caught.

## Meshes in tiles, M5 part 2

**The model was corrected first**, in three things that P4's sweeps had not asked about:

- **What is joined.** A polygon with a corner that is no number was joined to the next tile, at a cost that is none, and one whose id is another's lent that one its border: a path went from a polygon in the middle of a tile straight into the next.
  Neither is joined now (ADR 005 row 146).
- **Polygons without corners** had their middle at the tile's corner, and paths led through them, as in the flat mesh before M4 (row 134).
- **The origin that a tile stores** is k·size, which can need 55 bits. Rounded to an f64 and then to an f32, it is wrong where the f64 lies in the middle between two f32s and the product does not. A random tile never shows it; tiles made for it do, 910 of 5,600.
  An f64 that something was cut from gets an odd last bit now, which keeps the second rounding right.

The first replay agreed on 909 of 913 rows. The other four were outlines that cannot be baked: the port refuses them and keeps the tile, as was noted for M5 above, and the model had baked them to nothing.

**The fuzzer found nothing**, with its own seed and 46 others: 700 worlds each, whose tiles are loaded, unloaded, baked and joined at random, with memory that runs out. It keeps a table of what is joined beside the world, and holds each path to the cheapest that going over all
polygons finds, in the tile that has both ends first. Neither did other golden rows: twelve other seeds of the generators, 10,152 rows, all alike.

**The index was made twice.** A first form counted each polygon's links and then laid them side by side, in two passes over all joins. The second chains them in one pass, which makes loading a tile into a world of 1,024 tiles about 1.7 times as fast. 1.1.0 has no bench for that.

**Planted faults: 673 of 721 are caught** in `tiled` and in what `mesh_search`, `mesh` and `owned` gained, by the golden rows, the suites and the fuzzers: every simple change of every line. An untouched copy passes. The 48 that are left change no answer:

- fifteen move a tie, or a test against 0 where 0 gives the same, and eight add an offset of 0 the other way;
- fourteen take away a quick look before an exact one, or a hint where to look first;
- six take away a trace span, which only the build with `RAASTA_LOGGING` shows, and three go on after an error that is reported anyway;
- two change a bound of the search that stays one.

The first round left 60 of 724. **Nine were gaps**, and are closed: a way in one tile that ends at the world's first polygon, though a cheaper one goes round; the least cost when a cheap tile goes; where a new or a failed copy of a tile lies; text that is cut off when memory runs out; a tile that a document has twice,
whose first mesh was not given back; and the name in a refusal. Three lines did nothing, and are gone.

**Do the sweeps see a fault?** 142, made in the same way in the model: 114 are found by a share of each sweep, and golden rows see two more. Twenty-six change nothing: branches that only 1.1.0's own rules reach, ties, and the order in which the tiles about a position are asked.

**The gate** objected once at the first run: every step passed on x86_64, PE (wine) and aarch64 (qemu), but the compiler warned that the new fuzzer keeps 197 KB of static data, and the gate takes no warning. Its tables come from allocated memory now, and the
group that runs the fuzzers, with its planted faults, was run again and passed. 600,458 sweep cases with 0 wrong, each of the 77 repairs needed, and 46 of 46 planted faults caught.

## Meshes in space, M5 part 1

**The model was corrected first**, as for the flat mesh in M4: no path leads through a polygon without corners or with one that is not finite, and random numbers are held to 0 to 1 (ADR 005 rows 129, 130
and 134, which hold in space too). Two sums that Python keeps more exactly than plain additions do are now made of plain additions. The first replay agreed on 3,313 of 3,317 rows. The other four were one mesh, with a corner whose
height alone is no number: the port held nothing on it, as it says, and the model still found it from above. The model holds nothing on it now either.

**The new fuzzer found a fault that the truth had excused.** Its ground is made of level tiles, ramps and walls with corners at whole numbers, so whole numbers judge each answer. On three of 24 seeds other than its own a random
point was on no polygon. Rounding in f64 had taken it from a side at x = 0 to -3·10⁻¹⁷. `random_point` looks at the f32 points around such a point for one that the mesh holds, but beside zero those are far closer together than what
f64 is off by, so none of them was back on the tile. The sweeps passed over it as the tip of a needle, where no f32 point need be on the mesh. It takes numbers that lead exactly to a side, which a grid of samples has and random ones have not: of 850,000 on
rectangles with a side at zero 1,148 were lost.

- **The truth is strict now**: a step around a point is one of f32, but at least 2⁻⁴⁶ of the largest coordinate, and only where none of those is on the mesh is a point excused. Two new cases ask for points on a side at zero.
- **The rule is corrected** in the model and in both ports, for the flat mesh had it too (row 54). Without it the truth objects to 125 of 2,160 points on a flat mesh and to 122 of 2,880 in space. Five rows of `mesh` had recorded such points.
- After that the fuzzer passed with 30 other seeds.

**A first look before the sides.** Whether a polygon has a point's foot takes 118 ns to ask, and a mesh asks every polygon. Now it is passed over when the foot is more than √2 times as far from its first corner as its farthest corner is, with
room for what rounding may have done to the plane's direction. The model does the same. On 1,024 polygons `find_poly_at` takes 0.055 ms instead of 0.12, and `find_path` from corner to corner 0.52 instead of 0.62, on a busy host. 1.1.0 has no bench of
its mesh in space, so nothing of this is in the record.

**Other rows than the committed ones** were put to the port: ten other seeds of the same generators, 35,887 rows. One differed, by the sign of a zero: a random number of -0 is 0 for the port, and was -0 for the model, which follows the port now. Both meshes have a row for it.
All others agreed.

**Planted faults: 886 of 945 are caught** in `mesh3d` and in what `mesh_search`, `mesh` and `plane` gained, by the golden rows, the suites and the fuzzers. They are every simple change of every line, as in M4 part 5. An untouched copy passes.
The 59 that are left change no answer that any row shows:

- fifteen take away a trace span, which only the build with `RAASTA_LOGGING` shows;
- eleven change how much room is left for rounding, in the foot's sides and in the first look; there is sixteen times as much as is needed, and half a million random points far above needles showed no difference;
- twelve move a tie, or a test against 0 where 0 gives the same;
- twenty-one take away a quick look before an exact one, check again what is checked elsewhere, or set a number that is not read. One of them could change a random point in a triangle by the last bit of an f64.

The first round left 64 of 948. Five were gaps, and are closed: what a new polygon costs, the middle and the direction of a polygon without area right after another one, a plane that an infinite corner tilts, and the limit on polygons that are there already. The
others changed code that did nothing, and it is gone.

**Do the sweeps see a fault?** 183, made in the same way in the model: 152 are found by a fair share of each sweep, and golden rows see six more. Twenty-five change nothing: ties, looks that only save time, the room for rounding in the first look, and
branches that only 1.1.0's own rules reach.

**The gate** passed whole at the first run, on x86_64, PE (wine) and aarch64 (qemu): 594,850 sweep cases with 0 wrong, each of the 76 repairs needed, and 46 of 46 planted faults caught.

## Strings and corridors, M4 part 5

**The model was corrected first**, where writing the twin raised a question. A string from, to or through what is nowhere is none. A polygon without area has no border. A way that is planned anew as far as
some polygon can end in another one on a floor below: then it is planned anew whole (ADR 005 rows 142 and 143). A sum that Python keeps more exactly than plain additions do is now made of plain additions.
The first replay then agreed on 7,338 of 7,362 rows, every string among them. The other 24 were the reference reader of documents, which did not hold `current_idx` to the last polygon as 1.1.0 does.

**The two new fuzzers found two faults of method**, in the port and its model alike, that no sweep had asked about. The second showed only with other seeds than the committed one:

- **Sleeves with a wall on either side.** P4 judged `funnel_portals` on triangles in a row, where each cell has one wall. In cells with two, 30 of 24,000 strings told more clearance than they kept, and one of them kept less than a
  hundredth of it: it all but touched a wall. Three things were missing. A string can have to go round the end of a later portal before that of an earlier one, so a leg is now held against the ends on both sides of its cells too. A
  start or a goal can lie nearer to a wall than to its ends, which counts now. And an end that is hidden by the next one saw too much room, so that its circle could hold the next one's whole: it is now at most that
  of the next one and half the way there. The truth asked for none of the three: `berth2` and the sweep's own measure take the walls between the ends too, and the new sweep `straits` has cells with two walls. Before, it
  objected to 5 of 3,040; then it objected to none, nor to any of 144,000 more. The audit of 2.0.0 found more of the kind, in `smooth_path` too: see the record of 2.0.1.
  The truth has a second method for its own answer (`berths`), which was made to agree on such cells first: 1,512 random ones, and three known by hand.
- **Polygons behind the agent** (ADR 005 row 141). `replan_local` kept them when they no longer led to the new way, as 1.1.0 does. An agent that was pushed back into one of them had a corridor with a gap. The
  sweep `pushed_back` asks for it now.

Two other ways were tried for the first and dropped. One gave `funnel_portals` cells and walls as `smooth_path` has them: but a sleeve of bare portals can lie over itself, and then walls count that are near on the
plane and not on the way (87 of 1,968). The other counted walls that an end does not see: where a sleeve winds about a point by more than a turn, some of those belong to another layer (2 of 2,053).

**Other rows than the committed ones** were put to the port: ten other seeds of the same generators, 72,215 rows, and all agreed.

**Planted faults: 1,435 of 1,582 are caught** in `smooth`, `smooth_round` and `corridor`, by the golden rows, the suites and the fuzzers. They were not chosen by hand this time: they are every simple change of every line, such as a line that is gone, a
test that never holds, a comparison that lets a tie through or a sign. An untouched copy passes. The 147 that are left change no answer that any row shows:

- sixty-five move a tie, or ask for a side or a direction of 0, which there is not;
- eighteen go on after an error that is reported anyway, and nine take away a trace span, which only the build with `RAASTA_LOGGING` shows;
- forty-five take away a quick look before an exact one, check again what is checked elsewhere, or set a field that is written later or never read;
- ten could change an answer: how wide a hair is taken to be beside a string (eight), which side of half a turn a gate behind a corner lies on, and which of two circles that a leg cuts is put in first.

The first round left 177 of 1,590. **25 were gaps**, and are closed: what an end of the string sees past portals that fold back, or behind a wall; portals that only the last ones have room for; strings walked in the other direction; an id that is one
more than the last; what a corridor holds after it is made over memory that held something, or after a copy that failed; and a refused document whose memory was not given back. Eight changed code that did nothing, and it is gone.

**Do the sweeps see a fault?** 393, made in the same way in the model: 281 are found by a fair share of each sweep. Golden rows see fifty more, most of them ties that decide between equal strings. Sixty-two change nothing: ties, looks that only save time, and
branches that only 1.1.0's own rules reach.

**Not timed for the record yet**: the host is busy with other work, at a load of 20 to 50. `smooth.bcyr` holds the twin, and what strings cost besides, for which 1.1.0 has no bench.

**The gate** objected twice at the first run, and both times rightly: the test ledger was older than the last test, and a fault planted in the truth's `berth2` no longer showed, for the wider truth covered for it. `berths` asks for each part by itself now. The second run passed whole, on x86_64, PE (wine)
and aarch64 (qemu).

## Obstacles and an agent's radius, M4 part 4

**The first replay of erosion failed, and not always alike**: an answer depended on what had been computed before it. The port took a wall's place as a typed pointer and added bytes to it, and Cyrius steps
whole records there, so it read far behind its list. Addresses are worked out as whole numbers now. After that 2,070 of 2,074 rows agreed.

**The last four were the model's doing.** They are polygons that cross themselves. The port knows how each is wound from the ground it worked out, and the model asked again, for the piece that was left. Both are
fair for such a polygon, and the model hands on what it knows now, as the port does. No answer for a polygon that does not cross itself changed, and the sweeps found nothing wrong before or after.

**Other rows than the committed ones** were put to the port too: twelve other seeds of the same generators, some 42,000 rows, and all agreed. They showed what the committed ones lack: ten planted faults that no
committed row saw were seen there. Each of those meshes was made smaller until the fault no longer showed, to one to six polygons, and is a row with a name.

**Do the sweeps see a fault?** 96, one at a time, in the model: 60 are found. Golden rows see twenty-nine more, one of them only since a row was added for it: a disc that ends at a corner to the last bit, which
blocks nothing. Seven change nothing: three quick looks that only save time, at a disc's own rectangle, at a mesh that is narrower than the radius, and at that width along one axis alone; the order in which borders that lie on
each other are taken; a check for corners that are nowhere, which have no area either; a border at the radius exactly; and a turn that is none but for rounding, which is cut away as a sliver without width.

**Planted faults: 297 of 343 are caught** in `mesh_carve`, `mesh_erode` and in what `plane` gained, by the golden rows, the suites and the fuzzers. An untouched copy passes. The 46 that are left change no
answer that any row shows:

- nineteen only cost time: they take away a quick look that comes before an exact one, look at each border twice, or go on after an error that is reported anyway;
- eleven take away one of two things that cover for each other, such as the check of a piece's corners before and after they are thinned out;
- fourteen move a limit to where nothing lies, or change an order that no answer keeps;
- two could change an answer, and 5,255 random meshes did not show it: how two walls that both fold back within a hair are told apart, and how wide a cut's own rounding is taken for a polygon that is smaller than the radius.

The first round caught 259 of 346. **38 were gaps**: the ten that other seeds saw; a shape's text that fails to be written or read, lists that are emptied, and a carver that is made over memory that held something (seven); rows for floors that lie
over each other, doors aslant, slivers that turn over and walls that all end at one point (seventeen); a rectangle over a polygon with a corner that is there twice; two that needed a distance of
their own, such as a door whose sides are 4 apart at 2^24; and a piece that fits another only once two are one, which a search found. **Three changed code that did nothing**, and it is gone: checks for a polygon without corners where it has no border anyway, and for a side without length among sides that have one.

**Not timed for the record yet**: the host is busy, with a load of 18 to 35. Under that load the first form of erosion took 430 µs for the bench's twenty polygons. Most of it went into cuts that miss: a strip is now
held against each piece's outline first, and a side against the other polygon's rectangle. It takes 185 µs since, with the same bits. P5 had measured 69 µs for the signs and cuts alone.

**The gate** passed whole at the first run, on x86_64, PE (wine) and aarch64 (qemu), and its 46 planted faults are caught as they should be.

## The searches over a mesh, M4 part 3

**The model was corrected first**, in three things that writing the twin brought up. The sweep `odd_inputs` asks for each of them now:

- **A partial search met a polygon without corners** and stopped with an error. Such a polygon is in no path, and those on both sides of it are its neighbours still (ADR 005 row 134).
- **Ids went on past the last `u32`.** After 4294967295 a link's id is 0 again.
- **A document's second factor for a polygon counted.** The first one does, and the least over all of them bounds the search.

A goal that is no number or lies at infinity keeps a partial path where it starts, as in 1.1.0.

**The replay agreed the first time**: 1,211 rows of `offmesh` and 2,438 of `mesh_search`, at 0 ulp. 1,674 more were added to `mesh_search` after the first round of planted faults, and they agreed too.
They are small boards on which many paths cost the same, and two ways that are each other's mirror image near 2^20, where f64 is finer on one side than on the other. A distance that is
rounded in another order there breaks the tie, and the other way comes out.

**Do the sweeps see a fault?** 53, one at a time, in the model: 32 are found. Golden rows see seventeen more. Four change nothing: a closed polygon looked at first, or opened again; a bound
from polygons that all cost more than 1; and a least factor below 0, which is held to 0 a second time later on.

**Planted faults: 227 of 241 are caught** in `offmesh`, `mesh_search` and in what `mesh` gained, by the golden rows, the suites and the fuzzer. An untouched copy passes. Of the fourteen that are left,
thirteen change no answer: eight only cost time, two take another road to the same middle, two cover for each other (both at once are caught), and one looks for the nearest polygon from no start.
**One is not tested**: a partial search that goes on after a block was refused. It shows only when one block is refused and the next one given, and the freelist's hook refuses all that follow.

The first round caught 206 of 242. **Eighteen were gaps**: records made over memory that held something, and a registry that was emptied (three); a link's text (two); the order of sums (three);
an end that waits for a cheaper one (three); links that are closed or lead from nowhere, and a polygon that is an end and has a link too (three); the estimate (two); the middle of a polygon without area;
and a goal inside a polygon that is on another's border. **Four changed code that did nothing**, and it is gone: an end that waited was put on the open list a second time, where
keeping the best so far is enough and needs no memory; and a distance was asked whether it is 0 before a division that tells it anyway.

**Not timed for the record yet**: the host is busy, with a load of 14 to 25.

**The gate** passed whole at the first run, on x86_64, PE (wine) and aarch64 (qemu), and its 46 planted faults are caught as they should be.

## The mesh, M4 part 2

**Two things came out of writing the Cyrius twin, and went into the model first**:

- **One torn polygon spoiled the whole mesh.** The model passed a polygon with a NaN corner on to `closest_point`, which then gave a NaN, and its sum of areas
  left `random_point` without an answer. No sweep had asked. Such a polygon now holds nothing and gives no point, and all others keep theirs (ADR 005 row 129).
- **A random number past 1** puts the point outside its polygon, and a NaN makes it one. They are held to 0 to 1 (row 130).

**A point that is returned lies on the mesh**, wherever one of the nine f32 points about it does (E16). Random triangles need the four diagonal ones of these so rarely that no
golden row did. Triangles a few f32 steps wide, of 10^-44, need them all, with ties and with coordinates of 0; the rows have three of each kind, as far as they were found.

**Do the sweeps see a fault?** 57, one at a time, in the model: 36 are found. Golden rows see sixteen more: fourteen change some, and two stop the script that writes them. They are
the least of the costs, which only a search will show (part 3), the order of neighbours and of ties, a polygon whose id is not its place, and a corner that is there
twice. Five change nothing: a border of three polygons, which no outline has; a point on the mesh, which is nearest to itself; a ray without a direction, which gets nowhere; two corners, which
hold nothing either way; and the end of a side, taken as it is or computed.

**Planted faults: 333 of 352 are caught** in `mesh` and in what `plane`, `json` and `triangulate` gained, by the golden rows, the suite and the fuzzer. An untouched copy passes. The
nineteen that are left change no answer: eight only cost or save time; six move a point by less than an f32 can hold; three leave the owner of a copy to its buffers, which bring it
with them; one makes an empty rectangle empty in another way; and one looks again for the least cost only where that can have changed.

The first round caught 294 of 369. **42 were gaps**: whose the memory of a record is that was read or set (nine); a border told from the inside, which the searches will ask
for (five); the f32 beside 0 and below it (four), and which of the nine is taken (four); what is left of a text when writing to it fails (three); what a record held before it was
read into (three); a mesh as full as 32 bits can count (two); two polygons that share two sides of a straight line (two); and ten others. The second round showed one more, a
version 1 file that ends right behind an id. **Fourteen changed code that did nothing**, and it is gone: a check of each count in a file against its length, which the reading itself makes;
whether a ray or a point is finite, for which no sign and no distance is told anyway; and half of a double area, of which only the ratio counts.

**Not timed for the record yet**: the host is busy, with a load of 8 to 31. Under that load reading a mesh from its bytes was the one twin that stood out; with the area and the rectangle
taken in one loop, and corners asked for infinities by their bits, it takes about half of what it took.

**The gate** passes whole on x86_64, PE (wine) and aarch64 (qemu), and its 46 planted faults are caught as they should be. The first run stopped at one step, the suites with the spans compiled in:
`mesh.tcyr` did not include `logging`. With it the step passes, and each of the suite's 10,751 spans that opens closes.

## Triangulation, M4 part 1

**Three things came out of writing the Cyrius twin, and went into the model first**:

- **The last three corners.** The ears are cut until three corners are left, and nobody asked which way those turn. An outline that crosses itself could so end with
  a clockwise triangle, or one without area, and pass for a good one. They have to turn left now (ADR 005 row 123). With that the areas add up whenever an answer is given.
- **A polygon that goes round twice** turns left at every corner, and is not convex. Triangles that overlap can be joined into one; an outline's own cannot (row 124).
- **Two triangles that share an edge without length** share a point. Joining them gave a result with an edge that neither had, which the port's table of
  edges has no place for. A search for rows that a planted fault would change found it: 22 of 40,000 heaps of triangles. They are left apart now, and in
  40,000 heaps no join makes an edge that is new.

**Of 4,000 random outlines** of three to nine corners on whole numbers, most of which cross or touch themselves:

| | Cut | Refused | A line | A triangle clockwise or without area | Areas that do not add up |
|---|---:|---:|---:|---:|---:|
| 1.1.0's rules | 2,875 | 0 | 1,125 | 1,045 | 753 |
| the port's | 991 | 2,841 | 168 | 0 | 0 |

"A line" is an empty answer. 1.1.0 gives it too when it finds no ear at all, and so does not tell the two apart.

**The sign's filter** needs the least normal number in its bound (P5), and no golden row asked for it. Products just above f64's range lose digits, and then a difference larger than
rounding explains has the wrong sign: once in 60,000 triples of that size. Four such triples are rows now. The model lacked it too, and its signs are compared with fractions
whenever rows are made.

**Do the sweeps see a fault?** 34, one at a time, in the model: 30 are found. The first round found 26, and showed that nothing held joined polygons to their promise: a merge
that gives up after one pass, or that forgets the new polygon's edges, still gives convex parts. They are held to it now. Golden rows pin three of the other four (which ear comes
next, the edge without length, and a filter without a bound), and a triangle joined with itself never gives anything convex.

**Planted faults: 165 of 180 are caught** in `plane` and `triangulate`, by the golden rows, the suite and the fuzzer. An untouched copy passes. The fifteen that are left change
no answer: a step that only saves time, where the one after it finds the same (eight); a bound that is half as wide, and still wide enough (one); equal
indices, which are the same whichever is taken (one); one more try of an ear that has just been refused (one); counting where a polygon starts to fall instead of where it starts to rise,
and letting through one that does neither, which turns back on itself (two); and which outermost corner tells how the outline runs (two). An outline that is cut into left turns alone
turns left at each of those, and any other is refused either way; 60,000 outlines agree.

The first round caught 146 of the 179 that could be planted. **Ten were gaps**, and are caught now: products below f64's range (four), an outline whose only ear is the last one
tried, which edge a merge goes back to after a join (two), and memory: how much the answers take, and whose the work is done in (three). Seven more changed nothing because the code
that they changed did nothing. It is gone.

**The literal checker had a hole.** `# own:` in a file's header says that its float literals are the port's own. It was looked for in every line, and a sentence in the middle of `path.cyr`
began with it, so that file was never checked. Only the header counts now, and a case in the checker's self-test holds it to that. The file had nothing to report.

**Not timed for the record yet**, as with HPA\*: the host is busy, with a load of 16 to 53.

**The gate** passed whole at the first run, on x86_64, PE (wine) and aarch64 (qemu), and its 46 planted faults are caught as they should be.

## HPA\*, M3 part 3

**The model lost two checks and a search**, none of which changes a path. Each was work that could decide nothing:

- whether a piece's first cell is open was asked twice, where the step onto it had been checked just before (two checks);
- a crossing that no longer holds was put to the grid's A\*. It is a straight step, which fails only when the cell at its far end cannot be entered, so no other
  way leads there either. 1.1.0 asks only when that cell is closed, and is refused at once. In the port an infinite cost closes a cell too, and there the search
  would have looked at every cell that can be reached before it gave up. A planted fault that changed nothing showed this one.

It gained what the paths did not need: where a place's cluster is and what its bounds are, and the nodes and edges that a caller can count and look at. The
planted faults then showed three small things in the module that did nothing either, and they are gone.

**A way that was opened after the build is not missed.** 1.1.0 documents that it may be. In the port the grid's A\* has the last word whenever the graph has no
route, or a piece of one cannot be mended (E12), so there is a path exactly where there is one on the map as it is. What a graph out of date still costs is
length and time: over changed maps 115 of 1,200 paths were dearer than the best, by 3.9 % over all of them and 4.3 times as dear at worst. Neither has a bound but the grid's size, and closed cells alone do it, since each piece that is cut is looked for over the whole grid by itself. With a wall across each cluster on the way, and its gap at the far side, a path was 20 times as dear as the best over 256 cells a side; and 126 pieces that were cut took 30 times as long as one A\* over 2,048. The sweep, the suite and the fuzzer hold the answer to that now.

**Do the sweeps see a search that is wrong?** 45 faults, one at a time, in the model: 39 are found. Six give paths that can still be walked, which is all that the
documentation asks for. Golden rows pin four of them: a start that is not kept inside its cluster, no estimate, and mending in the cluster alone or over the grid alone. The other
two change nothing. The sweep `clusters` was made sharper for this: it judges where the clusters lie, the graph's nodes and the cost of each of its edges by themselves.

**Planted faults: 245 of 252 are caught** in `hpa` and in what `grid_search` gained for it, by the golden rows, the suite and the fuzzer. An untouched copy passes. The seven
that are left change no answer: a slot too many in the search's memory; an owner that the copy of a buffer sets again (two); a search that is made and whose
result is not used, or a pair that is looked at and skipped (three); and a guard for a closed node that is reached more cheaply, which only rounding could bring about.

The first round caught 219 of the 248 that could be planted. **Nineteen were gaps in the suite**, and are caught now:

- where memory comes from (thirteen): a record that forgets its allocator, after a drop, in a copy, or for a search's own memory, takes it from the
  freelist, and nothing asked. The suite runs everything now while the freelist refuses every block;
- a copy that forgets two of the counts, and one that found no memory and keeps what lay there before (three);
- an entrance that is read twice into the same record, and one that is written while a block is refused (two);
- a second piece that is mended when there is no memory for it, which was covered up by what the first had left.

A twentieth showed in the second round: the same for a search that mends in a larger cluster than the start's. The path back from a narrow cluster at the edge
asks for that. Three faults of the first round changed nothing because the code that they changed did nothing. It is gone.

**The gate** passed whole at the first run, and its 46 planted faults are caught as they should be.

**Not timed for the record yet**: the host is busy, with a load of 44 to 64, and the two twins wait. Within the same runs `hpa_200x200_batch20` takes a thirty-seventh
of what `astar_200x200_batch20` does, where Rust's record has a thirty-eighth, and building takes 3.1 times as long as the twenty paths, where Rust's has 3.4.

## Searches spread over frames, M3 part 2

**The model changed in three places before it was transcribed**, none of which changes a path:

- the number of cells expanded goes on over a new start (E13), so it never falls while a search runs;
- the batcher's ids start again at 0 after 2³² − 1, as 1.1.0's do, and who came first is kept apart from the id;
- each active request takes its share off the budget. The shares are never more than all of it, so 1.1.0's guard against going below 0 is not needed.

**Do the sweeps see a search that is wrong?** 51 faults, one at a time, in the model: 50 are found. The other lets a budget of 0 count as a step over a
map of other sides, which a golden row and the suite pin. The sweep `requests` was made sharper for this. It keeps its own record now of
who asked first and how urgently, and asks of each frame: does a budget get used, are no more active than may be, does the most urgent request
that waits start first, and is none started in vain. In 64,872 cases 0 are wrong. In 4 of them the path is not the cheapest, all on maps that changed while the
search ran: the documentation asks for a path that can be walked, and E13 gives that.

**Planted faults: 179 of 180 are caught** in `incremental`, `batch` and what `grid_search` gained for them, by the golden rows, the two suites and the
fuzzer. An untouched copy passes. The one that is left changes no answer: a frame that takes 1 off its budget for each request, not the request's share. The shares are
never more than the budget, so it ends with the last request either way.

The first round caught 168. **The other eleven were gaps in the suites**, and are caught now:

- a copy of a search that forgets which cells are closed, or how much it holds (four): each copy was made on ground where no cell is reached twice, and
  none was given a larger search while memory ran out;
- one block of a copy, or of a new search, that is refused while the next is not (two);
- that there is no path, when the frame has no room to say so: it was never the first answer of a frame;
- an answer's id after it is made new, and after a copy that found no memory (two), in a record that held 0 before as well;
- a batcher that is dropped while requests are active, and one that is made in memory that held something (two).

The suites' own allocator fills each block with ones now: a cell that nobody wrote about is closed, and its way in leads off the grid.

**The gate** passed whole. Of its 46 planted faults 45 were caught as they should be. The other, a suite that asserts nothing, was caught too, but
`gates_faults.py` still waited for the number of suites that there were before this part. It counts them now, and the fault was planted again.

**The nine twins that waited for a quiet host are timed**, in five runs with a load of 0.3 to 1.5 and the floor at 12 to 13 ns. The first run was about 6 %
faster than the other four, and the record holds the least, as it does for the others. "P6" is its loop on the same core in the same runs:

| Bench | Cyrius, ns | against Rust | against P6 |
|---|---:|---:|---:|
| `theta_50x50` | 59,048 | 1.3 | 0.73 |
| `theta_50x50_obstacles` | 208,497 | 1.7 | 0.95 |
| `lazy_theta_50x50` | 30,880 | 2.7 | — |
| `flow_field_20x20` | 60,808 | 2.9 | 1.59 |
| `flow_field_50x50` | 459,495 | 2.7 | 1.47 |
| `influence_stamp_circle` ² | 1,648 | 2.7 | 0.86 |
| `influence_decay_100x100` ² | 1,774 | 2.4 | 0.92 |
| `dstar_compute_50x50` | 5,331,000 | 2.1 | 1.37 |
| `dstar_replan_50x50` ¹ | 5,279,000 | 2.4 | 1.36 |

¹ and ² mark the Rust rows that are no baselines ([the record](../benchmarks-rust-v-cyrius.md)). The port's own `dstar_mend_50x50`, which closes one cell and mends
the search, takes 211,994 ns: a twenty-fifth of a new search. 1.1.0 has no bench of `incremental` or `batch`.

## D\* Lite, M3 part 1

**The model changed in four places before it was transcribed.** None of them changes an answer of the search itself:

- once it has given up (E14), computing and telling it of a change do nothing more, and nothing takes that back but a new search;
- at the cap on expansions it gives up too, where 1.1.0 stops with cells unsettled. No input of these sweeps came to it, since their maps were small. On larger ones a door that shut did, until 2.0.1 made the estimate a hair short (see the record of 2.0.1);
- the grid's A\* answers with the steps that were allowed when the search was made, as the search itself does;
- asking for a step or a path changes nothing: only working out a cell's cost can make it give up.

**Do the sweeps see a search that is wrong?** 43 faults, one at a time, in the model: 37 are found. The other six change no answer: no
estimate at all, or one from the goal, which only make it settle more; the start's own check and the cells already walked through, which are nets; a cap
half as large; and the last of several equal steps, which the golden rows fix. The first round showed **two gaps**. A search that forgets how far its
start has moved was found once or never, and one that keeps its old order when cheaper ground appears never:

- the new sweep `carried_off` sets the start down anywhere on wide, open maps, and closes a cell on its way. The ways to forget a move give
  28 to 32 wrong paths of 769. The scene was chosen by measuring 60 kinds: on maps 10 cells wide they give one wrong path in 300;
- `lazy_replans` lays roads now that are cheaper than any ground before them.

The path after an early stop is judged as well as the step. The whole sweep has 508,154 cases, 0 wrong, and each of the three repairs is still needed.

**Planted faults: 150 of 161 are caught** in `dstar`, by the golden rows, the suite and the fuzzer. An untouched copy passes. The eleven that are left change no
answer:

- the queue's way down looks one place past its end, where the entry that is being put back still lies (two of them);
- a row below 0 is not asked about: the index that comes of it is below 0 as well;
- the grid's least cost is taken over when computing starts, and not when the search is made;
- the costs that the neighbours have start with whatever the memory held (two): each is worked out before it is used;
- the early stop does not ask whether the start is settled: if it is not, its own entry comes first;
- the cap on expansions is half as large, or gone;
- two entries with the same key and another cost, of which the older is taken for the newer;
- a cell whose two costs are equal is taken for one that got cheaper, but such a cell was passed over just before.

The first round caught 131 of 160. **Seventeen of the others were gaps in the suite**, and are caught now: memory that is refused once and then
given, which no hook of the freelist does; whose the memory is that a path is made in; a record over memory that was not empty, and one that was
dropped; a path that is asked for before a change is worked in; the queue's room for nine entries; and the grid's A\* after giving up, on maps where
nothing is dear any more. One was **a check that did nothing**, which is gone.

**The agent of the suite walks along a strip of 32 by 8 cells.** On 30 by 30 the plain solver that judges each step made the suite the
slowest there is: 26 s of processor time under qemu with `--bounds`, now 9. A short way will not do: on 18 by 18 to (17, 12) the suite no longer sees that the
margin of the early stop is gone (row 31), since the rounding of the keys does not add up to it. Of 632 walks that were tried 38 show it, and on the
strip one to each of the four goals tried does. By itself the suite sees 124 of the 161 faults, and saw 123 before.

**The gate needed two changes.** Two of its planted faults said that `dstar.rs` had landed, which is no fault any more: they name `debug_draw.rs` now, a
module of M8. And the self-test of the solvers waits 1,800 s for a planted fault, not 600: the limit is there for one that never ends, and a host with a
load of 97 reached it with nothing wrong.

**Time**, within one run on a busy host (load 65 to 97 on 16 threads): a change of one cell in the middle of 50 × 50 is mended, with its path, in a
twentieth of what a new search takes (0.52 ms against 11.0). 1.1.0 has no bench of that: its `dstar_replan_50x50` makes a new search. The twin
takes 1.2 to 1.5 times what P6's loop takes on the same core.

## Flow fields and influence maps, M2 part 5

**Do the sweeps see a field or a map that is wrong?** 33 faults, one at a time, in the model: 32 are found. The other opens a closed cell again, which
changes no answer. Influence maps had no truth of their own before this part. It keeps each value as a rational and rounds it once where it is
stored; the new sweep `influence` holds the model to it.

**Planted faults: 141 of 146 are caught** in `grid_flow`, `influence` and what `grid` and `json` gained for them: 115 by the suites, 26 by the golden
rows. A copy with a comment changed passes. The five that are left change no answer:

- a clone that starts without its owner, which the copy of the values sets again;
- no question whether two rows of cells overflow: twice any width past the i64s is negative, and is refused as such;
- the last 64 values decayed as a remainder, by the same product;
- the greatest value found with `>` in place of `_raasta_max`, which keeps the first of two zeros too;
- a cell size that is the least one replaced by the least one.

The first round caught 139 and showed **one gap in the suite**: a circle of a negative radius was stamped only where nothing was left over from a
circle before it. It also showed **two checks that did nothing**, which are gone: whether the goal was reached before the arrows are written, and
whether a document's cell size is a NaN, which no document can say.

**A search without an estimate still works one out**, times 0. Skipping it takes 7 to 9 % off a flow field and puts 3 % on A\* over 50 × 50 cells, in six
runs of each version in turn on a busy host. So it stays.

**Not timed for the record then** ([M3 part 2](#searches-spread-over-frames-m3-part-2) has the times): the host was busy, with a load of 12 to 130. Within the same runs `flow_field_50x50` takes 24 times what
`grid_astar_50x50` does, where Rust's record has 30. Beside P6's loops the flow fields take 1.35 and 1.38 times as long, since they run the search
that all share and P6 had one of their own; a circle takes 0.86 times and decay 0.97.

## Paths at any angle, M2 part 4

**Do the sweeps see a Theta\* that is wrong?** 42 faults, one at a time, in the model's sight, its cost of a leg and its two searches: 32 are found as
wrong answers, in `sight`, `any_angle`, `weighted_legs` or `published`, and 6 more as routes that got longer or dearer. The four that are left change
nothing that this sweep could see: Theta\* without an estimate, which only takes longer; the step instead of the leg where both cost the same,
in either search, which adds cells where nothing turns, as the sweep `straight_ways` of 2.0.1 finds; and Lazy Theta\* with an estimate by grid length.
The golden rows hold the port to the model in all four.

**Planted faults: 96 of 104 are caught** in `grid_theta`, 80 by its suite, 15 by the golden rows, and one only by the fuzzer: a way whose cell before is
the one with index 0. A copy with a comment changed passes. The eight that are left change no answer:

- a leg over ground of cost 1 has its cells counted one by one, and costs its length all the same;
- a leg along a row, or a column, starts from another part where it would leave it, which it never does (twice);
- a cell is looked at along a leg that would change nothing (three ways to say when);
- another weight for a search whose estimate has none;
- Theta\* too looks along each leg again when it leaves the cell at its end: it looked before.

A ninth in the first round was a check that did nothing: sight looked at its last cell, which is known to be open. It is gone.

**Looking less**: 1.1.0 looks along every leg and then compares costs. Here the leg's cost comes first, and nobody looks along one that would change
nothing. Sight has no effect, so the answers are the same, bit for bit. Four runs of each version, in turn on a busy
host: `theta_50x50` takes 0.82 times as long, by the medians, and the other two twins as long as before.

**Not timed for the record then** ([M3 part 2](#searches-spread-over-frames-m3-part-2) has the times). The host was busy, with a load of 17 to 30: the floor was 16 to 31 ns, which is 12 when it is quiet. What can be
said is what the same five runs say of each other: `theta_50x50` takes 3.2 times what `grid_astar_50x50` does, `lazy_theta_50x50` 1.7 times, and
`theta_50x50_obstacles` 2.0 times what A\* does on that map, where Rust's record has 7.9, 2.1 and 3.5. Beside P6's loops the two of Theta\* take 0.67
and 0.97 times as long.

## Jump points and queries, M2 part 3

**Do the sweeps see a jump point search that is wrong?** They were written before the module, so this was asked of the model first: 18 faults, one at a
time. 17 are found, most by several sweeps, by up to 78 of the 108 larger maps. The other opens a closed cell again, which changes no answer.

**Planted faults: 103 of 106 are caught** in `grid_jps` and `query`, 78 by the suite of the searches, 9 by the query's, 13 by the golden rows, and
three only by the fuzzer. Two copies with nothing changed but a comment or a blank line pass. The three that are left change no answer:

- the cell at a side that is not there is read, and what was read is not used;
- a way to a closed cell is tried, and ends at once;
- a jump point that is closed already is looked at again: nothing gets cheaper by it.

The first round caught 97. **Three of the nine it missed went on after memory was refused**: the suite's map was too plain for jump points to
open many cells, so it has pillars now. One took four times the memory that a query says it takes. **Two read cells past the grid's edge** and stopped at places where nothing turns, which costs
time and no path shows. So the fuzzer now compares every jump, from every cell in every direction, with 1.1.0's own definition of it.

**Timed** in the same runs as P6's loops: 0.45 times P6's over open ground of 50 × 50 cells, 0.40 of 100 × 100, and 1.16 among walls. P6 read
each cell at the side of a run twice, once as the one beside it and once as the one before; here it is read once. Against Rust's record that is
1.5, 1.3 and 2.6 times, where P6 forecast 3.2, 3.3 and 2.2. A query takes 2.6 times Rust's, and 5 % less than A\* that takes its memory anew.

**When jump points pay**: on the benches' walls they take 0.22 times what A\* takes. Over open ground, from corner to corner, which is all that the benches
ask of them, they take as long at 50 × 50 and 1.6 times as long at 100 × 100, in 1.1.0's record too (2.4 and 4.1 times), whose documentation
calls them significantly faster. Measured for 2.0.1 between random cells, on 50 to 1,600 cells a side: about half of A\*'s time or less where walls make
rooms or corridors, half to two thirds in corridors one cell wide, and about half to four fifths where one cell in a hundred or more is closed. Over open ground
it depends on the goal: longer to one that is near, or about along a row, a column or a diagonal, and 0.12 to 0.46 times from a corner to the middle of a far
side. With just a few single cells closed they gain up to some 400 cells a side, and take up to five times as long beyond.

## Planted faults, M2 part 2

**`grid_search`, and what it added to `owned`: 151 of 155 are caught**, each planted alone in a copy: 123 by the suite, 26 by the golden rows, and two
only by the fuzzer. A copy with a comment changed passes all three. The four that are left change no answer:

- an entry of the open list whose cell is closed already is expanded again: nothing gets cheaper by it;
- where two searches meet, a closed cell is counted once more: its sum was counted when the later of its two costs came in;
- a short fill in vector lanes too, which writes the same words;
- no check that the components' numbers run out: that takes 2³² of them, and as many cells.

The first round caught 143, and what it missed was worth having:

- **Gaps in the suite**, closed since: a record that keeps the last search's weight, a block that is refused although the next ones are there, a
  refusal in the middle of a search that a later one hides (twice), the numbers' queue refused while they have room, and a message written on success.
- **A gap in the golden rows**: the estimate is the weight times (the distance times the least cost). In the other order its last bit differs, and with
  it the path on about one map in 100,000. The corpus has one of those now.
- **Code that did nothing**, removed: a width set to 0 for a rectangle without cells.

## The searches of M2 part 2, timed

The twins of the benches took about 1.6 times P6's loops at first, on the same core and in turn with them. What was tried:

- the steps from a cell as a mask of eight bits in place of a list of cells: 16 % off connected components, and little off A\*. Kept;
- the distance and the estimate `#inline`: 4 % off A\* across a 50 × 50 grid; the others moved by 7 % less to 6 % more, which may be the noise
  of a busy host. Kept;
- the grid's and the search's fields in locals, the neighbour's index without a multiplication, and the opening of a cell, the steps and the
  next cell `#inline`, alone and together: no better by the least of 600 short windows, so the plain form stays.

**Where it stands**, timed again on a quiet host after the part was committed: 1.26 to 1.44 times P6's loops in the same runs, and 1.71 across
a 10 × 10 grid. P6's loops leave out the checks of arguments and the building of the path, and their heap checks neither its room nor its costs
and returns no code. How much of the difference that makes was not measured. Against Rust's record the searches for a path take 1.8 to 3.7 times
as long, where P6 forecast 1.8 to 2.7; connected components take as long as Rust's (1.02), where it forecast 0.8. See
[the benchmark record](../benchmarks-rust-v-cyrius.md).

## Planted faults, M2 part 1

**`grid`, and what it added to `json` and `mathx`: 148 of 152 are caught**, each planted alone in a copy: 143 by the suite or the golden rows, and
five only by a fuzzer. The four that are left change no result. They take a shortcut away: a cost that is set to what it was, a recount one step
early, a rectangle without rows, and a NaN radius that no cell is within.

The first round caught 132 of 154, and what it missed was worth having:

- **Gaps in the suite**, closed since: cells that differ in one coordinate only, a clone's owner, a record that is not zeroed, a row so far off that
  its index wraps round to the first, distances whose squares take more than 63 bits, a first block that is refused alone, and an empty grid
  2³¹ cells long, where the search for an open cell must not start.
- **Code that did nothing**, removed: a check for a quotient below its whole number, which rounding cannot give (in the model too); a NaN test that
  `f64_to` makes itself; and counts that were always written again.

## Planted faults, M1 part 3

**`logging`: 45 of 47 are caught**, each planted alone in a copy: 41 by the suite, and four by a program that takes the bundle and reads
`RAASTA_LOG` from its environment, as the gate's does. The two that are left change how `Z`, or a character below `A`, is lower-cased. Neither gives
a letter of a level's name. With E28, whose default is `warn`, the old default is a 48th fault, and it is caught: 46 of 48.

**The gate: 46 of 46 are refused**, and the seven copies with no fault pass. New are a bundle that does not read `RAASTA_LOG`, a span that stays
open, and a result that is another with the spans.

**A repair of the fault runner.** Its copies shared one wine prefix, and there a suite on PE now and then ended without its output: 8 of 18 runs
of the suites from six copies at once, and 0 of 12 with a prefix for each. So a fault could be reported by a step that had not seen it, or a sound
copy be refused. Each worker has its own now. The gate itself runs alone in its prefix and was never touched.

## Planted faults, M1 part 2

**The modules: 76 of 80 are caught**, each planted alone in a scratch copy, by the suites, or by the fuzzers where they see nothing.

| What | Faults | Caught |
|---|---:|---|
| the region in `owned` | 10 | 10 |
| `json`: writing | 5 | 5 |
| `json`: reading | 35 | 33 |
| the error's codec | 7 | 7 |
| `path` | 23 | 21; a refused request that is written all the same, by the fuzzer alone |

The four that are left change no outcome:

- a tree that is kept although memory was refused while it was made: bayan gives none then;
- a field that is looked up after the read has failed: the first failure stands;
- `memcpy` for `memmove` where a path is filled from its own last points: they only move down, and a copy that runs upwards is right there;
- a status that is written after memory ran out: the code is the refusal's either way, unless the status is none too.

The first run caught 68. The other eight showed gaps, each closed by an assertion: a size that wraps round when it is rounded up, a region of
several blocks, what a negative length and a negative count say, the reason for refused memory, which names no place in the document, a reason
that has no room, one whose place has none, and the owner of a result that is read into.

**The gate: 43 of 43 are refused**, and the seven copies with no fault pass. One was missed at first: the fault that leaves public functions
untested took two groups out of a suite, and part 2's suites run the same functions. It now plants as many untested functions as `src/` has.

## Planted faults, M1 part 1

**The modules: 50 of 52 are caught**, each planted alone in a scratch copy, by the suites, or by the fuzzer where they see nothing.

| Module | Faults | Caught |
|---|---:|---|
| `mathx` | 8 | 8, by the golden rows |
| `owned` | 14 | 14; a text's room of 40 bytes in place of 48 by the fuzzer alone |
| `heap` | 13 | 11 |
| `error` | 17 | 17 |

The two that are left look one entry past a heap's end, where the entry that is being moved down still lies. It is compared with itself, so nothing
changes. The first run caught 45. The other five showed gaps, each closed by an assertion: growth copying what lies past the old block, a
count that wraps round with the length, the owner of a refused clone, a refused clone of an error in a record that held something, and a
message that is the beginning of another.

**The gate: 43 of 43 are refused**, and the seven copies with no fault pass, one of them with a made-up module more. New among them are a constant
that is not the generator's, and a heap that breaks ties the other way, which the replay and the fuzzer each refuse. The first run showed that the
suites' and the last group's copies had no corpus to replay; `gates.sh` writes it for them now.

## Planted faults, M0 part 5

`scripts/gates_faults.py` puts one fault at a time into a copy of the tree and runs the group of `gates.sh` that should refuse it. **41 of 41 are
refused, each by the step that is there for it.** Every group first has to pass on a copy with no fault, and the build, the suites and coverage also
on one with a made-up first module, so that the steps which wait for M1 have been seen to pass and to fail.

| Group | Faults | What they are |
|---|---:|---|
| the lock, hygiene | 9 | an edited file in `lib/`; format, line length, a missing comment, an abort path, an include; a step that says nothing, writes into `lib/` or stages |
| reference | 14 | digests and the generator; the spec and its record; a literal; a module without its surface, its tests or a true marker; stale ledgers and Rust times; the upstream ledger; links and names |
| build | 5 | an entry that does not compile, warns, or fails on PE alone; a stale bundle, and one that calls what nothing defines |
| suites | 6 | a wrong value, a suite that asserts nothing, a warning, output that differs on PE or on aarch64 alone, a read past an array's end |
| probes, last | 4 | a changed triple of P5; a bench and a fuzzer that fail; a module that no test runs |
| truth | 3 | a broken solver, the model without a repair, a repair that nothing shows to be needed |

The truth group's copies run a few sweeps only. That its checks see mistakes in the solvers and the model is what `truth_check.py --self-test` (118 faults)
and `sweep.py --undo` (71 repairs) show, and both are part of the gate.

## Planted faults, M0 part 4g

**P5: 5 of 5 are caught**: no least normal in the filter, no bound at all, an upright edge taken for a zero, a level edge taken for one, and the call's
answer dropped. The first was missed until some triples lay so low that the *differences* round, 2 of 2,048 of them.

**P6: 8 of 12 are caught**, each planted alone in a scratch copy: ties by the higher index, a short √2, a lane fill that stops early, a funnel that
does not narrow on a line, an agent that makes the whole of the change, a decay and a stamp off by a hair, and no snap to a cell. The funnel never ends, so
`run.sh` gives each program a minute.

The other four change no digest: sight past a corner, an ear on a straight corner, no side for a tie, and an edge that only touches a
cell. The benches' scenes hold no case that shows them. **So P6's digests say that the timed loops do the benches' work; they do not say that a
function is right on its edges.** That is for the golden rows and the truth gate of each module. P4's sweeps judge the model on such edges.

## Planted faults, M0 part 4f

122 faults were put into scratch copies of the two models, beside the 13 repairs taken away: **110 are caught.** The other 12 change no answer
that can be called wrong. Four make other rectangles of the same cells: in up to 1,590 of 6,000 grids, and each of those meshes is
right too. One looks at a pair of cells from one side only, and changes nothing in the 6,000. The rest are limits that no case can stand on exactly, a
shortcut that gives what the long way gives, a margin round the grid, and a count that corrects itself.

The first run caught 88 of 113, and 11 of the misses were gaps in the sweep. Nothing asked for neighbours in order, for the last grid that is
allowed, or for a box whose corners are the wrong way round. No triangle had its corners on whole cells, where touching a cell and being in it differ, and no
radius ever ended just short of a cell. One more fault showed code that was not needed, and it was taken out.

**Three mistakes were the sweep's own.** The rooms were judged by a rule that forgot E25: from the top of one box an agent steps to the next, and over a
wall that is no higher than `max_climb` from there. Seed 1 showed it, and 101 seeds of the corrected rule are clean. A sweep had the name of another family's and silently took its place; `sweep` refuses that now. And the
allowance for slivers was stricter than anything 1.1.0 or the port promises.

## Planted faults, M0 part 4e

141 faults were put into scratch copies of the three models and of the path lengths, beside the 9 repairs taken away: **139 are caught.** The
other two take away the fallbacks that never ran.

The first run caught 125 of 146. Seven of the rest changed no answer. Two of them showed code that was not needed, and it was taken out: the
upward half of a density cell's correction, and the size of a plane in the noise it is allowed. The others showed gaps in the sweep: no planes
that all but coincide, no agent about to land on another, no plane at infinity beside a real one, no agent at NaN in a crowd's cells.

**The mistakes were the sweep's own this time**, five of them, and other seeds showed two:

- two borders of an obstacle can be equally near, and either is right;
- agents in a ring head for the very spot where the others will be, so that every way out is as short;
- the corner of two planes 10⁻⁸ apart in angle moves by 5·10⁻⁹ with the last bit of an offset. The first rule for that, planes that all ask for
  more, failed for planes that face each other. The rule now asks whether the answer is the best for planes moved by no more than the noise;
- the allowance for a long walk did not grow with its length;
- an expectation of two agents that turn although they only just touch.

**One mistake was in the model and in the solver alike**, so that no sweep could show it: where neighbours balance each other, `separation`
gave nothing, and 1.1.0 gives the small mean itself. It was found by reading. All branches of the eight modules were then read against
`rust-old/` once more, and nothing else differed.

## Planted faults, M0 part 4d

151 faults were put into scratch copies of the three models, beside the 6 repairs taken away: **146 are caught.** The other five change no
answer: three only do work twice, and two leave out parts of the order of connections that a stable sort keeps anyway.

The first run caught 110 of 148. Most of the rest showed gaps in the sweep: no foot exactly on a slanted side, no needle in space without an f32
point in it, no tiles more than one apart, no two closed rooms with a start between them, no polygon in the middle of a way whose id is not its
index. Some showed that code was not needed, and it was taken out: a threshold in the normal, a second look at ids, a filter before the search of
the near tile.

**Two mistakes that no fault could show**, in the model itself:

- a position 10⁻⁴⁵ to the right of a border was on the border, as seen from the tile to its left;
- a point 7 units beyond the tip of a needle was on it, and one 6·10⁻⁸ beside another. The noise that f64 was allowed was the product of all
  that the two factors are made of, which for a needle is some 10⁷ times too much. Two new seeds found one path of 1,600 each. The sweep's own
  allowance had hidden it, being as generous. Both are tight now, and there are needles in every run.

**Five complaints were the sweep's own fault.** Twice it measured in space where the plane of a polygon counts. It allowed nothing for points
that rounding takes across a cut, where an f32 step is a sixteenth of the ground. It took a path from 1.4·10⁻¹¹ beside a polygon as wrong, at
coordinates of 5·10⁴, though it allowed as much for `find_poly_at`. And it wanted a random point at a needle's tip on the ground, where none of
the 27 f32 points about it is; the flat mesh's sweep had that rule already. **One planting was void**: a new case had a wrong expectation,
so every fault seemed caught. The faults were planted again, and the script now asks first that the sweep passes.

## Planted faults, M0 part 4c

86 faults were put into scratch copies of `erode.py`, `pull.py` and what they use, beside the 5 repairs taken away: **82 are caught**, two
of them only with more cases than one run of the sweep has. The other four change no answer that can be called wrong:

- the test that joined pieces are convex, which never refuses one;
- which of two corners at one place is kept;
- portals between the corners as they are given, where the model takes them as erosion joins them: they differ by the looseness of the mesh;
- whether a line through a point counts as crossing there, which matters only where there is no room at all.

The first run caught 67 of 89 and showed gaps: no corners in the middle of open sides, no halls whose corners miss each other, no long
streets, no goal close to a wall. Code that no fault could show to be needed was taken out, after comparing the strings with and without it.

**Mistakes that no fault could show**, in the model itself. The first was found by a scene laid by hand, the others by some 36,000 checks at
a time on new seeds, in one string or two each:

- a line of reference through the sleeve ran along a border that it was to cross, when all gates lie on one line;
- a leg that misses its last gate went round a wall beside it on the wrong side;
- a goal on the line of its own gate sent the string once round that gate's end;
- a wall that rounding lets into a room by 10⁻⁷ was passed on its far side;
- at 10⁶ a goal three f32 steps from a corner was taken for the corner;
- half of a door became a wall, on a loose mesh where the other half happened to lie exactly in line. This one was in the borders that
  erosion and portals share.

Each has a fixed case in the sweep now. The last 60 seeds showed no other.

The 56 faults of part 4b are caught too, on the code that the two parts share. Two of them needed a new case each: the borders of a needle
and of polygons smaller than 10⁻⁴.

## Planted faults, M0 part 4b

56 faults were put into scratch copies of the models, beside the 20 repairs taken away: **56 are caught.** The first run caught 44 of 48. The
other four showed gaps: nothing asked whether the mesh keeps its least cost in step (two of them), whether a random point is spread evenly
within one polygon, or whether an agent pushed back along its corridor is found there. Before that the repairs taken away had shown four
gaps, among them that no two ways were ever close enough to need the centroid's origin.

**One mistake of the model was hidden by its judge.** `closest_point` gave (10, 0) for (10²⁰, 5) where (10, 5) is nearest, and the judge's
allowance grew with the distance. It came out only when the audit's published examples were run by themselves. The allowance is now three
units of the mesh's own last place.

## Planted faults, M0 part 4a

28 faults were put into scratch copies of the models, beside the 18 repairs taken away: **27 are caught.** The last lets fringe search visit
a superseded entry again, which changes no answer. The first run caught 22 of 27 and showed four gaps: costs were never raised again,
cheap ground seldom appeared late, and neither HPA\*'s entrances nor a request's share of the budget was judged. One more fault, added then,
showed that nothing judged which waiting request starts first. The undone repairs showed three weak sweeps before that: 18,720 lazy replans
had missed what 3,799 now find, because their maps closed cells at random and not on the way.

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
