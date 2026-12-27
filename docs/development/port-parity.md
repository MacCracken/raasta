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
| costs of 10³⁰ beside 1 | the path is legal, and dearest where it must be; past such a cell f64 no longer tells short from long. An infinite cost is the way to close a cell |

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
- **The clearance** is measured on the finished string, against the walls of the mesh.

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

- What is narrower than 10⁻⁴ is neither a wall nor a gap, because the borders of a mesh may be that far apart. A mesh not much larger than
  that must have its corners meet exactly, and then it is eroded exactly.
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
- **A half-plane** is a unit normal and an offset. The search has RVO2's steps, and no threshold for "parallel": where f64 cannot tell, either
  answer breaks the planes by no more than f64 is off. When no velocity keeps to all planes, the one that breaks them least is found as RVO2
  does. A second search then takes the nearest to the preferred, with every plane eased by that much and 2⁻³⁰ of the speed limit.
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
  exact top. Steps, climbs and erosion go by that, and the whole voxels serve only to say what is solid and how much air is above it.
- **A cell against a collider** is a square against a shape, by their distance. The square is taken 10⁻⁴ of a cell smaller on each side: 100 cells
  of 0.1 are not 10 in f32, and a wall drawn along a side would close the cells on both sides of it.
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

**Planted faults: 646 of 666 are caught** in the three modules and in what `path`, `mesh` and `grid_flow` gained: every simple change of every line. The 20 that are left change no answer:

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
  at hand. And where no way along a line is better than another the search takes the nearest place, not the farthest. The sweep `without_limit` asks for limits from 10³ to infinity: the old form has 201 of 360 wrong, the new one none, nor at three other seeds.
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
- **A grid of too many cells** became the heightfield of one column, as 1.1.0's documentation has it, "from which nothing is baked". That holds near the origin alone: farther out the spare cell round the scene is less than the step between two f32s, and the one column has ground in it. A floor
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
- some give the sign of a zero, the room that is asked for beyond what is needed, or the spare column at a grid's edge, which nothing stands in.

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
  objected to 5 of 3,040; now it objects to none, nor to any of 144,000 more. `smooth_path` was right all along, as it knows the walls beside each cell.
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
length: over changed maps 115 of 1,200 paths were dearer than the best, by 3.9 % over all of them and 4.3 times as dear at worst. The sweep, the suite and the fuzzer hold the answer to that now.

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
- at the cap on expansions, which no input has reached, it gives up too, where 1.1.0 stops with cells unsettled;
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
nothing that the documentation promises: Theta\* without an estimate, which only takes longer; the step instead of the leg where both cost the same,
in either search; and Lazy Theta\* with an estimate by grid length. The golden rows hold the port to the model in all four.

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

**When jump points pay**: among walls they take 0.22 times what A\* takes. Over open ground they take as long at 50 × 50 and 1.6 times as long at
100 × 100, in 1.1.0's record too (2.4 and 4.1 times), whose documentation calls them significantly faster.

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
