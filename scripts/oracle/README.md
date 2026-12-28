# scripts/oracle — raasta's reference

The reference is **accuracy**, by two gates ([ADR 006](../../docs/adr/006-two-gates-truth-and-bits.md)). Rust 1.1.0 says what to
port and is read as text; nothing here compiles or runs it. Python 3's standard library, and MPFR through ctypes.

```sh
python3 -I -B scripts/oracle/mpfr_ref.py               # the MPFR binding's self-checks
python3 -I -B scripts/oracle/golden.py                 # the row format's and the float texts' self-checks
python3 -I -B scripts/oracle/spec_facts.py --check .   # the record equals rust-old/, and rust-old/ is unedited
python3 -I -B scripts/oracle/gen.py --write .          # write tests/golden/ and the generated files
python3 -I -B scripts/oracle/gen.py --check .          # every generated file is current, and the table below true
python3 -I -B scripts/oracle/gen.py --digests .        # the corpus matches digests.txt
python3 -I -B scripts/oracle/mpfr_ref.py --check .     # every single-primitive class-C row against MPFR
python3 -I -B scripts/oracle/truth_check.py            # every reference solver against a second method, about a minute
python3 -I -B scripts/oracle/truth_check.py --self-test   # the same, then its planted faults, each of which must be caught
python3 -I -B scripts/oracle/sweep.py                  # P4: the port's algorithms judged by the solvers, one to three minutes
python3 -I -B scripts/oracle/sweep.py --only mesh/     # one family; or part of one sweep's name
python3 -I -B scripts/oracle/sweep.py --undo           # each repair of 1.1.0 taken away in turn; the solvers must object
python3 -I -B scripts/oracle/sweep.py --undo --first   # the same verdicts in a tenth of the time, as the gate runs it
python3 -I -B scripts/oracle/sweep.py --undo tile      # those whose name holds this, so that several can run side by side
python3 -I -B scripts/oracle/cr_verify.py --quick      # P2: the correctly rounded functions on three targets
python3 -I -B scripts/literals.py --check .            # every float literal in src/ is one of the spec's
bash scripts/probes/run.sh                             # the gated probes (P1, P3, P5, P6)
```

`bash scripts/gates.sh` runs all of these and the rest of the gates. The scripts that build Cyrius (`cr_verify.py`, `run.sh`) run one at a time: each build refreshes `lib/`. The others can run
side by side.

| File | What it holds |
|---|---|
| `mpfr_ref.py` | `sin`, `cos` and `hypot`, which are all the transcendentals 1.1.0 calls, decimal texts and exact rationals, each rounded once; and binary32's rounding |
| `golden.py` | the golden row format (its docstring is the specification), and Rust's `{}` and serde_json's texts of an f32 and an f64 by exact arithmetic |
| `rustsrc.py` | the readers of `rust-old/`: a tokenizer and an item parser that raise on any form they do not know |
| `spec_facts.py`, `spec_facts.txt` | the readers' recorded answers (D15). Every tool reads the record, so deleting `rust-old/` breaks nothing |
| `milestones.py` | which milestone each spec file, test, bench and example belongs to, and `LANDED`, the modules that have landed |
| `gen.py`, `digests.txt` | the golden corpus and the generated Cyrius files; the corpus is never committed, its digests are |
| `emit/` | the golden modules that need more than a table of arguments, a file for each |
| `cr_verify.py` | probe P2: ganita's functions over raasta's arguments, against MPFR |
| `truth/` | the truth gate's reference solvers, in exact arithmetic; its `__init__.py` lists the modules |
| `truth_check.py` | a second method for each of them, and the faults that prove the checks can fail |
| `model/` | the port's own algorithms in Python, for the bits gate: `grid.py`, `dstar.py`, `hpa.py`, `paths.py` (results, the incremental search, the batcher, influence maps), `plane.py` (signs, areas, borders), `mesh.py` (triangulation, the mesh, its searches, links, carving), `smooth.py` (portals, the funnel, corridors), `erode.py` and `pull.py` (what an agent's radius does to a mesh and to a string), `mesh3d.py`, `tiled.py` and `multilayer.py` (meshes in space, in tiles and in layers), `steer.py`, `agent.py` and `rvo.py` (steering and blending; followers, agents and formations; ORCA and crowds), `draw.py` (drawings and overlays), `bake.py` and `voxel.py` (heightfields, meshes round colliders and the mesh made of cells; voxel volumes), `jsontext.py` (the JSON of every serialized type), `jsonread.py` (how serde reads it), `logfilter.py` (how tracing-subscriber reads a filter) and `navbytes.py` (the binary navmeshes). `rules.py` names each repair of 1.1.0, and can take it away |
| `sweep.py`, `sweeps/` | probe P4: the models' answers, judged by `truth/`. `sweeps/` has a file for each family, and names the sweep that needs each repair |

**A solver in `truth/`** answers what a function's documentation asks, never by 1.1.0's formula. It takes `Fraction`s or f32 values,
gives exact numbers, and raises `exact.Wrong` for an answer the documentation does not allow. A new one needs a check by a method
that shares no code with it, and a planted fault in `FAULTS`.

**An algorithm in `model/`** is what the port will do: f64, one rounding where a value is stored or returned, and every order stated. Where it
departs from 1.1.0 it asks a rule of `rules.py`, and `needs(rule, sweeps)` in `sweeps/` names the sweep that shows the rule is needed.

**To change a generated file**, change the generator: `--write`, read the diff, then `--record` and commit `digests.txt`.
**To read something new from the spec**, add a `@fact` reader to `rustsrc.py`, then `spec_facts.py --freeze .`.

## The golden corpus

`gen.py --check` holds the rows and the classes of this table to the corpus. When rows are added, it says what to write here.

| Module | Rows | Class | What it is |
|---|---:|---|---|
| `constants` | 12 | A | `src/constants.cyr`, read back |
| `math` | 3,294 | A, B, C | `sin`, `cos` and `hypot` on their specials, the ends of their kernels' branches and raasta's ranges; `max`, `min` and `clamp`, with NaNs, zeros of both signs and ties; 393 roundings of an f64 to an f32; and Rust's `as i32` of an f64 |
| `text` | 2,278 | A | an f32's `{}` and serde_json text, and an f64's serde_json text |
| `heap` | 144 | S | the order in which entries leave a search's heap, many of them tied, with pushes and pops mixed |
| `error` | 27 | A | the text of 1.1.0's three errors |
| `json` | 2,167 | A | documents of an f32, a count, a list of vectors, `NavError` and the three types of `path.rs`, whole and damaged: the text written back, or the refusal; and values written, some of which no reader takes back |
| `path` | 192 | B, S | a path's four constructors, with its length |
| `logging` | 550 | A | the level that each `RAASTA_LOG` and each default gives, by tracing-subscriber's rules |
| `grid` | 2,617 | A, B, S | `GridPos` and `NavGrid` without the searches: distances, grids made and refused, scripts of edits with the costs that follow, places in the world, the nearest open cell, and documents, whole and damaged |
| `grid_search` | 5,285 | A, S | the paths of A\*, of its partial, weighted, fringe and bidirectional variants, connected components, and the search inside a rectangle with its costs, 2,319 rows of which three in four have cells of several costs and one in six a cell of infinite cost; 854 of jump point search; 1,630 of line of sight, what a leg costs, Theta\* and Lazy Theta\*; and 482 flow fields |
| `query` | 158 | S | the paths of several searches that share one query record, over the same map and over others |
| `influence` | 896 | A | influence maps made and refused; scripts of edits, circles and decays with the values that follow, the greatest and the least; places in the world; and documents, whole and damaged |
| `dstar` | 512 | T | D\* Lite through scripts of cells that open, close and change their cost, of moves of the start, and of both ways to compute, with the step and the path after each; some of them with costs so far apart that the grid's A\* answers, 19 with doors that shut off up to 64 × 64 cells, 7 with a cell that opens and closes some hundreds of times where the early stop does not come, and 32 with ground that is cheap for a while |
| `incremental` | 488 | A, T | a search through scripts of steps with their budgets and of changes to the map, with the status, the number of cells expanded and the path after each; and the JSON of its status |
| `batch` | 580 | A, T | a batcher through scripts of requests, cancellations, changes to the map and frames with their budgets, with the ids, the counts and each frame's answers in order; and the JSON of a request |
| `hpa` | 986 | A, T | HPA\* through scripts of changes to the map, of new clusters and of new graphs, with the entrances, the counts, the clusters of places and their bounds, and paths over graphs that are up to date or not; and the JSON of a cluster's id and of an entrance |
| `triangulate` | 3,364 | A, S | the sign of a turn, where each of its steps decides and where f64 alone would be wrong; outlines of every kind cut into triangles, as indices and as points, or refused; and triangles joined into convex polygons, of outlines, of patches with vertices inside, and in heaps that overlap |
| `mesh` | 4,757 | A, S | the middle of a polygon, and whether a point is in it, on its border or outside; which polygon of a mesh holds a point, the point nearest to one, where rays end, and random points; meshes baked from outlines, or refused; costs, an agent's factors and its filter through scripts; and meshes in their bytes, whole, cut short, damaged and of version 1, and as documents |
| `offmesh` | 1,211 | A | a registry of off-mesh links through scripts: links that are added, refused, taken out, closed and opened, which of them lead out of a polygon, and the registry afterwards; and links, their descriptions, types and ids as documents, whole and damaged |
| `mesh_search` | 4,485 | S | paths over a mesh, several to a row: plain, partial, with an agent's factors, with a filter, over links and on some layers. The meshes are small ones with one odd thing each, plans of rooms, lattices and small boards on which many paths cost the same, two ways that are each other's mirror image far from the origin, and polygons thrown anywhere, some closed, torn or without corners; the points are inside, on borders, off the mesh or not finite |
| `mesh_carve` | 2,573 | A, S | obstacles over a mesh through scripts: discs and rectangles that are added, refused, taken out and cleared, that overlap a polygon, touch it, or miss it by the last bit, over polygons that are flat, torn or without corners, with what is blocked after each step; the carver, its obstacles and their shapes as documents, whole and damaged; and paths round obstacles over the meshes of `mesh_search` |
| `mesh_erode` | 3,256 | S | meshes for an agent with a radius, each eroded apart and in its own place: small ones with one odd thing each, halls with pillars, streets of rooms with other corners on either side, doors shut or listed on one side, corners a hair apart, fans about a point, triangles that were baked, rooms far from the origin, turned and tiny, and polygons thrown anywhere, some torn, flat or crossing themselves; floors at an angle, as they are baked, and rooms with strips of slivers between them, some cut into triangles, closed, on a layer of their own or behind a shut door; corners that are there twice but for a hair or a few steps of f32, triangles hardly larger than a hair, and halls with many doors; and floors whose polygons have each their own corners, a few steps of f32 from the others', with needles where the outline turns, or slivers side by side; and rooms, doors and slivers in a row that do not quite meet, doors with needles in them that cross themselves by a step, rooms round a point that one of them has twice, and needles whose tips cross by a few steps |
| `smooth` | 8,942 | A | waypoints left out, of paths that turn by about the least angle that is kept, run back or have a point that is nowhere, each apart and in its own place; the portals of paths over meshes, whose borders are whole, in part, a hair apart, between two slivers or cut by corners, of polygons that are some hairs apart, also in a mesh that reaches far out, over what erosion leaves of floors that slivers cut, and of paths that are none; strings through portals for a point and for some radii: triangles in a row, cells with a wall on either side, fans about a point by up to two whole turns, doors in the line of a wall, exactly and but for a hair, also from a hair in front of one, long bends, strips narrower than a hair, and last portals with a width for a point, ends that alternate, several gates in one circle, and the ways that the audit found wrong; portals that belong to nothing; and a portal's documents |
| `corridor` | 5,192 | A, S | corridors through scripts of moves, trims, new ways and goals while polygons open and close, on plans, lattices, two floors above each other and polygons thrown anywhere, with what each step gave; strings through corridors, for a point and for some radii, over the meshes of `mesh_erode` and those whose doors, corners or ends are a hair from where they should be, through slanted, thin and whole rooms for agents up to far wider than the way, through many rooms with doors, a hall of slabs and a fan with nearly all walls within the radius, to and fro through a door, over floors as they are baked and eroded, through rooms with doors on one line, past corners a step apart, over two boxes of different height and up behind a wall that hangs, with the agent or the goal outside its polygon, for a point over rooms of whole numbers, as they are and turned by an angle, with the agent on borders or a hair in front of a door, and over what erosion leaves of floors that slivers cut; and a corridor's documents |
| `mesh3d` | 3,838 | A, S | polygons in space: their middle and direction, and whether they have a point's foot, on level ground, ramps, walls and needles, far out, bent, torn or without corners; meshes of such ground, floors over each other among them, with the polygon that a point is on, the height of the ground, points put on it, random points and paths; meshes with one odd thing each, boards on which many paths cost the same, and two ways that all but do; and meshes in their bytes, whole, cut short and damaged, and as documents |
| `tiled` | 958 | A, S | worlds in tiles through scripts: tiles that are loaded, taken out, baked or refused, and joined one by one or all at once, with what is joined after each step and ways between pairs of points, and the world's document at the end; worlds with one odd thing each, at the ends of the i32s, with ground short of a border or over it, torn, or with ids that are no places; documents whose joins are in another order, stand there twice or lead nowhere, and whose tiles are in any order, some of them there twice or at another corner; boards on which many ways cost the same, and two ways that all but do; the tiles of positions, out to where a quotient in f64 is wrong; and the four types' documents, whole and damaged |
| `multilayer` | 916 | A, S | meshes in layers through scripts: layers that are put in, replaced and taken out, connections of every cost, one way or both, some to polygons or layers that there are not or not yet, with ways between pairs of points after each, and the document at the end; layers with one odd thing each, torn, closed, or with ids that are no places; stairs that cost the same, and many at one polygon; documents whose layers are in any order, some of them there twice; and the three types' documents, whole and damaged, with the keys that are numbers and those that are none |
| `region_mesh` | 337 | S | cells made into meshes: drawings with holes, teeth, corners that touch, cliffs and pits, whose cells find their regions by the steps that can be climbed or have them given; regions that are too small; no climb and any; cells from the least f32 to the largest, and far out; and random ground |
| `collider_nav` | 932 | A, S | meshes round colliders: boundaries of every kind, torn, crossing themselves or without a width; discs, boxes, polygons, walls and posts, each for some radii, those below 0 and without end among them, and what is no number; cells of no size and of every other; random boundaries with up to four colliders, near and far; and the shapes and settings as documents, whole and damaged |
| `heightfield` | 1,773 | A, B, S | heightfields through scripts: triangles of every slope, on edges, off by a hair, needles, torn and far beyond, rasterized one by one, in lists or by indices, with every span and its exact top after them; where one can stand for slopes and climbs of all kinds; clearance, erosion and meshes over ground of any height; whole bakes of scenes with boxes, walls, slabs, stairs and ramps, and with settings that are none; and the three types' documents, with tops and without, in no order, whole and damaged |
| `voxel` | 1,749 | A, B, S | distances of voxels to the ends of the i32s; volumes through scripts: voxels that open, close and change their cost, with paths between pairs, the least cost, and the document at the end; each of the 26 steps, past solid voxels and over dear ones; sides that are none or too long; the voxel of a position and the middle of one; and the two types' documents, whole and damaged |
| `steer` | 2,124 | A, B | steering to a point, from it and arriving at it, at every odd speed, place and slow radius; pursuit, evasion and wandering; flocks that push, align and join, in balance, all but in balance, on one side and at the radius; rocks beside, behind, about and at the end of a ray, two as near, and what is no number; and the three types' documents, whole and damaged |
| `steer3d` | 532 | A, B | the same three ways in space, and the two types' documents |
| `blend` | 830 | A, B | blends by weight: weights of 0, below 0 and very small, and speeds that hold them; by priority: thresholds at the limit, groups in any order, priorities up to the last `u32`; and the two types' documents |
| `follow` | 451 | A, S | paths followed from place to place, begun again, with waypoints that are the same, all near, or refused; every threshold; the index of one whose document says that it is past the end; and the type's documents |
| `agent` | 652 | A, S | agents tick by tick: with a path or without, past rocks, with steps longer than a threshold, far from the origin, on maps in kilometres, and with every odd limit, alone and two together, step, place and velocity; and the type's documents, its position in the digits of an f64 |
| `formation` | 878 | A, B | slots of the five shapes, to the last index that there is, about leaders who face any way, whose direction has any length or none; the way to them; and the two types' documents |
| `rvo` | 2,915 | A, B, S | half-planes of pairs that meet, part, touch, overlap or share a spot; the best velocity for sets of half-planes, parallel, given again with normals of other lengths and by points far along them, back to back with one across, leaving a narrow wedge, almost alike, contradictory, out of reach, far away beside near ones, and none, with limits from 0 to infinity; groups through ticks: rings, crossings, squeezes, piles, one between two that touch it, neighbours on one spot, many small cells, and agents that are nowhere; and the two types' documents |
| `crowd` | 1,062 | A, S | the same groups with cells that hold too many, at every density; and how many share a cell, on borders that a quotient cannot tell |
| `debug_draw` | 813 | A, B | lines and points: meshes, those without corners or with bad ones among them; paths; grids of any size of cell, their open and closed cells, and flow fields that are whole, too short and too long, with steps of any length; and the three types' documents |
| `soorat` | 1,072 | A, B | the five overlays of the same meshes, paths and fields, of crowds, and of clusters, over their own grid and over others; and their documents |
| `parallel` | 456 | S | batches by each of the seven functions, on open, walled and dear ground and over meshes, some of whose requests have no path: the answers of the serial model in order, from three threads |

`tests/parity.tcyr` replays every module that `modules.txt` lists but `logging`, which is `tests/logging.tcyr`'s, and fails on a row it does not know. `gen.py` also writes files that are
committed: `src/constants.cyr`, `tests/parity_const.cyr`, and what each example prints, `docs/examples/*.expected`, by the model (`emit/examples.py`).
