# raasta 1.1.0 audit: grid.rs, query.rs, dstar.rs, incremental.rs, hpa.rs, influence.rs, batch.rs, path.rs, parallel.rs

> Read-only audit of Rust 1.1.0's text, 2026-12-20, for the [port plan](../../development/raasta-port-plan.md) §3.3. No Rust was
> compiled or run: "Rust" means a Python or C transcription of the text. The probes named here were scratch programs and are not
> kept; M0's truth gate writes them again. Rates describe the audit's own random scenes, not a consumer's maps.

**How it was measured.** No Rust was run. `grid/base.h`, `model.inc` and `dstar.inc` are a C transcription of the searches from their text, compiled
for `float` (Rust's arithmetic: gcc SSE, `-ffp-contract=off`), `double` and `__float128`. They include std's `BinaryHeap` sift
algorithm, written from memory of std because the source is not installed, so a specific cell sequence among ties is "as modelled".
The costs, failures and rates do not depend on it except where said. "Truth" is Dijkstra in `__float128` with √2 to 113 bits
over the exact f32 cell costs, and a path is always judged by its exact cost, never by the g-score Rust holds.
Conversions and circles: `conv.py` (numpy float32 against `Fraction`). Heaps and `nearest_walkable`: `misc.py`, `near.py`.

Baseline: on 31 918 small random grids (walls, costs .25 to 5, with and without diagonals) A*, JPS, bidirectional and fringe all return
legal least-cost paths, and weighted A* stays in its bound. **The algorithms are right. The conflicts are arithmetic, plus a few definitions.**

## 1. Conflicts

| # | Where | What Rust does | Truth / guarantee missed | Measured: Rust -> true | Accurate form | Confidence |
|---|---|---|---|---|---|---|
| **G1** | dstar.rs:204 (`process_queue`, early stop), 461-476 (keys). `compute_path_lazy` + `next_step` | stops when `top_key >= start_key`, comparing rounded `min(g,rhs)+h+km` exactly | D* Lite (Koenig & Likhachev) is correct only if a vertex tied with the start key on k1 is still processed (its k2 is smaller). A tie is the normal case on a grid, and one ulp of noise hides it | 5x5, unit costs, start (0,1)->(1,2), goal (4,4), then block (4,3) (map below): `next_step` = (2,2), route **4.4142**; true **3.8284**. Over 91 709 lazy replans (walls only, 4..19 square): **474 return a step when no path exists, 254 start a longer route (worst +28.8 %)**, 0 the other way. **f64 alone does not cure it**: 36 + 28 failures in 122 782 | `double` AND a tolerance: stop only when `top.k1 > start.k1 * (1 + 1e-9)`, ignoring k2. Result: **0 failures in 246 525 replans** for 0.05 % more expansions (0.9 % on unit cost). Proof that rounding is the only cause: with the diagonal set to 1.5 (all arithmetic exact) the code as written has 0 failures in 37 640 | High |
| **G2** | hpa.rs:587, 633 (`AbstractGraph::find_path`) | `octile_distance(goal)` **without `min_cost`** | inadmissible as soon as one cell costs < 1. The grid searches were repaired for this in 1.1.0 (CHANGELOG:100); HPA* was missed | against the abstract graph's own least cost: longer in 156/983 (costs .25..5, worst **+43.8 %**), 182/926 (roads of .1, worst **+74.4 %**); 0/963 on unit cost | `grid.heuristic(p, goal)`, as everywhere else (also Manhattan when 4-connected: tighter) | High |
| **G3** | hpa.rs:380 (`AbstractGraph::build`: the middle pair of an entrance), 227-243 (`scan_border` looks at walkability only) | one representative per entrance, whatever it costs | doc: "`None` if no path exists". `set_cost` documents INFINITY as "effectively impassable" | 16x8, cluster 8, cost(7,4) = INFINITY, (0,0)->(15,7): **HPA* None**, A* 17.8995. Same cell at 1000: HPA* **1016.9** | an infinite-cost cell ends a run as a wall does; the representative is the pair of least crossing cost, ties to the one nearest the middle (unchanged on unit cost). Completeness then holds | High |
| **G4** | dstar.rs:330 `path`, 148 `next_step` | follow `argmin(step + g[n])` over f32 g | doc: "`None` if no path exists" | 24x24, wall at x=3 with one door of cost 2e7 (>= 2^24), (22,20)->(0,5): `path()` = **None**, `next_step` loop **never arrives** (5000 steps); true rest 27.2132. 8 unit cells then ground of cost 1.19e-7 (the clamp): **None for 225/225** reachable starts | f64 moves the limit from 2^24 to 2^53 x the smallest step: checked, doors to 1e12 give 27.2132 and the cheap ground gives None for 0/215. Keep `MIN_CELL_COST` = 2^-23: **do not shrink it to f64's epsilon**, or the plateau returns | High |
| **G5** | grid.rs:579, 668, 771, 1066, 1198, 1273, 1452, 1531, 1691, 1724, 1853ff (`RectSearch`); query.rs, incremental.rs, dstar.rs: every `g + step*cost` | f32 running sum | "optimal" (README:10, lib.rs:12; fringe, bidirectional, weighted(1) docs) | **(a) absorption.** Same door at 2e7, (0,5)->(22,20), cost after the door: A* 36.00, bidirectional 28.38, fringe 32.97, flow field (the other way) 54.00; true **27.2132**. Door + random 60x60: wrong in 1/346 at 1e6, 275/345 at 1e7 (+8.6 %), 336/336 at 2e7 (+57 %; fringe +200 %). Cheap ground (1e-7) after 8 unit cells: 222/224 wrong, x1.45. **(b) drift, unit cost.** Adding f32 √2 is biased: -2.9e-5 a step for g in 512..2048, +9.3e-5 in 2048..4096, -1.5e-4 in 4096..131072, then ±1e-2 and worse. 2300x320 grid, two corridors: A* and fringe return 2533.000000, true 2195+239√2 = **2532.997041**. 860x560: flow field and D* return 560+399√2 = 1124.271211, true 700+300√2 = **1124.264069**. **(c) ordinary costs** (.1..10, to 200x200): 1 miss in 321, +1e-9 relative: harmless | f64 g, h and f. f64 had no miss in any case above. Unit cost: two different a+b√2 differ by at least about 1/(2√2·b), 3.5e-6 at 10^5 steps, far above f64's accumulated error | High |
| **G6** | grid.rs:356→37-43, 1294, 1290 (`line_cost`), 1006, 1102: Theta*, Lazy Theta* | a line-of-sight shortcut is charged its **octile** length, so a shortcut never gains anything; h is octile too | "any-angle pathfinding" (doc, README:12). Theta* (Nash et al. 2007) charges the straight-line length, and `PathResult.length` measures exactly that | 6x9, wall (1,4), (2,8)->(1,0): Rust (2,8)(2,1)(1,0) = **8.4142**; same algorithm with Euclidean cost 8.1623; true shortest 8.0828. 60x60: Rust longer in 734/1143, shorter in 145 (neither is optimal), mean +0.59 %, worst +5.6 %; 20x20 worst +6.0 % | Euclidean length for g and h (x `min_cost`). Weighted lines: `(euclid/octile) * Σ step·cost` over the same Bresenham cells, which equals the grid step on adjacent cells. **A change of metric: the maintainer should see it** | High that they differ; medium that it is a bug rather than a choice |
| **G7** | grid.rs:477 `nearest_walkable` | first hit in a Chebyshev ring, corner first (`dx=-r, dy=-r`) | "the nearest walkable cell" | 3x3, centre blocked: **(0,0)** at 1.4142; nearest (1,0), (0,1), ... at 1. Not Euclid-nearest in **10 771 / 19 598** random queries, ratio up to √2 | least integer `dx²+dy²`; after the first hit at distance d go on through ring floor(d). Fix a tie order (§2) | High |
| **G8** | grid.rs:481 same, the search radius | `r <= max(w,h)` measured from `pos` | "Returns `None` if no walkable cell exists in the grid" | 10x10 open, query (20,20): **None**; true (9,9). 100x1, query (0,200): None; true (0,0) | bound by the farthest grid cell; start from the ring that first touches the grid, so a far query costs no more | High |
| **G9** | grid.rs:523 `world_to_grid`; influence.rs:138 `sample` | `floor` of the f32-rounded quotient | the cell is `floor(x / cell_size)` exactly | cell_size .1: -0.30000001192 -> **-3**, true **-4**. cell_size .7: 2.0999999046 -> 3, true 2. One of the three floats at each edge is wrong: 1993/12000 (.1), 1999 (.3), 1917 (.7), 0 for 1.0 and .25. Random positions, cell .1: 9, 461 and **44 318 of 200 000** wrong for \|x\| < 100, 1e4, 1e6 | f64 inputs do not remove it: with f64 throughout, plain floor is wrong at 1 259 416 of 9 599 976 edge points, and with this correction at **0**: `q = floor(x/cs)`; `r = fma(-q, cs, x)`; `r < 0` → q−1; `r >= cs` → q+1 | High |
| **G10** | grid.rs:514 `grid_to_world` then 523 | `x as f32 + 0.5` | a cell's centre lies in the cell | round trip fails from x = 8 388 609 (cell 1.0: gives 8 388 610), 8 388 606 (.1), 8 388 603 (.3) | f64 | High; only reachable on a grid that long |
| **G11** | grid.rs:523 | `NaN as i32` = 0, so NaN is **cell 0** | NaN is in no cell; `InfluenceMap::sample` (influence.rs:141) already rejects it | `world_to_grid(NaN, NaN)` = (0,0), normally walkable | an out-of-grid sentinel (i32::MIN), or the port's error convention | High on the fact; the form is a decision |
| **G12** | influence.rs:150-167 `stamp_circle` | a negative radius is squared | no point is within a negative distance; `NavGrid::block_circle` (grid.rs:418) returns early | centre (.5,.5), radius **-0.1**, cell 1: adds to **(0,0)**. (Only for small \|r\|; r=-3 is empty) | return if radius is NaN or < 0 | High |
| **G13** | grid.rs:417-436, influence.rs:159-167 | f32 `d² <= r²` with a rounded cell centre | "center lies within the circle" | centre (.55,.55), r .5, cell .1: **10 cells** marked, e.g. (5,0), (2,1), that are outside. The other sizes tried were right | f64 inputs and arithmetic (cells within rounding of the circle stay ill-conditioned: judge by the input-spread rule) | High, minor |
| **G14** | path.rs:52, 63 `PathResult::found`, `partial` | f32 running sum of f32 lengths | "Total path length" | 10 001 waypoints, cell .1, diagonal: 1414.10571 -> **1414.21358** (-7.6e-5); cell 1: 14141.167 -> 14142.136. `length()` also overflows/underflows: 1e20 -> inf, 1e-25 -> 0 | f64; `hypot` if the range matters | High |
| **G15** | grid.rs:656 `find_path_partial` | nearest by f32 octile distance | "the closest reachable point" | open 100x100, start (50,50), goal (1e8,50): ends at **(92,43)**, octile 99 999 910.9; true **(99,50)**, 99 999 901. Goal (2e7,50): (99,48). Right for goals to 1e6. Seen when the goal is off the grid | integers for dx, dy and f64 | High (the tied cell chosen is as modelled) |
| **G16** | grid.rs:579 etc. | f32 cost overflow | a finite route exists | 5x1 with two cells of cost 2e38: **None**; f64 finds it | f64 | High, extreme |
| **G17** | dstar.rs:459-460 `is_consistent`, absolute `<= f32::EPSILON` | treats a real change <= 1.19e-7 as none | "recompute the shortest path" | `compute_path` + `path`, costs about 1e-7..2.4e-6: 215/47 415 routes longer, worst **+5.6 %**; costs about 1e-6: 32, +1.3 %. None from 1e-5 up | exact `g == rhs`. rhs is recomputed by the same expression, so equality is stable: f64 with exact equality had 0 errors in 284 689 full replans and never hit the expansion cap | High |
| **G18** | hpa.rs:410-419 | the b→a edge replays the a→b path reversed | docs: "finds the shortest path to every other node" of the cluster | 8x8 clusters, costs .25..5: the replay is longer than the true reverse route in 1272/2323, worst **x1.297**. Equal on unit cost | run the per-node search from every node and cache both directions when `non_unit_costs > 0` | High; HPA* is approximate, so this is quality rather than a broken promise |

G1's map, after the edit (S = current start, X = just blocked):
```
#..#.
..#..
.S...
....X
##..G
```

**HPA\* quality, for reference, not a conflict:** against grid A*: mean x1.067, worst x3.0 on unit cost; x1.22 / x3.7 on mixed costs; x1.14 / x7.0
with cheap roads. Docs admit the trade-off for the same cluster only, so the port should say it for every query.

## 2. Order dependence

**Every grid search heap**: `AStarNode`, `QueryNode`, `IncrementalNode` (`Ord` = reversed f only, NaN → `Equal`), `DStarNode` (reversed (k1, k2); NaN → `Equal`).
**Ties are not total**, `BinaryHeap` is not stable, and ties are the rule on grids. The winner is fixed by the neighbour order
(`(0,1) (0,-1) (1,0) (-1,0) (1,1) (1,-1) (-1,1) (-1,-1)`), strict `<` relaxation (the first parent stays) and std's sift code.

Observable results:
- **The cells of the path** (never its cost, beyond G5): `find_path`, `_weighted`, `_jps`, `_theta`, `_lazy_theta`, `_bidirectional`, `GridPathQuery`,
  `IncrementalGridPath`, `flow_field` directions. For Theta* the **length** too, since ties pick the turning points.
- `find_path_partial`: which of several equally near cells ends the path (first one popped).
- `IncrementalGridPath::nodes_expanded`, how many `step` calls a path needs, and so the frame in which `PathBatcher` completes it.
- HPA* on weighted grids: which equal path is cached decides the b→a cost (G18), so the **abstract costs** too.
- D* Lite: after `compute_path` the route depends only on g and the neighbour order. After `compute_path_lazy` the set of settled cells also depends on heap ties.

Port spec proposed: a **total order** (f ascending, then g descending, then insertion sequence or cell index), one comparator for all searches. Keep the
neighbour order and the strict `<`. Compare with Rust by legality and exact cost, not cell by cell: moving to f64 changes ties anyway.
These tests need the same tie rule in two functions: `weighted_1_0_matches_astar`, `weighted_clamps_below_1`, `query_with_mismatched_grid_does_not_panic`.

**`PathBatcher`, equal priorities are not FIFO.** `PendingEntry::cmp` looks at priority only. As modelled, requests 0..9 of one priority start in order
**0, 2, 6, 9, 8, 5, 7, 4, 1, 3** (six: 0, 2, 5, 4, 1, 3). Observable in completion order and latency. Spec: (priority, sequence number).
The id wraps at u32, so use a separate 64-bit sequence.

**`PathBatcher.active` loses its order.** batch.rs:253 (and `cancel`, :191) use `swap_remove`: with A B C D active, when A completes the budget order is D, B, C, although the
doc says "Higher-priority queries get budget first". A more urgent request queued later is appended behind the active ones. Spec: ordered removal and
insertion by (priority, sequence).

Deterministic already: `find_path_fringe` (a stack, no heap); the HPA* abstract heap (`Reverse((f, id))`, total); entrances and nodes (horizontal borders
row by row, then vertical ones column by column); `connected_components` ids (row-major first cell); `nearest_walkable` (ring loops; G7 changes it: ties by
the loop order of Rust, or lowest y then x). HPA*'s `HashMap` is only looked up by key, never iterated; only its derived `Debug` text varies between
runs. No sorts in these files. rayon: `par_iter().map().collect()` keeps the request order and shares nothing, so results equal the serial ones. Only the
call order of the closure in `find_paths_custom_parallel` is open.

## 3. Surface

`S` = serde Serialize + Deserialize. Coordinates `i32`, sizes `usize`, scalars `f32`.

**grid.rs**
- `GridPos { pub x: i32, pub y: i32 }` S, Copy, Eq, Hash. `new(x,y)`, `manhattan_distance(self,o)->i32`, `octile_distance(self,o)->f32`.
- `NavGrid` S, Clone, Debug: private `width, height, cell_size, walkable: Vec<u64>, costs: Vec<f32>`, `pub allow_diagonal: bool`; caches with `#[serde(skip)]`: `min_cost, min_cost_cells, non_unit_costs`.
  Deserialization goes through `NavGridData` (same fields and order) and rejects: bad cell size, w*h overflow, wrong word count, wrong cost count, NaN cost (messages at grid.rs:105-118); it clamps costs to `f32::EPSILON` and rebuilds the caches.
  - `new(w,h,cs)` (1x1 fallback on overflow or bad cell size; cs kept finite and positive), `try_new -> Result<_, NavError>`, `width/height/cell_size`
  - `set_walkable(x,y,bool)`, `is_walkable(x,y)->bool` (false outside), `set_cost(x,y,f32)` (NaN ignored, clamped to EPSILON), `cost(x,y)->f32` (INFINITY outside)
  - `block_rect/unblock_rect(x0,y0,x1,y1)` (inclusive, clamped), `block_circle/unblock_circle(Vec2,r)`, `set_cost_rect(..,cost)`, `clear()` (keeps `allow_diagonal`)
  - `nearest_walkable(GridPos)->Option<GridPos>`, `grid_to_world(GridPos)->Vec2`, `world_to_grid(Vec2)->GridPos`, `has_line_of_sight(a,b)->bool`
  - `find_path, find_path_partial, find_path_jps, find_path_theta, find_path_lazy_theta, find_path_fringe, find_path_bidirectional (start,goal)->Option<Vec<GridPos>>`, `find_path_weighted(start,goal,weight)`
  - `flow_field(goal)->Vec<(i32,i32)>`, `connected_components()->Vec<u32>` (u32::MAX = blocked)
- crate-internal: `heuristic_scale`, `heuristic`, `RectSearch { run, cost_to, path_to }` (used by hpa.rs; holds reusable scratch).

**query.rs** `GridPathQuery` (no derives; scratch: g, parents, closed, heap, dims): `new(&grid)`, `find_path(&mut self,&grid,start,goal)`. Reallocates itself for other dimensions (the doc of `new` still says it cannot).

**dstar.rs** `DStarLite` (no derives; holds g, rhs, heap, km, h_scale, and `allow_diagonal` as it was at `new`): `new(&grid,start,goal)->Option`, `compute_path(&grid)`, `compute_path_lazy(&grid)`, `next_step(&grid)->Option<GridPos>`, `update_cell(&grid,pos)`, `set_start(pos)`, `path(&grid)->Option<Vec<GridPos>>`, `start()`, `goal()`.

**incremental.rs** `IncrementalStatus { InProgress, Found, NotFound }` S, non_exhaustive. `IncrementalGridPath` (Debug, Clone; holds scratch): `new(&grid,start,goal)->Option`, `step(&grid,u32)->IncrementalStatus`, `start, goal, status`, `path()->Option<Vec>`, `to_path_result(&grid)->PathResult`, `nodes_expanded()->usize`.

**hpa.rs** `ClusterId { pub cx, cy: u32 }` S, `Entrance { pub cells: Vec<(GridPos,GridPos)>, pub cluster_a, cluster_b }` S, `AbstractNodeId(pub u32)` S. `GridClusters` (Debug, Clone, no serde): `build(&grid,u32)`, `cluster_of(pos)`, `cluster_size, clusters_wide, clusters_high`, `entrances()->&[Entrance]`, `cluster_bounds(id,&grid)->(GridPos,GridPos)`. `AbstractGraph` (Debug, Clone, no serde; holds the path cache): `build(&grid,&clusters)`, `node_count, edge_count`, `node_position(id)` ((-1,-1) if unknown), `node_cluster(id)` (u32::MAX pair if unknown), `find_path(&grid,&clusters,start,goal)`.

**influence.rs** `InfluenceMap` S (through `InfluenceMapData`: rejects NaN or <= 0 cell size, overflow, wrong length; messages at :38-57), private `width, height, cell_size, values`. `new(w,h,cs)` (cs clamped up to EPSILON; 0x0 on overflow), `width, height, cell_size`, `get(usize,usize)` (0 outside), `set, add`, `sample(Vec2)`, `stamp_circle(Vec2,r,v)`, `decay(f)` (clamped to 0..1, NaN ignored), `clear, values, max_value, min_value`. There is **no** propagation or falloff: only a flat stamp and a multiplication.

**batch.rs** `PathRequestId(pub u32)` S, `RequestPriority(pub u32)` S, Ord, `QueuedRequest { pub id, start, goal, priority }` S (public, but no public function takes or returns it), `BatchedResult { pub id, result }`. `PathBatcher` (Debug, Default): `new()` (4 active), `with_max_active(n)` (>= 1), `enqueue(start,goal,priority,&grid)->Option<Id>`, `cancel(id)->bool`, `request_count, active_count, queued_count`, `process(&grid,u32)->Vec<BatchedResult>`, `clear()` (ids go on).

**path.rs** `PathStatus { Found, Partial, NotFound, Invalid, Pending }` S, non_exhaustive. `PathRequest { pub start, goal: Vec2 }` S, `new`. `PathResult { pub status, waypoints: Vec<Vec2>, length: f32 }` S (not validated): `found, partial (Vec<Vec2>)`, `not_found, invalid`, `is_found, is_partial`.

**parallel.rs** (feature `parallel`) `find_paths_parallel`, `find_path_results_parallel`, `find_mesh_paths_parallel` (NavMesh), `find_paths_jps_parallel`, `find_paths_theta_parallel`, `find_paths_custom_parallel<F: Fn(&NavGrid,GridPos,GridPos)->Option<Vec<GridPos>> + Sync>`, `flow_fields_parallel`.

## 4. Notes for the porter

- **Cost model**: step length (1 or √2) x cost of the cell **entered**; the start is never charged. The flow field, D* and the backward half of bidirectional charge the cell they come *from* in their own direction. √2 is f32 `SQRT_2` = 1.41421354; octile uses `SQRT_2 - 1` (an exact subtraction), so step and heuristic agree.
- **Movement**: a diagonal needs both orthogonal cells open. Four copies of the neighbour function (grid, query, incremental, dstar), identical in order: one in the port.
- **Costs**: clamp at f32::EPSILON, INFINITY = impassable, NaN ignored. `write_cost` keeps `min(1, least cost)` with a count, O(1), full rescan when the last minimum cell is raised. Blocked cells count too (still admissible, only slower). JPS needs `non_unit_costs == 0`, else it is plain A*.
- **Walkability**: a bitset of u64, spare bits set. Serialized as words, so JSON carries u64 values over 2^53.
- **Per call**: each search allocates g (f32), parent (`Option<usize>`, 16 bytes a cell) and closed (bool), all O(w*h), plus a heap and the path. Bidirectional doubles it. `find_path_partial` runs a whole A* first, then a second one that exhausts the region. `GridPathQuery` reuses the arrays but still fills them, O(w*h) a call: a generation stamp would make it O(visited).
- **JPS**: no-corner-cutting variant. Straight: forced when a side cell is open and the one behind it is blocked, adding (0,side) and (dx,side). Diagonal: natural neighbours only. 8 fixed slots, (0,0) = unused. `g + octile(jump)`, then the cells between are filled in.
- **LOS**: integer, i64, exact: `(1+2ix)*ny - (1+2iy)*nx`; on 0 both side cells must be open.
- **Bidirectional**: strict alternation; stops when either top f >= mu or a side is empty. Correct with consistent heuristics.
- **Fringe**: two vectors used as stacks; an entry carries the g it was queued with and is skipped if it changed. **Its passes explode when costs are not few**: each distinct f is a pass that rescans the list. Random costs 1..2: 200x200 took 25 972 passes and 8.6 M visits against 26 098 A* expansions; 400x400 took 108 955 and 71.9 M against 110 995. The doc's "more cache-friendly than A*" does not hold there.
- **D* Lite**: lazy deletion (duplicates stay, skipped on pop if consistent), re-push when the key is outdated, cap of `4*len + 64` expansions a call (never hit in 508 602 modelled updates; on a hit the popped vertex is lost). `h_scale` only goes down, and re-keys the queue. `update_cell` must be called for every changed cell; then every affected edge is covered, also when several change at once. `path()` follows argmin with a `visited` array.
- **Incremental**: the budget counts expansions, not pops. The goal is not counted. 0 does nothing. Other dimensions → NotFound.
- **Batch**: `per_query = max(budget / active, 1)`, so the remainder is never spent (7 over 4: 4 spent). The whole share is charged even if the query ends early, and requests promoted in a frame wait for the next one. Lookups by linear scan.
- **HPA***: entrance = maximal run of open pairs on a border, middle pair (`len/2`). Order of a query: empty → not walkable → same cell → inside the cluster → abstract A* → refine. Each cached segment is checked cell by cell, else repaired in the cluster, then on the grid, then a full A*.
- **Closures, iterators, generics** to unfold: `RectSearch::run` (closure `h` captures the goal; `extent`), `find_paths_custom_parallel<F>` (function pointer), `filter_map`/`windows`/`rev`/`skip` in hpa.rs, `let-else` and `is_some_and`. No trait is public.
- f32 limits in `stamp_circle`: `self.width as f32 - 1.0` saturating casts (a negative gives 0). Port as a clamped integer.

## 5. Not measured, and checked good

**Suspected, by reading only**
- `IncrementalGridPath::step` does not look again at closed cells: if the grid changes between steps, the result can cross a cell that is now blocked, or be longer (a lower `min_cost` makes the queued f values inadmissible). The doc only requires equal dimensions. `PathBatcher` passes it on. State it, or re-check the path at the end, as HPA* does.
- i32 overflow (panic in debug, wrap in release): `octile_distance`/`manhattan_distance` with far-apart points; `nearest_walkable` with `pos` near i32 limits. Reachable: `world_to_grid(±1e12)` saturates to i32::MAX/MIN, and `find_path_partial` or `nearest_walkable` then use it. i64 in the port.
- JSON: an INFINITY cost is valid, but serde_json writes it as `null` (its source, read), which an `f32` field refuses. So a documented grid does not round-trip. Same for non-finite influence values.
- `Sum` for f32 starts at -0.0 in recent Rust, from memory: an empty or one-point `PathResult` would have length `-0.0`, visible in JSON. The port gives +0.
- `cluster_of` with a negative position wraps through `as u32` (-1 → cluster 536 870 911 at size 8). Out of grid, so only odd. `find_path` is guarded.
- `connected_components` ignores INFINITY costs, so "mutually reachable" can be false there. `find_path` still answers None.
- `find_path_weighted` with weight INFINITY: `inf * 0` = NaN at the goal, which compares `Equal`. Still a legal path.
- `stamp_circle`/`InfluenceMap::new` accept an infinite cell size; `NavGrid` does not.

**Measured and found good**
- A*, JPS, bidirectional, fringe: 31 918 cases, no illegal path, no reachability mismatch, no excess cost. JPS on 968 grids of 30..89: least cost in all.
- Weighted A* (1.5): never beyond its bound, though closed cells are not reopened (known result for a consistent h).
- `has_line_of_sight`: 180 000 checks against an exact integer supercover: 0 differences, 0 asymmetric. No Theta* segment without line of sight in 2122 grids.
- D* Lite `compute_path` + `path`: 47 433 updates at ordinary costs (f32), all least-cost. `update_cell`, `set_start` and re-keying are right.
- km growth: the lazy failures do **not** grow with km (0 in 91 662 at km 1e3..1e6, where coarser keys make the ties exact again; 13 at 1.7e7, where km stops growing). f64 settles it.
- HPA* reachability: equal to A* in all 2872 routes with finite costs.
- `write_cost`'s cache, the rectangle clamps, `flow_field` (no cycles, since directions come from the search tree), `decay`, `get`/`set` bounds: by reading.
