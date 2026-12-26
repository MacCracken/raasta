# 005 — The divergence register from Rust 1.1.0

**Status**: Accepted (rows are appended as the port finds them, never renumbered)
**Date**: 2026-12-22

## Context

The port carries every 1.1.0 function and feature but the bridges ([ADR 004](004-cyrius-port-rust-spec-accuracy-reference.md)).
Cyrius is not Rust, though, and accuracy rather than 1.1.0 decides values. Consumers moving from 1.x need one list of what
differs.

## Decision

Every observable difference from 1.1.0 has a row here. An item of 1.1.0's public surface with neither a Cyrius counterpart
nor a row fails the surface gate. `docs/guides/migration-2.0.md` (M9) is written from this register. The classes are in the
[port plan](../development/raasta-port-plan.md) §6.1.

### The API

| # | Rust 1.1.0 | Cyrius 2.0.0 | Compared by |
|---|---|---|---|
| 1 | methods, `new`, `Default` | `raasta_<type>_<method>(p, …)`, `raasta_<type>_new(out, …)`, `raasta_<type>_default(out)` | per function |
| 2 | `Result<T, NavError>`, `Option<T>` | a `RAASTA_ERR_*` code or a presence flag, the result through an out-pointer, and an `err: *RaastaError`, which may be 0, for the message | code and text, class A |
| 3 | glam's `Vec2` and `Vec3`, re-exported from hisab | hisab's `HVec2f` and `HVec3f`, passed by pointer (D9) | element-wise |
| 4 | f32 arithmetic | f64, rounded once where a value is stored or returned ([ADR 007](007-f32-data-f64-evaluation.md)) | class B |
| 5 | closures, and generics over them | `cb(ctx, …)` called through `callptr` (D10) | class S |
| 6 | `Vec` and `String` fields, builders | owned arrays with `_init`, `_drop` and `_clone`; a refused allocation returns `RAASTA_ERR_OUT_OF_MEMORY` where Rust aborts | element-wise |
| 7 | searches that allocate their scratch on each call, and `GridPathQuery` for A\* | the same: A\* alone has a form that takes the caller's query record, `RaastaGridPathQuery` (D11, E29) | class S |
| 8 | the order of a `HashMap`, and of ties in a `BinaryHeap` | specified ([ADR 008](008-specified-orders.md)) | class S |
| 9 | `#[non_exhaustive]` enums | integer `RAASTA_*` members, append-only, with the `_ =>` arm. A number that is no member is refused | class A |
| 10 | counts, sizes and ids as `usize` or `u32` | a negative one, or one past the Rust type's range, is `RAASTA_ERR_INVALID_PARAMETER` | tests |
| 11 | the `parallel` feature, on rayon's global pool | the bundle `dist/raasta-parallel.cyr`; workers start for the call (D6) | against the serial run |
| 12 | the `soorat-compat` feature | part of the one bundle (D6) | — |
| 13 | the `logging` feature and tracing's line format | `-D RAASTA_LOGGING`, and sakshi's line format (D14) | each span's and event's level and name |
| 14 | `Debug` text on every type | not carried: JSON is the text form (D16) | — |
| 15 | `Agent` and `RvoAgent` keep their position in f32 | f64, because small steps vanish in an f32 sum (D1, plan §3.2). Their JSON carries f64 digits, which 1.x still reads | class T |
| 16 | the `bridge` module | held until 2.1.0 (D19) | the ledger's 14 rows marked *held* |
| 105 | a struct around one `u32`: `NavPolyId`, `CarvedObstacleId`, `OffMeshLinkId`, `LayerId`, `AbstractNodeId`, `PathRequestId`, `RequestPriority` | the number itself, with no record and no constructor (E27). Its JSON is the bare number, as serde writes it, and row 10 holds its range | class A |
| 106 | a `NavError` always has its text | 1.1.0's three have theirs, word for word. The port's own codes (memory refused, a malformed document, an argument outside its range) carry a message, and where memory for that is refused too, the code stands and the message is empty | code and text, class A |
| 110 | `RAASTA_LOG` and `init_with_level`'s default are tracing-subscriber filters: levels by module, library, span and field. A `RAASTA_LOG` that is malformed is passed over without a word | one level for the whole process, as sakshi has. An item is a level or `raasta=<level>`. A `RAASTA_LOG` that names anything else is refused with a warning, and the default holds; in a default such an item is passed over, and with none left the level is `error`. Both functions return the level in force | golden rows, class A |
| 111 | a span is printed only beside an event inside it, and nothing is until the program sets up a subscriber. After that `init` leaves it as it is | sakshi writes a line where a span opens and one where it closes, and starts at `info` without being set up. So with `-D RAASTA_LOGGING` traced calls write to stderr from the start, unless the level is lower. The first `raasta_log_init` sets the process's level, whoever set it before. Its default is `warn`, where `init`'s is `info` (E28): both then show 1.1.0's one warning and no span, and `RAASTA_LOG=info` asks for the spans | tests, golden rows |
| 112 | `NavGrid` takes every pair of sides whose product fits a `usize`, though a cell's coordinate is an `i32` | a side is at most 2³¹ cells, the most that have a coordinate. A longer one is `RAASTA_ERR_GRID_OVERFLOW`, and refused in a document. A grid that long has memory only when its other side is very short | golden rows, class A |
| 114 | a grid search returns `Option<Vec<GridPos>>`, and `None` when there is no path | the path is written to a buffer of `RaastaGridPos`, and "no path" is `RAASTA_ERR_NONE` with a path of length 0: one that is found has at least one cell. A refused allocation leaves the buffer as it was. The numbers of `connected_components` are `u32`s in a buffer too, with `RAASTA_NO_COMPONENT` for `u32::MAX` | tests, golden rows |
| 115 | `find_path_partial` calls `find_path`, and searches a second time when that finds nothing. A subscriber sees the span of `find_path` inside its own | one search, which remembers the nearest cell it has closed. The second of 1.1.0's repeats the first step for step, so the answers are the same; `find_path` has no span there | golden rows; 18,000 answers of the model compared |
| 116 | `GridPathQuery::new` cannot fail, and a search over a grid of other sides replaces the record's buffers | `raasta_grid_path_query_new` returns a code, and need not be called: a record that is only initialized takes its memory as it searches. It keeps the most memory that it needed, whatever the sides, and any grid can follow any other. The paths are the same | tests, golden rows |
| 117 | `DStarLite::new` gives `None` for an end that is off the grid, and `next_step` when there is no path. Over a grid of other sides than its own a search goes on, among the cells that both have | `raasta_dstar_lite_new` returns `RAASTA_ERR_INVALID_PARAMETER`, and leaves the search that the record held. `raasta_dstar_lite_next_step` writes 1 or 0 at `found`, and returns a code. A grid of other sides is refused by every call that takes one. After memory is refused, computing goes on where it stopped when it is called again, and a change of a cell has to be told again | class S, the suite and the fuzzer |
| 118 | `IncrementalGridPath::new` gives `None` for an end that is closed or off the grid, and `path` while none is found. A record always holds a search | `raasta_incremental_grid_path_new` returns `RAASTA_ERR_INVALID_PARAMETER`, and leaves the search that the record held. `raasta_incremental_grid_path_path` writes a path of length 0. A record that is only initialized answers `NOT_FOUND`. A refused allocation takes nothing back: the step goes on from there when it is called again. `nodes_expanded` counts every cell that was expanded, those before a new start (row 41) with them | class T, the suite and the fuzzer |
| 119 | `PathBatcher::enqueue` gives `None` for an end that is closed or off the grid, and `process` returns a new `Vec`. `RequestPriority` and the budget are `u32`s | `raasta_path_batcher_enqueue` returns a code, and writes the id at `id`. `raasta_path_batcher_process` empties the caller's buffer `done` and writes the answers there; `raasta_batched_results_drop` frees the buffer and the paths in it. A priority or a budget that is no `u32` is refused, and changes nothing. A refused allocation ends the frame early: the answers in `done` are good, and every other request goes on at the next call | class T, the suite and the fuzzer |
| 120 | `GridClusters::build` and `AbstractGraph::build` cannot fail, and `find_path` gives `None` where there is no path. A graph, its clusters and a grid that do not belong together are taken as they come | all three return a code. `raasta_grid_clusters_build` refuses a cluster size that is no `u32`, `raasta_abstract_graph_build` a grid of other sides than the clusters were made for, and `raasta_abstract_graph_find_path` a grid or clusters of other sides or another cluster size than the graph's; each leaves what the record held. A path that is not there has length 0. `raasta_grid_clusters_entrances` returns an address and a count, and the ids of nodes are numbers (row 105) | class S, the suite and the fuzzer |
| 121 | `AbstractGraph::find_path` calls the grid's `find_path` where it mends a piece or finds nothing. A subscriber sees that span inside its own | the same search in the memory that it has already, without a span of its own, as in row 115. The answers are the same | golden rows, the suite |
| 122 | `triangulate`, `triangulate_points` and `merge_convex` return a `Vec` each, of index triples, of `[Vec2; 3]` and of `Vec<usize>`. They cannot fail, and `merge_convex` panics on an index that no vertex has | each returns a code and writes to the caller's buffers: `RaastaTriangle` records; three `HVec2f` for each triangle; and the polygons' indices in one row, with a second buffer that says where each polygon ends. An index out of range, a count below 0 or a coordinate that is not finite is `RAASTA_ERR_INVALID_PARAMETER`, with the buffers empty; a refused allocation leaves them as they were | golden rows, the suite and the fuzzer |
| 125 | `find_poly_at` returns an `Option<NavPolyId>`, `get_poly` an `Option<&NavPoly>` and `polys` a slice. `closest_point`, `raycast` and `random_point` return an `Option<Vec2>` | the id or -1; the polygon's address or 0; and an address with a count. The other three return 1 and write the point at `out`, or return 0 and leave it | golden rows, the suite |
| 126 | a `NavMesh` owns its `NavPoly`s, each with two `Vec`s, and `add_poly` takes one over. It cannot fail, nor can `bake`; `from_bytes` gives `None` for what it cannot read | the mesh keeps all corners in one block and all neighbours in another, and its `RaastaNavPoly` records are views into them: to be read, not changed or dropped, until the next one is added. `raasta_nav_mesh_add_poly` copies, and the polygon stays the caller's; it may be one of the mesh's own. All three return a code and leave the mesh as it was when they fail: for an outline that `raasta_triangulate` refuses (rows 57 and 123), for bytes that are no mesh, and for an id, a layer or a neighbour that is no `u32`. A mesh has at most 2³² − 1 polygons, corners and neighbours, which is what its bytes can count; more is `RAASTA_ERR_OUT_OF_MEMORY`. `raasta_nav_poly_set` is new, and gives a polygon its corners and neighbours | golden rows, the suite and the fuzzer |
| 127 | `AreaCostMultiplier::set`, `NavQueryFilter::exclude` and `set_include_only` cannot fail | each returns a code: for an id that is no `u32`, for a factor that is NaN (row 51), and for refused memory. What was there stays | golden rows, the suite |
| 131 | `OffMeshLinkRegistry::add_link` returns the new `OffMeshLinkId`. `remove_link` returns an `Option<OffMeshLink>`, `get_link` an `Option<&OffMeshLink>`, `links` a slice, and `links_from_poly` a `Vec<&OffMeshLink>` | `raasta_off_mesh_link_registry_add_link` returns a code and writes the id: for a polygon's id that is no `u32`, a type that is none, a cost that is NaN (row 51), and for refused memory. `_remove_link` returns 1 and writes the link at `out`, which may be 0, or returns 0 and leaves it; `_get_link` returns the link's address or 0; `_links` an address with a count; and `_links_from_poly` a code, with the addresses in the caller's buffer. An address holds until a link is added or taken out. Behind the last `u32` ids start again at 0, as in a release build of 1.1.0; a debug build panics | golden rows, the suite |
| 132 | `NavMesh::find_path`, `find_path_with_costs`, `_with_links`, `_filtered`, `_on_layers` and `_partial` return an `Option<Vec<NavPolyId>>`, and cannot fail | each returns a code and writes the ids to the caller's buffer, a word each. A path without ids means that there is none; one that is found has at least one, as in the grid's searches. Refused memory leaves the buffer as it was, and so does a count of layers below 0, which is `RAASTA_ERR_INVALID_PARAMETER` | golden rows, the suite, the fuzzer |
| 135 | `ObstacleCarver::add_obstacle` returns the new `CarvedObstacleId`, `remove_obstacle` a `bool`, and `blocked_polys` and `obstacles` a slice each; `find_path_carved` an `Option<Vec<NavPolyId>>`, and `erode_navmesh` the new `NavMesh`. None of them can fail | `raasta_obstacle_carver_add_obstacle` returns a code and writes the id: for a kind of shape that is none, and for refused memory, which leave the carver as it was. `_remove_obstacle` returns a code and writes 1 or 0 at `removed`, which may be 0. The lists are an address with a count, the carver's own, to be read until an obstacle is added or taken out. `raasta_nav_mesh_find_path_carved` is as in row 132. `raasta_erode_navmesh` returns a code and puts the new mesh in the place of the one at `out`, which may be the mesh itself; refused memory leaves that as it was. An obstacle's ids start again at 0 behind the last `u32`, as a link's do in row 131 | golden rows, the suites and the fuzzers |
| 140 | `funnel_smooth` and `funnel_portals` return a `Vec<Vec2>`, `extract_portals` an `Option<Vec<Portal>>`; `PathCorridor::new` and `find` an `Option<Self>`, `replan`, `replan_local` and `set_goal` a `bool`, `polys` a slice, and `smooth_path` a `Vec<Vec2>`. None of them can fail | each that allocates returns a code. Points, portals and strings go to the caller's buffer, and refused memory leaves that as it was; `raasta_funnel_smooth` can work in the buffer that holds its waypoints. No portals mean that there is no way, or an empty path. `raasta_path_corridor_new` refuses a path without polygons as `RAASTA_ERR_INVALID_PARAMETER`, and an id that is no `u32`. `_find`, `_replan`, `_replan_local` and `_set_goal` write 1 or 0 at `found`, which may be 0; without a way, and without memory, the corridor is as it was. `_replan_local` refuses a place below 0. `_polys` returns an address with a count. `raasta_funnel_portals` and `raasta_path_corridor_smooth_path` write the clearance that is kept (row 65) at an address that may be 0: 0 for a point, and where there is no string | golden rows, the suites and the fuzzers |
| 144 | `NavPoly3D` and `NavMesh3D` have their polygons, `Option`s and `Vec`s as the flat ones do. `sample_height` returns an `Option<f32>`, `snap_to_surface` and `random_point` an `Option<Vec3>`, `centroid` and `normal` a `Vec3` | as rows 125, 126 and 132 have it for the flat mesh. `sample_height`, `snap_to_surface` and `random_point` return 1 and write at `out`, or return 0 and leave it; `raasta_nav_poly_3d_centroid` and `_normal` write at `out`. `raasta_nav_poly_3d_set` is new, and gives a polygon its corners and neighbours | golden rows, the suite and the fuzzer |

### Choices of the maintainer

Accepted 2026-12-21 (plan §3.4), where accuracy alone does not settle the question. P4 adds the measured differences. E7 keeps
1.1.0's behaviour, so it has no row. E9 is open.

| # | Choice | Rust 1.1.0 | Cyrius 2.0.0 |
|---|---|---|---|
| 17 | E1 | a polygon's centroid is the mean of its vertices | its area centroid. Some navmesh costs and paths change: on 893 plans of rectangular rooms 5 paths did (P4) |
| 18 | E2 | a carved obstacle blocks a polygon when it covers the centroid | when the two overlap. Of 240 sets of obstacles 1.1.0 blocks other polygons in 126 (P4) |
| 19 | E3 | the agent radius is lost across portals and at corners; a portal too narrow is squeezed to its middle | erosion and string pulling keep the radius from every wall; a portal too narrow is reported, with the path still returned |
| 20 | E4 | a cell is clear of colliders by its centre | when its whole square is clear and inside the boundary. Thin walls block; polygon counts change. Of 200 walls of 0.05 to 0.45 across a room, at the default cell of 0.5, 1.1.0 lets a path through 96 (P4) |
| 21 | E5 | heightfield erosion and climb count whole cells and voxels | distances in world units: to the cell's square, and between exact heights. In 117 of 120 bakes with the default cell of 0.3, 1.1.0's mesh is nearer to a box than the radius, on average by 30 % of it (P4) |
| 22 | E6 | walking to and from an off-mesh link is free | both walks are charged. Another path on 67 of 1,248 (P4) |
| 23 | E8 | a Theta\* shortcut costs its grid length | its straight-line length. On 81 open maps of 40 × 40 (P4), 1.1.0's path is longer on 35 and shorter on 12, by 0.3 % on average |

### Formats

| # | What | Rust 1.1.0 | Cyrius 2.0.0 |
|---|---|---|---|
| 24 | the JSON of an infinite cost, which `NavGrid::set_cost` documents and `NavVolume::set_cost` accepts | written as `null`, and refused when read | the same bytes written; `null` in `costs` is read as infinity (P3) |
| 128 | the JSON of a `NavPoly`'s cost and of an `AreaCostMultiplier`'s factor that is not finite | written as `null`, and refused when read, so a mesh with a closed polygon cannot be loaded again | the same bytes written, and `null` is read as infinity, as in row 24. A NaN and -∞ are written `null` too, and so come back as infinity |
| 133 | the JSON of the cost of an `OffMeshLink` or an `OffMeshLinkDesc` that is not finite | written as `null`, and refused when read | the same bytes written, and `null` is read as infinity, as in rows 24 and 128: a link that is closed by its cost stays closed. A coordinate that is not finite is written as `null` too, and refused when read, as in 1.1.0 |
| 107 | an f32 in a document | rounded to an f64 first, and not always correctly there, since serde_json is built without `float_roundtrip`; then to an f32 | the text's nearest f32, rounded once, so every f32 that is written reads back as itself. 1.1.0 reads its own `7.038531e-26` as the next f32; of 236,355 random ones, through a correctly rounded f64, none changed |
| 108 | documents that serde_json reads and nothing of 1.x writes | read: a count of 2⁶³ or more; and, in a field the type does not have, a lone surrogate escape (`"\ud800"`) or more than 128 levels of nesting | `RAASTA_ERR_DESERIALIZE`. So is a document past 4 GiB, where bayan keeps no place for a number |
| 109 | the JSON of a `NavError` | each of its three variants has one | the port's own codes have none: writing one is `RAASTA_ERR_INVALID_PARAMETER`, and nothing is written |

### Accuracy

Values and results the port repairs (D4). The candidates are the 92 findings in the
[audits of 1.1.0](../audit/2026-12-20-accuracy-of-1.1.0/), and plan §3.3 lists the ones that matter most. **A row is added here
when probe P4 confirms its candidate**, with what 1.1.0 does, the accurate form and the measured difference. Rates are those of
the sweep's own cases (`scripts/oracle/sweep.py --rust` and `--undo`), which seek out the edges; they are not a consumer's maps.

**Grids** (P4, 2026-12-22). In every row the port's rule gave 0 wrong answers on the same cases. Measured with 1.1.0's arithmetic
and rules, but in rows 32, 33 and 35 with only that repair undone.

| # | Finding | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 25 | G4, G5, G14, G16 | running costs and lengths add up in f32 | f64, rounded where a value is stored | of 24 maps with two corridors of about 1,000 steps, A\* and fringe take the longer on 6, D\* Lite and flow fields on 7, bidirectional on 8. Behind a door of cost 2·10⁷ D\* Lite finds no path. Two cells of cost 2·10³⁸ in a row: no path. A length is up to 130 units of its last place off |
| 26 | G15 | the reachable cell nearest a far goal, by f32 distances | f64 | 805 of 1,320 goals, up to 2³¹ cells off, end at a cell that is not the nearest |
| 27 | G9, G10, G13 | a position's cell, a cell's centre and a circle's cells, in f32 | f64, and past cell 2²⁸ the sign of the distance to the cell's edge | on and beside cell edges, 10,589 of 28,738 positions get another cell; 14 of 1,980 circles have a wrong cell |
| 28 | G11 | a NaN position is in cell 0 | it is in no cell, and is refused | always |
| 29 | G7, G8 | `nearest_walkable` tries corners first, and no farther than the map is wide | least straight distance over the whole map; of equals the lower index | 1,175 of 1,980 |
| 30 | G12 | `stamp_circle` squares a negative radius | it stamps nothing, as `block_circle` | radius −0.1 on a cell's centre marks the cell |
| 31 | G1 | the early stop of `compute_path_lazy` compares rounded keys | f64, and a margin of 10⁻⁹ | 62 of 3,799 steps after a cell on the way closed are wrong. In f64 without the margin, 34 are |
| 32 | G17 | D\* Lite ignores a change below 1.19·10⁻⁷ | g and rhs agree when they are equal | with costs near 10⁻⁶, 4 of 2,400 paths are longer, by up to 4.6 % |
| 33 | G2 | HPA\*'s estimate ignores cells cheaper than 1 | the grid's own heuristic | 34 of 797 routes dearer than its own graph allows, at worst 2.8 times |
| 34 | G3 | HPA\* crosses an entrance in its middle, whatever that costs | where crossing costs least; a cell of infinite cost ends an entrance, and no route enters one | no path beside an infinite cost; past a cell of cost 1,000, a route of 1,016.9 where 17.9 is best |
| 35 | G18 | HPA\* walks a cluster's path backwards for the other direction | on weighted ground each direction has its own | 10 of 797 routes dearer than its own graph allows, by up to 5.5 % |
| 36 | ADR 008 | `PathBatcher` moves its last request into a gap | the active requests stay in order of priority, then of arrival | out of order after 236 of 3,223 frames |
| 37 | P4 | `find_path_weighted` with an infinite weight multiplies it by an estimate of 0; `InfluenceMap::new` keeps an infinite cell size, and so does its JSON (`1e39`) | the largest f32 stands for infinity in all three, as `NavGrid::new`'s fallback has it | a NaN key at the goal |
| 113 | M2 | a circle whose centre is infinite closes every cell when its radius is infinite too, and none otherwise | a centre that is not finite is no place, as in row 28: such a circle holds no cell, whatever its radius | always |

**Choices the sweep of the grids raised**, accepted by the maintainer on 2026-12-22 (plan §3.4, E10 to E14):

| # | Choice | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 38 | E10 | `connected_components` joins cells across an infinite cost | a cell of infinite cost is a component of its own | 268 of 1,320 maps, one kind in four with infinite costs, had an id shared by cells that cannot reach each other |
| 39 | E11 | a Theta\* leg on weighted ground is charged for the cells of Bresenham's line | for each cell it runs through, by the length inside | 5 of 480 paths run through a cell of infinite cost. Against the ground A\*'s path crosses, routes cost 1.05 times as much on average and 3.0 at worst; the port's, 0.99 and 1.006 |
| 40 | E12 | HPA\* answers "no path" when its graph finds none | it asks the grid's A\* first | 29 of 1,085 answers wrong on maps that changed after the build, closed cells alone being enough. The documentation allows a miss for openings only; the port misses none, since A\* has the last word there too |
| 41 | E13 | `IncrementalGridPath` gives a path over cells that closed while it ran | the path is checked when found. If it no longer stands the search starts again, in the same memory and with what is left of the step's budget, or ends without a path when an end has closed | 50 of 579 |
| 42 | E14 | D\* Lite loops, or finds a path where there is none, once a cost is so great that a step vanishes beside it | the search notices, and answers by the grid's A\* from then on, until a new one is made | in f64 without this, 19 of 64 walks through doors that cost from 3 to 3.4·10³⁸ never arrive |

**Navmeshes, string pulling and corridors** (P4, 2026-12-22), for an agent without a radius. In every row the port's rule gave 0 wrong
answers on the same cases. Measured with 1.1.0's arithmetic and rules, but in rows 45 and 48 with only that repair undone.

| # | Finding | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 43 | M6, M7, M20, M21, M27 | signs in f32, with thresholds: what holds a point, ears, convexity, where a ray meets an edge | exact signs (hisab's `orient2d_sign`); a ray asks each vertex once which side of it the vertex lies on | of 540 simple outlines 71 are triangulated wrong and 95 baked wrong. With vertices of mixed scales 470 of 3,174 points get the wrong answer. A ray through a vertex, or with a direction of length 10²⁰, meets nothing |
| 44 | M16 | areas and centroids from coordinates as they are | from the polygon's first vertex; two centroids' distance from the difference of those vertices | the area of a unit square at 10⁶ is 65,536. Even in f64, centroids taken as they are choose the dearer of two ways that differ by 2·10⁻¹¹ of their cost |
| 45 | M20, M22 to M25 | what is below 1.2·10⁻⁷, 10⁻⁵ or 10⁻¹² counts as zero | zero is zero, at every scale | no random point on 200 of 1,440 draws, on meshes of 10⁻⁵; 67 of 540 strings of that size do not arrive; `funnel_smooth` drops a right angle with legs of 3·10⁻⁴; erosion drops a square of side 3.4·10⁻⁴ |
| 46 | M3 | a portal is the first overlap of two edges | the whole border of the two polygons | 19.698 where 18 is shortest; up to 3 times as long |
| 47 | M17, M18, M26, and P4 | edges overlap within 10⁻⁴, by f32 distances, and over more than 10⁻⁴ | edges exactly along each other meet over any length. Others may be apart by 10⁻⁴, or by 2⁻²² of the largest coordinate where that is more, as rounding the vertices of both to f32 moves them. It is measured from the line of the longer edge. Where two needles seem to meet on both sides, the exact border counts. A portal's ends are vertices | a corner in the middle of a slanted side has no border with it in 282 of 600 cases; a side 3,000 long shared by two polygons is not seen |
| 48 | M8, M9 | `find_path_partial` ends at the nearest centroid, and polygon costs do not count | at the nearest polygon; of equals the cheapest to reach, then the lower index. Costs count as in every search | another polygon on 14 of 1,248, a dearer path on 40 |
| 49 | M13 | string pulling can give a waypoint twice in a row, and so can the way by the centroids where there are no portals | once | in 273 of 540 sleeves |
| 50 | M28 | `closest_point` and `raycast` answer for NaN and infinity; for a point too far away the point itself comes back | no answer for what is not finite. Distances are compared by their difference, so a point 10³⁸ away has its nearest point too | always |
| 51 | M29 | a NaN cost, of a polygon, a link or an agent's factor, makes ground free | refused where it is set; one read from a file closes the polygon. A negative one is free | always |
| 52 | P4 | `merge_convex` joins triangles round an inner point into a polygon that turns back on itself, which is not convex | it does not | 126 of 240 patches of triangles, most of them with a vertex inside. The triangles of an outline have none, so `bake` is not concerned |

**Choices the sweep of the navmeshes raised**, accepted by the maintainer on 2026-12-23 (plan §3.4, E15 to E19):

| # | Choice | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 53 | E15 | a search from a point on a border starts in the polygon of the lowest index, and ends likewise | in whichever of the polygons that hold the point the cheapest path begins, the walk from the point to the polygon's middle counted | from corners of 695 plans of rooms 102 strings differ. Where they do, 1.1.0's is 11 % longer on average and 2.03 times as long at worst; 19 are shorter, by up to 17 %. From a corner where two rooms touch without a door it can find no path at all |
| 54 | E16, and M5 | `closest_point` and `random_point` round to the nearest f32 point, which the mesh may not hold | to the nearest one that it holds. Beside zero f32 points lie closer together than what f64 is off by; there the ones looked at are 2⁻⁴⁶ of the polygon's largest coordinate away | from outside a random triangle, 1,229 of 3,701 nearest points lie off it, and `find_path` from them fails. Without the last sentence 125 of 2,160 random points on or beside a side at zero lie off the mesh, and 122 of 2,880 in space |
| 55 | E17 | `replan_local` can leave a corridor that visits a polygon twice | the loop is cut | 44 of 105 agents pushed off their corridor; the string is then up to 2.1 times as long |
| 56 | E18 | a failed `set_goal` changes the goal and keeps the polygons | it changes nothing | 87 of 1,720 steps left the goal outside the corridor's last polygon |
| 57 | E19 | `triangulate` and `bake` return what was cut before the ears ran out | an error, and no triangles | two unit squares joined at a corner: one of them comes back. A square with a hole on a slit: nothing does |
| 123 | M4 | three corners that are left when the ears have been cut are a triangle, whichever way they turn | they have to turn left. If they do not, the outline crosses or touches itself, and row 57 holds for it too | of 4,000 random outlines on whole numbers, most of which cross themselves, 1.1.0 cuts 2,875 and refuses none: 1,045 get a triangle that is clockwise or has no area, and in 753 the areas do not add up to the outline's. The port cuts 991, all of them right, refuses 2,841, and finds 168 to be lines |
| 124 | M4 | `merge_convex` asks each corner for itself whether it is convex | the polygon must also go round once, and a corner at the same point as the one before it is passed over, so that it hides no reflex one. Two triangles that share an edge without length are not joined: they have a point in common, and no border | with row 52 repaired and this one not, 311 of 6,000 heaps of triangles that overlap get a polygon that is not convex. The triangles of an outline need none of it: 0 of 5,400 outlines, most of which cross themselves |
| 129 | M4 | a polygon with a corner that is not finite takes part with the sides that it has left | it holds nothing, and no point is given on it; the other polygons keep theirs. Only a file and `add_poly` can bring one in | with the square (0, 0) to (1, 1), whose corner (1, 1) is (1, NaN), in front of another at x = 2: the first is said to hold (0.5, 0.5), to have the point nearest to (-1, 0.5), and to stop a ray from there. `random_point` can give no point of any polygon but the last, as the sum of the areas is NaN |
| 130 | M4 | `random_point` takes its three numbers as they come | less than 0, and NaN, counts as 0, and more than 1 as 1 | on the square (2, 0) to (3, 1), `v` = 5 gives (-2, -4), and a NaN gives a NaN |
| 134 | M4 | the middle of a polygon without corners is (0, 0), and a path may lead through it | no path leads through it, as none does through a polygon with a corner that is not finite. Only a file and `add_poly` can bring one in | between two squares that are each its neighbour, it is a way from one to the other, however far apart they are |
| 136 | M4 | for `erode_navmesh` a polygon has a border with those that it lists itself | two polygons are beside each other when either lists the other. A door that leads one way is a door for both rooms, and not a wall for the second | of two rooms, of which only the first lists the second, 1.1.0 moves the second's side of the door inwards by the radius, and leaves the first's: a path through the door crosses a gap as wide as the radius |
| 137 | M4 | a polygon that lists itself shares every side with itself, so `erode_navmesh` leaves all of it, and it stays its own neighbour | nobody is beside itself | a square of 10 that lists itself keeps its walls at a radius of 1. Only a file and `add_poly` can bring one in |
| 138 | M4 | `erode_navmesh` keeps a polygon with a corner that is not finite as it is, and its neighbour's side towards it | it has no ground, so nothing of it is left, and nothing is beside it, as in row 129 | beside the triangle (10, 0), (∞, 0), (10, 10), a square of 10 keeps its side at x = 10 at any radius |
| 139 | M4 | an obstacle blocks a polygon whose middle is on its rim too, so one of no size can block. A disc is asked by the square of its radius, so a radius of -3 is as one of 3. The middle of a polygon without corners is (0, 0) | only what lies inside an obstacle is blocked: nothing does in one without an inside, and a polygon without corners is nowhere | with the square of 10 about (5, 5): a disc there of radius 0 or -3, and the rectangle from (5, 5) to (5, 5), each block it |
| 141 | M4 | `replan_local` keeps the polygons behind the agent, also when it was pushed off its way and they do not lead to the new one | they stay only when the new way begins in the polygon where the agent was, and so lead there. Else the corridor begins with the new way | an agent that is pushed off its way, has a new one, and is pushed back behind it stands in a corridor with a gap on 602 of 1,500 plans of rooms: `[3, 5, 6]` became `[3, 8, 9, 6]`, where 3 and 8 are not neighbours, and the string then goes by the middles of the polygons, through walls |
| 142 | M4 | `replan_local` joins the new way to the rest of the corridor also where the two do not meet | then the local search has failed, and the whole way is planned anew, as 1.1.0 documents for a failure | the middle of a polygon can lie in another one too, of a floor below, and the search leads there: on two rows of rooms above each other 294 of 800 corridors have two polygons that follow each other and are no neighbours |
| 143 | M4 | a position, a goal or a portal that is not finite gives a string with that point in it, or without it; a polygon without area, or with a corner that is not finite, has a border whose left and right are any; and the way by the polygons' middles passes one without corners at (0, 0) | there is no string from, to or through what is nowhere; such a polygon has no border with any, and is passed over where its middle is nowhere | between the squares at x = 0 and x = 1, by a polygon without corners: (0.5, 0.5), (0, 0), (1.5, 0.5). From (0.5, 0.5) to (NaN, 0.5) the string is these two points |

**What an agent's radius does** (P4, 2026-12-23), the measured half of row 19 (E3). In every row the port's rule gave 0 wrong answers on
the same cases.

| # | Finding | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 58 | M1 | `erode_navmesh` keeps the whole of an edge that meets a neighbour anywhere | the parts of the edge that are wall are eroded, and the border is not | a room of 10 × 10 beside a corridor 2 wide keeps a clearance of 0 at any radius. With this undone 126 of 224 meshes keep ground nearer to a wall than the radius |
| 59 | M2 | only a polygon's own walls cut it, by straight lines | the walls of every polygon within the radius do, and round the ends of walls the cut is an arc of short segments | three rooms in an L keep the ground up to the corner, and a path passes it at 0.707 for a radius of 1. As 1.1.0 computes, 90 of 224 meshes keep ground too near a wall, and 73 lose more than the arcs explain |
| 60 | M4 | `funnel_portals` moves the ends of a portal along it by the radius | the ends are circles, and the string runs along their tangents and arcs | 344 of 416 strings through random sleeves come nearer to a wall than the radius they claim |
| 61 | M5 | a portal too narrow is squeezed to its middle, without a word | the string runs through the middle, and the clearance that it really keeps comes back with it | 187 of 416 random sleeves have less room than the radius somewhere |
| 62 | P4 | `smooth_path` knows only the corridor's portals, so their ends hold the string where there is no wall, and walls beside the corridor do not | it knows the mesh's walls. An open corner holds nothing, and the end of a wall behind an open border does | of 244 corridors, 40 have room for the agent only when the walls are known, and 16 only seem to have it by the portals. Where both have room, the portals' string is longer on 35 of 184, by 4 % on average and 34 % at worst, and on 23 comes nearer to a wall than the radius, to 0.26 of it |
| 63 | P4 | eroded polygons keep their neighbours, also those they no longer meet | neighbours are those with which a border is left | 39 of 224 meshes: a path then leads through a door that erosion has closed |

**Choices the sweep of the radius raised**, taken by the maintainer on 2026-12-25 (plan §3.4, E20 to E23):

| # | Choice | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 64 | E20 | an eroded polygon stays one polygon | what is left of a polygon can be several, each convex, with ids of their own | 1,955 polygons of 448 meshes become 3,520. Half of the meshes do not grow, and one grows 7.7 times |
| 65 | E21 | nothing says that a way is too narrow | `funnel_portals` and `smooth_path` give the clearance that is kept: the radius, or less where there is no room | see row 61 |
| 66 | E22 | `smooth_path` and `funnel_portals` know the same | `smooth_path` keeps away from the mesh's real walls. `funnel_portals` is given no mesh, and takes the lines between the ends of its portals for walls | see row 62 |
| 67 | E23 | no arcs | an arc becomes segments of at most 22.5°, outside the circle by at most 1.96 % of the radius | with 45° it is 8.2 %, and 2,448 polygons instead of 3,520. Ground is lost by .7 % more on average, and by 25 % in the worst mesh |

**Meshes in space, in tiles and in layers** (P4, 2026-12-24). In every row the port's rule gave 0 wrong answers on the same cases. Rows 17, 43
to 45, 47, 50, 51, 53 and 54 hold for these modules too, and in space rows 128 to 130 and 134. Measured with only that repair undone, but in
rows 69 and 73 with 1.1.0's arithmetic and rules.

| # | Finding | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 68 | M10 | `contains_point_projected` leaves out one axis of the point as it stands, so a point off the plane moves sideways | its foot on the plane is taken first, at right angles | 1,266 of 23,720 answers. A point three above a ramp of 45° is not found over it |
| 69 | M14, M19 | the origins of tiles, positions in them and distances between them are world coordinates in f32 | a tile's own coordinates in f64, and whole tiles counted between. A position is in the tile k with k·size ≤ x < (k + 1)·size | on and beside borders, out to tile 2³¹, 2,183 of 5,600 positions get another tile. 727 of 836 connections store another cost |
| 70 | M15 | a tile leaves out its right and top border, its polygons do not, and only the tile of the position is searched | when none of its polygons has the position inside, the eight tiles about it are searched too, and row 53 (E15) decides | 151 of 1,260 paths are not found, or are up to 26 % dearer |
| 71 | E15, in space | a search starts in the nearest polygon, of equals the first | in any that is as near, but for the rounding of corners to f32, and row 53 decides | 265 of 1,600 paths |
| 72 | P4 | a connection between layers leads into ground of infinite cost | it does not. It still leads out of such ground | 32 of 2,880 paths |
| 73 | ADR 008 | `rebuild_tile_connections` puts a tile's connections last, so their order, and the JSON, tell what was loaded when | the order that `rebuild_connections` gives, always | 58 of 252 worlds |

**A choice the sweep of meshes in space raised**, accepted by the maintainer on 2026-12-24 (plan §3.4, E24):

| # | Choice | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 74 | E24 | `find_poly_at` and `find_path` in space know the polygons that have a point's foot, at right angles to their planes | also those that the point is straight above or below; the nearest wins. `contains_point_projected` stays the foot alone | with the foot alone, 533 of 18,401 middles of sides find no polygon after `snap_to_surface`. Of the paths that exist, 158 of 5,618 between points on the ground are lost, and 1,290 of 5,757 where the points may be above it |

**Steering, ORCA and crowds** (P4, 2026-12-24). In every row the port's rule gave 0 wrong answers on the same cases. Row 4 alone repairs
S16, S18 and S19, and row 15 is S5. Measured with only that repair undone, but where the row says 1.1.0.

| # | Finding | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 75 | S1, S2, S4, S16 | `solve_velocity` takes planes within 10⁻⁵ of parallel as parallel, as RVO2 does, and turns points about the middle of a circle in f32 | a plane is a unit normal and an offset, and no two are "almost parallel". One without a direction, or that is not finite, says nothing | 20,000 sets of planes, many almost parallel. 1.1.0 is up to 88 m/s over a limit of 2, and breaks the planes by more than it must in 677, by up to 3 m/s. In f64 it still does in 158. The port does in none, and is over the limit by f32's rounding, 8·10⁻⁸ |
| 76 | S3 | where no velocity keeps to all planes, the last step of the search picks one of those that break them least | the nearest of them to the preferred velocity | an agent at rest, squeezed from two sides: in 3,000 of 3,000 it darts sideways, at up to its full speed. The port's stays |
| 77 | S17 | normals within 10⁻⁴ of length 1 are used as they are | every normal is brought to length 1 | 57 of 2,040 velocities, by up to 5·10⁻⁵ |
| 78 | S5 | see row 15 | `velocity` stays f32, and the position moves by the velocity that a caller can read | the last 10 m to a waypoint take 2,762 ticks at the origin. With an f32 position the agent stops 0.29 m short for ever at 10⁴, and 2.34 m at 10⁵. As 1.1.0 computes, nobody in a crowd at 10⁶ moves at all |
| 79 | S6 | `avoid_obstacles` tests a box along the ray, goes by the centres, and pushes for what lies beside or behind | the ray, as documented: it meets the obstacle where it enters it, and the push is `max_force·(1 − t/look_ahead)`. No look-ahead gives no push | of 20,000 rocks 87 pushed though the ray misses them, and 379 did not though it meets them. Otherwise the push is stronger, by 9 % of `max_force` on average. For whole walks see the parity record |
| 80 | S9, S11 | weights that add up to less than 1.2·10⁻⁷ give no velocity; a leader's direction shorter than that is +x, and so short a relative velocity of two that overlap is none | only a sum of exactly 0 gives none, so a negative sum is a sum; a direction or a relative velocity of any length but 0 counts. "The target is reached" stays at 1.2·10⁻⁷ | a weight of 10⁻⁸ gives (0, 0) for (3, 4). A direction (0, 10⁻⁸) turns the formation by 90° |
| 81 | S10 | `blend_priority` compares a group's speed with the threshold after it is held to the limit | before | with the threshold at the limit the first group never surely wins: 66 of 1,649 blends |
| 82 | S12, S13, S14 | a horizon of 0 or less is an infinite one; a cell size of 0 is 1.2·10⁻⁷, and cells end at 2³¹; a negative `max_density` makes agents walk backwards | a horizon, a neighbour distance or a cell size that is not above 0, and a `max_density` below 0 or NaN, are refused; 0 is a full stop. Cells are i64, and a cell is k with k·size ≤ x < (k + 1)·size. `compute_orca_half_plane` says that both agents of a pair on one spot get the same side | 1.1.0 has 974 of 1,200 positions in another cell, out to 10¹⁴ cells |
| 83 | S15 | an agent at NaN is a ghost at the origin's cell. A NaN preferred velocity or time step makes the position NaN for good | who is nowhere is nobody's neighbour, and in no cell. A preferred velocity that is not finite is 0, and so is such a time step: velocities are set, and nobody moves. `PathFollower` refuses a NaN threshold and waypoints that are not finite | beside one agent at NaN, another that wants (1, 0) in an empty field is forced to (2, 0) or (−2, 0) |
| 84 | S18, S19, S20 | `cohesion`, `alignment`, `wander`, `pursuit` and `evade` go by way of world coordinates | all from the agent: the mean of the differences, and `to_target + v·T` | 1.1.0 pushes 3,342 of 5,000 flocks that are aligned already, with full force. The heading of `cohesion` is off by up to 0.4° at 10⁴ and 23° at 10⁵; the port's by 3·10⁻⁶° |
| 85 | S21 | `PathVisualization` sums costs, and `Circle` slots turn, in f32 | in f64, each stored value rounded once | as 1.1.0 computes, 35 of 48 long paths have a cost that is not the rounded one |
| 86 | P4 | a formation takes the leader's `forward` as it is stored, or read from a file, for a unit vector | its direction, whatever its length | rounding only after `update_leader`. A `forward` of another length, from JSON, moves every slot |

**Baking and voxels** (P4, 2026-12-24). In every row the port's rule gave 0 wrong answers on the same cases. Measured with only that repair
undone, but where the row says 1.1.0. H2, K1 and K2 are rows 20 and 21. Rows 87 and 88 hold choices that the maintainer accepted on 2026-12-24
(plan §3.4, E25 and E26).

| # | Finding | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 87 | H1, E25 | `mark_walkable_from_triangles` asks for a walkable triangle within one voxel of a solid's top, so a riser on the side of a cell closes the floor beside it | the same function, and `mark_walkable_from_triangles_climb`, which the bake uses: a walkable triangle within `max_climb` of the top is enough when the top is not a ceiling | with the default sizes, 58 of 330 steps of 0.2 to 0.9 m are refused though the climb is 0.9: none up to 0.4 m, and 58 of 211 above |
| 88 | H3, E26 | a step is a difference of whole voxels, and the lowest floor of a scene counts one voxel too high | each span keeps its exact `top` beside `min_y` and `max_y`, and a step is the difference of two. In JSON `top` is one more key, written only where it is not the voxel's upper edge ([ADR 009](009-formats-compatible-with-1x.md)) | of 400 steps of 0.6 to 1.2 m for a climb of 0.9, 17 are refused from 0.81 m on, and 15 are climbed up to 0.997 m. From the lowest floor all up to 1.0 m are |
| 89 | H4, H5 | the slope by an f32 normal and cosine, and any limit is taken | f64. Only what faces up is walkable; a limit that is NaN or below 0 admits nothing, and one of π/2 or more every upward face | of 20,000 ramps of exactly 45°, 4,599 are refused at 45°. Under a NaN limit everything is walkable, ceilings too; −0.5 is taken for 0.5, and 2π for level ground alone |
| 90 | H6, K5 | "no area" and "no length" are below 1.2·10⁻⁷ | exactly 0 | a floor 3.4·10⁻⁴ wide bakes to nothing, and so does one 5·10⁹ wide |
| 91 | H7 | voxels are u16 and saturate | u32: 1.x cannot read a heightfield with a voxel past 65,535 | with voxels of 0.01, floors at 700 m and 900 m connect |
| 92 | H8 | the grid is laid round every vertex | round the triangles that count: those that are finite and have an area | one vertex at −∞ or 10³⁰ spoils the whole bake |
| 93 | H9 | heights and radii are divided in f32 and rounded up | what is over a whole voxel or cell by less than 10⁻⁴ of it is not over it; the same holds for colliders and their cells | 5 voxels of 0.12 are no room for an agent of 0.6 |
| 94 | H10, H11 | spans with one voxel of air between them become one. `mark_walkable` says it looks at the slope | only spans that overlap or touch, as documented. `mark_walkable` marks every span as before, and says so | 158 of 1,581 columns |
| 95 | H12 | a grid is refused only when its cell count overflows a `usize` | a grid of more than 2³¹ − 1 cells gives the 1 × 1 heightfield or the empty mesh, and memory that is refused is an error | by reading: 1,000 m in cells of 10⁻⁶ ends the program |
| 96 | K3 | a radius grows a box by its sides, with square corners | round corners, as for the same box given as a polygon | with cells of 0.25 a box of 4 × 4 and its polygon block different cells at radii of 1 and 2; with square corners 70 of 1,200 cells beside a shape are wrong |
| 97 | K4 | a circle's radius and the agent's are added and squared, whatever the sign | nothing is blocked when the sum is below 0. A box shrinks by a negative radius as before, and a polygon stays as it is | a radius of −3 blocks a circle of 1 as if it were 2 |
| 98 | K6, R1, V3 | centres and corners of cells in f32, rounded twice | f64, rounded once | 365 of 1,560 middles of voxels, out to index 2³¹ |
| 99 | V1, V2 | `world_to_voxel` floors an f32 quotient, and NaN is voxel 0 | as rows 27 and 28 | 888 of 1,560 positions beside a voxel's side, out to 2³¹ |
| 100 | V4 | differences of positions wrap at 2³¹ | i64: `chebyshev_distance` returns one | from −2·10⁹ to 2·10⁹ is 294,967,296 |
| 101 | V5 | a `NavVolume` from a file takes any cost | below 0 is 0, as `set_cost` has it, and NaN is refused; `null` is infinity (row 24) | a cost of −2 is loaded, and A\* is then not optimal |
| 102 | P4 | `NavVolume` keeps the least cost it ever had, and does not store it | it rises again with the cells, so a volume that is saved and loaded gives the same paths | 7 of 576 paths differ after loading |
| 103 | P4 | the spans of a column come in the order they were made, until something sorts them | from the lowest up, always ([ADR 008](008-specified-orders.md)) | 140 of 1,581 columns |
| 104 | P4 | a collider or a boundary that is not finite, a NaN radius, and a box whose corners are the wrong way round go into the comparisons | a NaN collider and such a box block nothing; a NaN radius or a boundary that is not finite gives the empty mesh | a polygon with one NaN corner still blocks 32 cells, and the box 1,120 once a radius is added |

## Consequences

- **Positive** — a consumer reads one register to migrate.
- **Negative** — the register has to be kept current in every part; the surface gate enforces the API half of it.

## Alternatives considered

- **Record differences in the CHANGELOG only.** Rejected: a gate cannot read prose.
