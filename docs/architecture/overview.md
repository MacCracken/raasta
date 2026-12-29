# Architecture Overview

> Raasta — navigation and pathfinding for the AGNOS ecosystem

Raasta was ported from Rust to Cyrius in 2.0.0. This page gives the Cyrius library's modules, then the map of the Rust 1.1.0 crate that they
are ported from.

## Module map: Cyrius

One bundle, `dist/raasta.cyr`; `dist/raasta-parallel.cyr`, the same with `parallel`, for programs that want threads
([ADR 003](../adr/003-feature-gated-parallel.md)); and beside either `dist/raasta-physics.cyr`, for programs that have impetus's bodies ([ADR 010](../adr/010-bridges.md)). The order is the dependency order in `cyrius.cyml` `[lib]`, and no `src/` file includes another.

| Module | Milestone | Content |
|---|---|---|
| `constants` | M1 | generated from the spec record |
| `mathx` | M1 | correctly rounded sine, cosine and hypotenuse, and Rust's `max`, `min` and `clamp`, all in f64 ([ADR 007](../adr/007-f32-data-f64-evaluation.md)) |
| `owned`, `heap` | M1 | owned record arrays with fallible growth; one heap with a total order ([ADR 008](../adr/008-specified-orders.md)) |
| `error`, `json`, `logging` | M1 | `RAASTA_ERR_*` and `RaastaError`; the JSON parts and the error's codec ([ADR 009](../adr/009-formats-compatible-with-1x.md)); spans under `-D RAASTA_LOGGING` |
| `path` | M1 | path requests, results and status |
| `grid`, `grid_search`, `grid_jps`, `grid_theta`, `grid_flow` | M2 | the grid and its codecs; A\* and its variants; jump point search; any-angle search; flow fields |
| `query`, `influence` | M2 | reusable scratch; influence maps |
| `dstar`, `incremental`, `hpa`, `batch` | M3 | replanning, time-sliced search, hierarchical search, request batching |
| `plane`, `triangulate`, `offmesh`, `mesh`, `mesh_search`, `mesh_carve`, `mesh_erode`, `smooth`, `smooth_round`, `corridor` | M4 | the exact sign that all of them decide by; triangulation and merging; the navmesh, its search, obstacles, and erosion, which works out the mesh's walls for string pulling too; string pulling, for a point and, in `smooth_round`, for an agent with a radius; path corridors |
| `mesh3d`, `tiled`, `multilayer` | M5 | the navmesh in space, in tiles and in layers. Their paths come from one search in `mesh_search`, which asks each kind of mesh for the ways that lead on. In tiles and layers it counts the polygons through all of them, and touches only those that a path comes to |
| `region_mesh`, `collider_nav`, `heightfield`, `voxel` | M6 | the bakers, and voxel volumes. Both bakers end in `region_mesh`, which makes polygons of cells: `collider_nav` gives it those that are clear, `heightfield` the ground of each column with its exact height. `voxel` searches in the memory of `grid_search` |
| `steer`, `steer3d`, `blend`, `follow`, `agent`, `formation`, `rvo`, `crowd` | M7 | steering, agents, formations, collision avoidance and crowds. All of it is reckoned from the agent, so that no answer depends on where the map lies, and only a position that adds up from tick to tick is an f64. `follow`, `agent` and `formation` steer by `steer`'s two ways to a point. `rvo` finds neighbours in a list that is in order of cells, which `crowd` counts its agents in too |
| `parallel`, `debug_draw`, `soorat` | M8 | batches on worker threads; debug geometry; the visualization structs. A batch's threads each take the next request, search in memory of their own and write to the request's own place, so an answer does not depend on how many there are. They call the searches' inner forms, which open no spans, since sakshi has one stack of them for the whole process. Drawings are laid out from the cells themselves, not from middles that are rounded already |
| `physics` | 2.1.0 | the bridge to impetus's rigid bodies, a bundle of its own, `dist/raasta-physics.cyr` ([ADR 010](../adr/010-bridges.md)): what a collider takes from the ground of agents, as `collider_nav` takes it |
| `physics_walk` | 2.1.0 | in the same bundle: agents, groups and crowds that walk as bodies |
| `bridge` | 2.1.0 | what is exchanged with impetus, jantu and pavan as plain numbers ([ADR 010](../adr/010-bridges.md)). It names none of them. A slope can be walked just where `heightfield`'s default settings give ground |

## The functional spec: Rust 1.1.0 (`src/` at the tag `1.1.0`)

| Module | Responsibility |
|--------|---------------|
| `grid` | 2D grid navigation — A*, JPS, Theta*, Lazy Theta*, fringe, bidirectional, weighted A*, flow fields, connected components |
| `mesh` | Convex polygon navmesh — bake, A* pathfinding, area costs, query filters, obstacle carving, off-mesh links, serialization, erosion |
| `mesh3d` | 3D navmesh — projected point-in-polygon, A*, height queries, random point |
| `multilayer` | Multi-layer navmesh — overlapping surfaces with cross-layer connections |
| `tiled` | Tiled navmesh — streaming tiles, localized re-baking, cross-tile pathfinding that visits polygons lazily through a cross-tile link index |
| `voxel` | 3D navigation volumes — voxel grid with 26-connected A* for flying/swimming |
| `smooth` | Path smoothing — simple string-pulling + portal-based SSFA funnel with agent radius |
| `corridor` | Path corridor — sliding window over polygon paths with local replanning |
| `path` | Path request/result types, PathStatus |
| `steer` | 2D steering — seek, flee, arrive, pursuit, evade, wander, flocking, obstacle avoidance |
| `steer3d` | 3D steering behaviors |
| `blend` | Steering combination — weighted blending + priority-based selection |
| `formation` | Formation movement — line, wedge, circle, grid, custom slot patterns |
| `rvo` | RVO/ORCA — local collision avoidance with spatial hashing |
| `crowd` | Crowd simulation — density-aware movement on top of RVO |
| `agent` | Navigation agent — position, velocity, path following, obstacle avoidance |
| `follow` | Path follower — waypoint progression with seek/arrive |
| `hpa` | Hierarchical pathfinding — HPA* with cluster graph + cached intra-cluster paths; every grid search confined to one cluster while the graph is up to date |
| `incremental` | Time-sliced A* — spread pathfinding across frames |
| `batch` | Request batching — priority queue with per-frame budget |
| `dstar` | D* Lite — incremental replanning for dynamic environments |
| `query` | Reusable query objects — pre-allocated scratch buffers |
| `influence` | Influence maps — 2D overlay grids for danger zones, strategic value |
| `triangulate` | Ear-clipping triangulation + convex merge |
| `heightfield` | 3D geometry → navmesh — per-cell triangle clipping into a voxel heightfield, slope and clearance filtering, climb-aware erosion and regions; only upward-facing (CCW from above) triangles are walkable |
| `collider_nav` | Colliders → navmesh — walkable boundary minus collider obstacles, rasterized on a cell grid |
| `region_mesh` | Shared by the bakers — decomposes rasterized walkable regions into exact convex cell rectangles with shared-edge neighbors; never spans or links across an unclimbable step |
| `parallel` | Multi-threaded batch pathfinding with rayon (`parallel` feature) |
| `offmesh` | Off-mesh links — jumps, ladders, teleporters, doors |
| `debug_draw` | Debug visualization geometry output |
| `bridge` | Cross-crate bridges — impetus, jantu, pavan conversions |
| `integration` | Downstream consumer APIs (soorat rendering) |
| `error` | Error types |
| `logging` | Optional tracing setup |

## Consumers

- **kiran** — game engine (NPC navigation, crowd movement)
- **joshua** — simulation (agent pathfinding)
- **impetus** — physics (collision-aware steering)
- **soorat** — rendering (the visualization structs)

## Dependencies

- **hisab** — the f32 vector records and the exact orientation sign
- **impetus** — its 3D bundle, for `dist/raasta-physics.cyr` alone; optional
- **The Cyrius stdlib** — the leaves named in `cyrius.cyml`

1.1.0 also used serde, and tracing and rayon behind features. The port has its own codecs (D7), sakshi (D14) and the stdlib's threads (D6).
