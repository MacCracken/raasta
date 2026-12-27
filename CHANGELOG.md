# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/).

## [Unreleased]

### Changed
- **CI runs a job for each platform**, all at once: Linux x86_64, Linux aarch64 and Windows, and beside them the reference and hygiene, the solvers, the sweeps, and the benches, fuzzers and coverage. One job did all of the platforms one after another before, in up to 16 minutes. `scripts/gates.sh --on <platform>` runs one platform alone, and hygiene holds the jobs together to the whole gate. The library is the same

## [2.0.0] — 2026-12-27

The port of the Rust crate 1.1.0 to Cyrius ([port plan](docs/development/raasta-port-plan.md)): every public item, test, benchmark and example but the bridges, accurate by two gates, and the same to the bit on x86_64, aarch64 and Windows.

### Breaking

- **raasta is a Cyrius library.** The Rust crate ends at 1.1.0, on crates.io. Names, results, errors and memory are written another way: the [migration guide](docs/guides/migration-2.0.md) takes them one by one. A program names hisab in its manifest, before raasta
- **Answers change where 1.1.0 was wrong**: paths over ground whose costs add up over a long way, polygons' middles, obstacles and radii, what is baked beside thin walls, how flocks and ORCA groups move. [ADR 005](docs/adr/005-port-api-divergences.md) has a row for each, with how often it shows. **`raasta_separation` pushes less the farther a neighbour is**, so flocks need another `max_force`
- **`bridge` is not there yet**: the conversions for impetus, jantu and pavan follow in 2.1.0. Until then stay on 1.1.0 if you need them

### Added
- **M0 part 1, the scaffold** (`cyrius port`, toolchain 6.7.24) — `cyrius.cyml` and its lock, the vendored stdlib leaves and hisab 3.6.0 in `lib/`, the scaffold binary, and Cyrius CI and release workflows. The scaffold's suite checks hisab's f32 records and its exact orientation sign on three targets
- **M0 part 2, the oracle core and probes P1–P3** — `scripts/oracle/` reads 1.1.0's text into 477 recorded facts, binds MPFR, and writes a reproducible corpus of 4,016 golden rows; `scripts/literals.py` holds each float literal to the spec's; `scripts/probes/` holds the gated probes. On x86_64, aarch64 and PE: the language forms the port needs hold (66 checks), ganita's `sin`, `cos`, `sincos` and `hypot` are correctly rounded on 1,637,047 arguments, and 1.x's JSON and binary files read back and write the same bytes (53,370 cases). Records: `docs/development/port-parity.md`
- **M0 part 3, the reference solvers** — `scripts/oracle/truth/` answers, in exact arithmetic, what the documentation of each family asks: grid and navmesh searches, line of sight, triangulations and convex parts, erosion, string pulling with and without a radius, ORCA, the closed forms, and baking. `truth_check.py` holds each to a second method on 77,654 cases, and catches 59 of 59 planted faults
- **M0 part 4a, the model of the grids and their conflict sweep (P4)** — `scripts/oracle/model/` holds the port's own algorithms for the grid searches, D\* Lite, HPA\*, the incremental search, the batcher and influence maps. `sweep.py` judges them by the reference solvers: 214,379 cases, 0 wrong. Undoing any one of the 18 repairs of 1.1.0 makes answers wrong or routes worse, so each is needed. ADR 005 rows 25–42 hold the differences, five of them choices the maintainer accepted; ADR 006 has the bound for searches
- **M0 part 4b, the model of the navmeshes and their conflict sweep (P4)** — `scripts/oracle/model/` gains triangulation and merging, the mesh with its seven searches, off-mesh links, obstacle carving, nearest points and rays, string pulling and corridors, for an agent without a radius. 50,334 cases, 0 wrong, and each of the 20 repairs of 1.1.0 is needed. ADR 005 gains rows 43 to 57; five of them are choices the maintainer accepted (E15 to E19)
- **M0 part 4c, the model of an agent's radius and its conflict sweep (P4)** — `scripts/oracle/model/` gains erosion that keeps the radius from every wall, across borders and round corners, and string pulling round circles that reports the clearance it really keeps. 4,295 cases, 0 wrong, and each of the 5 repairs of 1.1.0 is needed. ADR 005 gains rows 58 to 67; four of them are choices that wait for the maintainer (E20 to E23)
- **M0 part 4d, the model of meshes in space, in tiles and in layers, and their conflict sweep (P4)** — `scripts/oracle/model/` gains the navmesh in space with its heights and random points, the tiled mesh whose tiles keep coordinates of their own, and the layered mesh with its connections. 78,294 cases, 0 wrong, and each of the 6 new repairs of 1.1.0 is needed. ADR 005 gains rows 68 to 74; one of them is a choice the maintainer accepted (E24)
- **M0 part 4e, the model of steering, ORCA and crowds and their conflict sweep (P4)** — `scripts/oracle/model/` gains steering in the plane and in space, blending, path followers, agents, formations, ORCA and crowds. 76,222 cases, 0 wrong, and each of the 9 new repairs of 1.1.0 is needed. ADR 005 gains rows 75 to 86; ADR 006 has the bound for ORCA's velocities
- **M0 part 4f, the model of baking and voxels and their conflict sweep (P4)** — `scripts/oracle/model/` gains heightfields, meshes round colliders, the mesh made of cells, and voxel volumes. 25,157 cases, 0 wrong, and each of the 13 new repairs of 1.1.0 is needed. ADR 005 gains rows 87 to 104; two of them hold choices the maintainer accepted (E25 and E26). ADR 006 has the bound for the closed forms, 2⁻⁴⁸, and every sweep judges by it
- **M0 part 4g, the last probes (P5, P6)** — hisab's exact orientation sign gives the right sign on 16,384 triples, alone and from eight threads, on x86_64, aarch64 and PE. 61 inner loops of the 55 benchmarks give the model's answers on all three, and forecast the port at 0.2 to 7.5 times Rust's time, 2.4 at the median, over the 34 benchmarks that could be run whole. Loops decide most signs inline and call hisab for the rest, which costs 1.06 times the inexact form in a mesh search ([ADR 007](docs/adr/007-f32-data-f64-evaluation.md)). Method and figures: `docs/development/port-parity.md`
- **M0 part 5, the gates** — `scripts/gates.sh` runs every check of the port on x86_64, aarch64 and PE, and CI runs the same script. New with it: a check that all 963 items of 1.1.0's public surface have a counterpart or a row of [ADR 005](docs/adr/005-port-api-divergences.md), ledgers of the 744 Rust tests and of the requests filed upstream, and checks of formatting, comments and links. 41 planted faults are each refused by the step that is there for them (`scripts/gates_faults.py`)
- **M1 part 1, the first modules** — `dist/raasta.cyr` holds the foundation: `constants` (generated), `mathx` (correctly rounded sine, cosine and hypotenuse), `owned` (growable memory that reports a refused allocation), `heap` (a search's open list, with ties in a stated order) and `error` (`RAASTA_ERR_*` codes with 1.1.0's texts). The corpus grows to 5,665 rows, and `tests/parity.tcyr` replays it bit for bit on x86_64, aarch64 and PE. ADR 005 gains row 106
- **M1 part 2, JSON and paths** — `json` holds the parts that 1.x's codecs are made of, on bayan's tree in memory that is given back whole, and the codec of `RaastaError`; `path` holds path requests, results and statuses. A document reads and writes byte for byte as serde_json has it, a refusal names the field or the place, and it changes nothing. The corpus grows to 8,024 rows, and a second fuzzer damages documents. ADR 005 gains rows 107 to 109
- **M1 part 3, logging** under `-D RAASTA_LOGGING` — `raasta_log_init` and `raasta_log_init_with_level`, which read `RAASTA_LOG`, and the spans that the modules will trace, through the stdlib's sakshi. `raasta_log_init` starts at `warn`, where 1.1.0's `init` starts at `info`: sakshi writes two lines for a span, and `RAASTA_LOG=info` asks for them. One level holds for the whole process ([ADR 005](docs/adr/005-port-api-divergences.md) rows 110 and 111). The corpus grows to 8,574 rows, and the gate builds and runs every suite and a consumer of the bundle with the spans too. M1 is complete
- **M2 part 1, the grid** — `grid` holds `RaastaGridPos` and `RaastaNavGrid` without the searches: cells and costs with their edits, places in the world, the nearest open cell, and 1.x's JSON. A position's cell, a circle's cells and the nearest open cell are exact, where 1.1.0 misses some. A side of more than 2³¹ cells is refused, and a circle round a point at infinity holds no cell. The corpus grows to 11,273 rows, and a third fuzzer keeps a plain list beside each grid. ADR 005 gains rows 112 and 113
- **M2 part 2, the first searches** — `grid_search` holds `raasta_nav_grid_find_path` (A\*) and its `_partial`, `_weighted`, `_fringe` and `_bidirectional` variants, `raasta_nav_grid_connected_components`, and the search inside a rectangle that HPA\* will use. Of equally cheap paths each always gives the same one, on every target. A path without cells means that there is none. `find_path_partial` searches once, where 1.1.0 searches twice. The corpus grows to 13,424 rows, a fourth fuzzer puts every search to a plain solver, and 11 of 1.1.0's benchmarks have their twins. ADR 005 gains rows 114 and 115
- **M2 part 3, jump points and queries** — `raasta_nav_grid_find_path_jps` in `grid_jps` finds a cheapest path by jump point search where every cell costs 1 and steps may be diagonal, and is A\* elsewhere. `query` holds `RaastaGridPathQuery`, a record that a caller keeps, so that A\* runs again and again in the same memory. The corpus grows to 14,436 rows, and 15 of 1.1.0's benchmarks have their twins. ADR 005 gains row 116
- **M2 part 4, paths at any angle** — `grid_theta` holds `raasta_nav_grid_has_line_of_sight`, `raasta_nav_grid_find_path_theta` and `raasta_nav_grid_find_path_lazy_theta`. A straight leg costs its length, or where costs differ, what the cells that it runs through cost for the length inside each; 1.1.0 charges the grid length, along Bresenham's line ([ADR 005](docs/adr/005-port-api-divergences.md) rows 23 and 39). The corpus grows to 15,920 rows, a fifth fuzzer holds sight and legs to a second definition of both, and 18 of 1.1.0's benchmarks have their twins
- **M2 part 5, flow fields and influence maps, which completes the grids** — `raasta_nav_grid_flow_field` in `grid_flow` gives every cell the step of a cheapest path to one goal, found by one search. `influence` holds `RaastaInfluenceMap`: values that are set, added to, stamped in circles, decayed and sampled by place, and 1.x's JSON. A place's cell and a circle's cells are exact, a circle of a negative radius stamps nothing, and an infinite cell size is the largest f32 ([ADR 005](docs/adr/005-port-api-divergences.md) rows 27, 30 and 37). The corpus grows to 17,298 rows, two more fuzzers hold both to plain definitions, and 22 of 1.1.0's benchmarks have their twins
- **M3 part 1, D\* Lite** — `dstar` holds `RaastaDStarLite`: a cheapest path to one goal that is mended when cells open, close or change their cost, and when the agent moves. `raasta_dstar_lite_compute_path` settles every cell; `raasta_dstar_lite_compute_path_lazy` stops once the start is settled, and its next step and its path are cheapest ones too, where 1.1.0 gives some wrong ones. Where costs lie so far apart that a step vanishes in a sum, the grid's A\* answers ([ADR 005](docs/adr/005-port-api-divergences.md) rows 31, 32, 42 and 117). The corpus grows to 17,752 rows, an eighth fuzzer changes 3,000 grids under a moving agent, and 24 of 1.1.0's benchmarks have their twins
- **M3 part 2, searches spread over frames** — `incremental` holds `RaastaIncrementalGridPath`, an A\* search that takes a budget of cells at each call. A path is checked against the map when it is found, and the search starts again if a cell of it has closed since, where 1.1.0 gives a path through closed cells ([ADR 005](docs/adr/005-port-api-divergences.md) row 41). `batch` holds `RaastaPathBatcher`: requests are taken by priority and then in the order they came, a few are active at a time, and `raasta_path_batcher_process` shares a frame's budget between them. ADR 005 gains rows 118 and 119. The corpus grows to 18,820 rows, and a ninth fuzzer holds both to a plain solver. The nine bench twins that waited for a quiet host are in the record: 1.3 to 2.9 times 1.1.0's times
- **M3 part 3, HPA\*, which completes the dynamic grids** — `hpa` holds `RaastaGridClusters`, which cuts a grid into square clusters and finds where one leads into the next, and `RaastaAbstractGraph`, a small graph over those ways, with the paths inside each cluster kept. `raasta_abstract_graph_find_path` looks for a path over the graph and fills it in cell by cell, and searches the grid's cells only inside single clusters. A border is crossed where that costs least, each direction over weighted ground has its own path, and the grid's A\* is asked before the answer is "no path" ([ADR 005](docs/adr/005-port-api-divergences.md) rows 33, 34, 35 and 40). ADR 005 gains rows 120 and 121. The corpus grows to 19,806 rows, a tenth fuzzer changes maps under graphs that are not made again, and 26 of 1.1.0's benchmarks have their twins
- **M4 part 1, triangulation** — `triangulate` holds `raasta_triangulate` and `raasta_triangulate_points`, which cut a simple outline into triangles, and `raasta_merge_convex`, which joins triangles into larger convex polygons. `plane` holds the exact sign that they and all mesh modules decide by. An outline that touches or crosses itself is refused when it runs out of ears, or when its last three corners do not turn left, where 1.1.0 gives a part of the mesh or triangles that are clockwise; and a joined polygon is always convex ([ADR 005](docs/adr/005-port-api-divergences.md) rows 43, 45, 52, 57 and 122 to 124). The corpus grows to 23,152 rows, an eleventh fuzzer cuts and joins with memory that runs out, and 27 of 1.1.0's benchmarks have their twins
- **M4 part 2, the navigation mesh** — `mesh` holds `RaastaNavMesh` with its polygons, how one is baked from an outline, which polygon holds a point, the point nearest to one, where a ray ends, random points, costs, and its bytes and documents; and what an agent adds to it, `RaastaAreaCostMultiplier` and `RaastaNavQueryFilter`. Its searches, erosion and carving follow. Points are exact at every scale, and one that is returned is on the mesh wherever an f32 point is. A polygon with a corner that is not finite holds nothing and spoils nothing, `random_point` holds its numbers to 0 to 1, and a mesh with a closed polygon can be read from its JSON again ([ADR 005](docs/adr/005-port-api-divergences.md) rows 17, 43 to 45, 50, 54, 57 and 125 to 130). The corpus grows to 27,199 rows, a twelfth fuzzer asks, bakes, damages and reads meshes with memory that runs out, and 32 of 1.1.0's benchmarks have their twins
- **M4 part 3, paths over the mesh** — `mesh_search` holds `raasta_nav_mesh_find_path` and its `_partial`, `_with_costs`, `_filtered`, `_with_links` and `_on_layers` variants, and `offmesh` the links that lead from one polygon to another without a border between them, with 1.x's JSON. Each finds a cheapest path by one search, and of equally cheap ones always the same. A point on a border is in every polygon there, and the path begins or ends in the one for which it is cheapest; the walk to an off-mesh link and from it is charged; a partial path ends at the polygon nearest to the goal, by the cheapest way there. No path leads through a polygon without corners, and a link that is closed by an infinite cost can be read from its JSON again ([ADR 005](docs/adr/005-port-api-divergences.md) rows 17, 22, 44, 48, 51, 53 and 131 to 134). The corpus grows to 32,522 rows, a thirteenth fuzzer holds every kind of path to the least costs that it works out by itself, and 38 of 1.1.0's benchmarks have their twins
- **M4 part 4, obstacles and an agent's radius** — `mesh_carve` holds `RaastaObstacleCarver`, which knows the polygons that discs and rectangles block, with 1.x's JSON, and `raasta_nav_mesh_find_path_carved`. An obstacle blocks every polygon that it overlaps, and none that it only touches. `mesh_erode` holds `raasta_erode_navmesh`, the mesh for an agent with a radius: it takes what lies within the radius of any wall, also of a wall in another room, and round corners; it leaves doors open, however the rooms on either side are cut; and what is left of a polygon can be several, each convex, with its cost and its layer. With both `mesh.rs` is ported whole, but for one test that needs string pulling ([ADR 005](docs/adr/005-port-api-divergences.md) rows 18, 19, 45, 58, 59, 63, 64 and 135 to 139). The corpus grows to 37,227 rows, two more fuzzers judge both by whole-number geometry of their own, and 40 of 1.1.0's benchmarks have their twins
- **M4 part 5, strings and corridors** — `smooth` holds `raasta_funnel_smooth`, which leaves out waypoints where a path hardly turns, `raasta_extract_portals`, and the shortest string through portals for a point; `smooth_round` the one for an agent with a radius, `raasta_funnel_portals`, which bends round corners in arcs, runs through the middle where there is less room, and tells the distance that it keeps; and `corridor` holds `RaastaPathCorridor`, with 1.x's JSON: where an agent is on its path, how the rest of it is planned anew, and `raasta_path_corridor_smooth_path`, which keeps the radius from every wall of the mesh. A corridor stays a chain of neighbours: a way that is planned anew in part visits no polygon twice, does not end on another floor, and drops what no longer leads to it; and without a way to a new goal nothing changes ([ADR 005](docs/adr/005-port-api-divergences.md) rows 19, 45, 55, 56, 60 to 62, 65 to 67 and 140 to 143). With it the navigation meshes of `mesh.rs`, `smooth.rs` and `corridor.rs` are ported whole. The corpus grows to 46,273 rows, two more fuzzers judge strings and corridors by geometry of their own, and 41 of 1.1.0's benchmarks have their twins
- **M5 part 1, meshes in space** — `mesh3d` holds `RaastaNavMesh3D`, convex polygons at any height and slope, with 1.x's `RNV3` bytes and JSON: which polygon a point is on, told apart by height where floors lie over each other; the height of the ground, and a point put on it; random points spread evenly over its area; and the cheapest path over it. A point's foot is taken at right angles to a polygon's plane, and a point straight above or below a polygon is on it too, so what `raasta_nav_mesh_3d_snap_to_surface` puts on the ground can always be walked from ([ADR 005](docs/adr/005-port-api-divergences.md) rows 68, 71, 74 and 144). Random points beside a side at zero were a hair off the mesh now and then, in the flat mesh too: both are put right (row 54). The corpus grows to 49,798 rows, and an eighteenth fuzzer judges ramps, walls and floors in whole numbers
- **M5 part 2, meshes in tiles** — `tiled` holds `RaastaTiledNavMesh`, a world whose tiles are loaded, unloaded and baked again one at a time, with 1.x's JSON; what is joined over the borders of tiles, for one of them or for all; and paths over the whole world. Each tile keeps coordinates of its own and is counted by whole numbers, so a world is as exact far from 0 as it is there. A path touches only the tiles that it comes to, however many are loaded. A change that fails, for want of memory or for an outline that cannot be baked, leaves the world as it was. A polygon that no path can go over is joined to nothing ([ADR 005](docs/adr/005-port-api-divergences.md) rows 69, 70, 73, 145 and 146). The corpus grows to 50,712 rows, a nineteenth fuzzer keeps a table of what is joined beside worlds that change, and 43 of 1.1.0's benchmarks have their twins
- **M5 part 3, meshes in layers, which completes the mesh families** — `multilayer` holds `RaastaMultiLayerNavMesh`, floors and bridges that lie over each other, with 1.x's JSON; the connections between them, such as stairs and lifts, each with a cost of its own; and the cheapest path over all of it. A path touches only the layers that it comes to. A connection leads neither into closed ground nor over a polygon that is nowhere, and a change that fails leaves everything as it was ([ADR 005](docs/adr/005-port-api-divergences.md) rows 72 and 147 to 149). The corpus grows to 51,604 rows, and a twentieth fuzzer holds every path to the cheapest over layers that come and go
- **M6, the bakers and voxel volumes** — `collider_nav` makes a mesh of the ground inside a boundary that no disc, box or polygon covers; `heightfield` one of the triangles of a scene in space, by columns of voxels, with slopes, an agent's height and radius, and the highest step he climbs; `region_mesh` turns the cells of both into polygons; and `voxel` holds `RaastaNavVolume`, with cheapest paths for what flies or swims; all with 1.x's JSON. A wall blocks however thin it is, for a cell counts only when its whole square is clear. Steps are compared by their exact heights and a radius by its distance, not by whole voxels and cells: `RaastaHeightSpan` has one more field, `top`, which 1.x passes over in a document. `raasta_heightfield_mark_walkable_from_triangles_climb` is new beside the one without a climb. A grid of more than 2³¹ − 1 cells bakes to nothing, and one vertex that is not finite no longer spoils a bake ([ADR 005](docs/adr/005-port-api-divergences.md) rows 20, 21, 87 to 104 and 150 to 152). The corpus grows to 56,157 rows, three more fuzzers judge both bakers and the volumes by whole numbers and by trying every step, and 46 of 1.1.0's benchmarks have their twins
- **M7, motion** — `steer` and `steer3d` seek, flee, arrive, pursue, evade, wander, keep with a flock and pass obstacles; `blend` makes one of several outputs, by weight or by priority; `follow` and `agent` take an agent along a path; `formation` holds the places round a leader; `rvo` keeps the agents of a group clear of each other by ORCA; and `crowd` slows them down where they stand too close together; all with 1.x's JSON. **`raasta_separation` pushes the harder the nearer a neighbour is**, as 1.1.0 documented and did not do: each with `max_force·(1 − distance/radius)`, added up, to `max_force` at most (E9, [ADR 005](docs/adr/005-port-api-divergences.md) row 153). Positions of `RaastaAgent` and `RaastaRvoAgent` are f64, since small steps are lost in an f32 far from the origin; their documents have more digits, which 1.x reads. An agent that is squeezed holds still instead of darting aside, obstacles are met by the ray that was documented, and one agent at NaN no longer pushes others away. A horizon, a distance, a cell size or a density that is none is refused. The differences from 1.1.0 are rows 75 to 86 and 153 to 159
- **M8, around the core** — `parallel` works on many requests at once: `raasta_find_paths_parallel` and its `_results`, `_mesh`, `_jps`, `_theta` and `_custom` forms, and `raasta_flow_fields_parallel`. The caller says how many threads work, his own among them, and each answer is bit for bit what its search gives by itself. **It is in a bundle of its own, `dist/raasta-parallel.cyr`, which holds the whole library and is included in place of `dist/raasta.cyr`**, so only who wants threads carries them ([ADR 003](docs/adr/003-feature-gated-parallel.md)). `debug_draw` turns meshes, paths, flow fields and grids into coloured lines and points, and `soorat` holds the overlays that a renderer takes as they are; both with 1.x's JSON. What is drawn on a grid is reckoned from the cells and rounded once ([ADR 005](docs/adr/005-port-api-divergences.md) rows 160 to 165). The corpus grows to 67,061 rows, and two more fuzzers hold batches to the searches made one by one, and drawings to what can be measured on them. All of 1.1.0's modules but the bridge are ported
- **M9, the release** — 1.1.0's ten integration tests and the code of its documentation, on the bundle as a consumer takes it; its four examples in [docs/examples/](docs/examples/), each with the output that the reference model gives, compared on three targets; the [migration guide](docs/guides/migration-2.0.md) and [Using raasta](docs/guides/usage.md). `scripts/doc_code.py` builds and runs every piece of code in the README and the guides, and builds each manifest there as a project of its own. The gate asks for the whole surface, all tests and all examples now. The release publishes the source, both bundles and their checksums
- **docs** — ADRs 004–009: the port and its decisions, the divergence register, the two gates, f32 data with f64 evaluation, specified orders, and formats compatible with 1.x. `docs/benchmarks-rust-v-cyrius.md` holds 1.1.0's recorded 55 benchmarks as the Rust column; five are marked as unusable baselines

### Changed
- **CI** runs `scripts/gates.sh` in place of a build and `cyrius test`
- **The Rust 1.1.0 crate moved to `rust-old/`**, unchanged, with its README and its two guides. It is the port's functional spec, read as text and never built
- **docs** — `CLAUDE.md`, `CONTRIBUTING.md`, the README, the roadmap and the architecture overview describe the port. ADRs 002 and 003 carry an amendment for 2.0.0

## [1.1.0] — 2026-12-14

Toolchain/dependency update plus a full P(-1) audit of all 34 modules: 74
verified defects fixed, each with a regression test that fails on 1.0.0.

### Breaking
- **heightfield** — `HeightfieldConfig` has a new public field, `max_climb`, so a struct literal that lists every field no longer compiles. Migration: add `max_climb: 0.9` (the default) or finish the literal with `..HeightfieldConfig::default()`. Configs serialized by 1.0.0 in self-describing formats such as JSON still load, with the default
- **heightfield** — only upward-facing triangles are walkable: the normal `(v1 − v0) × (v2 − v0)` must have a positive Y component, i.e. floors wind counter-clockwise when viewed from above in a right-handed, Y-up frame (glTF/OpenGL front faces, the Recast convention). Geometry wound the other way now bakes no walkable floor. Migration: swap the second and third vertex of each triangle (or reverse index order) if your floors wind clockwise; with the `logging` feature, `mark_walkable_from_triangles` warns when every walkable-slope triangle faces down

### Added
- **heightfield** — `HeightfieldConfig::max_climb` (default 0.9, Recast's default for a 2 m tall, 0.6 m radius agent): the highest step between neighboring cells an agent can climb. `Heightfield::erode_walkable_climb(agent_radius, max_climb)` erodes away from unclimbable steps and drops as well as unwalkable cells; `erode_walkable` is the same with no climb limit

### Changed
- **toolchain** — MSRV 1.89 → 1.100; `rust-toolchain.toml` tracks `stable` (1.100.1); CI MSRV job updated. Edition 2024 is still the latest stable edition
- **deps** — hisab 0.24 → 1.4, serde 1.0.230, rayon 1.12, tracing 0.1.45, tracing-subscriber 0.3.24; dev: criterion 0.5 → 0.8 (benches use `std::hint::black_box`), serde_json 1.0.157; lockfile refreshed. hisab's `num` feature is now enabled alongside `transforms`: hisab 1.4.0's `transforms` module imports `crate::num` without declaring the feature dependency, so `transforms` alone does not compile
- **cargo** — removed `homepage` (redundant with `repository`; cargo 1.100 warns); added `[package.metadata.docs.rs] all-features = true`; `tarpaulin-report.json` (~950 KB) excluded from the published crate; `make check` now also runs `deny` and `doc`
- **mesh** — `NavMesh::to_bytes` writes binary format **v2**, which adds each polygon's `layer`; `from_bytes` reads v1 and v2. raasta 1.0.0 cannot read v2 data
- **mesh** — `erode_navmesh` renumbers polygon ids contiguously when polygons are removed (input ids held elsewhere, e.g. by off-mesh links or carvers, are then invalid for the result); unchanged when nothing is removed
- **smooth** — `Portal::left`/`right` now consistently mean the traveller's left/right, as documented; results for baked (CCW) navmeshes are unchanged. `extract_portals` on a one-polygon path returns `[start, goal]` portals instead of none
- **formation** — `FormationShape::Circle` slot placement changed (see *Fixed*); slots 1, 2 and 4 are unchanged
- **blend** — `blend_priority` uses a strict `> threshold`, matching its documentation
- **grid** — cost setters ignore NaN and clamp values below `f32::EPSILON`; `+inf` makes a cell impassable. Theta\*/Lazy Theta\* take a line-of-sight shortcut on non-uniform-cost grids only when it is no more expensive than the regular step
- **voxel** — `NavVolume::set_cost` clamps negative costs to 0 and ignores NaN; `NavVolume::new` returns an empty volume if the dimensions overflow
- **heightfield / collider_nav** — baked navmeshes contain more, smaller polygons along curved or diagonal boundaries (e.g. 11 / 22 / 38 polygons for the `collider_nav_20x20` scene at 1.0 / 0.5 / 0.25 cell size, instead of one hull covering the obstacles), and polygon edges lie on cell boundaries rather than cell centres
- **heightfield** — rasterization is conservative: every cell a triangle overlaps gets a span, not only cells whose centre it covers, so a walkable area can reach up to one cell past an outer edge that is not cell-aligned (eroded by `agent_radius`, as in Recast). The 2D bake keeps one surface per cell — the top of the lowest walkable span — and connects neighbors only within `max_climb`, so regions and polygons split at unclimbable steps
- **heightfield** — `Heightfield::new` returns a 1×1 heightfield for a non-positive/non-finite cell size or overflowing dimensions (previously clamped to `f32::EPSILON`, requesting enormous grids); the bakers return an empty mesh for such configs
- **hpa** — `node_position`/`node_cluster` return documented sentinels for unknown ids instead of panicking
- **hpa** — when start and goal share a cluster and are connected inside it, `AbstractGraph::find_path` returns the shortest path within the cluster (previously a full-grid A\*, which could occasionally find a slightly shorter route through a neighbouring cluster); when they are only connected outside it, the abstract search handles it. Every grid search HPA\* runs is confined to one cluster, so each costs the same however large the map is (the abstract search still scales with the number of entrances)

### Fixed

#### Local avoidance (rvo, crowd)
- **rvo** — ORCA leg half-planes had inverted normals (both left and right legs), so the "permitted" side was the inside of the velocity obstacle and head-on agents passed straight through each other (minimum separation 0.0000017 with a combined radius of 1.0). Normals now match RVO2 (`direction.perp()`)
- **rvo** — `solve_velocity` could panic via `f32::clamp(min > max)` (reachable from `RvoSimulation::step` with fast or overlapping agents, and on NaN `max_speed`); it also mis-handled parallel constraints, clamped radially after projecting (violating the constraint just projected onto), optimized toward the current result instead of the preferred velocity, and returned unclamped speeds when infeasible. Replaced with a faithful port of RVO2's `linearProgram1/2/3`, including the minimize-max-violation fallback, with a reusable scratch buffer so `step()` stays allocation-free
- **rvo** — overlapping agents now resolve over the simulation time step (as in RVO2) instead of `time_horizon / 2`; agents spawned on the same spot now separate (pair-order tie-break) instead of staying stacked forever
- **rvo** — spatial hash dropped no cells, so the map grew by one entry per cell ever visited; cells empty for a frame are now pruned
- **crowd** — density damping was written back into `preferred_velocity`, compounding every step (5 m/s → 0.32 m/s after 3 steps) and never recovering; damping now applies to a single step and the caller's preferred velocities are restored

#### NavMesh (mesh, smooth, corridor, offmesh)
- **mesh** — every A* variant indexed `g_score[start_id.0]` before validating the id, panicking when polygon ids are not their indices; endpoints are now resolved first and unresolvable neighbors are skipped instead of aborting the search
- **mesh** — `erode_navmesh` kept original ids while compacting the polygon list (triggering the panic above), offset shared portal edges (opening gaps so portals could not be extracted), and kept over-eroded polygons that had flipped inside out. Rewritten as Sutherland–Hodgman clipping against the offset half-planes of *boundary* edges only; vanished polygons are dropped and survivors renumbered contiguously with remapped neighbors
- **mesh** — `#[instrument]` on `from_bytes` (with `logging`) Debug-formatted the entire input byte slice; it now records only the length. (Unbounded allocation from hostile input: see *Security*)
- **mesh** — binary format dropped `NavPoly::layer` (round-trip lost layer filtering); see *Changed*
- **mesh** — A* heuristics overestimated when polygon costs, agent multipliers or off-mesh link costs were below 1, returning suboptimal paths; the heuristic is now scaled by a cached minimum cost (and link cost per unit distance), keeping searches optimal
- **mesh** — `NavPoly::contains_point` returned `true` for NaN points, excluded boundary points of clockwise polygons, and let degenerate (collinear) polygons contain points far along their line
- **mesh** — `random_point` reused `u` both to pick a fan triangle and as a barycentric coordinate (parts of polygons were never sampled), and could select a zero-area polygon
- **smooth** — `funnel_portals` used the mirror image of the documented `Portal` left/right convention, compensated only for CCW meshes: clockwise meshes and hand-built portals turned the wrong corner. The funnel now follows the documented convention and `extract_portals` orients portals by polygon winding; shared edges are matched by collinear overlap, so T-junctions and eroded meshes produce portals
- **smooth** — `extract_portals` returned no portals for a single-polygon path, so `funnel_portals` produced an empty path; it now returns degenerate start/goal portals (a straight segment)
- **corridor** — a deserialized `PathCorridor` with an out-of-range `current_idx` panicked in `smooth_path`/`trim_passed`/`move_position`; the index is clamped on load. When portals cannot be extracted, `smooth_path` now follows polygon centroids instead of a straight line that could cut through walls
- **offmesh** — link-aware A* no longer allocates a `Vec` per expanded node

#### 3D navigation (mesh3d, multilayer, voxel)
- **mesh3d** — `find_path` panicked on polygon ids that are not indices
- **mesh3d** — `NavPoly3D::normal` used only the first three vertices (zero normal when they are collinear, making the polygon contain points anywhere on its plane and invisible to `sample_height`); now uses Newell's method
- **mesh3d** — points on polygon edges were rejected for upward-facing winding (paths could not start on a seam); `find_poly_at` and `snap_to_surface` now pick the overlapping surface nearest the query height instead of the first polygon (bridges over floors)
- **mesh3d** — `random_point` sampling bias and zero-area selection (same as `NavMesh`); A* heuristic scaled for costs below 1
- **multilayer** — same-layer queries ignored layer connections (two areas on one layer joined only via another layer were unreachable); now falls back to the cross-layer search. Cross-layer heuristic is bounded by connection cost per unit distance (it overestimated with cheap connections); in-layer edges charge the entered polygon's cost, consistent with `NavMesh::find_path`; layer iteration order is deterministic
- **voxel** — diagonal moves cut corners between solid voxels; every partial axis step must now be navigable. Dimension overflow in `NavVolume::new` no longer panics; deserialization validates buffer lengths and cell size; the heuristic stays admissible for costs below 1; `set_cost` clamps negatives and ignores NaN

#### Baking (triangulate, heightfield, collider_nav)
- **heightfield / collider_nav** — both bakers emitted one convex hull of each region's boundary-cell centres, so holes (a pillar in a room, a circle collider) and concave outlines (L-shaped floors or boundaries) were covered by walkable polygons, while a half-cell strip along every outer edge was left uncovered. Regions are now decomposed into convex axis-aligned rectangles of whole cells (row runs merged across rows with identical spans) that tile the walkable cells exactly, with neighbors linked by shared edge segments (T-junctions included). Shared by both bakers in a new internal `region_mesh` module, replacing their duplicated hull/contour/neighbor code
- **heightfield** — walls were invisible to the baker: a vertical triangle has no XZ area, so barycentric interpolation failed and it wrote nothing, and every other triangle wrote one voxel at the height of the cell centre, leaving steep faces as slivers. Triangles are now clipped to each cell they overlap (Sutherland–Hodgman in f64 grid space, with boundary snapping against float noise) and fill the column over their full height range there. A span is walkable only when a walkable-slope triangle forms its top, so floor cells that a wall passes through block movement
- **heightfield** — no climb limit: walkable cells were flood-filled into one region regardless of height, so the top of a 1.5 m box, a cliff top and the floor below were all connected and paths ran over them. Neighbors now connect only within `max_climb`. Cells of one region can still meet at a cliff when a ramp joins them elsewhere; `region_mesh` never puts such a seam inside a polygon, splits polygon edges so each is wholly climbable or wholly not, and links polygons only across climbable edges
- **heightfield** — erosion used a 2D walkable mask, so a box with a walkable top counted as open floor and the floor beside it was not eroded (agents brushed through obstacles). `bake_navmesh_from_geometry` now erodes away from unclimbable steps and drops; with no climb limit the result is unchanged
- **heightfield** — walkability used `|normal.y|`, so ceilings and the undersides of overhangs counted as walkable as floors (an overhang above a pit baked as a walkable island); downward-facing triangles still block but are no longer walkable (see *Breaking* for the winding convention)
- **heightfield** — removing undersized regions rescanned the whole grid for each one, and each removed region was flood-filled again from every one of its cells
- **triangulate** — closed-ring input (last vertex == first) and consecutive duplicate vertices blocked every ear, silently returning a partial triangulation (half the area for a closed square); duplicates are now skipped. Three-vertex input is returned CCW like larger polygons
- **heightfield** — `mark_walkable_from_triangles` flagged the span touched most recently instead of the span the triangle lies in, so walkability depended on triangle order. A zero/NaN cell size no longer requests an enormous grid (the old unit test allocated ~1.7 GB); bakers return an empty mesh. Deserialization validates the span grid. Triangles entirely before the grid no longer scan the full row range
- **collider_nav** — `cell_size` of 0 overflowed `width * height` (panic in debug, out-of-bounds in release); invalid cell sizes now return an empty mesh

#### Steering & agents
- **formation** — `Circle` slot angles were `(i-1)/i · 2π`, bunching later slots just below 360° (slots 9 and 10 were 0.35 apart on a radius-5 circle); slots now follow a van der Corput sequence (0°, 180°, 90°, 270°, 45°, …), evenly spread for any follower count. Slots 1, 2 and 4 keep their previous positions
- **agent** — `Agent::update` could livelock on an intermediate waypoint when a tick's step exceeded twice the arrival threshold (oscillating around it forever); steps are now capped at the remaining distance to the current waypoint
- **steer** — `pursuit`/`evade` returned NaN when `max_speed` was zero or NaN
- **blend** — `blend_priority` with `threshold = 0.0` never fell through a zero-output group (`>=` vs the documented "exceeds")

#### Hierarchical & tiled (hpa, tiled)
- **hpa** — cached intra-cluster paths were returned without checking the current grid, so a wall added after `AbstractGraph::build` was walked straight through; every cached segment and inter-cluster step is now validated and recomputed on the live grid when stale (falling back to plain A* if the abstract route is obsolete)
- **hpa** — intra-cluster edges and the start/goal connections ran full-grid A\* (each allocating grid-sized buffers) despite the documented "within the cluster bounds": building cost one map-sized search per pair of entrances in a cluster, an unreachable goal searched the whole map once per entrance, and two entrances separated inside a cluster were joined by a cached path running through three other clusters. Searches are now confined to the cluster with reusable cluster-sized buffers — one Dijkstra per entrance node at build time, one forward and one reverse search per query — and each cluster's nodes are indexed instead of scanned
- **hpa** — abstract edge costs were octile lengths, ignoring terrain cost (a route through cost-100 cells was preferred); edges now use the same weighted metric as grid A*
- **hpa** — `GridClusters::build` with `cluster_size = 0` or a zero-sized grid panicked (division by zero / `u32` underflow); it now yields an empty clustering. `node_position`/`node_cluster` return documented sentinels instead of panicking on unknown ids; `cluster_bounds` no longer overflows on huge ids
- **tiled** — cross-tile polygons were linked by shared vertices only: borders overlapping without matching vertices were never connected, and polygons touching at a single corner point were. Connections now require border edges that overlap with positive length
- **tiled** — every cross-tile query rebuilt the global graph — a hash-map entry, centroid and adjacency list for every polygon of every loaded tile — before searching, so a one-border hop in a large world cost as much as crossing it. The search now visits `(tile, polygon)` nodes lazily, with each border polygon's cross-tile links and the heuristic scale kept in an index that is rebuilt when tiles or connections change (and on deserialization). Results are identical to the old search
- **tiled** — same-tile queries never left the tile, so two locally disconnected polygons joined through a neighbour tile were unreachable; cross-tile A* ignored `NavPoly::cost` (now charged, with an admissible heuristic); replacing a tile with `load_tile` kept stale connections; neighbour coordinates overflowed at `i32::MAX`; node numbering and serialization followed `HashMap` order (non-deterministic tie-breaking) and are now sorted
- **influence** — `sample` read cell (0,0) for negative or NaN positions (saturating `as usize` cast); deserialization did not validate `values.len()` (later panicking in `get`); `new` used an unchecked `width * height`. `decay` ignores NaN factors; `max_value`/`min_value` return 0.0 on an empty map
- **debug_draw** — `draw_flow_field` panicked when the field was shorter than the grid
- **integration/soorat** — `PathVisualization::from_path_result` produced one cost for an empty path; flow-field magnitude no longer overflows `i32`

#### Grid pathfinding (grid, dstar, batch, incremental, query)
- **grid** — Jump Point Search used the classic *corner-cutting* pruning rules on a grid that forbids corner cutting: it returned illegal diagonal moves between two blocked cells and missed paths A* finds. Rewritten as the no-corner-cutting JPS variant; it now also falls back to A* on non-uniform costs (as documented), tracked in O(1)
- **grid** — Lazy Theta\* returned the goal before its deferred line-of-sight check (paths through walls), ignored movement costs on optimistic edges, and charged the wrong cell when repairing a parent
- **grid** — bidirectional A\* stopped at roughly the first meeting point (`f_fwd + f_bwd >= μ`), returning suboptimal paths, and its backward search charged the cost of the wrong cell; it now uses the standard stopping rule
- **grid** — fringe search never tracked thresholds for newly generated nodes, degenerating into a cost-unaware breadth-first search after the first pass (and hanging on negative costs); reimplemented properly
- **grid** — every grid heuristic assumed costs ≥ 1, so cheap cells (roads) produced suboptimal paths in A\*, weighted A\*, Theta\*, bidirectional, fringe, incremental, query objects and D\* Lite. `NavGrid` now caches the minimum cost (O(1) per write) and scales all heuristics by it. Cost setters ignore NaN and clamp values below `f32::EPSILON`; `+inf` makes a cell impassable
- **grid** — flow fields charged the cost of the cell being left and chose directions without the step cost, pointing agents into expensive cells; an unwalkable goal now yields an all-zero field
- **grid** — `has_line_of_sight` was direction-dependent and let lines squeeze diagonally between two blocked cells (Theta\* inherited both); it is now a symmetric trace of every touched cell with the no-corner-cutting rule. On grids with non-uniform costs, Theta\*/Lazy Theta\* take a line-of-sight shortcut only when it is no more expensive than the regular step
- **grid** — `block_circle`/`block_rect`/`set_cost_rect` and friends looped over unclamped ranges (`block_circle(_, 1e6)` on a 10×10 grid ran ~4·10¹² iterations); ranges are clamped to the grid and NaN/negative radii are ignored
- **grid** — deserialization did not validate buffer lengths (later panicking in `is_walkable`); `try_new` accepted NaN/infinite cell sizes. JSON format unchanged
- **dstar** — the iteration cap counted stale queue pops, cutting ordinary replans short and leaving `path()` as `None` after a wall was added; it now bounds only real expansions. `g == rhs` is checked before subtraction (∞ − ∞); `path()`/`next_step()` return `None` for an unwalkable goal
- **batch** — a request whose start or goal became unwalkable before promotion silently vanished; it now produces a not-found `BatchedResult`. Request ids wrap instead of panicking on overflow
- **incremental / query** — stepping or querying with a grid of different dimensions panicked (out-of-bounds index); `IncrementalGridPath` now finishes as `NotFound` and `GridPathQuery` reallocates. `IncrementalGridPath::step(grid, 0)` no longer expands a node

### Security
- **deps** — lockfile update resolves RUSTSEC-2026-0204 (crossbeam-epoch, via rayon), RUSTSEC-2026-0649 / -0650 / -0659 (serde_json, dev-dependency) and a yanked pin-project-lite; `cargo audit` is clean
- **mesh / mesh3d** — `from_bytes` allocated whatever capacity the input claimed (a 20-byte input requested 32 GiB and aborted the process); element counts are now validated against the remaining input before allocating
- **grid / voxel / heightfield / influence / corridor / mesh** — serde deserialization validates buffer lengths, cell sizes and indices (same formats), so malformed data is rejected instead of panicking on first use

### Performance

Baseline: 1.0.0 on Rust 1.89 / hisab 0.24; after: 1.1.0 on Rust 1.100.1
(`bench-history.csv`, runs `2026-12-15T04:47:23Z` → `2026-12-15T05:48:05Z`).

- fringe_50x50: 98.43 µs → 5.93 µs (−94%) — fringe search now actually uses its threshold instead of degenerating to breadth-first search
- navmesh_random_point: 29.4 ns → 15.4 ns (−48%) — area-weighted selection and fan sampling no longer allocate per call
- flow_field_20x20: 27.01 µs → 17.96 µs (−34%); flow_field_50x50: 202.85 µs → 142.09 µs (−30%) — single pass records each cell's best next step
- theta_50x50_obstacles: 133.93 µs → 97.39 µs (−27%)
- navmesh_path_100_polys: 2.49 µs → 2.22 µs (−11%); navmesh_path_1000_polys: 22.94 µs → 20.39 µs (−11%); navmesh_path_carved/filtered/costs_100: −5% to −8%
- connected_components_50x50: 67.82 µs → 62.10 µs (−8%)
- collider_nav_20x20: 34.66 µs → 26.18 µs (−24%, run `2026-12-15T06:10:05Z`) — exact cell-rectangle decomposition with bucketed edge adjacency replaces per-region hull sorting and O(P²) vertex-distance neighbor matching; still 25.56 µs after the climb-seam handling was added (run `2026-12-15T08:00:09Z`)
- navmesh_to_bytes_100: 1.19 µs → 1.17 µs (−2%) despite writing the extra `layer` field (buffer is pre-sized exactly)
- hpa_200x200_batch20: 24.96 ms → 1.54 ms (−94%, run `2026-12-15T08:18:05Z`) — start/goal connections are one forward and one reverse search inside their clusters instead of a full-grid A\* per entrance node
- hpa_build_200x200 (new): 410.79 ms on the 1.0.0 algorithm (criterion run before the change) → 4.79 ms (−99%) — one cluster-bounded Dijkstra per entrance node replaces a full-grid A\* per pair of entrances
- tiled_path_32x32_tiles_short (new): 5.26 ms on the 1.0.0 search (criterion run before the change) → 3.53 µs (run `2026-12-15T08:30:51Z`) — a one-border hop no longer builds a graph of all 16 384 polygons first
- tiled_path_8x8_tiles_long (new): 302.19 µs → 323.77 µs (+7%, within the run-to-run noise of this release's runs) — a route across the world explores nearly every polygon either way

Slower, as the price of correctness:

- jps_50x50_obstacles: 951.9 ns → 8.47 µs — the 1.0.0 number timed a *failed* search: corner-cutting JPS returned no path on this serpentine maze. 1.1.0 returns a legal path with the same cost as A\*
- jps_50x50 / jps_100x100 (open grids): +34% / +36% — no-corner-cutting JPS checks both corner cells on every diagonal step
- lazy_theta_50x50: +30% — line of sight now traces every touched cell symmetrically instead of a thin one-way Bresenham line
- erode_navmesh_20: +29% — exact half-plane clipping with portal-edge detection (offline operation)
- rvo_step_100_agents: −3% to +6% across runs (within noise) — full RVO2 linear program (including the infeasible-case LP3) replaces the incorrect solver; rvo_step_20_agents is −3%
- triangulate_20gon: +6% — duplicate-vertex pass
- heightfield_bake_20x20: 101.79 µs → 115.00 µs (+13%, run `2026-12-15T08:00:09Z`) — triangles are clipped to every cell they overlap so walls rasterize; cells a triangle fully covers take their height range from its plane instead of being clipped (clipping every cell measured 268.72 µs in run `2026-12-15T07:48:41Z`). New benchmark heightfield_bake_obstacles (boxes, a wall and stairs, with climb-aware erosion): 258.66 µs (413.83 µs without the plane shortcut)

## [1.0.0] — 2026-03-29

### Added

#### Pathfinding Algorithms
- **lazy theta\*** — `NavGrid::find_path_lazy_theta()` deferred LOS checks for fewer line-of-sight tests than standard Theta*
- **D\* Lite** — `DStarLite` incremental replanning: `update_cell()` + `compute_path()` for efficient dynamic environment changes
- **bidirectional A\*** — `NavGrid::find_path_bidirectional()` dual-frontier search expanding fewer nodes
- **fringe search** — `NavGrid::find_path_fringe()` IDA*-like cache-friendly pathfinding
- **weighted A\*** — `NavGrid::find_path_weighted()` bounded-suboptimal search with inflated heuristic
- **partial path** — `NavGrid::find_path_partial()` and `NavMesh::find_path_partial()` return path to closest reachable point when goal is unreachable; `PathStatus::Partial` variant
- **connected components** — `NavGrid::connected_components()` flood-fill component IDs for instant unreachable-query rejection
- **incremental pathfinding** — `IncrementalGridPath` time-sliced A* with per-frame iteration budget; `step()` returns `IncrementalStatus` for cooperative scheduling
- **request batching** — `PathBatcher` queues path requests with `RequestPriority`; processes within per-frame budget; `max_active` concurrent query limit
- **query objects** — `GridPathQuery` reusable A* query with pre-allocated scratch buffers for zero per-path allocation

#### NavMesh Features
- **area costs** — `NavPoly.cost` field for per-polygon traversal cost; `AreaCostMultiplier` for per-agent cost overrides; `NavMesh::find_path_with_costs()`
- **off-mesh links** — `OffMeshLinkRegistry` for jump/ladder/teleport/door links; `NavMesh::find_path_with_links()` integrates links as A* edges; enable/disable for dynamic doors
- **funnel (SSFA)** — `funnel_portals()` proper Simple Stupid Funnel Algorithm on portal edges with agent radius shrinking; `Portal` type
- **path corridor** — `PathCorridor` sliding window over navmesh polygon paths; `move_position()`, `trim_passed()`, `replan()`, `replan_local()`
- **tiled navmesh** — `TiledNavMesh` with tile streaming (`load_tile`/`unload_tile`), cross-tile A* pathfinding, `rebuild_connections()`
- **dynamic rebuild** — `TiledNavMesh::rebake_tile()` localized re-baking; `rebuild_tile_connections()` for single-tile connection updates
- **obstacle carving** — `ObstacleCarver` marks polygons blocked by circle/rect obstacles at runtime; `NavMesh::find_path_carved()`
- **query filters** — `NavQueryFilter` with include/exclude lists; `NavMesh::find_path_filtered()` for per-agent polygon restrictions
- **nav layers** — `NavPoly.layer` field + `NavMesh::find_path_on_layers()` per-polygon layer filtering
- **agent erosion** — `erode_navmesh()` shrinks polygons inward by agent radius for conservative paths
- **random point** — `NavMesh::random_point()` and `NavMesh3D::random_point()` area-weighted sampling for wander/spawn
- **serialization** — `NavMesh::to_bytes()`/`from_bytes()` and `NavMesh3D::to_bytes()`/`from_bytes()` compact binary format (RNAV/RNV3 magic, versioned)

#### Steering & Agents
- **behavior blending** — `blend_weighted()` for weighted steering combination; `blend_priority()` for priority-based selection with fallback; `WeightedSteer` and `PrioritizedSteer` types
- **formation** — `Formation` with `FormationShape` (line, wedge, circle, grid, custom) + slot steering
- **influence maps** — `InfluenceMap` 2D overlay grid with stamp, decay, sample for danger/value annotations

#### Simulation
- **spatial hashing** — `RvoSimulation::step()` now uses spatial hash grid for neighbor queries (O(n^2) to O(n*k)); `RvoSimulation::with_neighbor_dist()`

#### 3D Navigation
- **multi-layer** — `MultiLayerNavMesh` overlapping navigation surfaces with cross-layer connections (stairs, elevators)
- **voxel nav** — `NavVolume` 3D voxel grid with 26-connected A* for flying/swimming agents
- **height queries** — `NavMesh3D::sample_height()` ground-snap (x,z) to y; `snap_to_surface()` convenience method
- **heightfield baking** — `Heightfield` voxelized 3D geometry representation; `bake_navmesh_from_geometry()` full pipeline (rasterize, walkability, clearance, erosion, region flood-fill, contour, convex hull, navmesh); `HeightfieldConfig` with slope, clearance, radius settings
- **collider nav** — `navmesh_from_colliders()` auto-generates NavMesh from physics collider shapes (circle/AABB/convex poly)

#### Performance Infrastructure
- **SIMD/SOA RVO** — `RvoSimulation` struct-of-arrays layout, pre-allocated work buffers, `#[inline(always)]` on `compute_orca_half_plane`; zero per-frame allocation in `step()`
- **parallel pathfinding** — feature-gated `parallel` module (`--features parallel`): `find_paths_parallel`, `find_mesh_paths_parallel`, `find_paths_jps_parallel`, `find_paths_theta_parallel`, `flow_fields_parallel`, `find_paths_custom_parallel` via rayon `par_iter`

#### Cross-Crate Integration
- **bridge** — cross-crate primitive-value bridges: impetus (collider to `Obstacle`, velocity 3D to `Vec2`), jantu (group target to `Vec2`, flee point to `(Vec2, f32)`), pavan (wind to movement cost, slope to speed scale)
- **integration/soorat** — feature-gated `soorat-compat` module: `NavMeshWireframe::from_navmesh()`, `PathVisualization::from_path_result()`, `FlowFieldVisualization::from_flow_field()`, `CrowdVisualization::from_crowd()`, `HpaOverlay::from_clusters()`

#### Testing & Tooling
- **tests** — 544 tests (all features), 51 benchmarks; `bench-history.sh` CSV tracking, `coverage-check.sh` validation

### Changed
- zerocopy 0.8.47 -> 0.8.48

### Fixed
- **bridge** — `wind_to_movement_cost` had inverted physics: tailwind was increasing cost instead of decreasing it. Sign of dot-product contribution corrected; wind-speed normalization removed so 10 m/s headwind properly yields 2x cost

## [0.26.3] — 2026-03-26

### Fixed

- **mesh** — `NavMesh::get_poly()` and `NavMesh3D::get_poly()` O(n) linear scan → O(1) index lookup
- **mesh** — `NavMesh` and `NavMesh3D` A* pathfinding: `HashMap`/`HashSet` → `Vec`-indexed arrays (eliminates hashing overhead)
- **grid** — JPS `jump()` converted from recursive to iterative (prevents stack overflow on large grids)
- **grid** — Theta\* now respects per-cell movement costs via line-cost accumulation along LOS shortcuts
- **triangulate** — `point_in_triangle` guarded against division by zero on degenerate triangles

### Added

- **tracing** — `#[instrument]` spans on all public pathfinding, baking, simulation, and query operations (gated behind `logging` feature)
- **serde** — `Serialize`/`Deserialize` on `SteerOutput`, `SteerOutput3D`, `HalfPlane`, `AbstractNodeId`, `Entrance`, `DebugLine`, `DebugPoint`, `DebugDraw`
- **tests** — 8 new tests: Theta\* cost awareness, flow field with costs, JPS large-grid maze stress test, RVO 20-agent simulation, serde roundtrips for new types
- **benchmarks** — 9 new benchmarks: Theta\* (open + obstacles), RVO step, crowd step, NavMesh bake (square + L-shape), triangulation, funnel smoothing

### Performance

- **navmesh_path_10_polys**: 1.67 µs → 381 ns (−77%)
- **navmesh_path_100_polys**: 21.1 µs → 2.52 µs (−88%)
- **navmesh_path_500_polys**: 193 µs → 11.5 µs (−94%)
- **navmesh_path_1000_polys**: 636 µs → 22.6 µs (−96%)
- **jps_50x50_obstacles**: 1.03 µs → 972 ns (−6%, iterative jump)

## [0.24.3] — 2026-03-24

### Added

- **hisab Vec2/Vec3 integration** — all public APIs use `hisab::Vec2` / `Vec3` instead of `[f32; 2]`
- **Jump Point Search** — `find_path_jps()` on NavGrid, 35x faster than A* on obstacle-heavy grids
- **Theta\* any-angle pathfinding** — `find_path_theta()` with Bresenham LOS, smoother paths without post-processing
- **Hierarchical pathfinding (HPA\*)** — `GridClusters`, `AbstractGraph` with cached intra-cluster paths, 2x faster than A* on batch queries
- **NavMesh baking** — `NavMesh::bake()` from polygon boundaries via ear-clipping triangulation + convex merge + auto neighbor detection
- **Obstacle avoidance steering** — ray-cone `avoid_obstacles()` function
- **Pursuit / Evade / Wander** — predictive chase, flee, and random exploration steering
- **Flocking** — `separation()`, `alignment()`, `cohesion()` for Reynolds-style group behaviors
- **Path following** — `PathFollower` with waypoint progression, seek/arrive steering
- **Agent component** — `Agent` struct with position, velocity, path following, obstacle avoidance
- **RVO/ORCA local avoidance** — `RvoSimulation` with ORCA half-planes + 2D incremental LP solver
- **Crowd simulation** — `CrowdSimulation` with density-aware velocity damping on top of RVO
- **3D steering** — `SteerBehavior3D`, `compute_steer_3d()` for seek/flee/arrive in 3D
- **3D NavMesh** — `NavMesh3D` with projected point-in-polygon, 3D A* pathfinding
- **Navigation queries** — `NavMesh::closest_point()`, `raycast()`, `NavGrid::nearest_walkable()`
- **Dynamic obstacle updates** — `block_rect`, `unblock_rect`, `block_circle`, `unblock_circle`, `set_cost_rect`, `clear`
- **Debug visualization** — `DebugDraw` geometry output (navmesh wireframe, path overlay, flow field arrows, grid walkability)
- **Ear-clipping triangulation** — `triangulate()`, `triangulate_points()`, `merge_convex()`
- **Line of sight** — `NavGrid::has_line_of_sight()` via Bresenham's line

### Changed

- Bumped `hisab` dependency 0.22 → 0.24 (transforms feature only)
- Made `tracing` optional (gated behind `logging` feature)
- Removed unused `thiserror` dependency
- License identifier `GPL-3.0` → `GPL-3.0-only` (SPDX compliance)

### Performance

- **Bit-packed walkability grid** — `Vec<bool>` → `Vec<u64>` bitset (8x memory reduction)
- **Zero-alloc neighbor iteration** — stack-based `[(i32,i32,f32); 8]` buffer replaces `Vec` in A* inner loop
- **Closed-set optimization** — bitset-based closed set for grid A*, Dijkstra, and NavMesh A*
- **HPA\* path cache** — O(1) refinement via precomputed intra-cluster paths
- **Persistent crowd density** — reusable HashMap instead of per-frame allocation
- **Vec2 SIMD** — steering behaviors use glam Vec2 (sub-nanosecond per call)
- `#[inline]` on all hot-path functions, `#[must_use]` on all pure functions
- `index_unchecked()` with `debug_assert` for safe unchecked grid access

### Tests

- 242 tests (up from 55): 230 unit + 6 integration + 1 doc + 5 should_panic

## [0.1.0] — 2026-03-23

### Added

- Initial scaffold
- `NavGrid` — 2D grid with walkability and movement costs
- A* pathfinding on grids (cardinal + diagonal, no corner-cutting)
- `NavMesh` — convex polygon navigation mesh with graph-based A*
- `GridPos` — grid coordinate type with Manhattan and octile distance
- Flow field generation from any goal position
- Path smoothing via funnel algorithm
- Steering behaviors: seek, flee, arrive
- `PathRequest` / `PathResult` / `PathStatus` types
- Serde support for all public types
- Grid ↔ world coordinate conversion
- Optional logging via `RAASTA_LOG` (feature-gated)
- 55+ unit tests, 6 integration tests
- 10 criterion benchmarks (grid A*, flow field, navmesh, steering, batch)
- Example: `basic` — grid pathfinding demo
