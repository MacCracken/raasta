# Migrating from raasta 1.x (Rust) to 2.0.0 (Cyrius)

raasta 2.0.0 is the Cyrius port of the Rust crate 1.1.0. It has all of 1.1.0's public surface, tests, benchmarks and examples, but the `bridge`
module, which 2.1.0 adds (row 16). [ADR 005](../adr/005-port-api-divergences.md) lists every deliberate difference, row by row, and the rows
are cited below. The Rust crate stays on crates.io at 1.1.0 and gets no further releases.

## Getting the library

Name the bundle in your `cyrius.cyml`, and hisab, whose vector records it uses, before it. `cyrius deps` vendors both into `lib/` with the stdlib
modules they need, and `cyrius build` puts them before your program, so no `include` is needed. It needs Cyrius 6.7.24. `dce = true` leaves out of
an x86_64 ELF program what it never calls: the program below takes 62 KB and not some 3 MB.

```toml
[build]
dce = true

[deps]
stdlib = ["alloc", "fmt", "string", "syscalls"]

[deps.hisab]
git = "https://github.com/MacCracken/hisab.git"
tag = "3.6.0"
modules = ["dist/hisab.cyr"]

[deps.raasta]
git = "https://github.com/MacCracken/raasta.git"
tag = "2.1.1"
modules = ["dist/raasta.cyr"]
```

**`[deps.hisab]` has to come first.** Behind raasta, or left out, the build stops at `struct field type 'HVec2f' is declared after its use`.

```cyrius
fn main() {
    alloc_init();
    var grid: RaastaNavGrid;
    var path: RaastaBuf;
    raasta_nav_grid_init(&grid, 0);
    raasta_buf_init(&path, 0);
    if (raasta_nav_grid_new(&grid, 20, 20, 1.0) != RAASTA_ERR_NONE) { return 1; }
    raasta_nav_grid_set_walkable(&grid, 10, 5, 0);          # a wall
    var start = RaastaGridPos { 0, 0 };
    var goal = RaastaGridPos { 19, 19 };
    if (raasta_nav_grid_find_path(&grid, &start, &goal, &path, 0) != RAASTA_ERR_NONE) { return 1; }
    print_num(path.len);                                    # 20
    println(" cells");
    raasta_buf_drop(&path);
    raasta_nav_grid_drop(&grid);
    return 0;
}
```

| Cargo feature of 1.1.0 | In 2.0.0 |
|---|---|
| `parallel` | `dist/raasta-parallel.cyr`, the whole library with batches on several threads. Name it *in place of* `dist/raasta.cyr` (row 11) |
| `soorat-compat` | part of both bundles (row 12) |
| `logging` | build with `-D RAASTA_LOGGING`, and add `sakshi` and `io` to your own stdlib list (row 13) |

**A smaller program for aarch64 and Windows.** `dce = true` leaves out little there so far, and hisab's bundle is large. Name the seven modules of it that raasta needs, in this order, and
the leaf `ganita`. The program above takes about half as much on both then, some 1.9 MB:

```toml
[build]
dce = true

[deps]
stdlib = ["alloc", "fmt", "string", "syscalls", "ganita"]

[deps.hisab]
git = "https://github.com/MacCracken/hisab.git"
tag = "3.6.0"
modules = ["src/error.cyr", "src/heap.cyr", "src/vec2.cyr", "src/vecval.cyr", "src/vecglam.cyr", "src/collision_core.cyr", "src/collision_mesh.cyr"]

[deps.raasta]
git = "https://github.com/MacCracken/raasta.git"
tag = "2.1.1"
modules = ["dist/raasta.cyr"]
```

## Names (row 1)

| Rust | Cyrius |
|---|---|
| a type, `NavGrid`, `NavMesh3D` | `RaastaNavGrid`, `RaastaNavMesh3D`, with the same public fields |
| a method, `grid.find_path(a, b)` | `raasta_nav_grid_find_path(&grid, &a, &b, &path, err)` |
| `Type::new(…)`, `Type::default()` | `raasta_<type>_new(&out, …)`, `raasta_<type>_default(&out)` |
| a free function, `compute_steer(…)`, `funnel_smooth(…)` | `raasta_compute_steer(…)`, `raasta_funnel_smooth(…)` |
| an enum's variant, `PathStatus::Found` | `RAASTA_PATH_STATUS_FOUND` |
| `logging::init`, `init_with_level` | `raasta_log_init`, `raasta_log_init_with_level` |

Names starting with `_raasta_` are private to the library.

## Results and errors (rows 2, 106, 114)

What can fail returns a code, `RAASTA_ERR_NONE` (0) when it succeeded, and puts its result at a pointer you give it. When it fails, that is as it was,
but for what a function's comment names. `raasta_triangulate`, `raasta_triangulate_points` and `raasta_merge_convex` leave their buffers empty when they refuse an argument (row 122), a `_clone` leaves its new
record empty, and work that goes on at the next call, such as a search over several frames or a heightfield that is being filled, keeps what is done.
Many take an `err: *RaastaError` last, which may be 0, for the message:

```cyrius
var grid: RaastaNavGrid;
var why: RaastaError;
var text: RaastaBuf;
raasta_nav_grid_init(&grid, 0);
raasta_error_init(&why, 0);
raasta_buf_init(&text, 0);
if (raasta_nav_grid_try_new(&grid, 10, 10, -1.0, &why) != RAASTA_ERR_NONE) {
    # why.code is RAASTA_ERR_INVALID_CELL_SIZE, and the text is 1.1.0's
    if (raasta_error_display(&why, &text) != RAASTA_ERR_NONE) { return 1; }
}
raasta_buf_drop(&text);
raasta_error_drop(&why);
raasta_nav_grid_drop(&grid);
```

`NavError`'s three variants are `RAASTA_ERR_GRID_OVERFLOW`, `RAASTA_ERR_EMPTY_MESH` and `RAASTA_ERR_INVALID_CELL_SIZE`. New are `RAASTA_ERR_OUT_OF_MEMORY`,
`RAASTA_ERR_DESERIALIZE` and `RAASTA_ERR_INVALID_PARAMETER`. No function of the library aborts: where Rust's allocator ends the process, or an index
panics, a function returns a code, or 0 in place of an address.

- **"No path" is no error.** `Option<Vec<GridPos>>` is a code and a buffer: a path that is found has at least one cell, and `path.len == 0` means that there
  is none. So it is with paths over meshes, tiles, layers and volumes (rows 132, 144, 145, 147, 152).
- **Other `Option`s** are 1 with the value at `out`, or 0 with `out` as it was: `raasta_nav_mesh_closest_point`, `raasta_nav_grid_world_to_grid`,
  `raasta_nav_mesh_3d_sample_height`. A NaN has no cell, and what is not finite has no nearest point (rows 28, 50). `raasta_nav_mesh_find_poly_at` returns the id, or -1 (row 125).
  A function that needs memory for it returns a code and writes 1 or 0 at `found`: `raasta_dstar_lite_next_step`, `raasta_path_corridor_find` (rows 117, 140).
- **A `new` that gave `None`** returns `RAASTA_ERR_INVALID_PARAMETER`, as `raasta_dstar_lite_new` does for an end that is off the grid (rows 117, 118, 140).
- **An `Option<&T>`** is an address, or 0: `raasta_nav_mesh_get_poly`, `raasta_rvo_simulation_agent`. An index that is not there gives 0 or a code.
- **A slice** goes in as a pointer and a count, and comes out as an address with a count, `var at, n = raasta_nav_mesh_polys(&mesh);`. What is out of the
  Rust type's range, a negative count above all, is `RAASTA_ERR_INVALID_PARAMETER` (row 10).

## Arguments (rows 3, 9, 105)

- **`Vec2` and `Vec3`** are hisab's `HVec2f` and `HVec3f`, and go in by pointer. So does every other struct.
- **`NavPolyId`, `OffMeshLinkId`, `LayerId`** and the other types around one `u32` are the number itself.
- **An enum** is an integer with a fixed value. New ones are only ever added at the end: match with a `_ =>` arm.
- **An enum whose variants carry values** is a record with a `kind`: `RaastaSteerBehavior`, `RaastaCarveShape`, `RaastaColliderShape`,
  `RaastaFormationShape` and `RaastaSteerBehavior3D`. A function for each variant fills one in (rows 150, 154, 156).

```cyrius
var target: HVec2f;
var here: HVec2f;
target.x = 100.0;
target.y = 0.0;
here.x = 0.0;
here.y = 0.0;

# SteerBehavior::Arrive { target, slow_radius: 5.0 }
var arrive: RaastaSteerBehavior;
var out: RaastaSteerOutput;
raasta_steer_behavior_arrive(&arrive, &target, 5.0);
if (raasta_compute_steer(&arrive, &here, 3.0, &out) != RAASTA_ERR_NONE) { return 1; }
if (out.velocity.x != 3.0) { return 1; }
```

## Memory (rows 6, 126, 140, 145, 147, 155, 184)

A `Vec` is a `RaastaBuf`, whose `ptr` and `len` you may read, and `raasta_buf_append` is its `push` and `extend` (2.1.1). Every record that owns memory has an `_init`, which you call once on a new record, with 0 for memory from
the stdlib's freelist or an `Allocator` of your own, and a `_drop`. `_clone` takes the place of `Clone`, and wants a new record or a dropped one: it does not free what is there.

A function that fills a buffer or a record replaces what it held. **But `_to_json`, `_to_bytes` and `raasta_error_display` append to their buffer**, where 1.1.0 returned a new one each time (row 184). Set its `len`
to 0 before the next document, or drop it.

**What Rust moved is copied.** `raasta_nav_mesh_add_poly`, `raasta_tiled_nav_mesh_load_tile`, `raasta_multi_layer_nav_mesh_add_layer`, `raasta_agent_set_path` and
`raasta_formation_new` copy what you give them, and it stays yours to drop. A polygon is filled in by `raasta_nav_poly_set`:

```cyrius
var mesh: RaastaNavMesh;
var poly: RaastaNavPoly;
var corners: f32[6];
corners[0] = 0.0;
corners[1] = 0.0;
corners[2] = 4.0;
corners[3] = 0.0;
corners[4] = 0.0;
corners[5] = 4.0;
var beside: i64[1];                        # the ids of its neighbours, a word each
beside[0] = 1;
raasta_nav_mesh_init(&mesh, 0);
raasta_nav_poly_init(&poly, 0);
poly.id = 0;
if (raasta_nav_poly_set(&poly, &corners, 3, &beside, 1) != RAASTA_ERR_NONE) { return 1; }
if (raasta_nav_mesh_add_poly(&mesh, &poly, 0) != RAASTA_ERR_NONE) { return 1; }
raasta_nav_poly_drop(&poly);               # the mesh has a copy
raasta_nav_mesh_drop(&mesh);
```

An address that points into a record, such as a polygon's or an agent's, holds until you call a function that adds something to the record, takes something out or puts something in its place, whether or not that succeeds.

## Your own functions (rows 5, 161)

A closure is a function and a `ctx` of your own. 1.1.0 has one place for it, `find_paths_custom_parallel`:

```cyrius
fn my_search(ctx, grid: *RaastaNavGrid, start: *RaastaGridPos, goal: *RaastaGridPos, path: *RaastaBuf): i64 {
    return raasta_nav_grid_find_path_jps(grid, start, goal, path, 0);
}

var grid: RaastaNavGrid;
var paths: RaastaBuf;                      # becomes a buffer of RaastaBuf, one for each request
var asked: RaastaGridPos[4];               # two requests, from and to
raasta_nav_grid_init(&grid, 0);
raasta_buf_init(&paths, 0);
if (raasta_nav_grid_new(&grid, 50, 50, 1.0) != RAASTA_ERR_NONE) { return 1; }
memset(&asked, 0, sizeof(RaastaGridPos) * 4);
store32(&asked + sizeof(RaastaGridPos), 49);                # from (0, 0) to (49, 0), and from (0, 0) to where it is
if (raasta_find_paths_custom_parallel(&grid, &asked, 2, 4, &my_search, 0, &paths, 0) != RAASTA_ERR_NONE) { return 1; }
if (paths.len != 2) { return 1; }
raasta_paths_drop(&paths);
raasta_nav_grid_drop(&grid);
```

`raasta_find_paths_parallel` and its kin ask how many threads should work, your own among them, since the stdlib does not tell how many processors there are; 0 stands for
`RAASTA_WORKERS`, which is 8. The answers are the serial ones, bit for bit, whatever the number (row 160). Each thread takes room for its stack and for a search of its own, so a batch can be refused memory that fewer would not need: after `RAASTA_ERR_OUT_OF_MEMORY`, which leaves the last batch as it was, ask again with 1.

## Stored maps (rows 24, 88, 91, 107 to 109, 128, 133, 149)

**Maps and meshes that 1.x stored load as they are**, from JSON (`_from_json`) and from `to_bytes`' formats, `RNAV` and `RNV3`. What 2.0.0 writes, 1.x reads, but for numbers that are not finite, which it never could, and
a heightfield with a voxel past 65,535.

- **An infinite cost comes back.** 1.x writes it as `null` and cannot read that. 2.0.0 writes the same, and reads `null` as infinity where it is the cost of a cell, a voxel, a polygon, a link, a join or a connection, or a factor of `RaastaAreaCostMultiplier`,
  whatever was written so: a cost of -∞ comes back as +∞ (row 128). Any other number that is not finite, such as a `max_speed` without a limit or a cost in a `RaastaPathVisualization`, is written as `null` too, and neither version reads it.
- Positions of `RaastaAgent` and `RaastaRvoAgent` have the digits of an f64, which 1.x reads.
- A `RaastaHeightSpan` has one more key, `top`, where its exact height is not a whole voxel. 1.x passes over it.
- Every f32 reads back as itself. 1.x reads some of its own one step off.
- Some documents that 1.x reads and nothing of it writes are refused: a count of 2⁶³ or more, and, in a field that the type does not have, more than 128 levels or half of a
  surrogate pair. So are a world in tiles whose tile size is not above 0 and a grid with a side of more than 2³¹ cells, which 1.x can make (rows 145, 112), and a document past 4 GiB (row 108).
- `Debug` text is gone (row 14). JSON is the text form of every type that 1.1.0 serializes; the simulations, D\* Lite, the search over several frames, the batcher and HPA\*'s clusters and graph have none, as there.

```cyrius
var mesh: RaastaNavMesh;
var text: RaastaBuf;
raasta_nav_mesh_init(&mesh, 0);
raasta_buf_init(&text, 0);
if (raasta_nav_mesh_to_json(&mesh, &text) != RAASTA_ERR_NONE) { return 1; }
if (raasta_nav_mesh_from_json(&mesh, text.ptr, text.len, 0) != RAASTA_ERR_NONE) { return 1; }
raasta_buf_drop(&text);
raasta_nav_mesh_drop(&mesh);
```

## Logging (rows 13, 110, 111, 162)

With `-D RAASTA_LOGGING` the spans are 1.1.0's, by the same names and levels, but for some inside others that are left out (rows 115, 121, 162), and go through the stdlib's sakshi to stderr. `RAASTA_LOG` is one level for the process, `debug`
or `raasta=debug`; naming a module is refused, with a warning where the default level shows warnings. **`raasta_log_init` starts at `warn`**, where 1.1.0 starts at `info`: a line is written where a span
opens and one where it closes, and `RAASTA_LOG=info` asks for them. A program that never calls it gets these lines from the start, for sakshi begins at `info`, and `RAASTA_LOG` is not read.
Two spans, of `raasta_compute_orca_half_plane` and `raasta_solve_velocity`, are at `trace` and show only there.

## What comes out different

**Where the answers differ, 1.1.0 was wrong or left open what it means**; the rows of the register say how often, where that was measured. Some of these rates are of tests that seek out the edges, and some of plain
random maps: the row says what was asked. If you pinned a number, look for its function here.

### Everywhere

Data stays f32. Every formula runs in f64 now and is rounded once, where a value is stored or returned (row 4), so last digits differ. **All three targets give the same bits.** Of
equally good answers one is always chosen, by a written rule, and never by the order of a hash map or a heap ([ADR 008](../adr/008-specified-orders.md)). A NaN and a circle's negative radius are refused, or
mean nothing, where 1.1.0 took them for cell 0, for free ground or for their squares, and so are the corners of a polygon and the middle of a circle at infinity (rows 28, 30, 50, 51, 82, 83, 104, 113, 139).

### Grids

- **Costs add up in f64** (row 25): on long walks 1.1.0 takes the longer of two ways now and then, and finds no path past a cell of cost 2·10⁷ with D\* Lite.
- **`raasta_nav_grid_nearest_walkable`** gives the nearest open cell by straight distance, over the whole map (row 29). 1.1.0 tried corners first, and looked no farther than the longer side of the map.
- **Theta\*** charges a shortcut its straight length, and on weighted ground the cells that it runs through (rows 23, 39). With a fifth of the cells closed paths are 0.3 % shorter on average.
- **`raasta_nav_grid_connected_components`**: a cell of infinite cost is a component of its own (row 38).
- **HPA\*** knows cells cheaper than 1, crosses a border where that is cheapest, and asks A\* before it says that there is no path (rows 33 to 35, 40).
- **D\* Lite** settles no cell more than twice in one search, as long as no way costs more than some 2·10¹² times the cheapest step, where rounding makes 1.1.0 go over some many times when a door shuts, and its queue does not grow with the number of changes (rows 175 and 176).
- **`RaastaIncrementalGridPath`** never gives a path over a cell that closed while it searched: it starts again, or ends without one when an end has closed (row 41).
- **`RaastaPathBatcher`** keeps equal priorities in the order they came (row 36).

### Meshes

- **A polygon's middle is the centroid of its area**, not the mean of its corners (row 17), so costs between polygons, and now and then a path, are others.
- **Inside or outside is decided exactly** (row 43): on corners of mixed scales 1.1.0 is wrong for one point in seven, and bakes one outline in six wrong.
- **An outline that cannot be cut to the end is refused**, by `raasta_triangulate` and `raasta_nav_mesh_bake` (rows 57, 123): one that crosses or touches itself and so runs out of ears. 1.1.0 returned what it had cut until then.
  Some that cross themselves are still cut, into triangles that overlap, so give a simple outline.
- **A point on a border** is in every polygon there, and a path begins in the one for which it is cheapest (row 53). `raasta_nav_mesh_find_path` between points on two sides of one polygon can have that polygon alone where 1.1.0 has two.
- **Portals are whole borders** (rows 46, 47), so strings are shorter: 1.1.0's are up to three times as long. Pieces that `raasta_erode_navmesh` has joined over a sliver have a portal too, though they are farther apart than borders may be otherwise (row 187). Along a wall a string turns at the near end of a door in its line, not at the far one (row 166), and a string to the left end of a last portal that has a width turns on its last leg too (row 167).
- **A partial path** ends at the polygon nearest to the goal, and counts the costs of polygons (row 48).
- **The walk to an off-mesh link** and from it is charged (row 22).
- **An obstacle blocks what it overlaps**, not only polygons whose middle it covers (row 18).
- **Corridors** stay whole: a local repair visits no polygon twice, also none behind the agent, and a goal that cannot be reached changes nothing (rows 55, 56, 141, 142 and 168).
- **In space** a point's foot is taken at right angles to the ground, and a point is also on the polygon that it is straight above or below; the nearest one counts (rows 68, 74). **Tiles** count in coordinates of their own, and are as exact far out as at 0 (rows 69, 70).

### An agent's radius

- **`raasta_erode_navmesh` keeps the radius from every wall**, round corners and across doors. What is left of a polygon can be several, with new ids (rows 58, 59, 63, 64, 136).
- **`raasta_funnel_portals` and `raasta_path_corridor_smooth_path` go round corners in arcs**, so there are more waypoints, and write the clearance that is really kept at `clearance`: less than the radius where there is no room (rows 60 to 62, 65).

### Bakers and volumes

- **Colliders block whole cells** (row 20): however thin a wall is, it blocks the cells that it reaches into. One without any thickness on a line of the grid closes the cells on both sides of it (row 177). Polygon counts change, and doors that are less than two cells
  wider than the agent may close, or three in a slanted wall, or between two walls without any thickness on lines of the grid; smaller cells open them.
- **Heightfields** compare exact heights and distances, not whole voxels (rows 21, 87, 88, 93, 94): steps up to `max_climb` are climbed, and the radius is kept from
  the foot of upright walls and steps that are higher. Expect most bakes to change: with the default cell 1.1.0's mesh was nearer to a box than the radius in 117 of 120. `raasta_heightfield_mark_walkable_from_triangles_climb` is new. An agent needs no more air over a floor than its height, but for up to a voxel in which the ceiling begins (row 178).
  So a floor that goes on beneath a deck, a bridge or a ramp hides it as soon as an agent has just enough air there, and not only from a voxel more on, as in 1.1.0: with the defaults ways over decks 2.00 to 2.19 above the lowest floor are gone, unless the floor is cut out beneath them ([more on this](usage.md#from-the-triangles-of-a-scene)).
  As in 1.1.0 a cell that a floor covers in part is ground all over. So up to a cell of the radius is lost along the edge of a drop, where a floor ends or lower ground begins, and a crack or a
  hole in which no whole cell lies is walked across. At the foot of a slope steeper than `max_slope` some of the radius is lost too, and most where the floor goes on beneath the slope. Such a slope is
  walked over in more places than in 1.1.0 when it is about as high as `max_climb`, and in some up to twice as high, which 1.1.0 hardly ever allowed ([more on this](usage.md#from-the-triangles-of-a-scene)).
- A slope limit of exactly 45° takes ramps of 45°, also when they are drawn in tenths (rows 89 and 179). Voxels are `u32`s (row 91). A stray vertex no longer spoils a bake (row 92).
- **Volumes** that are saved and loaded give the same paths (row 102), and `raasta_voxel_pos_chebyshev_distance` is right at any distance (row 100).

### Motion

- **`raasta_separation` pushes the harder the nearer a neighbour is**, as 1.1.0 documented and did not do: `max_force·(1 − distance/radius)` for each, added up, to `max_force` at most (row 153). **Flocks tuned on 1.1.0 need another `max_force`.**
- **`raasta_avoid_obstacles`** casts the ray that 1.1.0 described: what lies beside or behind pushes no longer, and what is ahead pushes harder, by 9 % of `max_force` on average (row 79).
- **`raasta_blend_priority`** compares a group's speed with the threshold before it is held to the limit (row 81).
- **Agents keep f64 positions** (rows 15, 78): `position` of `RaastaAgent` and `RaastaRvoAgent` is an `HVec2d`. Far from the origin 1.1.0's agents stop short, or do not move at all.
- **`raasta_agent_update`** pushes slow agents aside too (row 180): 1.1.0 lets one slower than 3.45·10⁻⁴ units a second, which is 0.35 m/s on a map in kilometres, walk through what is in its way. So a rock close behind a goal may now keep a slow agent from it, as it does a fast one. `max_speed` has to be finite, or the agent stands still, and an infinite `max_force` is no limit (rows 181, 185). In 1.1.0 such an agent may end at a NaN for good.
- **ORCA** holds the speed limit and breaks the rules of neighbours as little as can be, also where they are almost parallel (rows 75 to 77). Where no velocity keeps to all
  of them it takes, of those that break them least, the nearest to what the agent wants. So one that wants to stand, squeezed evenly from two opposite sides, stays, where 1.1.0's darts sideways.
  Squeezed unevenly it gives way, and that can be sideways too.
- **A horizon, a neighbour distance or a crowd's cell size that is not above 0 is refused** (row 82), and `max_density` 0 is a full stop.

## Speed

Exactness, checks and a younger compiler cost time. The [benchmarks](../benchmarks-rust-v-cyrius.md) have a twin for each of 1.1.0's 55. The grid searches take 1.3 to 3.7 times as long, HPA\* 2.6 to 2.8, paths over a
mesh 2.6 to 3.6, baking a mesh 0.9 to 3.0, and a step of ORCA 2.6 to 4.7. Eroding a mesh takes 40 times as long, for it is done another way. A `RaastaGridPathQuery` keeps the memory that it needed, and a group of agents asks for none after its first step.

**A world in tiles is best loaded first and joined once.** Every change of one tile makes the index of the whole world anew, as in 1.1.0. So load all tiles, then call `raasta_tiled_nav_mesh_rebuild_connections` once: 1,024 tiles of 16 polygons take about 50 ms that way, and 1.3 to 1.4 s when each is joined as it comes. For a world that is streamed, `raasta_tiled_nav_mesh_rebuild_tile_connections` joins the one tile that came.

## Bridges (rows 16, 188 to 190)

`bridge`, the conversions for impetus, jantu and pavan, is there from 2.1.0 on. [The guide](bridges.md) shows each in use.

| Rust | Cyrius |
|---|---|
| `collider_to_obstacle(position, radius)` | `raasta_collider_to_obstacle(&position, radius, &obstacle)` |
| `velocity_3d_to_2d(velocity)` | `raasta_velocity_3d_to_2d(&velocity, &out)` |
| `group_target_to_destination(target)` | `raasta_group_target_to_destination(&target, &out)` |
| `let (center, strength) = flee_point_to_repulsion(from, agent, range)` | `var strength: f32 = raasta_flee_point_to_repulsion(&from, &agent, range, &center);` |
| `wind_to_movement_cost(wind, direction)` | `raasta_wind_to_movement_cost(&wind, &direction)` |
| `slope_to_speed_scale(slope)` | `raasta_slope_to_speed_scale(slope)` |

An `[f32; 3]` is an `HVec3f`, and an `[f32; 2]` an `HVec2f`. Three answers can differ: a point to flee from works at any distance (row 188), a ramp of 45 degrees is never
impassable by a rounding (row 189), and what is no number gives a strength of 0, a cost of 1 or a scale of 0 in place of a NaN (row 190).
