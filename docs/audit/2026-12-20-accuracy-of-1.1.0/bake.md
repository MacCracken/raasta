# Audit: bakers, voxels, repository inventory (raasta 1.1.0, commit 8c66325)

> Read-only audit of Rust 1.1.0's text, 2026-12-20, for the [port plan](../../development/raasta-port-plan.md) §3.3. No Rust was
> compiled or run: "Rust" means a Python or C transcription of the text. The probes named here were scratch programs and are not
> kept; M0's truth gate writes them again. Rates describe the audit's own random scenes, not a consumer's maps.

Files: `src/heightfield.rs`, `src/voxel.rs`, `src/region_mesh.rs`, `src/collider_nav.rs`, and the repository around them.

**How it was measured.** No Rust ran. Probes are in `audit/bake/`:
- `hf.py`: line-by-line model of heightfield + region_mesh. f32 steps in `numpy.float32`, f64 steps in Python floats, `cosf`
  from glibc, glam 0.29.3's `cross` / `length` order, Rust's saturating casts. It reproduces 9 of the pinned tests' scenes
  (`p0.py`).
- `col.py`: the same for collider_nav. It gives the CHANGELOG's 11 / 22 / 38 polygons for the bench scene.
- `vox.c`: the A* with std `BinaryHeap`'s sift order, at `-ffp-contract=off`, against a `__float128` Dijkstra.
- Exact truth: `fractions.Fraction` on the same f32 inputs.

Confidence is **high** unless a row says otherwise. "By reading" means a proof from the text, with no number needed.

## 1. Conflicts

### 1a. Wrong answers on ordinary input

| # | Where | What Rust does | Guarantee missed | Measured | Accurate form |
|---|---|---|---|---|---|
| H1 | heightfield.rs:344-353, :771-776, :781 (`mark_walkable_from_triangles`, `cell_range`) | A vertical riser lying exactly on a cell boundary is rasterised into **both** cells. In the floor-side cell its top is more than 1 voxel above the floor, so that cell stops being walkable | Steps up to `max_climb` connect (module doc, config doc) | climb 0.9, cell 0.5. Riser at x = 5.0 (boundary): refused from **0.5 m** at cell_height 0.2, from **0.3 m** at 0.1. Same riser at x = 5.2: connected at every height tried to 0.8 m. Default config, 0.6 m step: refused at x = 3.0, 4.5, 6.0; connected at 3.1, 4.6. The grid origin is `min - cell_size`, so alignment is common. The pinned stairs test uses 0.2 m risers at cell_height 0.2, which the 1-voxel tolerance hides | Recast's low-hanging rule: an unwalkable top within `max_climb` above a walkable surface in the same cell is walkable. Modelled (`p9.py`): connects 0.3 / 0.5 / 0.8 at both x, still refuses 1.2 |
| H2 | heightfield.rs:411-426 (`erode_walkable_climb`) | Disk `dx²+dz² <= r²` with `r = ceil(radius / cell)`, measured between cell indices | `agent_radius` is the erosion radius in world units | Nearest kept polygon to a box: **0.312** for radius 0.6 at cell 0.3 (the defaults); **0.015** for 0.5 at 0.5; 0.505 for 1.0 at 0.5; 0.415 for 0.6 at 0.2. Offset (2,1) is outside an r = 2 disk but only 1 cell away. Shortfall is 1 cell for r = 1..3, 5, 6; 1.17 at 4; 1.34 at 7 | Clear a cell if a blocked cell's **square** is nearer than the radius: `hypot(max(abs dx - 1, 0), max(abs dz - 1, 0)) * cell < radius`. Modelled: minimum 0.6009, 0.5054, 0.75 for (0.3, 0.6), (0.5, 0.5), (0.5, 0.6), for 2 to 5 % less area. **Changes the rule pinned by `erode_walkable_matches_the_radius_window_rule`** |
| H3 | heightfield.rs:852-853, :890, :903 | Climb is tested on whole-voxel tops | "Walkable cells whose surfaces differ by more [than max_climb] are not connected", in world units | max_climb 0.9, cell_height 0.2: a **0.99 m** step connects, a **0.81 m** step is refused, depending on the floor's phase in the grid. Error is under 1 voxel each way | Keep each walkable surface's exact top (f64) beside the u16 span, and compare in world units. Otherwise document ±1 voxel. **Maintainer's decision: it is the method's resolution** |
| K1 | collider_nav.rs:97-126 (`navmesh_from_colliders`) | A cell is judged by its **centre** only | "Colliders are subtracted from this area"; `agent_radius` is padding | Circle r = 0.2 at a cell corner, cell 0.5: 0 cells blocked. A **0.4 m wall across the whole area**: 0 blocked, path goes through. 0.1 m wall + radius 0.15: same. Kept cells reach 0.353 m into the padded circle at cell 0.5, 0.174 at 0.25 (bound `cell·√2/2`) | Block a cell if its square overlaps the padded shape (square-to-circle, -box, -polygon distance `< padding`; open overlap at 0). By reading, no pinned test breaks; polygon counts change. **Maintainer's decision** |
| K2 | collider_nav.rs:103 (boundary) | Same centre test for the boundary | "a navmesh covering the walkable space" | Triangle (0,0) (10,0) (0,7), cell 0.5: 16 of 140 cells poke out, by up to 0.328. Width 10.3 is covered to 10.5; width 10.2 only to 10.0 | Keep a cell only if its square is inside the boundary. Goes with K1 |
| K3 | collider_nav.rs:185-190 (`Aabb` padding) | Grows the box by `padding` per axis: square corners | Padding is a distance (agent radius) | 4×4 box, cell 0.25: radius 1 blocks 576 cells, the same square as `ConvexPoly` 564; radius 2, 1024 against 976. Exact area 60.57, not 64. Corners are over-blocked by up to `(√2-1)·padding` | Distance from point (or cell) to the box `<= padding` |

### 1b. Wrong on boundary, scale or bad input

| # | Where | What Rust does | Measured | Accurate form |
|---|---|---|---|---|
| H4 | heightfield.rs:312, :331-332 | f32 normal, f32 `cosf`, `ny < min_ny` | Ramps exactly 45° (dyadic sizes) against the default max_slope: **243 of 20 000 refused** (17.15625 m: ny 0.70710671 < 0.70710677). General triangles and slivers: slope error at most 0.04°, 0 wrong decisions in 36 000 | f64 normal, and the inclusive test with a stated tolerance |
| H5 | heightfield.rs:312, :332 | No check on `max_slope` | f32 π/2: cos = -4.37e-8, so **vertical walls are walkable** (the wall's cell bakes at top 16 beside floor 2). 2.0 rad: downward faces are walkable. **NaN: everything is**, and a lone ceiling bakes 1 polygon. Docs: downward faces "are never walkable" | Require `normal.y > 0`; NaN marks nothing |
| H6 | heightfield.rs:328, :798 | `length(cross) < f32::EPSILON` means "zero area" | Absolute, so it depends on units: a floor 3.4e-4 wide (10×10 cells) bakes to nothing, 1e-3 is fine. Other end: 5e9 wide, length² overflows and the floor is unwalkable | Exact zero in f64, or relative to the edges |
| H7 | heightfield.rs:851-853 | Heights saturate at u16 | cell_height 0.01: floors at 700 m and 900 m with a cliff between, reference at 0: both read 65535 and **connect**. The limit is 65 535 voxels | Wider integers (i64 costs nothing in Cyrius), or refuse |
| H8 | heightfield.rs:581-590 | Bounds include triangles that rasterising ignores | One vertex at y = -inf wrecks the bake: the 10×10 floor with a box becomes 8 one-cell polygons. x = +inf gives an empty mesh. NaN and y = +inf are harmless | Bounds over finite triangles only |
| H9 | heightfield.rs:370, :411 | `ceil` of an f32 quotient with no tolerance; `climb_voxels` has one for this reason | Exact hundredths multiples: 294 of 2035 come out one too high (0.60 / 0.12 → 6). None on the 0.05 grid. **f64 does not cure it: 1.05 / 0.15 → 8, 2.1 / 0.3 → 8** | `ceil(q - 1e-4)` |
| H10 | heightfield.rs:865-866 (`add_span`) | Merges spans with a 1-voxel gap; its doc says "overlaps or touches" (tops are exclusive) | [1,2) + [3,4) → [1,4). Floor under a slab at 1.0 m, agent_height 0.5 = cell_height: exactly enough room, but the surface reads 4, not 2. Matters only when `agent_height <= cell_height`, and in `spans_at` | Merge when `min <= new_max && max >= new_min` |
| H11 | heightfield.rs:283-294 (`mark_walkable`) | Ignores its `max_slope`; marks every span | By reading. The doc says the normal test applies | Keep the behaviour, fix the doc (or drop the parameter) |
| H12 | heightfield.rs:174-183 | Only `width * depth` overflow is caught | By reading: 1000 × 1000 at cell 1e-6 is 1e18 cells × 24 bytes, over `isize::MAX`: `vec!` panics. The doc promises a 1×1 grid "instead of attempting an enormous allocation". Same in collider_nav.rs:92-95 (infinite extent × 1 row) and voxel.rs:122-135 | A stated cell limit, and the allocation checked |
| K4 | collider_nav.rs:182-183 | `r = radius + padding`, then `r * r` | Radius 1 with agent_radius -3 blocks 52 cells, the same as radius 2. Radius -2 also blocks 52. An `Aabb` with -3 blocks 0 | Nothing is blocked when `r < 0` |
| K5 | collider_nav.rs:196, :216 | Absolute f32 EPSILON guards | 3e-4 square polygon, padding 1e-4: 465 cells blocked against 605 by exact distance (edges < 3.45e-4 become points) | `len_sq == 0`; `padding > 0` |
| K6 | collider_nav.rs:99-100 | f32 cell centres | Against f64 on the same inputs, 10 000 cells of 0.1: 0 wrong to offset 1e4, 1 at 1e5, 21 at 1e6 | f64 |
| R1 | region_mesh.rs:77-82 | f32 `origin + x * cell` (two roundings) | Origin -0.3, cell 0.3: 1545 of 5000 corners not correctly rounded, at most 1 ulp. At 1e6 with cell 0.05: area 0.8875 against 0.9000 | f64 |
| V1 | voxel.rs:213-219 (`world_to_voxel`) | Floor of an f32 quotient | Multiples of the cell size: **1692 of 4001** differ from the exact floor for 0.1, 995 for 0.3, 0 for 0.25 and 1.0 (0.7 / 0.1 → 7; exact 6). Random points: at most 4 in 100 000 | Floor, corrected by comparing `k * cell` with x. State which voxel owns an edge: the decimal intent is usually Rust's answer |
| V2 | voxel.rs:213-219 | Casts NaN to 0 | NaN → voxel (0,0,0), a valid cell. 1e30 → 2147483647 | An error or sentinel for non-finite input |
| V3 | voxel.rs:203-209 | f32 centre | Round trip first fails at index 5 243 261 for cell 0.1, 8 388 821 for 1.0 (smallest found, sampled) | f64 |
| V4 | voxel.rs:29-34, :40-42 | i32 subtraction | x = ∓2e9: wraps to 294 967 296 in release (panics in debug); exact 4e9 | i64 |
| V5 | voxel.rs:87-112 (`TryFrom`) | Does not check `costs` | By reading: negative or NaN costs load, though `set_cost` clamps and ignores them. A closed-set A* is not optimal with negative costs | Validate on load |

## 2. Order dependence

1. **`NavVolume::find_path` ties.** `VoxelNode` orders by `f_score` alone, so equal f follows `BinaryHeap`'s layout. The
   path is observable. Same f32 model, ties by index instead: a different path in **164 of 400** open 10³ volumes, 39 of
   217 at 25 % solid, 2 of 217 with six costs, 0 of 221 with random costs. f32 against f64 alone changes 253, 76, 5, 0.
   Every path stayed optimal. Specify a total order (f, then index); test cost and validity, not the cells.
2. **`min_cost` is not serialised** (`serde(skip)`) and never rises. After a load it is recomputed, so a volume whose costs
   were lowered then raised may search in another order and break ties differently. Cost is unaffected.
3. **`spans_at` column order** follows insertion (`swap_remove`) until `mark_walkable` or `filter_clearance` sorts. 18 of 19
   triangle shuffles changed it; the set of spans never changed. It also reaches serialised output. Specify sorted columns.
4. **Deterministic:** the baked mesh (0 of 19 shuffles changed it), region ids (scan order), rectangles (row-major),
   neighbour lists (sorted, no duplicates). No HashMap in these files. `sort_unstable` is on distinct integers; the
   `sort_by_key` on `min_y` is stable, and merged spans never tie.

## 3. Surface

**heightfield**
- `HeightSpan { min_y: u16, max_y: u16, walkable: bool }`: Debug, Clone, Copy, serde.
- `HeightfieldConfig { cell_size 0.3, cell_height 0.2, max_slope FRAC_PI_4, agent_height 2.0, agent_radius 0.6: f32,
  min_region_area: usize 8, max_climb: f32 0.9 }`: Copy, Default, serde. `max_climb` has a serde default of 0.9.
- `Heightfield` (private: width, depth, origin, cell_size, cell_height, `spans: Vec<Vec<HeightSpan>>`): Clone, serde through
  `try_from`. Load checks `width * depth`, `spans.len()`, non-empty, both cell sizes positive and finite. It does **not**
  check origin, or spans for order, overlap or `min < max`.
- `new(min: Vec3, max: Vec3, cell_size: f32, cell_height: f32) -> Self`; `width() / depth() -> usize`; `origin() -> Vec3`;
  `cell_size() / cell_height() -> f32`; `spans_at(x: usize, z: usize) -> &[HeightSpan]` (empty off-grid)
- `rasterize_triangle(v0, v1, v2)`; `rasterize_triangles(&[[Vec3; 3]])`; `rasterize_indexed(&[Vec3], &[u32])` (skips bad
  indices and a trailing partial triangle silently)
- `mark_walkable(max_slope)`; `mark_walkable_from_triangles(&[[Vec3; 3]], max_slope)`; `filter_clearance(agent_height)`;
  `erode_walkable(agent_radius)`; `erode_walkable_climb(agent_radius, max_climb)`
- `bake_from_heightfield(&Heightfield, &HeightfieldConfig) -> NavMesh`;
  `bake_navmesh_from_geometry(&[[Vec3; 3]], &HeightfieldConfig) -> NavMesh`

**voxel**
- `VoxelPos { x, y, z: i32 }`: Copy, Eq, Hash, serde. `new`, `chebyshev_distance(self, VoxelPos) -> i32`,
  `distance_3d(self, VoxelPos) -> f32`.
- `NavVolume` (private: width, height, depth, cell_size, `navigable: Vec<u64>`, `costs: Vec<f32>`, `min_cost` skipped): serde
  through `try_from`. Load checks the product, both lengths and cell_size; not the costs.
- `new(width, height, depth: usize, cell_size: f32)`; `width / height / depth / cell_size`;
  `set_navigable(x, y, z: i32, bool)`; `is_navigable`; `set_cost(x, y, z, f32)`; `cost -> f32` (+inf off-grid);
  `voxel_to_world(VoxelPos) -> Vec3`; `world_to_voxel(Vec3) -> VoxelPos`; `find_path(start, goal) -> Option<Vec<VoxelPos>>`

**collider_nav**
- `ColliderShape` (non_exhaustive, serde): `Circle { center, radius }`, `Aabb { min, max }`, `ConvexPoly { vertices }`.
- `ColliderNavConfig { cell_size 0.5, agent_radius 0.0: f32, min_region_area: usize 4 }`: Clone, Default, serde.
- `navmesh_from_colliders(&[Vec2], &[ColliderShape], &ColliderNavConfig) -> NavMesh`;
  `navmesh_from_colliders_rect(Vec2, Vec2, &[ColliderShape], &ColliderNavConfig) -> NavMesh`

**region_mesh**: `pub(crate)` only: `mesh_from_cell_regions`, `mesh_from_cells`.

## 4. Algorithm notes

**Heightfield**
- Constants: `CLIP_EPS` 1e-4 (cells or voxels), `WALKABLE_TOP_TOLERANCE` 1 voxel, `MAX_CLIP` 7, `Plane::MAX_GRADIENT` 64,
  vertical if `|ny| < 1e-9`, `DROPPED` = u32::MAX.
- Already f64: grid-space vertices, clipping, plane heights. Still f32: bounds, the zero-area test, normals, `cosf`, the
  clearance and radius quotients, output corners.
- Bake: bounds grown by one cell and one voxel, rasterise, mark, clearance, erode, regions, rectangles.
- Span is `[floor(lo + eps), max(ceil(hi - eps), min + 1))`. A surface exactly on a voxel edge reads one voxel higher.
- `cell_spans`: clip to a z row, then per cell either the plane shortcut (cell fully covered) or an x clip. Fixed 7-vertex
  arrays, no allocation. `f` is a closure; in Cyrius, a function pointer with a context, or two copies of the loop.
- Surface is the **lowest** walkable top. Erosion clears every span in the column, so upper storeys go too.
- Rasterising after marking clears `walkable` on merged spans. Order is rasterise, then mark.
- Erosion: radius clamped to `max(w, d) / 2 + 1`; early-out when the disk spans at most one climb, otherwise a 4-connected
  flood with a generation stamp. Allocates disk, stamp, surfaces, erode flags and a stack per call.
- NaN or negative: agent_height → no filter; agent_radius → no erosion; max_climb → 0. Infinite radius erodes everything.
- `clearance as u16` saturates. The top span always has clearance.

**region_mesh**: `open` rectangles sorted by x0; a run ends where its top or bottom edge would mix connected and seam pairs;
it extends the rectangle above only on identical columns. `linked` is a generic closure. Layer 0, cost 1.0, ids = index.

**collider_nav**: even-odd ray cast (half-open: left and bottom edges inside), circle and box tests inclusive. Cost is every
collider × every cell: clip to the collider's box. Undersized regions rescan the whole grid, once **per cell** of the region
(heightfield fixed this in 1.1.0, this file did not): take `build_regions`' `DROPPED` approach. `width as i32` at :246 breaks
for grids 2³¹ wide.

**voxel**: 26-connected only; there is no 6 or 18 option. Move cost is `distance * cost(entered cell)`. Every partial step of
a diagonal must be navigable. Heuristic scaled by `min_cost` clamped to [0, 1]. Allocates 21 bytes a cell per query
(f32 + `Option<usize>` + bool). Index is `z*w*h + y*w + x`. No world origin. A cost of +inf makes a cell impassable.

## 5. Unmeasured, and checked good

**Suspected, not measured**
- f32 rounding could make `find_path` pick a slightly worse route on paths hundreds of cells long. Nothing seen at 10³.
- Headroom between neighbours is not checked (Recast does). With closed geometry the lintel blocks the cell, which the model
  confirmed; open geometry could link two floors whose shared opening is lower than the agent.
- `Heightfield` accepts a NaN origin on load, which would give NaN polygons.

**By design, worth documenting**
- A 44.6° ramp at cell 1.0 is cut into rows: each cell rises 0.99 > max_climb 0.9. Connected at cell 0.3. Needs
  `cell * tan(max_slope) <= max_climb`.
- Clearances from 2.0 up to 2.19 are refused for agent_height 2.0 at cell_height 0.2: safe side, under one voxel.
- With agent_radius 0 the mesh can overhang an unaligned floor edge by up to a cell (CHANGELOG says so).

**Checked good**
- Rasterising is conservative: 29 202 cells with positive exact overlap, 234 missed, the widest by 1.8e-6 of a cell; 0 extra.
  6 spans differed from the exact floor/ceil, by 1 voxel, all inside `CLIP_EPS`.
- region_mesh: 1500 random grids, 26 323 polygons, 0 violations of tiling, seams, unmixed edges, links or symmetry.
- Voxel heuristic is the exact 26-connected distance; f32 puts it up to 1.3e-7 relative above, f64 2.3e-16. 1055 searches
  in four settings, f32 and f64: all optimal in exact arithmetic.
- The slope decision did not depend on which vertex comes first (20 000 ramps).

## 6. Repository inventory

### Benchmarks
55 ids in `benches/benchmarks.rs`, 55 in the last run, **the same set**. Last run `2026-12-15T08:30:51Z`, commit field
`af87051`, branch main. `af87051` is the *parent*: the code measured was uncommitted and landed in `8c66325` (source files
were last written at 00:30:26 local, 25 s before the run). 18 runs in the file. Times in ns:

| id | ns | id | ns | id | ns |
|---|---|---|---|---|---|
| grid_astar_10x10 | 1098.9 | steer_seek | **0.2684** | navmesh_path_filtered_100 | 3477.3 |
| grid_astar_50x50 | 5651.8 | steer_arrive | **0.5607** | navmesh_path_carved_100 | 2870.6 |
| grid_astar_100x100 | 12782 | avoid_obstacles_10 | 22.597 | navmesh_to_bytes_100 | 1648 |
| grid_astar_50x50_obstacles | 35027 | agent_tick | 33.119 | navmesh_from_bytes_100 | 10930 |
| jps_50x50 | 13673 | rvo_step_20_agents | 8731.6 | navmesh_random_point | 18.131 |
| jps_100x100 | 52261 | crowd_step_20_agents | 9612.3 | erode_navmesh_20 | 3620.8 |
| jps_50x50_obstacles | 10278 | grid_astar_batch_100 | 821090 | rvo_step_100_agents | 126070 |
| theta_50x50 | 44595 | hpa_200x200_batch20 | 1526000 | blend_weighted_8 | 8.2454 |
| theta_50x50_obstacles | 121440 | hpa_build_200x200 | 5192500 | formation_slots_20 | 142.51 |
| flow_field_20x20 | 21078 | astar_200x200_batch20 | 58492000 | influence_stamp_circle | 609.64 |
| flow_field_50x50 | 168580 | lazy_theta_50x50 | 11622 | influence_decay_100x100 | 733.06 |
| navmesh_path_10_polys | 423.60 | bidirectional_50x50 | 6892 | collider_nav_20x20 | 28682 |
| navmesh_path_100_polys | 2537.1 | fringe_50x50 | 7709.1 | heightfield_bake_20x20 | 139810 |
| navmesh_path_500_polys | 13131 | weighted_astar_50x50_w2 | 7391.3 | heightfield_bake_obstacles | 278960 |
| navmesh_path_1000_polys | 29097 | connected_components_50x50 | 146590 | tiled_path_8x8_tiles_long | 323770 |
| navmesh_bake_square | 1426.1 | query_object_50x50 | 7627.7 | tiled_path_32x32_tiles_short | 3531.7 |
| navmesh_bake_l_shape | 2485.9 | dstar_compute_50x50 | 2512400 | partial_path_50x50_blocked | 274800 |
| triangulate_20gon | 660.98 | dstar_replan_50x50 | 2233000 | | |
| funnel_smooth_20_points | 68.988 | navmesh_path_costs_100 | 2682.3 | | |

Not a usable baseline:
- `steer_seek`, `steer_arrive`: under 1 ns in the last run, so folded away (inputs are not behind `black_box`).
- `dstar_replan_50x50` never replans: it builds a new `DStarLite` and solves from scratch.
- `influence_stamp_circle` and `influence_decay_100x100` share one map that is never reset, so values depend on the
  iteration count.
- `agent_tick`, `rvo_step_*`, `crowd_step_*` include a clone of the whole simulation.

### Tests and doc tests
742 `#[test]`: 732 in `src`, 10 in `tests/integration.rs`. 709 unit with default features; 9 more need `parallel`, 14
`soorat-compat`. Plus 2 doc tests = **744**, as documented. Doc tests that run: `src/lib.rs:20` (grid quick start) and
`src/mesh.rs:1514` (`ObstacleCarver`). Three more blocks are `ignore` (query.rs:18, batch.rs:81, parallel.rs:22), and so is
incremental.rs:34. In my files: heightfield 33, voxel 16, collider_nav 15, region_mesh 8.

### Examples
- `basic`: 20×20 grid with two walls; prints the step count and each cell with its world position, or "No path found!".
- `navmesh`: L-shaped bake; prints polygon count, the path's polygons and centroids, byte size, count after reload.
- `rvo_crowd`: 8 agents crossing a circle, 100 steps of 0.05; prints start and end positions and the minimum distance. Its
  comment says "verify no collisions", but nothing is asserted.
- `steering`: prints seek, arrive (with speed), avoid and blend velocities.

### Stale or wrong statements
- **zugot recipe**: 1.0.0 throughout (version, URL, sha256, header comments); `runtime = "rust-crate"`, group and tag
  `rust`, cargo build.
- **CLAUDE.md** says not to commit `Cargo.lock`; it is tracked. `tarpaulin-report.json` (954 KB) is tracked too.
- **overview.md**: "`serde` — serialization for all public types", usage.md "All types support serde", CONTRIBUTING the same.
  Nine do not: AbstractGraph, BatchedResult, CrowdSimulation, DStarLite, GridClusters, GridPathQuery, IncrementalGridPath,
  PathBatcher, RvoSimulation.
- **README** "glam (SIMD linear algebra)" and ADR 002 "SIMD performance via glam": glam's `Vec2` and `Vec3` are scalar.
- **README** "zero per-path allocation": by its signature family the query still returns a new path; not checked further.
- **usage.md** "Basic Grid Setup" uses `Vec2` without importing it; the steering block uses undefined `seek_output` and
  `avoid_output`. Neither compiles as printed.
- **roadmap.md** 1.0 line (544 tests, 51 benchmarks) is history, not stale. "34 modules" matches overview.md's 34 rows.
- Counts and versions in README, testing.md and CLAUDE.md (1.1.0, 744 / 721, 55) are right. No broken relative links.
- kiran and joshua have no local repository. No local manifest (`Cargo.toml`, `cyrius.cyml`) names raasta as a dependency.

### What `cyrius port .` leaves to do by hand (6.7.24, `--dry-run` on a scratch copy)
- It moves src, benches, examples, tests, Cargo.toml, Cargo.lock, rust-toolchain.toml, deny.toml, codecov.yml, Makefile,
  bench-history.csv and both workflows to `rust-old/`; keeps VERSION, CLAUDE.md and the roadmap; counts 25 768 Rust lines.
- **Not listed, so by hand:** `scripts/` (3 Rust scripts), `tarpaulin-report.json`, `benchmarks.md` (git-ignored, exists
  locally), and a frozen README and usage.md if their code blocks are to be ported as doc tests.
- **`cargo clean` first:** `target/` is 4.7 GB.
- Rewrite afterwards: CLAUDE.md, CONTRIBUTING.md, SECURITY.md, testing.md, usage.md, overview.md, ADR 002 and 003,
  `.gitignore`, and the zugot recipe.
