# Audit: mesh, mesh3d, tiled, multilayer, offmesh, corridor, smooth, triangulate (raasta 1.1.0)

> Read-only audit of Rust 1.1.0's text, 2026-12-20, for the [port plan](../../development/raasta-port-plan.md) §3.3. No Rust was
> compiled or run: "Rust" means a Python or C transcription of the text. The probes named here were scratch programs and are not
> kept; M0's truth gate writes them again. Rates describe the audit's own random scenes, not a consumer's maps.

**How the numbers were made.** No Rust ran. `audit/mesh/model.py` transcribes the Rust text onto numpy 2.5 `float32`
scalars (every + − × ÷ √ IEEE-rounded; glam 0.29.3's `length`, `distance`, `perp_dot`, `try_normalize` copied in its
operation order). "Exact" is `fractions.Fraction` on the same f32 inputs. Probes: `p1.py` … `p18.py`, `funnel.py`.
Random scenes are seeded; rates describe my scenes, not a consumer's maps.
Confidence: **[M]** measured on the model; **[P]** proved by reading, with a worked number.

## 1. Conflicts

### 1a. Wrong answers at ordinary scale (no unusual coordinates)

| # | Where | What Rust does | What it promises | Measured | Accurate form |
|---|---|---|---|---|---|
| M1 [M] | mesh.rs:1380-1390 `erode_poly`, `shares_edge` | an edge that overlaps a neighbour **anywhere** is kept whole, walls included | :1307 "an agent of that radius stays inside the original walkable area" | Room [0,10]² with a corridor x 10..20, y 4..6: the room's right wall does not move at all, clearance **0** for r = 0.25, 0.5, 0.9. `region_mesh`'s own decomposition of that shape has the corridor as [0,20]×[4,6]: both its walls stay at y = 4 and 6, and it survives r = 1.5 although it is 2 wide | split each edge at the overlaps into wall and portal parts (interval subtraction along the edge). The polygon must be split at those points, since one half-plane cannot cut part of an edge |
| M2 [M] | same | only a polygon's **own** edges cut it; a reflex corner or wall across a portal does not | same | The crate's own regression mesh (three 10×10 squares in an L, r = 1): polygon 1 keeps the corner (10,10), clearance **0**; the funnel path (5,5)→(10,9)→(11,10)→(12,18) passes **0.707** from the corner, asked 1.0 | the truth is {p : dist(p, wall) ≥ r}, whose boundary has arcs, so no convex polygon set equals it. Cut each polygon by every wall segment and reflex vertex within r, also across portals; the arc by a tangent polyline on the safe side, its excess stated. **Design decision** |
| M3 [M] | smooth.rs:240-265 `find_shared_edge` | returns the **first** overlapping edge pair | `funnel_portals` :138 "the shortest path that stays within the corridor" | A = [0,10]², B with a collinear vertex at (10,5) on the shared side: portal is (10,5)–(10,10), not (10,0)–(10,10). (1,1)→(19,1) gives (1,1),(10,5),(19,1), length **19.698**; the truth is **18** | union of all collinear overlaps between the two polygons (they are convex, so the shared part is one segment): min and max of the projected ends |
| M4 [M] | smooth.rs:288-304 `shrink_portal` | moves portal ends by r **along the portal** | :141 "to ensure the path has clearance" | r = 1: perpendicular portal **0.857**; 45° portal 0.659; (30,15)–(10,5) portal 0.499; a path that hugs the wall 0.243. Random sleeves with portals ≥ 10, r = 2: a corner is nearer than r in **87 %**, median 0.45 r, minimum 0.0003 r | string-pull against discs of radius r at the corners (tangent points and arcs, or their polyline). Along-portal shrinking is SSFA's usual approximation, so the alternative is to keep it and correct the sentence. **Decision** |
| M5 [P] | smooth.rs:291 | a portal narrower than 2r collapses to its midpoint and the path goes through | same sentence | 1-wide portal, r = 1: path passes 0.5 from both corners, with no signal | report "no passage", or document it |
| M6 [M] | mesh.rs:60, mesh3d.rs:90,623 `contains_point`, `contains_point_projected`, `contains_point_xz` | f32 cross-product sign | "Points on the boundary count as inside" | Points on the diagonal shared by two triangles of a quad, **exactly inside the union**: in **neither** polygon for 3.8 % (quad 10), 4.0 % (100), 3.1 % (1000), so `find_poly_at` is `None` inside the mesh. **The funnel's own radius-shrunk waypoints: 6.4 % (10), 8.9 % (100).** Example: a=(0.32236931,1.5080081), b=(9.4303017,8.9228134), c=(10,0), d=(0,10), p=(5.152813,5.4404922). False "in" also occurs (25 % of points beside an edge, at most 1.3e-5 outside at 100, 1.2e-3 at 10⁴) | the sign in f64 after widening: **0 wrong in 60,000** near-collinear rows, 0 in 60,000 more spread over 12 decades |
| M7 [M] | mesh.rs:1755-1768, 403 `raycast` | each edge decides `0 ≤ u ≤ 1` alone, in f32 | first intersection with an edge | From inside a convex polygon towards one of its vertices: **no hit at all in 2.6 %** (size 10), 3.1 % (1000), 1.6 % (at 10⁴). Example in `p10.out` | side of each **vertex** about the ray in f64, so both edges at a vertex agree: 0 misses in 20,000 |
| M8 [P] | mesh.rs:869-873 `find_path_partial` | "closest" is centroid to goal | :814 "closest reachable polygon" | Goal (101,50). [0,100]² is **1** away (centroid 51.0), [100,104]×[0,4] is **46** away (centroid 48.01). Rust returns the second | exact point-to-polygon distance. State the tie rule |
| M9 [P] | mesh.rs:887 `find_path_partial` | the fallback search leaves out `* neighbor.cost` | `cost` is the "traversal cost multiplier", and every sibling search charges it | a cost-100 polygon is crossed as if it cost 1 whenever the goal is unreachable or off the mesh, and is avoided when it is reachable | charge it |
| M10 [M] | mesh3d.rs:66-77 `contains_point_projected` | drops the normal's largest axis, which moves the point along that axis | :50 "Project a 3D point onto this polygon's plane" | Ramp y = x over [0,10]², point (8,11,5), 3 above it: Rust **false**; its foot is (9.5,9.5,5), inside, and it is over the ramp in XZ. Same at slope 1.2 and for (9.5,10.5,5). **45° itself drops X** (tie goes to X first), so anyone above a ≥45° ramp is tested sideways and `find_poly_at`/`find_path` give `None` | project orthogonally (f64), then drop the axis. For an agent standing **above** a ramp, the vertical (XZ) test is what `snap_to_surface` uses; the two differ. **Decision**; the text says plane |
| M11 [M] | mesh.rs:36 `centroid`, mesh3d.rs:28 | mean of the vertices | "Compute the centroid of this polygon" | 10×10 square with 3 collinear vertices on the right side: (**7.143**, 5), truth (5,5). Trapezoid (0,0),(10,0),(6,10),(4,10): (5,**5**), truth (5,**3.889**). It feeds every A* cost, carving, tiled costs and fallback paths | the area centroid, translated, f64; vertex mean only for zero area. **Changes path choices**, so the maintainer should see it |
| M12 [P] | mesh.rs:1608 `rebuild_blocked` | centroid in shape | :1507 "Marks polygons as blocked when obstacles **overlap** them"; :1556 says centroid | [0,10]², circle at (2,2) r = 2.8: not blocked (18 > 7.84); a path along y = 2 crosses the whole obstacle | **The two texts disagree.** True overlap (disc/rect against convex polygon) is the safe reading, but it blocks a large polygon for a small obstacle. **Decision** |
| M13 [M] | smooth.rs:189,210 `funnel_portals` | pushes a new apex even when it equals the last | a path | **Consecutive duplicate waypoints** in 20 % of 3-triangle sleeves and 78 % of 12-triangle ones. Portals s=(−7,2); (0,4)/(0,−7); (0,4)/(4,12); (0,21)/(4,12); g=(12,17) give (−7,2),(0,4),**(0,4)**,(4,12),(12,17). Length is right; a follower gets a zero-length leg | push only if different |
| M14 [M] | tiled.rs:178 `world_to_tile` | `floor(fl(pos/size))` | the tile holding the position | Not consistent with the tiles' own f32 origins: within 1 ulp of a border, 1,542 of 59,997 positions (size 0.1), 4,981 (3.3), 2,944 (10.1) get a local coordinate outside [0,size), hence `None` | divide in f64, then correct by comparing with the origins, computed in f64 |
| M15 [P] | tiled.rs:339 `find_path` | half-open tiles over closed polygons | boundary is inside | Only tile (0,0) of size 10 loaded: (10,5) is on its polygon, but maps to tile 1: `None` | when the position is on a tile border, try the neighbour too |

### 1b. Wrong far from the origin, or on long edges

| # | Where | Measured | Accurate form |
|---|---|---|---|
| M16 [M] | Untranslated f32 shoelace: mesh.rs:1461 `signed_area`, :1670 `polygon_area`, smooth.rs:268 `poly_area2`, triangulate.rs:67 `signed_area_of` | 2A of a unit square, truth 2: **0** at 10⁴ and 10⁵, **−131072** at 10⁶. Random triangles 1–2 across: mean area error 6.5 % at 10³; wrong sign 4.3 % at 3·10³ and **18.8 %** at 10⁴, zero in another 33 % and 54 % | subtract the first vertex, f64: at most 1.3e-15 relative for offsets 0 to 10⁶ |
| ↳ a | `erode_poly` drops the polygon | a 2.83-wide square, r = 0.25: gone in **15.5 %** at 10⁴, 71 % at 3·10⁴, 76 % at 10⁵ | |
| ↳ b | `find_shared_edge` swaps left and right, so the funnel turns at the **wrong corner** | unit squares: swapped in **17.4 %** at 10⁴, 30 % at 3·10⁴. One swap turns (0,0),(10,5),(20,0) into (0,0),(10,**10**),(20,0) | |
| ↳ c | `triangulate` takes CCW for CW, finds no ears, returns a partial list silently; `bake` gives a broken mesh | L of 2×2 units at 10⁴: partial **16 %**, disconnected 9 %. 20×20 at 10⁵: 19 %, 13 %. 10-vertex star of radius 1 at 10⁴: 25 % | |
| ↳ d | `random_point` weights polygons by noise | unit square at 10⁴ has weight 0 | |
| M17 [M] | mesh.rs:1439 `edge_overlap`: absolute 1e-4 against an f32 perpendicular distance | Two polygons with the **same two vertices**: edge not recognised in **15.6 %** at length 3,000, **25.5 %** at 10,000 (0 at ≤ 1,000). E.g. (181.08553,249.53543)–(−2587.1389,−906.72266). `extract_portals` is then `None`, the corridor falls back to centroids, erosion treats the portal as a wall | f64; identical vertices match first |
| M18 [M] | mesh.rs:1457: returns `a0 + dir·len` for the far end | up to 2.6e-5 from the shared vertex at 100, 8.6e-4 at 3,000 | return the vertex itself when the overlap ends on one |
| M19 [M] | tiled.rs:546: both centroids moved to world space before subtracting (the comment at :515 wants it exact far from 0) | size-10 tiles: cost wrong by 0.0012 at world 10⁴, 0.0093 at 10⁵, **0.076** at 10⁶; size 100 at 10⁷: 1.2 | local centroids plus `tile_size`, in f64 |

### 1c. Wrong at small scale: absolute thresholds

| # | Where | Measured | Accurate form |
|---|---|---|---|
| M20 [M] | triangulate.rs:161 `denom.abs() < f32::EPSILON` in `point_in_triangle`: denom is (2·area)², so a triangle under **1.7e-4** contains nothing | (0,0),(1,0),(1,1),(.6,.5),(0,1) × 0.01: triangles cover **1.667×** the polygon. Random 10-vertex stars, total area wrong by > 0.1 %: 0.3 % at radius 0.1, **24 %** at 0.03, **54 %** at 0.01 | three orientation signs in f64, no threshold |
| M21 [M] | triangulate.rs:334 `is_convex` accepts cross ≥ −1.19e-7 | a reflex quad of size 2e-4 is merged into one "convex" polygon | sign in f64, ≥ 0 |
| M22 [M] | mesh.rs:1747 `closest_point_on_segment`: `len² < 1.19e-7` returns `a` | segment (0,0)–(3.4e-4,0), p = (1,0): (0,0); truth (3.4e-4,0) | test `len² == 0` |
| M23 [M] | mesh.rs:405,1758,419 `raycast`: `length < EPS`, `\|denom\| < EPS`, `t > EPS` | direction (1.1e-7,0): `None`. A 1e-7 square from its centre: `None` | zero tests; scale does not matter in f64 |
| M24 [M] | mesh.rs:1373,1404 (2A), :930, mesh3d.rs:369 | a 3.4e-4 square vanishes in erosion and `random_point` is `None`; its text says "zero total area" | `== 0` |
| M25 [M] | smooth.rs:67 `funnel_smooth`: `len1·len2 > EPS` | a **right angle** with 3e-4 legs is dropped (kept at scale 1) | compare without dividing: `cross² > s²·l1²·l2²`, f64 |
| M26 [M] | mesh.rs:1443,1454: edges ≤ 1e-4 never overlap; parallel edges 9e-5 apart do | as stated | document as a world-unit tolerance, or make it relative |

### 1d. Extremes, NaN and infinity

| # | Where | Value | Truth |
|---|---|---|---|
| M27 [M] | mesh.rs:404 `raycast`, direction (1e20,0) | f32 length² overflows: `None` | (10,5); f64 cures it. (inf,0) has no direction: refuse |
| M28 [M] | mesh.rs:367-394 `closest_point`, (1e20,5) or (inf,5) | distance is inf, never `< inf`: returns the **query point**, off the mesh. Also for a mesh whose polygons have no vertices, and NaN in | (10,5); refuse non-finite |
| M29 [P] | NaN costs. `f32::max(NaN, x)` is x | `set_poly_cost(NaN)` → 1.19e-7, `add_link` → **0**, `LayerConnection` → **0**, `find_path_with_costs` multiplier → **0**: NaN makes a route **free**. `NavPoly.cost` NaN in `find_path`: unreachable | one rule: refuse NaN |

### 1e. What 1.1.0's own tests pin

Only **M5** is asserted directly: `portal_shrink_narrow_collapses` wants the midpoint. The tests I read for the others
hold under either reading: the centroid, carver and `bake_l_shape` tests use squares, obstacles and points where both
agree, and the radius tests assert only `len() >= 2`. `erode_keeps_portal_edges_connected` (the mesh of M2) also wants
every segment midpoint of the radius-0 path on the eroded mesh, so a new erosion must keep the result connected.

## 2. Order dependence

1. **`merge_convex` (triangulate.rs:214) follows `HashMap` key order**, and std's hasher is seeded per map. So
   `NavMesh::bake` and `merge_convex` can differ **between two calls on one input**. [M] 400 shuffles: plus shape → 20
   lists, **4 different decompositions, 3 or 4 polygons**; comb → 6 lists; 12-gon → 9 lists of one polygon (start vertex
   differs); square and L → 1. Visible in ids, vertex order, centroids, neighbours, `to_bytes`, JSON, every later path.
   *Specify:* scan edges by ascending (min, max) vertex index, restart after each merge, as Rust does.
2. **`bake` neighbours** (mesh.rs:306): values in `HashMap` order, but then sorted and deduplicated. Good.
3. **A\* ties.** `MeshNode`, `MeshNode3D`, `TileNode`, multilayer's `N`: `Ord` is reversed `partial_cmp` of f only, NaN
   → Equal. Ties are **not total**; std's heap then decides. Order is deterministic but not FIFO: seven equal pushes
   A..G pop as A C F G E B D (heap modelled from memory of std, its source is not on this host). On a uniform 4×4 grid
   of squares std returns 0,1,5,6,10,**14**,15 and (f, id) or (f, FIFO) return 0,1,5,6,10,**11**,15. Equal cost,
   different path. *Specify:* (f, then insertion number). Only cost can be held to Rust.
   A NaN f (infinite distance × 0 scale) compares Equal to all: refuse non-finite vertices.
4. **First match wins**, all visible: `find_poly_at` (shared edges, overlaps), filtered/carved/layer lookups,
   `sample_height`, `closest_point` (strict `<`), `raycast`, `find_shared_edge`, `snap_to_surface` (`min_by`: first),
   3D `find_poly_at` (strict `<`). Keep: mesh order.
5. **Relaxation is strict `<`**, so among equal g the first parent stays. Neighbour list order is then visible.
6. **tiled**: keys sorted by (x, y) with `sort_unstable`, keys distinct: good. But `connections` keep history order after
   `rebuild_tile_connections` (dropped, then appended Right, Left, Top, Bottom), which differs from a full
   `rebuild_connections`: ties and JSON depend on load history. *Specify:* keep sorted.
7. **multilayer**: search sorts layers. But **JSON writes `layers` in `HashMap` order** (derived), so bytes vary. Sort.
8. `OffMeshLinkRegistry::remove_link` is `swap_remove`: the last link takes the hole. Visible in `links()` and ties.

## 3. Surface

All derive `Debug, Clone, Serialize, Deserialize` unless noted; `C` = Copy, `K` = PartialEq+Eq+Hash, `D` = Default.

**mesh**: `NavPolyId(pub u32)` C K · `NavPoly {id, vertices: Vec<Vec2>, neighbors: Vec<NavPolyId>, cost: f32, layer: u32}`
`centroid()→Vec2`, `contains_point(Vec2)→bool` · `AreaCostMultiplier {multipliers: Vec<(NavPolyId,f32)>}` (private) D
`new, set(id,f32), get(id)→f32` · `NavQueryFilter {exclude, include_only}` (private) D `new, exclude, remove_exclude,
set_include_only(Vec), clear_include_only, allows(id)→bool, clear` · `NavMesh {polys; min_cost}` (private) D: `new, bake(&[Vec2]),
add_poly, polys()→&[NavPoly], get_poly(id)→Option<&NavPoly>, find_poly_at(Vec2)→Option<NavPolyId>,
closest_point(Vec2)→Option<Vec2>, raycast(origin,dir)→Option<Vec2>, set_poly_cost(id,f32), poly_count, to_bytes→Vec<u8>,
from_bytes(&[u8])→Option<Self>, random_point(rng,u,v)→Option<Vec2>`, and, all `(start, goal, …)→Option<Vec<NavPolyId>>`:
`find_path, find_path_with_costs(&AreaCostMultiplier), find_path_with_links(&OffMeshLinkRegistry),
find_path_filtered(&NavQueryFilter), find_path_partial, find_path_carved(&ObstacleCarver), find_path_on_layers(&[u32])` ·
`erode_navmesh(&NavMesh, f32)→NavMesh` · `CarvedObstacleId(pub u32)` C K · `CarveShape` C non_exhaustive `Circle{center,radius} |
Rect{min,max}` · `CarvedObstacle {id, shape}` C · `ObstacleCarver {blocked, obstacles, next_id}` (private) D `new,
add_obstacle(&mesh,shape)→id, remove_obstacle(&mesh,id)→bool, is_blocked, blocked_polys, obstacles, obstacle_count, clear`

**mesh3d**: `NavPoly3D {id, vertices: Vec<Vec3>, neighbors, cost}` (no layer) `centroid, normal, contains_point_projected` ·
`NavMesh3D {polys; min_cost}` D `new, add_poly, polys, poly_count, get_poly, find_poly_at, find_path, sample_height(x,z),
snap_to_surface(Vec3), random_point(rng,u,v), to_bytes, from_bytes`

**tiled**: `TileCoord {x,y: i32}` C K `new` · `GlobalPolyId {tile, local}` C K · `NavTile {mesh, origin}` · `TiledNavMesh
{tile_size, tiles, connections; index}` (private) `new(f32), tile_size, tile_count, world_to_tile, load_tile, unload_tile→bool,
has_tile, get_tile, rebake_tile(coord,&[Vec2]), rebuild_tile_connections, rebuild_connections, find_path→Option<Vec<Vec2>>`

**multilayer**: `LayerId(pub u32)` C K · `LayeredPolyId {layer, poly}` C K · `LayerConnection {from, to, cost, bidirectional}` C ·
`MultiLayerNavMesh {layers, connections}` (private) D `new, add_layer, remove_layer→bool, get_layer, layer_count,
add_connection, connections, find_path(LayerId,Vec2,LayerId,Vec2)→Option<Vec<LayeredPolyId>>`

**offmesh**: `LinkType` C K non_exhaustive `Jump Ladder Teleport Door Custom` · `OffMeshLinkId(pub u32)` C K · `OffMeshLink {id, start,
end, start_poly, end_poly, cost, bidirectional, link_type, enabled}` · `OffMeshLinkDesc` (same less `id`, `enabled`) ·
`OffMeshLinkRegistry {links, next_id}` (private) D `new, add_link(Desc)→id, remove_link→Option<OffMeshLink>, set_enabled,
get_link, links, links_from_poly→Vec<&OffMeshLink>, link_count`

**corridor**: `PathCorridor {polys, position, goal, current_idx}` (private) `new(Vec,pos,goal)→Option, find(&mesh,pos,goal)→Option,
polys, position, goal, current_index, remaining_polys, is_at_end, move_position(&mesh,Vec2), trim_passed, replan(&mesh)→bool,
replan_local(&mesh,usize)→bool, smooth_path(&mesh,f32)→Vec<Vec2>, set_goal(&mesh,Vec2)→bool`

**smooth**: `Portal {left, right}` C · `funnel_smooth(&[Vec2])→Vec<Vec2>` · `extract_portals(&mesh,&[NavPolyId],start,goal)→Option<Vec<Portal>>` ·
`funnel_portals(&[Portal],f32)→Vec<Vec2>`. **triangulate**: `triangulate(&[Vec2])→Vec<(usize,usize,usize)>`, `triangulate_points(&[Vec2])→Vec<[Vec2;3]>`,
`merge_convex(&[Vec2],&[(usize,usize,usize)])→Vec<Vec<usize>>`

**Custom serde**
- `NavMesh`, `NavMesh3D`: write `{"polys":[…]}`; `min_cost` skipped and rebuilt on load. No check that id = index.
- `TiledNavMesh`: `tiles` is an **array of [coord, tile]** sorted by (x, y); `index` skipped and rebuilt. Duplicate
  coordinates on load: the last wins. Connection `cost` is trusted as read.
- `PathCorridor`: `current_idx` clamped to the last polygon on load.
- `MultiLayerNavMesh`: `layers` is a JSON **object** with the layer number as a string key, unsorted.
- No `serde(default)` anywhere: `layer` is required in JSON (binary version 1 reads it as 0).

**Caches:** `min_cost` (both meshes), `QueryIndex {links, h_scale}`, `ObstacleCarver.blocked`. No interior mutability.
`blocked` goes stale when the mesh changes and is refreshed only by add/remove.

**Binary.** `RNAV`, little-endian: version u32 (writes 2, reads 1 and 2), count; per polygon id, nv, nv×(x,y), nn, nn×u32,
cost, layer (v2). `RNV3`: version 1 only, (x,y,z), no layer. Counts are checked against the bytes left, at 20 or 16
(`RNV3`: 16) bytes a polygon, before allocation. **Trailing bytes are accepted**; ids, NaN and costs are not checked.

## 4. Notes for the porter

- **Ids are indices.** `get_poly(id)` is `polys[id]` and `None` unless the stored id matches. Duplicate or shifted ids are
  unreachable, never a fault.
- **Six copies of one A\***: `find_path` and its costs, links, filtered, carved and layers forms differ only in the edge cost
  and one predicate. One core with a mode will do. g, parent, closed are dense arrays of n; the heap has no decrease-key:
  stale entries are skipped by `closed`. No iteration cap.
- Edge cost = centroid distance × cost of the polygon **entered**. The start polygon's cost is never charged, so a path and its
  reverse differ. Start and goal positions do not enter g.
- Heuristic = distance to the goal's centroid × min(1, min_cost), ≥ 0; × min multiplier in [0,1]; with links, also ≤ cost/distance
  of every **enabled** link, recomputed per call. Partial search: to the goal **point**, scale 1.
- Costs: `set_poly_cost` floors at 1.19e-7; `add_link` at 0. `add_poly` takes anything. A negative cost makes `find_path`
  relax negative edges with a closed set (not optimal); the costs form and multilayer clamp at 0.
- `erode_navmesh`: r ≤ 0 or NaN returns a clone. Clip order = edge order. Dedup at distance² < 1e-12; drop at < 3 vertices.
  Survivors renumbered.
- `triangulate`: drop duplicates at distance² ≤ 1e-12 (1e-6 apart); reverse if CW; ear loop from index 0, **stay** on the slot
  after a clip, wrap to 0; cap = n². **On the cap it returns what it has, with no sign of failure.** Collinear vertices
  are never ears (cross ≤ 0) and block by the closed containment test. Output: n − 2 triangles when whole.
- `merge_convex`: O(edges) rescan per merge, quadratic. Merged polygon starts after the shared edge in A and ends with its
  second vertex.
- Funnel: ≤ 0 and ≥ 0 sides, restart at apex + 1. Apex equality 1e-5 absolute. `portals[0].left` is the start,
  `portals[n-1].left` the goal. Radius ≤ 1.19e-7 or NaN: no shrinking.
- `funnel_smooth`: keeps a point when sin > 0.26 or cos < 0 (about 15.07°), measured from the last **kept** point.
- `random_point`: cumulative ≥ target, zero areas skipped, last positive as fallback; `u` picks the fan triangle and is rescaled;
  u + v > 1 reflects. 2D allocates nothing; 3D allocates a Vec of areas.
- Tiled: border tolerance 5 % of tile size **per side**, strict `<`, snapped, then `edge_overlap`. 4 neighbours; i32 edges
  checked. A\* keeps visits in a `HashMap`. `load_tile` drops old connections but makes none. Same tile: local search
  first, the global graph only if that fails, so a cheaper way through a neighbour tile is not taken (documented).
  Multilayer does the same, and rebuilds all nodes and adjacency **on each call**.
- Corridor: `move_position` scans forward from the current index, then back. Failed `set_goal` leaves the **new** goal with
  the **old** polygons. `smooth_path` falls back to centroids when a portal is missing, which includes every off-mesh link.
- Closures, iterators: `heights_at` and `iter_from_poly` return iterators; `fan_area`, `layer_ok`, `h`, `is_closed` are
  closures over locals; `chunk_by` groups border edges. No generics in the public API.

## 5. Suspected, checked, good

**Not conflicts by the text, but worth a decision**
- An off-mesh link's `start` and `end` are never read by any search: the walk to the link is free. [P] Start (1,5) in
  [0,100]×[0,10], link at (99,5) cost 1: g = 1, the walk is 98. Nor does the path say which link it used.
- `raycast` also stops at portals between polygons; the text says "a navmesh polygon edge".
- `funnel_smooth` does not look at walls: a 14.5° turn with 100-unit legs drops a waypoint 12.8 off the new line [M]. Documented as
  simplified, but its sentence "where a direct line of sight exists" is not tested by anything.
- `random_point` can return a point its own polygon excludes by rounding (24 % when u, v are put on an edge) [M].

**Unmeasured**
- `replan_local` can splice a local path through polygons of the tail ([9,3,2] + [2,3,4] → 3 twice), so the path doubles back.
- A carver's blocked list, or links, used after `erode_navmesh` renumbered (documented).
- `next_id += 1` overflow: panics in debug, wraps in release.
- Keyhole polygons (a hole joined by a bridge): one tried gave **0 triangles**, silently. Outside "simple polygon".
- A negative circle radius carves as |r|.

**Checked and good**
- The funnel **algorithm**: 24,000 random sleeves (3 to 40 triangles, integer coordinates, so no rounding) against an exact
  Lee–Preparata funnel, itself checked by convex minimisation to 8e-8: **never longer, never outside**. In f32 on real
  coordinates: good to 10⁴; at 10⁵ 0.08 % longer (up to 4.6 %); at 10⁶ 0.3 % (up to 55 %) and 0.7 % cut the corner.
- A\* is optimal on its own graph: 600 random 9×9 meshes with costs 0.01 to 10, worst excess 4e-16. The heuristic is
  consistent with costs under 1 (by reading; the link bound too, up to a rounding of cost/distance).
- `triangulate` at scale 1 to 10 near the origin: 600 random stars, area exact, no flipped triangle. Bake of a 12-gon and two
  L shapes: whole and connected. With 9 nearly collinear edge points: 3.8 % come back short, only slivers lost.
- 3D height (Newell, untranslated): mean error 3e-4, max 3.3e-3 at 10⁴, where 1 ulp is 9.8e-4; max 0.046 at 10⁵ (6 ulp).
  Mostly the inputs' own spread, so **not listed as a conflict**; f64 with translation is free.
- `closest_point` in general position: at most 1.4e-5 at coordinates ≤ 100. At t = 1 it misses the vertex by an ulp in 29 %.
- Vertex mean in f32: within 1.6 ulp at 10⁴. Mesh3D find_path's 3D distance is admissible on slopes. Binary size guards hold.
