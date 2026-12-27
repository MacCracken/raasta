# Using raasta

[Migrating from 1.x](migration-2.0.md#getting-the-library) has the manifest, and says how names, results and memory work. In short: call a record's `_init` once, check the code
that a function returns, and `_drop` what you made. The [examples](../examples/) are whole programs.

## Paths over a grid

| Algorithm | Function | Good for |
|---|---|---|
| A\* | `raasta_nav_grid_find_path` | anything; cells may have costs |
| Jump point search | `raasta_nav_grid_find_path_jps` | large open grids whose cells all cost 1. On others it is A\* |
| Theta\*, Lazy Theta\* | `raasta_nav_grid_find_path_theta`, `_lazy_theta` | straight ways at any angle; the lazy one looks along fewer lines |
| Bidirectional, fringe | `raasta_nav_grid_find_path_bidirectional`, `_fringe` | the same least cost by another order of work |
| Weighted A\* | `raasta_nav_grid_find_path_weighted` | a path that may cost up to `weight` times the least, sooner |
| Partial | `raasta_nav_grid_find_path_partial` | the nearest cell that can be reached, when the goal cannot |
| Flow field | `raasta_nav_grid_flow_field` | many agents with one goal: a step for each cell |
| D\* Lite | `raasta_dstar_lite_*` | a map that changes under an agent on its way |
| HPA\* | `raasta_abstract_graph_*` | many paths over a large map that seldom changes |
| Influence map | `raasta_influence_map_*` | danger, scent or worth, spread over cells |

```cyrius
var grid: RaastaNavGrid;
var path: RaastaBuf;
raasta_nav_grid_init(&grid, 0);
raasta_buf_init(&path, 0);
if (raasta_nav_grid_new(&grid, 100, 100, 1.0) != RAASTA_ERR_NONE) { return 1; }

# Closed areas
var pond: HVec2f;
pond.x = 50.0;
pond.y = 50.0;
raasta_nav_grid_block_rect(&grid, 10, 10, 20, 20);
raasta_nav_grid_block_circle(&grid, &pond, 5.0);

# A swamp. 1 is the usual cost, and an infinite one is as good as a wall.
raasta_nav_grid_set_cost_rect(&grid, 30, 30, 40, 40, 3.0);

var start = RaastaGridPos { 0, 0 };
var goal = RaastaGridPos { 99, 99 };
if (raasta_nav_grid_find_path(&grid, &start, &goal, &path, 0) != RAASTA_ERR_NONE) { return 1; }
if (path.len == 0) { return 1; }           # there is no path
raasta_buf_drop(&path);                    # RaastaGridPos records until then
raasta_nav_grid_drop(&grid);
```

A search takes its memory anew each time. `RaastaGridPathQuery` keeps it from one call of A\* to the next.

### A search over several frames

```cyrius
var grid: RaastaNavGrid;
var search: RaastaIncrementalGridPath;
var path: RaastaBuf;
var start = RaastaGridPos { 0, 0 };
var goal = RaastaGridPos { 63, 63 };
raasta_nav_grid_init(&grid, 0);
raasta_incremental_grid_path_init(&search, 0);
raasta_buf_init(&path, 0);
if (raasta_nav_grid_new(&grid, 64, 64, 1.0) != RAASTA_ERR_NONE) { return 1; }
if (raasta_incremental_grid_path_new(&search, &grid, &start, &goal, 0) != RAASTA_ERR_NONE) { return 1; }

# Each frame: a hundred cells at most
var status = RAASTA_INCREMENTAL_STATUS_IN_PROGRESS;
while (status == RAASTA_INCREMENTAL_STATUS_IN_PROGRESS) {
    if (raasta_incremental_grid_path_step(&search, &grid, 100, &status, 0) != RAASTA_ERR_NONE) { return 1; }
}
if (status != RAASTA_INCREMENTAL_STATUS_FOUND) { return 1; }
if (raasta_incremental_grid_path_path(&search, &path, 0) != RAASTA_ERR_NONE) { return 1; }
raasta_buf_drop(&path);
raasta_incremental_grid_path_drop(&search);
raasta_nav_grid_drop(&grid);
```

`RaastaPathBatcher` does so for many requests with priorities, and shares one budget among them.

### Many at once

With `dist/raasta-parallel.cyr` in place of `dist/raasta.cyr`:

```cyrius
var grid: RaastaNavGrid;
var paths: RaastaBuf;
var asked: i32[16];                        # four requests: from x, y to x, y
raasta_nav_grid_init(&grid, 0);
raasta_buf_init(&paths, 0);
if (raasta_nav_grid_new(&grid, 50, 50, 1.0) != RAASTA_ERR_NONE) { return 1; }
for (var k = 0; k < 4; k += 1) {
    asked[4 * k] = k;
    asked[4 * k + 1] = 0;
    asked[4 * k + 2] = 49;
    asked[4 * k + 3] = 49;
}
if (raasta_find_paths_parallel(&grid, &asked, 4, 2, &paths, 0) != RAASTA_ERR_NONE) { return 1; }       # by two threads
for (var k = 0; k < paths.len; k += 1) {
    var one = paths.ptr + k * sizeof(RaastaBuf);           # the k-th request's path, a RaastaBuf
    if (load64(one + offsetof(RaastaBuf, len)) == 0) { return 1; }
}
raasta_paths_drop(&paths);
raasta_nav_grid_drop(&grid);
```

## Meshes

### From an outline

The [navmesh example](../examples/navmesh.cyr) bakes one, finds a path and stores the mesh. `raasta_nav_mesh_add_poly` builds one by hand. An outline that crosses itself is refused.

The path is the polygons' ids. For the waypoints, a corridor and its string:

```cyrius
var mesh: RaastaNavMesh;
var corridor: RaastaPathCorridor;
var way: RaastaBuf;
var outline: f32[8];
var from: HVec2f;
var to: HVec2f;
var found = 0;
var clearance: f32 = 0.0;
raasta_nav_mesh_init(&mesh, 0);
raasta_path_corridor_init(&corridor, 0);
raasta_buf_init(&way, 0);
outline[0] = 0.0;
outline[1] = 0.0;
outline[2] = 100.0;
outline[3] = 0.0;
outline[4] = 100.0;
outline[5] = 100.0;
outline[6] = 0.0;
outline[7] = 100.0;
from.x = 5.0;
from.y = 5.0;
to.x = 95.0;
to.y = 95.0;
if (raasta_nav_mesh_bake(&mesh, &outline, 4, 0) != RAASTA_ERR_NONE) { return 1; }
if (raasta_path_corridor_find(&corridor, &mesh, &from, &to, &found, 0) != RAASTA_ERR_NONE) { return 1; }
if (found == 0) { return 1; }

# For an agent half a metre wide. The clearance that is really kept is less where there is no room.
if (raasta_path_corridor_smooth_path(&corridor, &mesh, 0.5, &way, &clearance, 0) != RAASTA_ERR_NONE) { return 1; }
if (way.len != 2 || clearance != 0.5) { return 1; }        # HVec2f records
raasta_buf_drop(&way);
raasta_path_corridor_drop(&corridor);
raasta_nav_mesh_drop(&mesh);
```

### From the triangles of a scene

```cyrius
# Floors face up: counter-clockwise seen from above, so that (b - a) x (c - a) points along +y.
var mesh: RaastaNavMesh;
var config: RaastaHeightfieldConfig;
var scene: f32[18];                        # two triangles, three corners each, x, y and z
memset(&scene, 0, 72);
scene[3] = 40.0;                           # (0, 0, 0), (40, 0, 40), (40, 0, 0)
scene[5] = 40.0;
scene[6] = 40.0;
scene[14] = 40.0;                          # (0, 0, 0), (0, 0, 40), (40, 0, 40)
scene[15] = 40.0;
scene[17] = 40.0;
raasta_nav_mesh_init(&mesh, 0);
raasta_heightfield_config_default(&config);
config.max_climb = 0.4;                    # the highest step between cells beside each other
if (raasta_bake_navmesh_from_geometry(&mesh, &scene, 2, &config, 0) != RAASTA_ERR_NONE) { return 1; }
if (raasta_nav_mesh_poly_count(&mesh) == 0) { return 1; }
raasta_nav_mesh_drop(&mesh);
```

Walls and steep faces block the cells that they pass through. A step is climbed when it is no higher than `max_climb`, so the top of a box is not reached from the floor unless a ramp or stairs lead there. The mesh is flat:
each cell keeps one surface, the lowest that can be walked. Only what faces up is ground, so ceilings never are, and neither is a floor that is wound the wrong way round: with `-D RAASTA_LOGGING` the baker warns
when every slope that could be walked faces down.

### Round colliders

```cyrius
var mesh: RaastaNavMesh;
var config: RaastaColliderNavConfig;
var pillar: RaastaColliderShape;
var low: HVec2f;
var high: HVec2f;
var middle: HVec2f;
low.x = 0.0;
low.y = 0.0;
high.x = 40.0;
high.y = 40.0;
middle.x = 20.0;
middle.y = 20.0;
raasta_nav_mesh_init(&mesh, 0);
raasta_collider_nav_config_default(&config);
raasta_collider_shape_init(&pillar, 0);
raasta_collider_shape_circle(&pillar, &middle, 5.0);
if (raasta_navmesh_from_colliders_rect(&mesh, &low, &high, &pillar, 1, &config, 0) != RAASTA_ERR_NONE) { return 1; }
raasta_collider_shape_drop(&pillar);
raasta_nav_mesh_drop(&mesh);
```

A cell is ground when no collider touches it. A door that is hardly wider than a cell may close: make `cell_size` smaller.

## Agents

The [steering](../examples/steering.cyr) and [rvo_crowd](../examples/rvo_crowd.cyr) examples show single behaviours, several made one, and a group that keeps clear of each other. `RaastaAgent` follows a path past
obstacles by itself, and `RaastaFormation` gives each of a group its place round a leader.

Two agents that come exactly head on stop face to face, for neither has a side to choose. A hundredth of a degree is enough for them to pass.

## Storing

Every type has `_to_json` and `_from_json`, and a navmesh `raasta_nav_mesh_to_bytes` and `_from_bytes` too. What is read is checked, and a document or bytes that are not sound are refused with `RAASTA_ERR_DESERIALIZE`,
without a change to the record.

## Showing

`RaastaDebugDraw` collects coloured lines and points of meshes, paths, flow fields and grids. `RaastaNavMeshWireframe`, `RaastaPathVisualization`, `RaastaFlowFieldVisualization`, `RaastaCrowdVisualization` and
`RaastaHpaOverlay` are records that a renderer such as soorat takes as they are.
