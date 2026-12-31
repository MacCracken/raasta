# Using raasta

[Migrating from 1.x](migration-2.0.md#getting-the-library) has the manifest, and says how names, results and memory work. In short: call a record's `_init` once, check the code
that a function returns, and `_drop` what you made. The [examples](../examples/) are whole programs.

## Paths over a grid

| Algorithm | Function | Good for |
|---|---|---|
| A\* | `raasta_nav_grid_find_path` | anything; cells may have costs |
| Jump point search | `raasta_nav_grid_find_path_jps` | cells that all cost 1, where walls make rooms or corridors (about half of A\*'s time or less, half to two thirds in corridors one cell wide), or where one cell in a hundred or more is closed (about half to four fifths between cells taken at random; to a far goal on a large grid it can be as long as A\*). Where all is open, only a goal that is far away and far off the start's row, column and diagonals. With just a few single cells closed, no grid of more than some 400 cells a side. Where a cell does not cost 1, or steps may not be diagonal, it is A\* |
| Theta\*, Lazy Theta\* | `raasta_nav_grid_find_path_theta`, `_lazy_theta` | straight ways at any angle; the lazy one looks along fewer lines |
| Bidirectional, fringe | `raasta_nav_grid_find_path_bidirectional`, `_fringe` | paths that cost as little as A\*'s, mostly for more work, and for fringe search far more where costs differ. They are there because 1.x has them |
| Weighted A\* | `raasta_nav_grid_find_path_weighted` | a path that may cost up to `weight` times the least, sooner |
| Partial | `raasta_nav_grid_find_path_partial` | the nearest cell that can be reached, when the goal cannot |
| Flow field | `raasta_nav_grid_flow_field` | many agents with one goal: a step for each cell |
| D\* Lite | `raasta_dstar_lite_*` | a map that changes under an agent on its way. For the next step or the path `raasta_dstar_lite_compute_path_lazy` is enough, and where the map changes often it is many times as fast as `raasta_dstar_lite_compute_path` |
| HPA\* | `raasta_abstract_graph_*` | many paths over a large map that seldom changes. They are good ones, not always the cheapest. Make the clusters and the graph again after a change: over an old graph a path is legal, but it can be many times as dear, and take many times as long to find |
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

# A swamp. 1 is the usual cost. No path enters a cell of infinite cost, but one may pass between two that touch at a
# corner, and sight goes through them: a wall is made of closed cells.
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

Each thread takes room for a stack and for a search of its own. After `RAASTA_ERR_OUT_OF_MEMORY` ask again with one, which needs the least.

## Meshes

### From an outline

The [navmesh example](../examples/navmesh.cyr) bakes one, finds a path and stores the mesh. `raasta_nav_mesh_add_poly` builds one by hand.

Give a simple outline. One that crosses or touches itself so that it cannot be cut is refused with `RAASTA_ERR_INVALID_PARAMETER`, but some that cross
themselves are not noticed, and bake into polygons that overlap.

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

# For an agent with a radius of 0.5, so one wide. The clearance that is really kept is less where there is no room.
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

The mesh is flat: each cell keeps one surface, the lowest that can be walked. So a floor that goes on beneath a box in which an agent could stand hides the top of that box.
In the same way it hides a platform, a deck, a bridge or a ramp, wherever an agent has enough air beneath them, and nobody gets over. With the default settings that begins at an underside 2.0 above the floor, or up to 0.2 higher. Cut the floor out beneath
what is to be walked over, ramps too. Or hang a sheet that faces down under all of it: more than a voxel above the floor, lower than `agent_height`, and nowhere above a ramp.

Only what faces up is ground, so ceilings never
are, and neither is a floor that is wound the wrong way round: with `-D RAASTA_LOGGING` the baker warns when every slope that could be walked faces down.

A cell is ground when a surface that can be walked lies in it, if only in part, unless something in the same cell rises more than `max_climb` above the highest point that the surface has there, or hangs too low over it.
And one can step from a cell to the next when the highest points in them, of the ground and of what stands on it, are no more than `max_climb` apart. So on level ground nobody steps over an upright wall that is higher
than `max_climb`, however thin it is, and a lower one is a step, and is climbed. The top of a higher box is reached only where a ramp or stairs lead there.

Mind what follows from this. Smaller cells and lower voxels, `cell_size` and `cell_height`, make all of it less but the last.

- **Edges.** At the edge of a drop, where a floor ends or lower ground begins, `agent_radius` is kept from the first cell that has nothing of the floor in it. So up to one cell of it is lost along the edge, also on top
  of a box, and up to two in the corner of a square hole. With no radius the mesh stands out over the edge: by up to a cell where that runs along the grid, and by up to a cell's diagonal, 1.4 cells, where it does not.
  From the foot of an upright wall that is too high to climb the whole radius is kept, except beside a ramp or stairs that lead up within that distance.
- **Cracks and holes.** A crack, a pit or a hole in which no whole cell of the grid lies is not seen at all. The mesh goes straight across it, whatever the radius. One is sure to be seen when it is two cells across, or
  three where its sides do not run along the grid.
- **Steep slopes.** A slope steeper than `max_slope` is no ground, but the floor at its foot is, so up to as much of the radius is lost there as at an edge. More is lost where the floor goes on beneath the slope, as it
  does under an object that was set down on it, since what begins less than a voxel or two above a floor counts as standing on it: at most as far as the slope takes to rise by two voxels, in addition. With the default
  settings, whose radius is 2 cells, that makes up to 2.3 cells at 46° and 1.7 at 60°, and up to one more at a corner of the object. And a steep slope is walked over where one step leads from the cells at its foot to the top.
  With the default settings that is so nearly everywhere up to a height of 0.8 when the floor goes on beneath it, and in some places up to twice `max_climb` in either case, even if it leans by only a hundredth of a
  degree. Make the sides of what nobody is to climb upright, or more than twice as high as `max_climb`.
- **Ceilings.** The air above a floor goes from the highest point of the floor in a cell to the lower edge of the voxel in which the ceiling begins. So a ceiling may have to hang up to a voxel higher than `agent_height` over
  level ground, and over a slope higher still, by as much as that rises within one cell. A sheet that hangs no more than a voxel above a floor does not count, and leaves it ground.
- **Ramps.** A ramp of 45° whose corners are written in tenths is often steeper by a hair once they are f32s. So a slope that is over `max_slope` by less than 5·10⁻⁵ of a radian is walked too. Farther than some 1,000 from the origin that may not be enough: set `max_slope` a little higher there.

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

A cell is ground when its whole square lies inside the boundary and no collider, grown by `agent_radius`, reaches into it. So a wall blocks every cell that it reaches into, however thin it is. One without any thickness that
lies along a line of the grid closes the cells on both sides of it.

A door in a wall along the grid is open wherever it lies when it is two cells wide, and one in a slanted wall when it is three, with twice the `agent_radius` added. A narrower one may close: make `cell_size` smaller. With no
`agent_radius`, a passage between two walls without any thickness that both lie on lines of the grid needs three cells, for each of them closes the cell on its inner side too.

### A world in tiles

```cyrius
var world: RaastaTiledNavMesh;
var square: RaastaNavMesh;
var way: RaastaBuf;
var outline: f32[8];
var from: HVec2f;
var to: HVec2f;
raasta_tiled_nav_mesh_init(&world, 0);
raasta_nav_mesh_init(&square, 0);
raasta_buf_init(&way, 0);
memset(&outline, 0, 32);                   # a square of 32, which fills a tile. Each tile counts from its own corner
outline[2] = 32.0;
outline[4] = 32.0;
outline[5] = 32.0;
outline[7] = 32.0;
if (raasta_nav_mesh_bake(&square, &outline, 4, 0) != RAASTA_ERR_NONE) { return 1; }
if (raasta_tiled_nav_mesh_new(&world, 32.0) != RAASTA_ERR_NONE) { return 1; }
for (var k = 0; k < 9; k += 1) {
    var tile = RaastaTileCoord { 0, 0 };
    tile.x = k % 3;
    tile.y = k / 3;
    if (raasta_tiled_nav_mesh_load_tile(&world, &tile, &square, 0) != RAASTA_ERR_NONE) { return 1; }
}
if (raasta_tiled_nav_mesh_rebuild_connections(&world, 0) != RAASTA_ERR_NONE) { return 1; }     # once, for all of them

from.x = 1.0;
from.y = 1.0;
to.x = 95.0;
to.y = 95.0;
if (raasta_tiled_nav_mesh_find_path(&world, &from, &to, &way, 0) != RAASTA_ERR_NONE) { return 1; }
if (way.len != 5) { return 1; }            # HVec2f records: the middles of the polygons
raasta_buf_drop(&way);
raasta_nav_mesh_drop(&square);
raasta_tiled_nav_mesh_drop(&world);
```

No path leads from one tile into another until they are joined. `raasta_tiled_nav_mesh_rebuild_tile_connections` joins one that comes later. Every load, unload and join goes over all tiles that are loaded, so join many
at once, and unload what is far away.

## Agents

The [steering](../examples/steering.cyr) and [rvo_crowd](../examples/rvo_crowd.cyr) examples show single behaviours, several made one, and a group that keeps clear of each other. `RaastaAgent` follows a path past
the obstacles that you name at each tick, and `RaastaFormation` gives each of a group its place round a leader. An agent's `max_speed` has to be finite; an infinite `max_force` is no limit. But between rocks that lie close together an agent without that limit gets stuck some four times as often as one with a `max_force` a few times its `max_speed`.

Two agents that come head on along an axis, each the other's mirror image to the last bit, stop face to face, for neither has a side to choose. The least difference lets them pass, such as a hundredth of a degree for one
of them.

A path need not come from a search. `raasta_buf_append` puts waypoints from a file, or drawn by hand, into a list like those that raasta gives out:

```cyrius
var way: RaastaBuf;
var follower: RaastaPathFollower;
raasta_buf_init(&way, 0);
raasta_path_follower_init(&follower, 0);
for (var k = 0; k < 3; k += 1) {
    var at: HVec2f;
    at.x = 4.0 * f64_from(k);
    at.y = 1.0;
    if (raasta_buf_append(&way, &at, 1, sizeof(HVec2f), 0) != RAASTA_ERR_NONE) { return 1; }
}
if (raasta_path_follower_new(&follower, way.ptr, way.len, 0.5, 2.0, 0) != RAASTA_ERR_NONE) { return 1; }
if (raasta_path_follower_waypoint_count(&follower) != 3) { return 1; }
raasta_path_follower_drop(&follower);
raasta_buf_drop(&way);
```

A crowd looks 20 times its horizon far, and the more agents that are in sight, the longer a step takes. Where many stand close together set the field `rvo.neighbor_dist` to twice the greatest speed times the horizon, and two radii:
with 5,000 agents, one to a square metre, a step takes 0.18 s and not 3.6 s.

## Storing

Every record and enum that 1.1.0 serializes has `_to_json` and `_from_json`, and a navmesh, flat or in space, `_to_bytes` and `_from_bytes` too. The two simulations, D\* Lite, the search over several frames, the batcher and HPA\*'s
clusters and graph have none; the agents of a simulation can be stored one by one, with `raasta_rvo_agent_to_json`.

**`_to_json` and `_to_bytes` append to the buffer.** Set its `len` to 0 before it takes another document, also when it held a path: of two meshes behind each other `raasta_nav_mesh_from_bytes` reads the first without a word, and
`_from_json` refuses them.

What is no record of the type, is cut short, or has parts that do not fit together, such as a grid with too few costs, is refused with `RAASTA_ERR_DESERIALIZE`, and the record that it was for stays as it was. But neither form
has a checksum: a number that was changed on the way is read as it stands, unless it breaks one of these rules.

JSON has no infinity and no NaN: both are written as `null`. That is read as infinity where it is the cost of a cell, a voxel, a polygon, a link, a join or a connection, or a factor of `RaastaAreaCostMultiplier`, and refused in
the place of any other number, the costs of a `RaastaPathVisualization` among them. That a mesh's polygons are convex, and that the neighbours that they name are there, is not checked.

## Showing

`RaastaDebugDraw` collects coloured lines and points of meshes, paths, flow fields and grids. `RaastaNavMeshWireframe`, `RaastaPathVisualization`, `RaastaFlowFieldVisualization`, `RaastaCrowdVisualization` and
`RaastaHpaOverlay` are records that a renderer such as soorat takes as they are.
