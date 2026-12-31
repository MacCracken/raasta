# Raasta

**Raasta** (راستہ — Urdu/Hindi for "path/way/route") — navigation and pathfinding engine for the [AGNOS](https://github.com/MacCracken/agnosticos) ecosystem.

Built on [hisab](https://github.com/MacCracken/hisab) for math. Made for [kiran](https://github.com/MacCracken/kiran) (game engine), [joshua](https://github.com/MacCracken/joshua) (simulation), and [impetus](https://github.com/MacCracken/impetus) (physics).

## Status

**2.0.0 is the port of the Rust crate 1.1.0 to Cyrius.** It has every public item, test, benchmark and example of 1.1.0, but its conversions for impetus, jantu and pavan, which came with 2.1.0. Where 1.1.0 is not accurate, 2.0.0 is: [ADR 005](docs/adr/005-port-api-divergences.md) lists every difference, with how often it shows where that was measured. Answers are the same to the bit on x86_64, aarch64 and Windows.

2.0.1 repairs what an [audit](docs/audit/2026-12-27-audit-2.0.0.md) of 2.0.0 found; the [changelog](CHANGELOG.md) says which answers change. 2.1.0 puts raasta [beside other libraries](docs/guides/bridges.md): 1.1.0's conversions, and a bundle for programs that have impetus's bodies. Every function of 2.0.1 is there and gives the same bits. 2.1.1 adds `raasta_buf_append`, which puts a path of your own into a list.

1.1.0 is the final Rust release. It stays on crates.io and receives no new features.

## Use it

```toml
[deps.hisab]
git = "https://github.com/MacCracken/hisab.git"
tag = "3.6.0"
modules = ["dist/hisab.cyr"]

[deps.raasta]
git = "https://github.com/MacCracken/raasta.git"
tag = "2.1.1"
modules = ["dist/raasta.cyr"]
```

hisab has to come first. `dist/raasta-parallel.cyr` is the same library with batches on several threads, and takes the place of `dist/raasta.cyr`.

- [Using raasta](docs/guides/usage.md), and five runnable [examples](docs/examples/)
- [Raasta beside other libraries](docs/guides/bridges.md): impetus, jantu and pavan, from 2.1.0 on
- [Migrating from 1.x](docs/guides/migration-2.0.md), with what each part of the Rust crate became

A function that can fail returns a code, `RAASTA_ERR_NONE` (0) when it did not. A record that owns memory begins with its `_init` and ends with its `_drop`.

### A path over a grid

```cyrius
var grid: RaastaNavGrid;
var path: RaastaBuf;
raasta_nav_grid_init(&grid, 0);
raasta_buf_init(&path, 0);
if (raasta_nav_grid_new(&grid, 20, 20, 1.0) != RAASTA_ERR_NONE) { return 1; }
raasta_nav_grid_set_walkable(&grid, 10, 5, 0);                 # a wall

var start = RaastaGridPos { 0, 0 };
var goal = RaastaGridPos { 19, 19 };
if (raasta_nav_grid_find_path(&grid, &start, &goal, &path, 0) != RAASTA_ERR_NONE) { return 1; }
print_num(path.len);                                           # 20 cells; 0 would be no path
println(" cells");
raasta_buf_drop(&path);
raasta_nav_grid_drop(&grid);
```

### A path over a mesh

```cyrius
var mesh: RaastaNavMesh;
var path: RaastaBuf;
var outline: f32[8];                                           # a square of 100, corner by corner
var from: HVec2f;
var to: HVec2f;
memset(&outline, 0, 32);
outline[2] = 100.0;
outline[4] = 100.0;
outline[5] = 100.0;
outline[7] = 100.0;
from.x = 5.0;
from.y = 5.0;
to.x = 95.0;
to.y = 95.0;
raasta_nav_mesh_init(&mesh, 0);
raasta_buf_init(&path, 0);
if (raasta_nav_mesh_bake(&mesh, &outline, 4, 0) != RAASTA_ERR_NONE) { return 1; }
if (raasta_nav_mesh_find_path(&mesh, &from, &to, &path, 0) != RAASTA_ERR_NONE) { return 1; }
if (path.len != 1) { return 1; }                               # the ids of the polygons, a word each
raasta_buf_drop(&path);
raasta_nav_mesh_drop(&mesh);
```

### Agents that keep clear of each other

```cyrius
var sim: RaastaRvoSimulation;
var agent: RaastaRvoAgent;
var place: HVec2f;
var wish: HVec2f;
var idx = 0;
place.x = 0.0;
place.y = 0.0;
wish.x = 1.0;
wish.y = 0.0;
raasta_rvo_simulation_init(&sim, 0);
if (raasta_rvo_simulation_new(&sim, 2.0) != RAASTA_ERR_NONE) { return 1; }                      # each looks two seconds ahead
raasta_rvo_agent_new(&agent, &place, 0.5, 2.0);                # its radius and the most speed
if (raasta_rvo_simulation_add_agent(&sim, &agent, &idx) != RAASTA_ERR_NONE) { return 1; }
if (raasta_rvo_simulation_set_preferred_velocity(&sim, idx, &wish) != RAASTA_ERR_NONE) { return 1; }
if (raasta_rvo_simulation_step(&sim, 0.016) != RAASTA_ERR_NONE) { return 1; }
raasta_rvo_simulation_drop(&sim);
```

## Features

### Grid Pathfinding
- **A\*** — standard optimal pathfinding with per-cell costs
- **Jump Point Search** — symmetry-pruned A\* for grids whose cells all cost 1 (no corner cutting; A\* itself on any other); mostly faster than A\* among walls and where one cell in a hundred or more is closed, and over open ground only to some goals
- **Theta\*** — any-angle paths via LOS shortcuts
- **Lazy Theta\*** — deferred LOS checks, fewer line-of-sight tests
- **Bidirectional A\*** — a search from each end; paths as cheap as A\*'s, mostly for more work
- **Fringe search** — IDA\*-like, without a heap; paths as cheap as A\*'s, for far more work where costs differ
- **Weighted A\*** — bounded-suboptimal for faster results
- **D\* Lite** — incremental replanning for dynamic environments
- **Flow fields** — precomputed direction grids for crowd movement
- **Connected components** — instant unreachable-query rejection

### NavMesh
- **Baking** — ear-clipping triangulation + convex merge from polygon boundaries
- **Heightfield baking** — Recast-style pipeline from 3D triangle geometry, with wall, slope, clearance and step-height (climb) filtering
- **Collider generation** — NavMesh from physics collider shapes
- **A\* pathfinding** — with area costs, query filters, off-mesh links, obstacle carving
- **Tiled navmesh** — tiles that are loaded, unloaded and baked again one by one, and paths across them
- **Multi-layer** — overlapping surfaces for bridges and multi-story buildings
- **Serialization** — compact binary save/load (RNAV format)
- **Navigation queries** — closest point, raycast, random point, height snap

### Steering & Agents
- **Core behaviors** — seek, flee, arrive, pursuit, evade, wander
- **Flocking** — separation, alignment, cohesion
- **Obstacle avoidance** — a push aside from the first obstacle that a ray ahead enters, the harder the nearer
- **Behavior blending** — weighted combination + priority-based selection
- **Formation movement** — line, wedge, circle, grid, custom slot patterns
- **Path following** — waypoint progression with arrive steering
- **Path corridor** — sliding window with local replanning

### Simulation
- **RVO/ORCA** — reciprocal collision avoidance, with neighbours found by cells
- **Crowd simulation** — density-aware velocity damping
- **Influence maps** — 2D overlay grids for danger zones and strategic value

### 3D Navigation
- **NavMesh3D** — 3D polygon mesh with projected pathfinding
- **3D steering** — seek, flee, arrive in 3D space
- **Voxel navigation** — 26-connected A\* for flying/swimming agents
- **Height queries** — ground-snap (x,z) → y

### Beside other libraries (2.1.0)
- **Bridges** — plain-number conversions for impetus, jantu and pavan: bodies as obstacles, groups and points to flee from, wind and slopes
- **Meshes round impetus's bodies** — what a collider takes from the ground, moved and turned with its body, for agents of any height (a bundle of its own, `dist/raasta-physics.cyr`)
- **Agents and crowds that walk as impetus's bodies** — raasta says where to, and impetus stops them at walls and knocks them about (the same bundle)

### Performance
- **Incremental pathfinding** — time-sliced A\* across frames
- **Request batching** — priority queue with per-frame budget
- **Query objects** — scratch memory kept from one path to the next, and asked for only when a search needs more than those before
- **RVO without allocation** — a group asks for no memory after its first step
- **Parallel pathfinding** — batch operations on worker threads (a bundle of its own)

## Feature Flags

| 1.1.0 | 2.0.0 |
|---|---|
| `logging` | the build flag `-D RAASTA_LOGGING` |
| `soorat-compat` | part of both bundles |
| `parallel` | a bundle of its own, `dist/raasta-parallel.cyr`: the library with batches on worker threads, to be included in place of `dist/raasta.cyr` |

## Development

```sh
cyrius deps                                     # vendors the pinned stdlib and hisab into lib/
python3 -I -B scripts/oracle/gen.py --write .   # writes the corpus that the suites replay
cyrius test                                     # runs the suites
bash scripts/gates.sh                           # every gate, on three targets: what CI runs
```

## Dependency Stack

```
raasta (navigation/pathfinding)
  ├── hisab (math — f32 vector records, the exact orientation sign)
  └── impetus (its 3D bundle; optional, for dist/raasta-physics.cyr alone)
```

## Documentation

- [Architecture Overview](docs/architecture/overview.md)
- [Roadmap](docs/development/roadmap.md)
- [Port plan](docs/development/raasta-port-plan.md) and [state](docs/development/state.md)
- [Decision records](docs/adr/README.md)
- [Using raasta](docs/guides/usage.md), and [migrating from 1.x](docs/guides/migration-2.0.md)
- [Working on raasta](docs/guides/getting-started.md)
- [Changelog](CHANGELOG.md)

## License

GPL-3.0-only
