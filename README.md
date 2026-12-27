# Raasta

**Raasta** (راستہ — Urdu/Hindi for "path/way/route") — navigation and pathfinding engine for the [AGNOS](https://github.com/MacCracken/agnosticos) ecosystem.

Built on [hisab](https://github.com/MacCracken/hisab) for math. Used by [kiran](https://github.com/MacCracken/kiran) (game engine), [joshua](https://github.com/MacCracken/joshua) (simulation), and [impetus](https://github.com/MacCracken/impetus) (physics).

## Status

**Raasta is being ported from Rust to Cyrius, and so far its foundation has landed, all of the 2D grid (A\* and its variants, jump point search, Theta\*, flow fields and influence maps), and everything for grids that change or are large: D\* Lite, searches that are spread over frames, one by one or in batches, and HPA\*. Of the navigation meshes, triangulation is in, the mesh itself with its baking, its queries and its formats, the paths over it, off-mesh links included, obstacles, the mesh for an agent with a radius, string pulling and path corridors, the meshes in space, in tiles and in layers, and the bakers, which make meshes from colliders and from the triangles of a scene. Voxel volumes are in too, and so is all that moves: steering, agents that follow paths, formations, collision avoidance by ORCA, and crowds. Batches on worker threads, debug drawing and the overlays for a renderer complete the modules. The examples, the migration guide and the release come next.** It ships as 2.0.0. Progress is in [`state.md`](docs/development/state.md), and the [port plan](docs/development/raasta-port-plan.md) says what comes when.

Until then, use the Rust crate. 1.1.0 is the final Rust release; it stays on crates.io and receives no new features. Its examples are in [its README](rust-old/README.md) and [its usage guide](rust-old/docs/guides/usage.md).

```toml
[dependencies]
raasta = "1"
```

The features below are 1.1.0's, which is the port's functional spec. Where 1.1.0 is not accurate, 2.0.0 is: [ADR 005](docs/adr/005-port-api-divergences.md) lists every difference. 1.1.0's bridges to impetus, jantu and pavan follow in 2.1.0.

## Features

### Grid Pathfinding
- **A\*** — standard optimal pathfinding with per-cell costs
- **Jump Point Search** — symmetry-pruned A\* for uniform-cost grids (no corner cutting; falls back to A\* on weighted grids)
- **Theta\*** — any-angle paths via LOS shortcuts
- **Lazy Theta\*** — deferred LOS checks, fewer line-of-sight tests
- **Bidirectional A\*** — dual-frontier search, fewer node expansions
- **Fringe search** — IDA\*-like cache-friendly algorithm
- **Weighted A\*** — bounded-suboptimal for faster results
- **D\* Lite** — incremental replanning for dynamic environments
- **Flow fields** — precomputed direction grids for crowd movement
- **Connected components** — instant unreachable-query rejection

### NavMesh
- **Baking** — ear-clipping triangulation + convex merge from polygon boundaries
- **Heightfield baking** — Recast-style pipeline from 3D triangle geometry, with wall, slope, clearance and step-height (climb) filtering
- **Collider generation** — NavMesh from physics collider shapes
- **A\* pathfinding** — with area costs, query filters, off-mesh links, obstacle carving
- **Tiled navmesh** — streaming, localized re-baking for open worlds
- **Multi-layer** — overlapping surfaces for bridges and multi-story buildings
- **Serialization** — compact binary save/load (RNAV format)
- **Navigation queries** — closest point, raycast, random point, height snap

### Steering & Agents
- **Core behaviors** — seek, flee, arrive, pursuit, evade, wander
- **Flocking** — separation, alignment, cohesion
- **Obstacle avoidance** — ray-cone detection with urgency scaling
- **Behavior blending** — weighted combination + priority-based selection
- **Formation movement** — line, wedge, circle, grid, custom slot patterns
- **Path following** — waypoint progression with arrive steering
- **Path corridor** — sliding window with local replanning

### Simulation
- **RVO/ORCA** — reciprocal collision avoidance with spatial hashing
- **Crowd simulation** — density-aware velocity damping
- **Influence maps** — 2D overlay grids for danger zones and strategic value

### 3D Navigation
- **NavMesh3D** — 3D polygon mesh with projected pathfinding
- **3D steering** — seek, flee, arrive in 3D space
- **Voxel navigation** — 26-connected A\* for flying/swimming agents
- **Height queries** — ground-snap (x,z) → y

### Performance
- **Incremental pathfinding** — time-sliced A\* across frames
- **Request batching** — priority queue with per-frame budget
- **Query objects** — pre-allocated scratch buffers, zero per-path allocation
- **SOA RVO** — struct-of-arrays layout with pre-allocated work buffers
- **Parallel pathfinding** — batch operations on worker threads (a bundle of its own)

## Feature Flags

| 1.1.0 | 2.0.0 |
|---|---|
| `logging` | the build flag `-D RAASTA_LOGGING` |
| `soorat-compat` | part of the one bundle |
| `parallel` | a bundle of its own, `dist/raasta-parallel.cyr`: the library with batches on worker threads, to be included in place of `dist/raasta.cyr` |

## Building the port

```sh
cyrius deps                              # vendors the pinned stdlib and hisab into lib/
cyrius build src/main.cyr build/raasta   # compile
python3 -I -B scripts/oracle/gen.py --write .   # write the corpus that the suites replay
cyrius test                              # run the suites
```

## Dependency Stack

```
raasta (navigation/pathfinding)
  └── hisab (math — f32 vector records, the exact orientation sign)
```

## Documentation

- [Architecture Overview](docs/architecture/overview.md)
- [Roadmap](docs/development/roadmap.md)
- [Port plan](docs/development/raasta-port-plan.md) and [state](docs/development/state.md)
- [Decision records](docs/adr/README.md)
- [Getting started](docs/guides/getting-started.md)
- [Changelog](CHANGELOG.md)

## License

GPL-3.0-only
