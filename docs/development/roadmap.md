# Raasta Roadmap

> **The port to Cyrius is done** (M0 to M9, 2026-12-22 to 2026-12-27), and is 2.0.0. 1.1.0 is the final Rust release; it stays on crates.io and
> receives no new features. The plan of record is [`raasta-port-plan.md`](raasta-port-plan.md), and progress is in [`state.md`](state.md). Nothing
> under *Future* went into the port (D17).

## 2.0.0 — the Cyrius port

Everything 1.1.0 does but the bridges, accurate by two gates ([ADR 006](../adr/006-two-gates-truth-and-bits.md)).

| Milestone | Content |
|---|---|
| M0 | Scaffold, the oracle (reference solvers and model), probes P1–P6 |
| M1 | Foundation: memory, the heap, errors, JSON parts, logging |
| M2 | Grids: A\* and its variants, JPS, Theta\*, flow fields, influence maps |
| M3 | Dynamic grids: D\* Lite, incremental search, HPA\*, the batcher |
| M4 | Navmesh: triangulation, search, erosion, carving, string pulling, corridors |
| M5 | 3D, tiled and layered navmeshes |
| M6 | Bakers: regions, colliders, heightfields, voxels |
| M7 | Motion: steering, formations, ORCA, crowds |
| M8 | Threads, debug drawing, the soorat structs |
| M9 | Release |

## After the port

1. **2.0.x** — the post-release audit and the repairs it calls for; done, as 2.0.1. `rust-old/` was deleted after it, in 2.1.0
2. **2.1.0** — bridges ([ADR 010](../adr/010-bridges.md)):
   - [x] part 1: 1.1.0's six conversions for impetus, jantu and pavan, in the core
   - [x] part 2: `dist/raasta-physics.cyr`, on impetus 2.1.0's 3D bundle: the outline that a collider takes from the ground of an agent of some height; and `rust-old/` deleted
   - [x] part 3: in the same bundle, agents and crowds that walk as impetus's bodies
   - [x] the close: `docs/examples/walker.cyr`, the bundle's benches
   - [ ] the release
3. **Consumer corrections** — kiran and joshua once they have a Cyrius repository, and soorat

## Future

Demand-gated — features added when consumers need them.

- [ ] Paths that count the wind, or anything else that costs more one way than the other: a search whose costs know directions
- [ ] Colliders of impetus's that are triangle meshes or heightfields, once it makes contacts with them
- [ ] A collider's triangles, for `raasta_bake_navmesh_from_geometry`: ground on ramps and floors made of boxes
- [ ] Tiled navmesh: an index that is changed in place, or made when a search asks for it, so that a tile that is loaded or joined costs what the tile costs and not what the whole world does
- [ ] A record for a mesh's ground that a caller keeps, so that strings for an agent with a radius do not make it anew each time
- [ ] A crowd made with its own `neighbor_dist`, and many obstacles, factors or exclusions added in one call
- [ ] SIMD-vectorized RVO inner loop (explicit SIMD intrinsics beyond auto-vectorization)
- [ ] NavMesh auto-LOD (simplify distant tiles)
- [ ] Predictive avoidance (velocity obstacles with time-to-collision ranking)
- [ ] Navigation event system (path invalidated, waypoint reached, corridor breach)
- [ ] WebAssembly target validation + optimization
- [ ] C FFI bindings for consumers in other languages

## Released (Rust)

### v1.0 — Released 2026-03-29

All planned features shipped. See [CHANGELOG.md](../../CHANGELOG.md) for details.

- 34 source modules, 544 tests, 51 benchmarks
- 90%+ test coverage
- Full clippy + fmt + doc clean

### v1.1.0 — Toolchain update + P(-1) audit

- Rust 1.100 (MSRV), hisab 1.4, criterion 0.8; all four `cargo audit` advisories resolved
- Full audit of all 34 modules: 74 verified defects fixed, each with a regression test (see CHANGELOG)
- [x] **Bakers: concave regions** — heightfield and collider bakers decompose regions into exact convex cell rectangles instead of one hull per region, so holes and concave outlines are preserved
- [x] **HPA\*: cluster-bounded searches** — intra-cluster, start/goal and same-cluster grid searches are confined to one cluster, so each costs the same however large the map is
- [x] **Tiled navmesh query cost** — cross-tile queries visit polygons lazily through a link index instead of rebuilding the global graph, so a query only touches what it explores
- [x] **Downward-facing triangles** — walkability follows the triangle winding (upward-facing front faces, the glTF/OpenGL and Recast convention), so ceilings and overhang undersides are never walkable
- [x] **Heightfield: walls and climb height** — triangles are clipped to every cell they overlap and fill their full height range, so walls block; `HeightfieldConfig::max_climb` keeps unclimbable steps apart in regions, polygons and erosion

## Dependency Map

```
raasta (navigation/pathfinding)
  └── hisab (math — f32 vector records, the exact orientation sign)
```
