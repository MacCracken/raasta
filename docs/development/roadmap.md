# Raasta Roadmap

> **Raasta** (راستہ) — navigation and pathfinding engine for AGNOS

## v1.0 — Released 2026-03-29

All planned features shipped. See [CHANGELOG.md](../../CHANGELOG.md) for details.

- 34 source modules, 544 tests, 51 benchmarks
- 90%+ test coverage
- Full clippy + fmt + doc clean

## v1.1.0 — Toolchain update + P(-1) audit

- Rust 1.100 (MSRV), hisab 1.4, criterion 0.8; all four `cargo audit` advisories resolved
- Full audit of all 34 modules: 74 verified defects fixed, each with a regression test (see CHANGELOG)
- [x] **Bakers: concave regions** — heightfield and collider bakers decompose regions into exact convex cell rectangles instead of one hull per region, so holes and concave outlines are preserved
- [x] **HPA\*: cluster-bounded searches** — intra-cluster, start/goal and same-cluster grid searches are confined to one cluster, so each costs the same however large the map is
- [x] **Tiled navmesh query cost** — cross-tile queries visit polygons lazily through a link index instead of rebuilding the global graph, so a query only touches what it explores
- [x] **Downward-facing triangles** — walkability follows the triangle winding (upward-facing front faces, the glTF/OpenGL and Recast convention), so ceilings and overhang undersides are never walkable
- [x] **Heightfield: walls and climb height** — triangles are clipped to every cell they overlap and fill their full height range, so walls block; `HeightfieldConfig::max_climb` keeps unclimbable steps apart in regions, polygons and erosion

## Future

Demand-gated — features added when consumers need them.

- [ ] SIMD-vectorized RVO inner loop (explicit SIMD intrinsics beyond auto-vectorization)
- [ ] NavMesh auto-LOD (simplify distant tiles)
- [ ] Predictive avoidance (velocity obstacles with time-to-collision ranking)
- [ ] Navigation event system (path invalidated, waypoint reached, corridor breach)
- [ ] WebAssembly target validation + optimization
- [ ] C FFI bindings for non-Rust consumers

## Dependency Map

```
raasta (navigation/pathfinding)
  └── hisab (math — Vec2, Vec3, geometry)
        └── glam (SIMD linear algebra)
```
