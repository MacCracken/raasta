# Benchmarks: Rust 1.1.0 against the Cyrius port

The Rust column is raasta 1.1.0's own record: 55 criterion benches, recorded 2026-12-15T08:30:51Z and copied as text from
`rust-old/bench-history.csv`. The record names commit `af87051`, the parent of the code it measured (`8c66325`, the tag). No Rust is
built or run for this file (ADR 004). Each Cyrius twin lands with its module (port plan §4.1). Speed is measured, never gated; a claim of
a speedup carries its numbers here and in the CHANGELOG.

**Five Rust rows are not usable baselines:**

- "folded": a result under 1 ns is a call the compiler folded away, so a twin has nothing to be compared with.
- ¹ the bench blocks a cell first and then times a new search from scratch, never a replan.
- ² one map is reused and never reset, so what a round works on depends on how many came before it.

**Method for the twins**: the least of many short windows, in each of five runs on one pinned core of a quiet host, read against a floor, the
same loop with a call that asks nothing: 12 ns. The load on 16 threads, on 2026-12-24, was 2 for A\*, its variants and the components, and 5 to 8
for jump points and the query. Theta\*, the flow fields, the influence maps and D\* Lite were timed on 2026-12-25 with a load of 0.3 to 1.5.

Figures are ns per call. "—" is a twin not yet landed, and "— ³" one that has landed and waits for a quiet host. What the twins are expected to take is P6's forecast, in
[`port-parity.md`](development/port-parity.md); a forecast never stands in this table.

| Bench | Rust 1.1.0 | Cyrius |
|---|---:|---:|
| `grid_astar_10x10` | 1,099 | 3,660 |
| `grid_astar_50x50` | 5,652 | 20,842 |
| `grid_astar_100x100` | 12,782 | 45,919 |
| `grid_astar_50x50_obstacles` | 35,027 | 122,036 |
| `jps_50x50` | 13,673 | 19,828 |
| `jps_100x100` | 52,261 | 70,057 |
| `jps_50x50_obstacles` | 10,278 | 26,402 |
| `theta_50x50` | 44,595 | 59,048 |
| `theta_50x50_obstacles` | 121,440 | 208,497 |
| `flow_field_20x20` | 21,078 | 60,808 |
| `flow_field_50x50` | 168,580 | 459,495 |
| `navmesh_path_10_polys` | 424 | — ³ |
| `navmesh_path_100_polys` | 2,537 | — ³ |
| `navmesh_path_500_polys` | 13,131 | — ³ |
| `navmesh_path_1000_polys` | 29,097 | — ³ |
| `navmesh_bake_square` | 1,426 | — ³ |
| `navmesh_bake_l_shape` | 2,486 | — ³ |
| `triangulate_20gon` | 661 | — ³ |
| `funnel_smooth_20_points` | 69.0 | — ³ |
| `steer_seek` | folded | — ³ |
| `steer_arrive` | folded | — ³ |
| `avoid_obstacles_10` | 22.6 | — ³ |
| `agent_tick` | 33.1 | — ³ |
| `rvo_step_20_agents` | 8,732 | — ³ |
| `crowd_step_20_agents` | 9,612 | — ³ |
| `grid_astar_batch_100` | 821,090 | 2,605,000 |
| `hpa_200x200_batch20` | 1,526,000 | — ³ |
| `hpa_build_200x200` | 5,192,500 | — ³ |
| `astar_200x200_batch20` | 58,492,000 | 179,341,000 |
| `lazy_theta_50x50` | 11,622 | 30,880 |
| `bidirectional_50x50` | 6,892 | 24,752 |
| `fringe_50x50` | 7,709 | 24,117 |
| `weighted_astar_50x50_w2` | 7,391 | 21,855 |
| `connected_components_50x50` | 146,590 | 149,217 |
| `query_object_50x50` | 7,628 | 19,994 |
| `dstar_compute_50x50` | 2,512,400 | 5,331,000 |
| `dstar_replan_50x50` ¹ | 2,233,000 | 5,279,000 |
| `navmesh_path_costs_100` | 2,682 | — ³ |
| `navmesh_path_filtered_100` | 3,477 | — ³ |
| `navmesh_path_carved_100` | 2,871 | — ³ |
| `navmesh_to_bytes_100` | 1,648 | — ³ |
| `navmesh_from_bytes_100` | 10,930 | — ³ |
| `navmesh_random_point` | 18.1 | — ³ |
| `erode_navmesh_20` | 3,621 | — ³ |
| `rvo_step_100_agents` | 126,070 | — ³ |
| `blend_weighted_8` | 8.2 | — ³ |
| `formation_slots_20` | 143 | — ³ |
| `influence_stamp_circle` ² | 610 | 1,648 |
| `influence_decay_100x100` ² | 733 | 1,774 |
| `collider_nav_20x20` | 28,682 | — ³ |
| `heightfield_bake_20x20` | 139,810 | — ³ |
| `heightfield_bake_obstacles` | 278,960 | — ³ |
| `tiled_path_8x8_tiles_long` | 323,770 | — ³ |
| `tiled_path_32x32_tiles_short` | 3,532 | — ³ |
| `partial_path_50x50_blocked` | 274,800 | 490,483 |
