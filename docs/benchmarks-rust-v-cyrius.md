# Benchmarks: Rust 1.1.0 against the Cyrius port

The Rust column is raasta 1.1.0's own record: 55 criterion benches, recorded 2026-12-15T08:30:51Z and copied as text from
its `bench-history.csv`. The record names commit `af87051`, the parent of the code it measured (`8c66325`, the tag). No Rust is
built or run for this file (ADR 004). Each Cyrius twin lands with its module (port plan §4.1). Speed is measured, never gated; a claim of
a speedup carries its numbers here and in the CHANGELOG.

**Six Rust rows are not usable baselines:**

- "folded": a result under 1 ns is a call the compiler folded away, so a twin has nothing to be compared with.
- ¹ the bench blocks a cell first and then times a new search from scratch, never a replan.
- ² one map is reused and never reset, so what a round works on depends on how many came before it.
- ³ not the same work: 1.1.0 moves the sides of each polygon inwards by themselves, and leaves whole every side that meets a neighbour. The port cuts the floor by all of its walls ([ADR 005](adr/005-port-api-divergences.md) rows 58, 63 and 64).

**Method for the twins**: the least of many short windows, in each of five runs on one pinned core of a quiet host, read against a floor, the
same loop with a call that asks nothing: 12 ns. The load on 16 threads, on 2026-12-24, was 2 for A\*, its variants and the components, and 5 to 8
for jump points and the query. Theta\*, the flow fields, the influence maps and D\* Lite were timed on 2026-12-25 with a load of 0.3 to 1.5.
The other thirty-one, from the navmeshes on, were timed on 2026-12-28 while other work came and went (a load of 1.8 to 6). So a run began only when both threads of a core had been idle for a second, and a
figure counts only where the three least of three to five runs agree to within 5 %. Before and after them the influence maps came out within 5 % of their figures here.

Figures are ns per call. What the twins are expected to take is P6's forecast, in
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
| `navmesh_path_10_polys` | 424 | 1,367 |
| `navmesh_path_100_polys` | 2,537 | 9,196 |
| `navmesh_path_500_polys` | 13,131 | 43,713 |
| `navmesh_path_1000_polys` | 29,097 | 86,730 |
| `navmesh_bake_square` | 1,426 | 1,264 |
| `navmesh_bake_l_shape` | 2,486 | 2,226 |
| `triangulate_20gon` | 661 | 1,388 |
| `funnel_smooth_20_points` | 69.0 | 282 |
| `steer_seek` | folded | 26 |
| `steer_arrive` | folded | 29 |
| `avoid_obstacles_10` | 22.6 | 171 |
| `agent_tick` | 33.1 | 189 |
| `rvo_step_20_agents` | 8,732 | 23,117 |
| `crowd_step_20_agents` | 9,612 | 25,610 |
| `grid_astar_batch_100` | 821,090 | 2,605,000 |
| `hpa_200x200_batch20` | 1,526,000 | 4,344,000 |
| `hpa_build_200x200` | 5,192,500 | 13,417,000 |
| `astar_200x200_batch20` | 58,492,000 | 179,341,000 |
| `lazy_theta_50x50` | 11,622 | 30,880 |
| `bidirectional_50x50` | 6,892 | 24,752 |
| `fringe_50x50` | 7,709 | 24,117 |
| `weighted_astar_50x50_w2` | 7,391 | 21,855 |
| `connected_components_50x50` | 146,590 | 149,217 |
| `query_object_50x50` | 7,628 | 19,994 |
| `dstar_compute_50x50` | 2,512,400 | 5,331,000 |
| `dstar_replan_50x50` ¹ | 2,233,000 | 5,279,000 |
| `navmesh_path_costs_100` | 2,682 | 9,476 |
| `navmesh_path_filtered_100` | 3,477 | 9,208 |
| `navmesh_path_carved_100` | 2,871 | 9,243 |
| `navmesh_to_bytes_100` | 1,648 | 1,817 |
| `navmesh_from_bytes_100` | 10,930 | 13,514 |
| `navmesh_random_point` | 18.1 | 105 |
| `erode_navmesh_20` ³ | 3,621 | 144,754 |
| `rvo_step_100_agents` | 126,070 | 591,234 |
| `blend_weighted_8` | 8.2 | 58 |
| `formation_slots_20` | 143 | 611 |
| `influence_stamp_circle` ² | 610 | 1,648 |
| `influence_decay_100x100` ² | 733 | 1,774 |
| `collider_nav_20x20` | 28,682 | 64,784 |
| `heightfield_bake_20x20` | 139,810 | 253,855 |
| `heightfield_bake_obstacles` | 278,960 | 828,216 |
| `tiled_path_8x8_tiles_long` | 323,770 | 197,942 |
| `tiled_path_32x32_tiles_short` | 3,532 | 8,247 |
| `partial_path_50x50_blocked` | 274,800 | 490,483 |

## The bundle on impetus

`dist/raasta-physics.cyr` has nothing in 1.1.0 to stand beside, so its figures stand beside raasta's own step and impetus's (`tests/physics.bcyr`). The least window of five runs on an idle core,
2026-12-28, with a load of 0.8 to 1.1; the five agree to within 7 % for the crate and 3 % for the others. The loop takes 4 ns of each.

| Call | ns |
|---|---:|
| the outline of a crate, turned by half a radian | 2,084 |
| of a pillar: a capsule that stands | 607 |
| of a log: a capsule that lies, 32 corners | 17,174 |
| of a rock: a hull of 32 points that the band cuts through | 132,942 |
| one body: `raasta_physics_walk` | 191 |
| 100 agents 3 apart: `raasta_rvo_simulation_step` | 533,752 |
| the same as bodies: `raasta_physics_rvo_step` | 547,790 |
| a step of the world with these 100 on a floor | 905,259 |

So being bodies costs a group of 100 less than 3 % of its step, 140 ns for each. A hull's time goes with the square of its points where the band cuts through it.
