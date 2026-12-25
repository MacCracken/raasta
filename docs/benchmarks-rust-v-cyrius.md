# Benchmarks: Rust 1.1.0 against the Cyrius port

The Rust column is raasta 1.1.0's own record: 55 criterion benches, recorded 2026-12-15T08:30:51Z and copied as text from
`rust-old/bench-history.csv`. The record names commit `af87051`, the parent of the code it measured (`8c66325`, the tag). No Rust is
built or run for this file (ADR 004). Each Cyrius twin lands with its module (port plan §4.1). Speed is measured, never gated; a claim of
a speedup carries its numbers here and in the CHANGELOG.

**Five Rust rows are not usable baselines:**

- "folded": a result under 1 ns is a call the compiler folded away, so a twin has nothing to be compared with.
- ¹ the bench blocks a cell first and then times a new search from scratch, never a replan.
- ² one map is reused and never reset, so what a round works on depends on how many came before it.

**Method for the twins**: the minimum of three runs on one pinned core, with nothing else running, read against a floor (the
same loop with no call).

**The 11 twins of M2 part 2 were not timed that way.** The host was busy with other work, a load of 40 to 47 on 16 threads, on 2026-12-24. Each
figure is the least of 20 to 60 short windows (five for `astar_200x200_batch20`) in each of four runs on one pinned core; the floor was 14 ns. P6's
loops, timed in turn with them, took 1.24 to 1.34 times what P6 has on record, so these figures are likely to be too high by about as much. They
are to be taken again on a quiet host.

Figures are ns per call. "—" is a twin not yet landed. What the twins are expected to take is P6's forecast, in
[`port-parity.md`](development/port-parity.md); a forecast never stands in this table.

| Bench | Rust 1.1.0 | Cyrius |
|---|---:|---:|
| `grid_astar_10x10` | 1,099 | 4,312 |
| `grid_astar_50x50` | 5,652 | 24,667 |
| `grid_astar_100x100` | 12,782 | 54,772 |
| `grid_astar_50x50_obstacles` | 35,027 | 145,980 |
| `jps_50x50` | 13,673 | — |
| `jps_100x100` | 52,261 | — |
| `jps_50x50_obstacles` | 10,278 | — |
| `theta_50x50` | 44,595 | — |
| `theta_50x50_obstacles` | 121,440 | — |
| `flow_field_20x20` | 21,078 | — |
| `flow_field_50x50` | 168,580 | — |
| `navmesh_path_10_polys` | 424 | — |
| `navmesh_path_100_polys` | 2,537 | — |
| `navmesh_path_500_polys` | 13,131 | — |
| `navmesh_path_1000_polys` | 29,097 | — |
| `navmesh_bake_square` | 1,426 | — |
| `navmesh_bake_l_shape` | 2,486 | — |
| `triangulate_20gon` | 661 | — |
| `funnel_smooth_20_points` | 69.0 | — |
| `steer_seek` | folded | — |
| `steer_arrive` | folded | — |
| `avoid_obstacles_10` | 22.6 | — |
| `agent_tick` | 33.1 | — |
| `rvo_step_20_agents` | 8,732 | — |
| `crowd_step_20_agents` | 9,612 | — |
| `grid_astar_batch_100` | 821,090 | 3,129,000 |
| `hpa_200x200_batch20` | 1,526,000 | — |
| `hpa_build_200x200` | 5,192,500 | — |
| `astar_200x200_batch20` | 58,492,000 | 245,378,000 |
| `lazy_theta_50x50` | 11,622 | — |
| `bidirectional_50x50` | 6,892 | 30,794 |
| `fringe_50x50` | 7,709 | 31,849 |
| `weighted_astar_50x50_w2` | 7,391 | 26,879 |
| `connected_components_50x50` | 146,590 | 178,618 |
| `query_object_50x50` | 7,628 | — |
| `dstar_compute_50x50` | 2,512,400 | — |
| `dstar_replan_50x50` ¹ | 2,233,000 | — |
| `navmesh_path_costs_100` | 2,682 | — |
| `navmesh_path_filtered_100` | 3,477 | — |
| `navmesh_path_carved_100` | 2,871 | — |
| `navmesh_to_bytes_100` | 1,648 | — |
| `navmesh_from_bytes_100` | 10,930 | — |
| `navmesh_random_point` | 18.1 | — |
| `erode_navmesh_20` | 3,621 | — |
| `rvo_step_100_agents` | 126,070 | — |
| `blend_weighted_8` | 8.2 | — |
| `formation_slots_20` | 143 | — |
| `influence_stamp_circle` ² | 610 | — |
| `influence_decay_100x100` ² | 733 | — |
| `collider_nav_20x20` | 28,682 | — |
| `heightfield_bake_20x20` | 139,810 | — |
| `heightfield_bake_obstacles` | 278,960 | — |
| `tiled_path_8x8_tiles_long` | 323,770 | — |
| `tiled_path_32x32_tiles_short` | 3,532 | — |
| `partial_path_50x50_blocked` | 274,800 | 601,801 |
