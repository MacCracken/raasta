# 005 — The divergence register from Rust 1.1.0

**Status**: Accepted (rows are appended as the port finds them, never renumbered)
**Date**: 2026-12-22

## Context

The port carries every 1.1.0 function and feature but the bridges ([ADR 004](004-cyrius-port-rust-spec-accuracy-reference.md)).
Cyrius is not Rust, though, and accuracy rather than 1.1.0 decides values. Consumers moving from 1.x need one list of what
differs.

## Decision

Every observable difference from 1.1.0 has a row here. An item of 1.1.0's public surface with neither a Cyrius counterpart
nor a row fails the surface gate. `docs/guides/migration-2.0.md` (M9) is written from this register. The classes are in the
[port plan](../development/raasta-port-plan.md) §6.1.

### The API

| # | Rust 1.1.0 | Cyrius 2.0.0 | Compared by |
|---|---|---|---|
| 1 | methods, `new`, `Default` | `raasta_<type>_<method>(p, …)`, `raasta_<type>_new(out, …)`, `raasta_<type>_default(out)` | per function |
| 2 | `Result<T, NavError>`, `Option<T>` | a `RAASTA_ERR_*` code or a presence flag, the result through an out-pointer, and an `err: *RaastaError`, which may be 0, for the message | code and text, class A |
| 3 | glam's `Vec2` and `Vec3`, re-exported from hisab | hisab's `HVec2f` and `HVec3f`, passed by pointer (D9) | element-wise |
| 4 | f32 arithmetic | f64, rounded once where a value is stored or returned ([ADR 007](007-f32-data-f64-evaluation.md)) | class B |
| 5 | closures, and generics over them | `cb(ctx, …)` called through `callptr` (D10) | class S |
| 6 | `Vec` and `String` fields, builders | owned arrays with `_init`, `_drop` and `_clone`; a refused allocation returns `RAASTA_ERR_OUT_OF_MEMORY` where Rust aborts | element-wise |
| 7 | searches that allocate their scratch on each call | the same, and a form that takes the caller's query record (D11) | class S |
| 8 | the order of a `HashMap`, and of ties in a `BinaryHeap` | specified ([ADR 008](008-specified-orders.md)) | class S |
| 9 | `#[non_exhaustive]` enums | integer `RAASTA_*` members, append-only, with the `_ =>` arm. A number that is no member is refused | class A |
| 10 | counts, sizes and ids as `usize` or `u32` | a negative one, or one past the Rust type's range, is `RAASTA_ERR_INVALID_PARAMETER` | tests |
| 11 | the `parallel` feature, on rayon's global pool | the bundle `dist/raasta-parallel.cyr`; workers start for the call (D6) | against the serial run |
| 12 | the `soorat-compat` feature | part of the one bundle (D6) | — |
| 13 | the `logging` feature and tracing's line format | `-D RAASTA_LOGGING`, and sakshi's line format (D14) | each span's and event's level and name |
| 14 | `Debug` text on every type | not carried: JSON is the text form (D16) | — |
| 15 | `Agent` and `RvoAgent` keep their position in f32 | f64, because small steps vanish in an f32 sum (D1, plan §3.2). Their JSON carries f64 digits, which 1.x still reads | class T |
| 16 | the `bridge` module | held until 2.1.0 (D19) | the ledger's 14 rows marked *held* |

### Choices of the maintainer

Accepted 2026-12-21 (plan §3.4), where accuracy alone does not settle the question. P4 adds the measured differences. E7 keeps
1.1.0's behaviour, so it has no row. E9 is open.

| # | Choice | Rust 1.1.0 | Cyrius 2.0.0 |
|---|---|---|---|
| 17 | E1 | a polygon's centroid is the mean of its vertices | its area centroid. Some navmesh costs and paths change |
| 18 | E2 | a carved obstacle blocks a polygon when it covers the centroid | when the two overlap |
| 19 | E3 | the agent radius is lost across portals and at corners; a portal too narrow is squeezed to its middle | erosion and string pulling keep the radius from every wall; a portal too narrow is reported, with the path still returned |
| 20 | E4 | a cell is clear of colliders by its centre | when its whole square is clear and inside the boundary. Thin walls block; polygon counts change |
| 21 | E5 | heightfield erosion and climb count whole cells and voxels | distances in world units: to the cell's square, and between exact heights |
| 22 | E6 | walking to and from an off-mesh link is free | both walks are charged |
| 23 | E8 | a Theta\* shortcut costs its grid length | its straight-line length. On 81 open maps of 40 × 40 (P4), 1.1.0's path is longer on 35 and shorter on 12, by 0.3 % on average |

### Formats

| # | What | Rust 1.1.0 | Cyrius 2.0.0 |
|---|---|---|---|
| 24 | the JSON of an infinite cost, which `NavGrid::set_cost` documents and `NavVolume::set_cost` accepts | written as `null`, and refused when read | the same bytes written; `null` in `costs` is read as infinity (P3) |

### Accuracy

Values and results the port repairs (D4). The candidates are the 92 findings in the
[audits of 1.1.0](../audit/2026-12-20-accuracy-of-1.1.0/), and plan §3.3 lists the ones that matter most. **A row is added here
when probe P4 confirms its candidate**, with what 1.1.0 does, the accurate form and the measured difference. Rates are those of
the sweep's own cases (`scripts/oracle/sweep.py --rust` and `--undo`), which seek out the edges; they are not a consumer's maps.

**Grids** (P4, 2026-12-22). In every row the port's rule gave 0 wrong answers on the same cases. Measured with 1.1.0's arithmetic
and rules, but in rows 32, 33 and 35 with only that repair undone.

| # | Finding | Rust 1.1.0 | Cyrius 2.0.0 | Measured |
|---|---|---|---|---|
| 25 | G4, G5, G14, G16 | running costs and lengths add up in f32 | f64, rounded where a value is stored | of 24 maps with two corridors of about 1,000 steps, A\* and fringe take the longer on 6, D\* Lite and flow fields on 7, bidirectional on 8. Behind a door of cost 2·10⁷ D\* Lite finds no path. Two cells of cost 2·10³⁸ in a row: no path. A length is up to 130 units of its last place off |
| 26 | G15 | the reachable cell nearest a far goal, by f32 distances | f64 | 805 of 1,320 goals, up to 2³¹ cells off, end at a cell that is not the nearest |
| 27 | G9, G10, G13 | a position's cell, a cell's centre and a circle's cells, in f32 | f64, and past cell 2²⁸ the sign of the distance to the cell's edge | on and beside cell edges, 10,589 of 28,738 positions get another cell; 8 of 1,980 circles have a wrong cell |
| 28 | G11 | a NaN position is in cell 0 | it is in no cell, and is refused | always |
| 29 | G7, G8 | `nearest_walkable` tries corners first, and no farther than the map is wide | least straight distance over the whole map; of equals the lower index | 1,175 of 1,980 |
| 30 | G12 | `stamp_circle` squares a negative radius | it stamps nothing, as `block_circle` | radius −0.1 on a cell's centre marks the cell |
| 31 | G1 | the early stop of `compute_path_lazy` compares rounded keys | f64, and a margin of 10⁻⁹ | 62 of 3,799 steps after a cell on the way closed are wrong. In f64 without the margin, 34 are |
| 32 | G17 | D\* Lite ignores a change below 1.19·10⁻⁷ | g and rhs agree when they are equal | with costs near 10⁻⁶, 4 of 2,400 paths are longer, by up to 4.6 % |
| 33 | G2 | HPA\*'s estimate ignores cells cheaper than 1 | the grid's own heuristic | 34 of 797 routes dearer than its own graph allows, at worst 2.8 times |
| 34 | G3 | HPA\* crosses an entrance in its middle, whatever that costs | where crossing costs least; a cell of infinite cost ends an entrance, and no route enters one | no path beside an infinite cost; past a cell of cost 1,000, a route of 1,016.9 where 17.9 is best |
| 35 | G18 | HPA\* walks a cluster's path backwards for the other direction | on weighted ground each direction has its own | 10 of 797 routes dearer than its own graph allows, by up to 5.5 % |
| 36 | ADR 008 | `PathBatcher` moves its last request into a gap | the active requests stay in order of priority, then of arrival | out of order after 236 of 3,223 frames |
| 37 | P4 | `find_path_weighted` with an infinite weight multiplies it by an estimate of 0; `InfluenceMap::new` keeps an infinite cell size | the largest f32 stands for infinity in both, as `NavGrid::new`'s fallback has it | a NaN key at the goal |

**Proposed to the maintainer** (plan §3.4, E10 to E14). The model has them; a row that is not accepted goes.

| # | Choice | Rust 1.1.0 | Cyrius 2.0.0, as proposed | Measured |
|---|---|---|---|---|
| 38 | E10 | `connected_components` joins cells across an infinite cost | a cell of infinite cost is a component of its own | 268 of 1,320 maps, one kind in four with infinite costs, had an id shared by cells that cannot reach each other |
| 39 | E11 | a Theta\* leg on weighted ground is charged for the cells of Bresenham's line | for each cell it runs through, by the length inside | 5 of 480 paths run through a cell of infinite cost. Against the ground A\*'s path crosses, routes cost 1.05 times as much on average and 3.0 at worst; the port's, 0.99 and 1.006 |
| 40 | E12 | HPA\* answers "no path" when its graph finds none | it asks the grid's A\* first | 29 of 1,085 answers wrong on maps that changed after the build, closed cells alone being enough. The documentation allows a miss for openings only |
| 41 | E13 | `IncrementalGridPath` gives a path over cells that closed while it ran | the path is checked when found, and the search starts again if it no longer stands | 50 of 579 |
| 42 | E14 | D\* Lite loops, or finds a path where there is none, once a cost is so great that a step vanishes beside it | the search notices, and answers by the grid's A\* | in f64 without this, 19 of 64 walks through doors that cost from 3 to 3.4·10³⁸ never arrive |

## Consequences

- **Positive** — a consumer reads one register to migrate.
- **Negative** — the register has to be kept current in every part; the surface gate enforces the API half of it.

## Alternatives considered

- **Record differences in the CHANGELOG only.** Rejected: a gate cannot read prose.
