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
| 23 | E8 | a Theta\* shortcut costs its grid length | its straight-line length |

### Formats

| # | What | Rust 1.1.0 | Cyrius 2.0.0 |
|---|---|---|---|
| 24 | the JSON of an infinite cost, which `NavGrid::set_cost` documents and `NavVolume::set_cost` accepts | written as `null`, and refused when read | the same bytes written; `null` in `costs` is read as infinity (P3) |

### Accuracy

Values and results the port repairs (D4). The candidates are the 92 findings in the
[audits of 1.1.0](../audit/2026-12-20-accuracy-of-1.1.0/), and plan §3.3 lists the ones that matter most. **A row is added here
when probe P4 confirms its candidate**, with what 1.1.0 does, the accurate form and the measured difference. None is confirmed
yet.

## Consequences

- **Positive** — a consumer reads one register to migrate.
- **Negative** — the register has to be kept current in every part; the surface gate enforces the API half of it.

## Alternatives considered

- **Record differences in the CHANGELOG only.** Rejected: a gate cannot read prose.
