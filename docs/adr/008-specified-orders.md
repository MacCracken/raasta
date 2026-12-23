# 008 — Every order is specified

**Status**: Accepted (D12)
**Date**: 2026-12-22

## Context

A uniform grid has many paths of the same length, and something has to pick one. In 1.1.0 it is often an accident:

- of the 11 heap entries, the eight of the grid, voxel and navmesh searches compare by cost alone, so a tie is settled by the layout
  of Rust's `BinaryHeap`. HPA\* breaks a tie by node id, and D\* Lite has a second key;
- a NaN cost compares equal to everything;
- `PathBatcher`'s requests compare by priority alone, so equal ones leave in no stated order;
- `merge_convex` walks a randomly seeded `HashMap`, so baking one outline twice can give two different meshes.

The port has to give one answer, the same on three targets, and Cyrius's own hash map has a seeded order too.

## Decision

**Every order that a caller can see is total, and is written in the function's documentation.**

- **Heap entries** compare by cost and then by index, the lower first. An entry with a second key compares by it before the
  index.
- **Requests of equal priority** are served first come, first served.
- **A hash map whose order can be seen** becomes a sorted array or an insertion-ordered one. One used only for lookup may stay
  a map.
- **A NaN key** has a stated place, or is refused where it enters.
- **Parallel results** are written by request index, so they equal the serial run's.
- Where 1.1.0's own order was random or unspecified, [ADR 005](005-port-api-divergences.md) row 8 covers it, and the function's
  documentation says what the port chose.

## Consequences

- **Positive** — the same input gives the same path and the same mesh, on every target, on every run. The bits gate can pin
  them.
- **Negative** — among equally short paths, the port can pick another than 1.1.0 did. A sorted array costs more to fill than a
  hash map; measured where it matters.

## Alternatives considered

- **Reproduce Rust's order between ties.** Rejected: it is an accident of `BinaryHeap`'s layout, and no document promises it.
- **Leave ties unspecified, and compare costs only.** Rejected: a replay, or two machines in one simulation, would part ways.
