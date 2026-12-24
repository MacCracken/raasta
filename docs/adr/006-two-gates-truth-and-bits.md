# 006 — Two gates: the truth and the bits

**Status**: Accepted (D3, D4). P4 has fixed the bounds, and they are recorded here.
**Date**: 2026-12-22

## Context

raasta's answers are mostly choices, not numbers. A path is a list of cells, and its truth is "no shorter path exists". A
formula cannot check that; another solver can. A model of the port's own algorithm cannot either: it would pass a search that
returns, bit for bit, a path which is not the shortest. The audits of 1.1.0's text found such cases (plan §3.3).

## Decision

Every function passes two gates.

1. **Truth**, on the model. The question the function's documentation states, answered by the plainest correct method in exact
   arithmetic, and written from the definition, never from Rust's text.
   - A **search** must return a cost equal to the reference's, compared exactly, unless its documentation says it is
     approximate. Then the path must be valid, its stated cost its own, and its excess over the optimum is measured.
   - A **closed form** must be within half an ulp of f32 of the exact value, plus what f64 evaluation can move.
   - A **mesh operation** is judged by areas and containment in rationals: polygons convex, none overlapping, area conserved.
   - The reference for each family is in plan §3.1.
2. **Bits**, on the port. A Python model of the port's own algorithm: f64 evaluation, one rounding, the same orders and caps.
   The port equals it at 0 ulp, with the same choices, on x86_64 ELF, x86_64 PE and aarch64. A call to hisab is modelled by
   hisab's own contract, the f32 nearest the exact value.

- **P4 fixes the bound for closed forms once**, from the whole library. It is never raised for one function.
- **A closed form's bound** (P4, 2026-12-24): past half an ulp of f32, f64 may move a value by 2⁻⁴⁸ of the size of the numbers that go in,
  times how far the exact answer turns on them. That is 32 roundings; a sum of n steps may have n/32 times as much more. The size is that of the
  differences a function takes, not of the coordinates, so the bound does not grow with the distance from the origin where the port promises that.
  Measured on the f64 values before they are stored, over steering, blending, formations, centroids, normals, distances and voxels: at most 0.08
  of it is used, which is less than three roundings. `HAIR` in `scripts/oracle/sweeps/` is this number, and every sweep judges by it.
- **A search's bound** (P4, 2026-12-22): the exact cost of its path is at most 2⁻⁴² of the least cost above it. That is what f64 can
  move in 2,000 steps. With costs from 2⁻²³ to 2⁵² the excess was exactly 0 in every case; with 10³⁰ and more beside 1 it reached
  8·10⁻³⁰. A navmesh keeps the bound only when lengths do not depend on where it lies: with centroids as plain f64 points, 3 of 360 near ties
  at 10⁶ and 8·10⁶ went past it, by 80 times at worst. So a centroid is kept as the polygon's first vertex and an offset from there
  (P4, 2026-12-22), and the excess is again exactly 0. In a tiled mesh that vertex stays in its tile's own coordinates, and whole tiles are
  counted between (P4, 2026-12-24).
- **A velocity from ORCA** (P4, 2026-12-24) is within the speed limit, breaks the planes by no more than it must, and is no farther from the
  preferred than the best, each to within 2⁻²³ of the limit, which is f32's rounding. Planes that are almost parallel have a corner that f64
  cannot place so well. There it must be the best for planes whose offsets are moved by no more than that.
- **A row outside is a conflict, and accuracy wins**: the model changes, then the port, and
  [ADR 005](005-port-api-divergences.md) gets a row.
- **Ties**: the truth gate accepts any path of the least cost; the bits gate pins one ([ADR 008](008-specified-orders.md)).

Who wins, in order: what the function's documentation and its published algorithm promise; the exact mathematics; then Rust
1.1.0, for everything else (signatures, guards, defaults, messages, and the choice of method). A choice none of them settles is
the maintainer's (E1–E26).

## Consequences

- **Positive** — the port is right as well as reproducible, and the claim is checked rather than argued.
- **Negative** — every function is written three times: truth, model, port. Exact solvers are slow in Python, so exhaustive
  rows use small maps, with a few large ones beside them.

## Alternatives considered

- **The bits gate alone.** Rejected: it proves the port equals its model, and nothing about the model.
- **Known-good paths as expected values.** Rejected: a stored path is what some implementation printed.
