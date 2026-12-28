# 004 — Port to Cyrius as 2.0.0: Rust 1.1.0 is the functional spec, accuracy is the reference

**Status**: Accepted
**Date**: 2026-12-21 (the maintainer accepted the port plan's decisions D1–D21 and choices E1–E8: "Accept all"; E10–E14 on 2026-12-22 and E15–E19 on 2026-12-23, in the same words; E24 to E26 on 2026-12-24). The port began
on 2026-12-22.

## Context

AGNOS libraries are moving from Rust to Cyrius. raasta 1.1.0, released 2026-12-15, is the last Rust release. It depends on
hisab, which is already a Cyrius library.

The maintainer's goal: "Rust is taken as functionality and features - accuracy is the oracle. Moving away from Rust do not
make oracles in that language. Bridges can be held until after primary port process."

## Decision

raasta 2.0.0 is a Cyrius library, and **everything ports but the bridges, which wait**. The plan of record is
[`raasta-port-plan.md`](../development/raasta-port-plan.md).

- **Rust 1.1.0 is the functional spec.** It moves to `rust-old/` as tagged and is read as text only: never compiled, run,
  linked or edited. The maintainer deletes it after 2.0. (Deleted on 2026-12-28, by their word, as part of 2.1.0. The record of its facts is the spec now.)
- **Accuracy is the reference**, by two gates ([ADR 006](006-two-gates-truth-and-bits.md)). A golden value is never what
  Rust printed.
- **Where the two disagree, accuracy wins.** The port repairs it, and [ADR 005](005-port-api-divergences.md) records it.
- **No Rust in the tooling, from day one.** Oracles, generators, ledgers and probes are Python (standard library, and MPFR
  through ctypes) and C.
- **Functional parity is gated without running Rust**: surface parity (every public item has a counterpart or an ADR 005
  row) and the test ledger (730 of 744 at M9, with the bridge's 14 held; 744 of 744 since 2026-12-28, for 2.1.0).

The decisions, in short. The full text, and what was not chosen, are in plan §0.2.

| # | Decision |
|---|---|
| D1 | 2.0.0, one tier: f32 data, f64 evaluation; positions that add up from tick to tick are f64 ([ADR 007](007-f32-data-f64-evaluation.md)) |
| D2 | The golden corpus is generated, never committed; its sha256 digests are |
| D3 | Two gates on every function: independent reference solvers, and a bit-exact model |
| D4 | Accuracy repairs a missed promise, a wrong sign, a sum that drifts, a threshold that depends on where the map lies. Methods documented as approximate port as they are, measured |
| D5 | `raasta_*`, `Raasta*`, `_raasta_*`, `RAASTA_*` |
| D6 | `dist/raasta.cyr`, soorat structs included, and `dist/raasta-parallel.cyr`; logging by `-D RAASTA_LOGGING` |
| D7 | Hand-written JSON codecs and the two binary formats, compatible with 1.x both ways ([ADR 009](009-formats-compatible-with-1x.md)) |
| D8 | `RAASTA_ERR_*` codes with a `RaastaError` record; Display text byte for byte |
| D9 | hisab 3.6.0 for vectors and for the exact orientation sign ([ADR 007](007-f32-data-f64-evaluation.md)) |
| D10 | A callback is `cb(ctx, …)`, with as many parameters as it needs |
| D11 | Owned record arrays with fallible growth; what allocates returns a code; a search can reuse the caller's query record |
| D12 | Every order is total and written down ([ADR 008](008-specified-orders.md)) |
| D13 | ganita's correctly rounded `sin`, `cos`, `sincos` and `hypot`; `sqrt` is the hardware's |
| D14 | sakshi; 1.1.0's 144 spans and its one warning; `RAASTA_LOG` keeps its name. Its default was to stay `info`, and is `warn` since E28 (2026-12-24) |
| D15 | The spec's facts are recorded at M0, so `rust-old/` can be deleted without breaking a script |
| D16 | `_eq`, struct copies and `_clone`; `Debug` is not carried |
| D17 | None of the roadmap's *Future* list folds into 2.0.0 |
| D18 | Dependency order, grids first |
| D19 | Bridges are held until after the port, its audit and its repairs; they land in 2.1.0. The soorat structs port at M8 |
| D20 | crates.io keeps `raasta = "1"`; the zugot recipe moves to 1.1.0 now and to the bundle at 2.0.0 |
| D21 | The pin is 6.7.24 and follows cyrius's releases through the port; ADRs continue at 004 |

## Consequences

- **Positive**
  - The project verifies itself with Cyrius, Python, MPFR and C. No Rust toolchain is pinned.
  - A path is the shortest where the documentation says so, and the same one on every target.
- **Negative**
  - Some results differ from 1.1.0's: another path of equal length, a mesh with more polygons, a wall that now blocks. Each is
    a row in ADR 005 and in the migration guide.
  - Every function is written three times: truth, model, port.
- **Neutral**
  - The Rust consumers stay on crates.io 1.x.

## Alternatives considered

- **A Rust oracle.** Rejected: it defines correct as what Rust printed, and the port exists to leave Rust.
- **Replace the approximate methods in the port.** Rejected (D4): that is new functionality, and parity with 1.1.0 could no
  longer prove the port.
- **Port the bridges with the rest.** Rejected (D19), by the maintainer's word.
