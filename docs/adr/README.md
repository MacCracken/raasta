# Architecture Decision Records

Decisions about raasta: what we chose, the context, and the consequences we accept.

- **Filename**: `NNN-kebab-case-title.md`, zero-padded to three digits. Never renumber.
- **One decision per ADR.** A later decision gets a new ADR, and the old one's status becomes `Superseded by NNN`.
- Accepted records are amended, never rewritten. Start from [`template.md`](template.md).

| ADR | Title | Status |
|---|---|---|
| [001](001-flat-crate.md) | Flat library crate | Accepted |
| [002](002-hisab-types.md) | Use hisab types in the public API | Accepted; amended by 007 for 2.0 |
| [003](003-feature-gated-parallel.md) | Feature-gated parallel pathfinding | Accepted; amended by 004 for 2.0 |
| [004](004-cyrius-port-rust-spec-accuracy-reference.md) | Port to Cyrius as 2.0.0: Rust 1.1.0 is the functional spec, accuracy is the reference | Accepted |
| [005](005-port-api-divergences.md) | The divergence register from Rust 1.1.0 | Accepted (rows appended as the port finds them) |
| [006](006-two-gates-truth-and-bits.md) | Two gates: the truth and the bits | Accepted |
| [007](007-f32-data-f64-evaluation.md) | f32 data, f64 evaluation, on hisab's vectors | Accepted |
| [008](008-specified-orders.md) | Every order is specified | Accepted |
| [009](009-formats-compatible-with-1x.md) | JSON and binary formats compatible with 1.x | Accepted |
| [010](010-bridges.md) | Bridges: plain numbers in the core, a bundle where another library's types are needed | Accepted |

001–003 were written for the Rust crate. The plan of record is the [port plan](../development/raasta-port-plan.md). Why a
decision was made lives here; what is non-obvious about the code lives in [`../architecture/`](../architecture/); how to do
something lives in [`../guides/`](../guides/).
