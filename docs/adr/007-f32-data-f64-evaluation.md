# 007 — f32 data, f64 evaluation, on hisab's vectors

**Status**: Accepted (D1, D9). P5 and P6 have measured what it costs; their results are at the end.
**Date**: 2026-12-22

## Context

1.1.0 stores and computes in f32, on glam. Its meshes, grids and files are f32, and doubling them would change every stored
document. Its arithmetic is where the errors come from (plan §3.2): in one scene of near-collinear points, f32 gives the wrong
side for 58 % of 60,000 orientation tests and f64 for none; 10,000 diagonal steps add up to 14,141.167 where the length is
14,142.136; an agent at 10,000 m walking at 0.02 m/s never moves.

hisab 3.6.0 has f32 vectors as records, and the exact sign of an orientation as a public function.

## Decision

**Records, JSON and binary files stay f32. A formula widens its inputs, runs in f64, and rounds once, where a value is stored
or returned.** A running cost stays in f64 for as long as it runs.

- **One exception**: state that adds up from tick to tick is stored in f64. That is the positions of `Agent` and `RvoAgent`.
  Evaluating in f64 does not help while the record is f32.
- **From hisab**, and nowhere else:

  | Call | Where |
  |---|---|
  | `HVec2f`, `HVec3f` | every vector that is stored or passed, by pointer |
  | `orient2d_sign` | wherever a sign decides structure: a triangulation, a side of a portal, containment on an edge |
  | any other function | only where that one call is the whole of what is stored or returned: a distance, a normalized direction |

- **Every other formula** runs on f64 locals. hisab rounds each operation to f32, so a chain of its calls rounds more than
  once: of 1,000,000 random cases in ±100, a subtraction and then a length differ from one rounding in 20 %, and two
  subtractions and then a cross product in 42 %. `hvec2f_distance` alone differs in none.
- **`f32::EPSILON` stays 1.19e-7** where it is kept at all. Written as f64's, `alignment` pushes a flock that is already aligned.

## Consequences

- **Positive** — documents keep their size and form, and one rounding is the most a stored value carries.
- **Negative**
  - A conversion for each operand read and each result stored. P6 measured it, and it is small (at the end).
  - Cyrius only warns where an f32 meets an f64 in one expression, and computes on the raw bits. The gates take every float
    warning as an error.
  - **One mix does not warn** (P1): an f32 returned through a function pointer and bound to an f64. A callback's result is
    bound to a variable of the callback's own type.
  - hisab's bundle adds 1.8 MB to an aarch64 or PE program, until cyrius drops dead code there. An application can name six of
    its modules instead (plan §10, L3).
- **Neutral** — plain f64 is not exact either: (2⁻⁴⁰, 0), (2²⁰, 2²⁰), (−2²⁰, −2²⁰) turn left, and f64 calls them collinear. The
  scaffold's suite holds this case on three targets.

## Alternatives considered

- **f32 evaluation, then an f64 tier.** Rejected: it keeps the errors above in 2.0.0.
- **f64 everywhere.** Rejected: it doubles every mesh and grid and changes the documents. Cyrius's generics take both, so an f64
  form can be added when a consumer needs one.
- **hisab's function for every operation.** Rejected: the extra roundings, and about six times the cost of the plain formula
  for a distance.
- **raasta's own vector records.** Rejected: hisab has them now, and ADR 002 stands.

## Results of P5 and P6 (2026-12-24)

The figures and the method are in [`port-parity.md`](../development/port-parity.md).

- **The exact sign holds from several threads**: 65,536 signs by eight threads on each of three targets, 0 wrong. With one scratch in
  common, wrong signs appear in every run.
- **It is not called for every sign.** A call for each makes a containment test 3.5 to 6.5 times as long. A loop decides inline what a float
  filter can: the difference of the two products is more than 2⁻⁵⁰ of the sum of their sizes, plus the least normal number. It then looks for the
  zeros that need no arithmetic, and asks `orient2d_sign` for the rest. The answers are the same, and the test takes 1.2 to 1.7 times the
  plain form's time; a whole mesh search takes 1.06.
- **Evaluating in f64 costs little.** A\* is no slower than in f32 (0.83 and 0.88 times). ORCA's pair loop takes 1.04 times as long, as long as
  its planes are kept in f64 between two uses; kept in f32 they cost 1.24.
