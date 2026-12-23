# Port parity: the probes' records

What was measured, how, and what it decided. The probes are listed in [plan §5 step 5](raasta-port-plan.md). The worst truth
rows and the class F reports join as modules land.

## P1 — the language forms, and what records cost (2026-12-22, cyrius 6.7.24)

**Forms** (`scripts/probes/p1_lang.cyr`): 66 checks on raw bits, 0 failed, with the same output on x86_64 ELF, aarch64 (qemu)
and PE (wine). They cover every † row of plan §1.2: f32 fields, parameters, returns, constants and globals; packed 8-byte
vectors, alone and inside records; exact widening and one rounding, for literals too; Rust's saturating casts; callbacks of up
to six parameters with a context they write to; a bitset with its top bit in use; serde_json's text of an f32; presence flags
with out-pointers; and an enum's `_ =>` arm. Two results come from loops and are held to a Python model
(`p1_model.py`): the order in which a heap of (cost, index) gives up 2,000 entries, most of them tied, and an array that four
threads fill by claiming indices.

**Three facts that shape the modules:**

- **A callback's float is bound to a variable of the callback's own type.** Through a pointer the compiler does not know the
  callee, so `var c: f64 = callptr(cb, …)` of an f32 callback takes the f32's raw bits, **in silence**. Every other mix of
  widths found so far warns.
- **A pointer to a function is called with `callptr`.** `cb(…)` is an undefined function.
- **The cast from an address to a typed pointer is a call unless it is `#inline`.** `fn as_half(p): *P1Half { return p; }` is
  how a record in an array is reached, so it runs once an iteration. Reading an f32 field compiles to the same instructions as
  a raw `load32`.

**Costs** (`scripts/probes/p1_layout.cyr`, `run.sh --timing`): fifteen processes on one pinned core, 150 alternating rounds
each. A ratio is the median over the rounds of a form's time against the raw form's in the same round. The load average was
between 2 and 6 on 16 threads, from other work on the host; P6 times the real loops.

| Shape | Form | Least, ns | Against raw |
|---|---|---:|---:|
| A\* on a 64 × 64 grid, a cell expanded | raw loads and locals | 250.7 | 1.00 |
| | heap entries as records, with a comparison function | 381.2 | 1.52 |
| | the same, casts and comparison `#inline` | 270.7 | 1.08 |
| | raw, with walkability through a callback | 272.9 | 1.09 |
| ORCA's line loop, a pair of lines | raw loads and locals | 8.76 | 1.00 |
| | half-planes as records | 11.99 | 1.37 |
| | the same, the cast `#inline` | 8.81 | 1.13 |
| | records, and two helper functions | 15.46 | 1.76 |

Every form of a shape gave the same bits. The inlined ORCA form is not steady: in three runs with the host busier its
median ratio was 1.27 to 1.38, while its least time stayed within 1.05 to 1.13 of the raw one. The cause was not looked for.

**Decisions.** Typed records everywhere, with `#inline` on the casts to them and on a heap's comparison. Helper functions stay out of the innermost
loops, or are `#inline`. Raw loads are kept for a loop that P6 shows needs them. D10's callbacks stand: one costs about a
tenth of an A\* expansion.

## P2 — the correctly rounded functions (2026-12-22, ganita in cyrius 6.7.24, MPFR 4.2.2)

`scripts/oracle/cr_verify.py`, the full run: **1,637,047 arguments on each of the three targets, 0 mismatches**, and the same
bits on every target.

| Function | Arguments a target | What calls it |
|---|---:|---|
| `ganita_f64_sin_cr` | 410,015 | wander, a formation's circle |
| `ganita_f64_cos_cr` | 410,015 | the same, a wedge, the slope limit |
| `ganita_f64_sincos_cr` | 410,015 | the pairs above, in one call |
| `ganita_f64_hypot_cr` | 407,002 | the flow field's directions |

- These four are every transcendental 1.1.0 calls (the reader's `fn_calls`). `sqrt` is the hardware's, and correctly rounded.
- The arguments: 4,096 places round a formation's circle, in f64 and as 1.1.0's f32 had them; slope and wedge angles; wander
  angles over one turn and grown to 10⁵; any f32; the f32 and the f64 nearest to multiples of π/2; every pair of steps from −40 to 40, and any
  i32 pair; every binade; and the specials, NaN payloads among them.
- `--self-test` changes the last bit of some results and requires each function to report it. **The first version of that test
  changed results in a range too narrow to hold any**, and passed without testing anything; it is fixed, and all four report.

## P3 — 1.x's documents and files (2026-12-22, bayan in cyrius 6.7.24)

`scripts/probes/p3_files.py`: **53,370 cases on each of the three targets, 0 differ.**

| Part | Cases | Held to |
|---|---:|---|
| the model's float text | 25,837 | serde_json's own output, recorded in bayan's fixtures with zmij 1.0.23, which 1.1.0 locks. Not run on the targets |
| JSON documents of all 69 types 1.1.0 serializes, parsed and written again | 357 | the model, byte for byte |
| leaves of the wrong kind, refused | 8 | — |
| f32 texts written; read back | 23,492; 23,435 | the model; the value itself |
| f64 texts written | 4,528 | the model |
| `RNAV` 1 and 2 and `RNV3` files, whole, cut short and damaged | 1,550 | the model of `to_bytes` and `from_bytes`; 1,134 are refused, as 1.1.0 refuses them |

**What it settles for the codecs (D7):**

- **An f32 is read from its text, with `f32_parse_n` over the span bayan keeps.** Through `bayan_json_v_float` it rounds twice: `7.038531e-26`,
  a binary32's own shortest text, comes back one unit high. It is the one such value among the probe's 23,435, so random tests would
  not find it. The probe carries it.
- **A bitset word is read with `bayan_json_v_uint`.** A grid that is open everywhere writes `18446744073709551615`, and
  `bayan_json_v_int` gives 0 for it, which is a grid of walls.
- **An infinite cost**: 1.1.0 allows one, writes it as `null`, and serde refuses `null` for an f32, so 1.1.0 cannot read its own document. The port
  writes the same `null` and reads it as infinity (ADR 005 row 24). It is unambiguous: a grid or a volume never holds a NaN cost.
- **A tile map is an array of pairs in order of (x, y)**, and a layer map is an object whose keys are numbers in quotes. The
  second is in hash order in 1.x; the port sorts it (ADR 008).
- **`RNAV` version 1 comes back as version 2 with layer 0**, and bytes after the last polygon are ignored, as in 1.1.0.

**What it does not cover.** The codecs themselves: missing fields, the checks on loading, and 1.1.0's repair of what is derived
are M1 onward. And it cannot see whether a count is checked *before* memory is taken for it: with that check loosened the
answers are the same, because the file runs out. M5's codec needs a test that measures the allocation.

## Planted faults, M0 part 2

Each was put into a scratch copy or a generated driver, and removed.

| Where | Faults | Caught |
|---|---|---|
| the spec and its record | a constant changed; a test file edited; a recorded fact missing | 3 of 3 |
| the corpus | one bit of a golden row, looked for by `gen --check`, `--digests` and MPFR; a stray file | 4 of 4 |
| `literals.py` | a literal ten times too small, and the 14 cases of its self-test | all |
| P1 | ties broken by the greater index; an f32 callback bound to an f64; a sum kept in f32; `0.0 - x` for `-x` | 4 of 4 |
| P2 | a last bit changed in each function | 4 of 4 |
| P3 | an f32 read through an f64; a u64 read as an i64; version 1 read with a layer; a count checked loosely | 3 of 4: the last changes no answer, see above |
| P3's self-test | a wrong byte in each of the five parts | 5 of 5 |
