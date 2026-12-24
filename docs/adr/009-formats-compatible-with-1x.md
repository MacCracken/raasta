# 009 — JSON and binary formats compatible with 1.x

**Status**: Accepted (D7). P3 verified the forms on 2026-12-22; its result is at the end.
**Date**: 2026-12-22

## Context

1.1.0 derives serde on 68 public types, and writes navmeshes in two binary formats. Stored maps exist in 1.x's forms.

Cyrius's `#derive` JSON, tried on 6.7.24, takes a missing field, or a value of the wrong type, as 0, where serde refuses both.
It has no `Vec<f32>`, which a grid's costs are, and hisab's vector records carry no codec.

## Decision

**Hand-written JSON codecs on bayan's value tree, byte-compatible with 1.x's serde_json output in both directions**, for every
value its reader keeps:

- field names and order as declared, enums in serde's forms, `Option` as `null` or the value;
- floats as their shortest round-trip text for their own width, f32 or f64;
- **validation on read, as 1.x has it**: `NavGrid`, `InfluenceMap`, `NavVolume` and `Heightfield` through their checks;
  `NavMesh`, `NavMesh3D` and `TiledNavMesh` through the forms that rebuild what is derived; `PathCorridor` with its place in the
  corridor clamped;
- the one defaulted field: a `HeightfieldConfig` written by 1.0.0, without `max_climb`, reads it as 0.9.

**The binary formats keep their bytes**: `RNAV` version 2 is written and versions 1 and 2 are read; `RNV3` is written and
read. Every count is checked against the bytes that remain before anything is allocated, as 1.1.0 does.

`Agent` and `RvoAgent` positions are f64 (ADR 007), so their JSON has more digits than 1.x's. 1.x reads it.

**One key is added**: a `HeightSpan`'s exact `top`, in voxels and f64, after 1.x's own (E26, accepted 2026-12-24). It is written only where it is
not `max_y`, and without it `top` is `max_y`, so a document of 1.x keeps its bytes. By reading, 1.x skips the key: nothing in 1.1.0 denies
unknown fields.

**The versions that define 1.x's JSON bytes**, recorded from `rust-old/Cargo.lock` so they outlive it:

| Crate | Version | sha256 in the lockfile |
|---|---|---|
| serde | 1.0.230 | `8437a8b4601ee770ce0c773480d21c760ee62f8fd64acfa662c4ab70a984f7a9` |
| serde_json | 1.0.157 | `debc07d7854b58dfc9e9b75c1ed833dbc8fa7e5a1458fc0c7e33d217567eb9cc` |
| zmij (serde_json's float formatter) | 1.0.23 | `29666d0abbfad1e3dc4dcf6144730dd3a3ab225bbbdac83319345b1b44ccfc1b` |

## Consequences

- **Positive** — 1.x's maps read unchanged, and a soorat consumer sees the same bytes.
- **Negative** — 68 codecs to write and test by hand. Each needs a byte round-trip test and a fuzzed reader.
- **Neutral** — by reading, 1.1.0 writes a cell of infinite cost, which its documentation allows, as `null`, and then refuses to
  read it. The port writes the same `null` and reads it as infinity ([ADR 005](005-port-api-divergences.md) row 24).

## Alternatives considered

- **`#derive` JSON.** Rejected for the behaviour above.

## Verified by P3 (2026-12-22)

Documents of all 69 types that 1.1.0 serializes, and files in the three binary forms, read back and write the same bytes on the
three targets ([port-parity.md](../development/port-parity.md)). Three rules for the codecs came out of it:

- an f32 is parsed from its text, over the span bayan keeps of each number. Through bayan's f64 it rounds twice;
- a `u64` or `usize` is read with `bayan_json_v_uint`: a bitset word of an open grid is past an i64;
- a count in a binary file is checked before memory is taken for it, and the test has to measure that, because the answers do
  not show it.
