"""serde_json's text of 1.1.0's serde types, from their recorded Rust declarations (D7, ADR 009).

A value is built from Python data by Rust type text: a float as a Python float (an f32 holding a binary32), an integer and a
bool as themselves, a unit enum variant as its name, a struct variant as (name, [fields]), Option as None or the value, Vec,
arrays, tuples and vectors as lists, a struct as a list of its written fields in order, and a map as a list of (key, value)
in the order it is written. `text` gives the document and its tape: one letter a leaf in document order, which says how the
port's codec must read it and print it back:

    f  an f32      F  an f64      c  a cost, whose infinity is `null`      n  null
    i  a signed integer      u  an unsigned one, to 2^64 - 1      b  a bool      s  a string (a unit variant's name)

(falak 2.0.1's scripts/oracle/model/jsontext.py, given f32s, vectors, tuple structs, struct variants, skipped fields and maps.)
"""
import math
import re

import golden as G
import rustsrc as R


def _serde(derives):
    return any(d.split("::")[-1] == "Serialize" for d in derives)


def _split(s):
    """`s` split at its top-level commas; a trailing one leaves nothing."""
    out, depth, at = [], 0, 0
    for k, c in enumerate(s):
        depth += (c in "<([{") - (c in ">)]}")
        if c == "," and depth == 0:
            out.append(s[at:k])
            at = k + 1
    return out + ([s[at:]] if s[at:] else [])


# Every type a document can hold: written fields as (name, type), and a tuple struct's one field as its type.
_WRITTEN = [s for f in R.FILES for s in R.structs(f) if _serde(s[2])]
NEWTYPES = {s[0]: s[4][0][2] for s in _WRITTEN if [f[0] for f in s[4]] == ["0"]}
STRUCTS = {s[0]: [(f[0], f[2]) for f in s[4] if f[3] != "skip"] for s in _WRITTEN if s[0] not in NEWTYPES}
ENUMS = {e[0]: {v[0]: [tuple(p.split(":", 1)) for p in _split(v[1][1:-1])] if v[1] else None for v in e[4]}
         for f in R.FILES for e in R.enums(f) if _serde(e[2])}
TYPES = [*STRUCTS, *NEWTYPES, *ENUMS]
VECTORS = {"Vec2": 2, "Vec3": 3}
INTS = {"i32": (-2 ** 31, 2 ** 31 - 1), "u16": (0, 2 ** 16 - 1), "u32": (0, 2 ** 32 - 1), "u64": (0, 2 ** 64 - 1), "usize": (0, 2 ** 64 - 1)}
# Costs that may be infinite (the grid's setter documents it, the others' accept it), and their type with that said; serde_json writes `null`.
COSTS = {("NavGrid", "costs"): "Vec<cost>", ("NavVolume", "costs"): "Vec<cost>", ("NavPoly", "cost"): "cost", ("NavPoly3D", "cost"): "cost",
         ("OffMeshLink", "cost"): "cost", ("OffMeshLinkDesc", "cost"): "cost", ("TileConnection", "cost"): "cost", ("LayerConnection", "cost"): "cost", ("AreaCostMultiplier", "multipliers"): "Vec<(NavPolyId,cost)>"}
# Voxels: u16 in 1.x, u32 in the port (ADR 005 row 91).
VOXELS = {("HeightSpan", "min_y"), ("HeightSpan", "max_y")}
# Positions that add up: f64 in the port (D1), f32 in 1.x.
WIDE = {("Agent", "position"), ("RvoAgent", "position")}

_ESCAPES = {'"': '\\"', "\\": "\\\\", "\b": "\\b", "\f": "\\f", "\n": "\\n", "\r": "\\r", "\t": "\\t"}


def string(s):
    """serde_json's string: the two-letter escapes, `\\u00xx` for other controls, everything else as it is."""
    return '"' + "".join(_ESCAPES.get(c) or (f"\\u{ord(c):04x}" if c < " " else c) for c in s) + '"'


def fields(pairs, values, owner="", wide=False, without=()):
    parts = []
    for (name, ty), v in zip(pairs, values, strict=True):
        if name in without:
            continue
        ty = "u32" if (owner, name) in VOXELS else COSTS.get((owner, name), ty)
        if wide and (owner, name) in WIDE:
            ty = "[f64;2]"
        parts.append((name, text(ty, v, wide)))
    return "{" + ",".join(f'"{n}":{d}' for n, (d, _) in parts) + "}", "".join(t for _, (_, t) in parts)


def items(ty, v):
    """The element types of a sequence type for the value v."""
    if ty in VECTORS:
        return ["f32"] * VECTORS[ty]
    if m := re.fullmatch(r"Vec<(.+)>", ty):
        return [m[1]] * len(v)
    if m := re.fullmatch(r"\[(.+);(\d+)\]", ty):
        return [m[1]] * int(m[2])
    if ty.startswith("(") and ty.endswith(")"):
        return _split(ty[1:-1])
    raise ValueError(f"no serde form for {ty}")


def text(ty, v, wide=False, without=()):
    """(document, tape) of value `v` of Rust type `ty`; `wide` gives the port's f64 positions; the fields named in `without`
    are left out of the outermost struct."""
    if ty in ("f32", "f64", "cost"):
        t = G.serde_text(v, 64 if ty == "f64" else 32)
        return t, {"f64": "F", "f32": "f", "cost": "c"}[ty] if t != "null" or ty == "cost" else "n"
    if ty in INTS:
        lo, hi = INTS[ty]
        if not lo <= v <= hi:
            raise ValueError(f"{v} is no {ty}")
        return str(v), "i" if lo else "u"
    if ty == "bool":
        return ("true" if v else "false"), "b"
    if ty in NEWTYPES:
        return text(NEWTYPES[ty], v, wide)
    if ty == "HeightSpan" and len(v) == 4:               # the port's own key, after 1.x's: a top that is not the voxel's upper edge (E26)
        d, t = fields(STRUCTS[ty], v[:3], ty, wide, without)
        return (d, t) if v[3] == v[1] else (f'{d[:-1]},"top":{text("f64", v[3])[0]}}}', t + "F")
    if ty in STRUCTS:
        return fields(STRUCTS[ty], v, ty, wide, without)
    if ty in ENUMS:
        name = v if isinstance(v, str) else v[0]
        payload = ENUMS[ty][name]
        if (payload is None) != isinstance(v, str):
            raise ValueError(f"{ty}::{name} does not match {v!r}")
        if payload is None:
            return f'"{name}"', "s"
        d, t = fields(payload, v[1], name, wide)
        return "{" + f'"{name}":{d}' + "}", t
    if m := re.fullmatch(r"Option<(.+)>", ty):
        return ("null", "n") if v is None else text(m[1], v, wide)
    if m := re.fullmatch(r"HashMap<(\w+),(\w+)>", ty):
        if m[1] in STRUCTS:                              # serialize_tile_map writes a sequence of pairs
            return text(f"Vec<({m[1]},{m[2]})>", v, wide)
        parts = [(string(str(k)), text(m[2], x, wide)) for k, x in v]
        return "{" + ",".join(f"{k}:{d}" for k, (d, _) in parts) + "}", "".join(t for _, (_, t) in parts)
    parts = [text(t, x, wide) for t, x in zip(items(ty, v), v, strict=True)]
    return "[" + ",".join(d for d, _ in parts) + "]", "".join(t for _, t in parts)


def sample(ty, rng, f32, owner=""):
    """A value of type `ty`: floats from `f32()`, the rest from `rng`."""
    if ty == "f32":
        return f32()
    if ty in INTS:
        lo, hi = INTS[ty]
        return rng.choice((0, 1, 7, hi, lo, rng.randint(lo, hi), rng.randint(0, min(hi, 1000))))
    if ty == "bool":
        return rng.random() < 0.5
    if ty in NEWTYPES:
        return sample(NEWTYPES[ty], rng, f32)
    if ty in STRUCTS:
        return [[math.inf if rng.random() < 0.2 else f32() for _ in range(5)] if COSTS.get((ty, n)) == "Vec<cost>" else sample(t, rng, f32)
                for n, t in STRUCTS[ty]]
    if ty in ENUMS:
        name = rng.choice([*ENUMS[ty]])
        payload = ENUMS[ty][name]
        return name if payload is None else (name, [sample(t, rng, f32) for _, t in payload])
    if ty.startswith("Option<"):
        return None if rng.random() < 0.4 else sample(ty[7:-1], rng, f32)
    if m := re.fullmatch(r"HashMap<(\w+),(\w+)>", ty):
        if m[1] in STRUCTS:                              # sorted by its coordinates, as 1.1.0 writes it
            keys = sorted({(rng.randint(-9, 9), rng.randint(-9, 9)) for _ in range(rng.choice((0, 1, 3)))})
            return [[list(k), sample(m[2], rng, f32)] for k in keys]
        return [(k, sample(m[2], rng, f32)) for k in rng.sample(range(100), rng.choice((0, 1, 3)))]
    if ty.startswith("Vec<"):
        return [sample(ty[4:-1], rng, f32) for _ in range(rng.choice((0, 1, 2, 5)))]
    return [sample(t, rng, f32) for t in items(ty, None)]
