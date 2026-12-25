"""The golden module `influence`: InfluenceMap (influence.rs), made, changed and asked, and its JSON.

The values are the model's (model/paths.py), which `sweep.py --only grid/influence` and `--only grid/areas` hold to the truth.

`InfluenceMap::edit` is a map made and then changed: its sides and cell size, and the changes, each a method's name and its arguments. The
outputs are the answers to the questions among them, then the bits of every value, row by row: 8 hex digits, or `nan`.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model import paths
from model.rules import EPSILON, F32_MAX

from . import json as JSON
from .grid import SIZES, TINY

NAN, INF = math.nan, math.inf
VALUES = [1.0, -1.0, .5, 0.0, -0.0, NAN, INF, -INF, F32_MAX, -F32_MAX, TINY, -TINY, 2.0 ** 24, M.f32(.1), M.f32(-3.3)]
FACTORS = [0.0, -0.0, 1.0, .5, M.f32(.95), M.f32(.1), TINY, EPSILON, M.from_bits32(0x3F7FFFFF), M.from_bits32(0x3F800001), 2.0, -1.0, NAN, INF, -INF]

# By method: the kinds of its arguments, and what it does to the model's map; a question gives its answer's token.
EDITS = {
    "set": ("iih", lambda m, *a: m.set(*a)),
    "add": ("iih", lambda m, *a: m.add(*a)),
    "stamp_circle": ("hhhh", lambda m, x, y, r, v: m.stamp_circle((x, y), r, v)),
    "decay": ("h", lambda m, f: m.decay(f)),
    "clear": ("", lambda m: m.clear()),
    "get": ("ii", lambda m, x, y: G.h(m.get(x, y))),
    "sample": ("hh", lambda m, x, y: G.h(m.sample((x, y)))),
    "max_value": ("", lambda m: G.h(m.max_value())),
    "min_value": ("", lambda m: G.h(m.min_value())),
}


def edit_row(m, width, height, size, script):
    g = paths.InfluenceMap(width, height, size)
    told, out = [G.i(width), G.i(height), G.h(size)], []
    for name, *args in script:
        kinds, act = EDITS[name]
        told += [G.s(name), *(G.h(a) if k == "h" else G.i(a) for k, a in zip(kinds, args, strict=True))]
        answer = act(g, *args)
        out += [answer] if answer else []
    m.row("InfluenceMap::edit", "A", told, [*out, G.s(",".join("nan" if math.isnan(v) else f"{M.bits32(v):08x}" for v in g.values))])


def made(m):
    """`new` has an answer for every size: a cell size too small, or none, is 2^-23, an infinite one the largest f32, and too many cells are none."""
    for size in (*SIZES, EPSILON, M.from_bits32(0x33FFFFFF), TINY, F32_MAX, 0.0, -0.0, -1.0, NAN, INF, -INF):
        for w, h in ((3, 2), (0, 0), (0, 5), (7, 0), (2 ** 63 - 1, 0), (2 ** 63 - 1, 2), (2 ** 32, 2 ** 31), (3, 2 ** 62), (2 ** 62, 3), (2 ** 32, 2 ** 32), (2 ** 63 - 1, 2 ** 63 - 1)):
            g = paths.InfluenceMap(w, h, size)
            m.row("InfluenceMap::new", "A", [G.i(w), G.i(h), G.h(size)], [G.i(g.width), G.i(g.height), G.h(g.cell_size), G.v(len(g.values))],
                  "1.x has no memory" if 2 ** 63 <= w * h < 2 ** 64 else "1.x: infinity" if size == INF else "")


def edits(m, rng):
    ask = [("max_value",), ("min_value",)]
    corners = [("get", x, y) for x, y in ((0, 0), (3, 3), (4, 0), (0, 4), (10, 10), (-1, 0), (0, -1), (2 ** 63 - 1, 0), (-2 ** 63, 0))]
    around = [("sample", x, y) for x, y in ((-3.0, -3.0), (-.5, .5), (.5, -.5), (NAN, .5), (.5, NAN), (-INF, .5), (INF, .5), (4.5, .5), (.5, .5), (-0.0, -0.0), (-TINY, 0.0),
                                            (4.0, 0.0), (M.from_bits32(0x407FFFFF), 0.0), (F32_MAX, F32_MAX))]
    full = [("set", x, y, float(4 * y + x + 1)) for y in range(4) for x in range(4)]
    for w, h, size, script in (
            (4, 4, 1.0, [("set", 2, 3, 5.0), ("add", 1, 1, 3.0), ("add", 1, 1, 2.0), *ask, *corners]), (4, 4, 1.0, [("set", 0, 0, 7.0), *around]), (4, 4, 1.0, full),
            (4, 4, 1.0, [("set", 0, 0, -5.0), ("set", 1, 1, 10.0), ("set", 2, 2, 3.0), *ask]), (0, 0, 1.0, [*ask, ("get", 0, 0), ("clear",), ("decay", .5), ("sample", 0.0, 0.0)]),
            (0, 5, 1.0, [*ask, ("stamp_circle", 0.0, 0.0, 9.0, 1.0)]), (3, 1, 1.0, [("set", k, 0, NAN) for k in range(3)] + ask),
            (3, 1, 1.0, [("set", 0, 0, -0.0), *ask, ("set", 1, 0, -0.0), ("set", 2, 0, 0.0), *ask, ("set", 0, 0, NAN), *ask]),
            (3, 1, 1.0, [("set", 0, 0, 0.0), ("set", 1, 0, -0.0), ("set", 2, 0, -0.0), *ask]), (2, 1, 1.0, [("set", 0, 0, INF), ("set", 1, 0, -INF), *ask]),
            (2, 1, 1.0, [("set", 0, 0, INF), ("set", 1, 0, INF), *ask, ("set", 0, 0, -INF), ("set", 1, 0, -INF), *ask]),
            (2, 2, 1.0, [("set", 0, 0, F32_MAX), ("add", 0, 0, F32_MAX), ("add", 1, 0, TINY), ("add", 1, 0, -TINY), ("set", 0, 1, -0.0), ("add", 0, 1, -0.0), ("set", 1, 1, 2.0 ** 24),
                         ("add", 1, 1, 1.0)]), (10, 10, 2.0, [("set", 1, 1, 7.0), ("sample", 2.5, 2.5), ("sample", 2.0, 3.5), ("sample", 4.0, 2.0)]),
            (10, 10, 1.0, [("stamp_circle", 5.0, 5.0, 1.5, 1.0), ("get", 5, 5), ("get", 0, 0)]), (9, 9, 1.0, [("stamp_circle", 4.5, 4.5, r, 1.0) for r in (0.0, 1.0, 2.0, 3.0)])):
        edit_row(m, w, h, size, script)
    for x, y in ((INF, 0.0), (0.0, -INF), (NAN, 0.0), (0.0, NAN), (1.5, 1.5)):
        edit_row(m, 3, 3, 1.0, [("stamp_circle", x, y, r, v) for r, v in ((1.0, 1.0), (INF, 2.0), (-1.0, 4.0), (NAN, 8.0), (F32_MAX, 16.0))])
    for f in FACTORS:                                           # every kind of value by every kind of factor, in lanes of four and what is left
        edit_row(m, 5, 3, 1.0, [("set", k % 5, k // 5, v) for k, v in enumerate(VALUES)] + [("decay", f), *ask])
    for w, h in ((64, 1), (65, 1), (9, 15), (16, 16), (130, 1)):    # lengths on both sides of what the port's lanes take at once
        for f in (M.f32(.95), 0.0):
            edit_row(m, w, h, 1.0, [("stamp_circle", M.f32(rng.uniform(0, w)), M.f32(rng.uniform(0, h)), M.f32(rng.uniform(9, 99)), M.f32(rng.uniform(-9, 9))) for _ in range(5)]
                     + [("decay", f), *ask])
    for _ in range(260):
        w, h, size = rng.randint(1, 12), rng.randint(1, 9), rng.choice(SIZES)
        at = lambda n: rng.choice((rng.randrange(n), rng.randrange(n), rng.randint(-2, n + 1)))  # noqa: E731
        near = lambda n: M.f32(rng.choice((rng.uniform(-1, n + 1), rng.randint(0, 2 * n) / 2)) * size)  # noqa: E731
        few = [M.f32(rng.uniform(-9, 9)) for _ in range(3)] + [rng.choice(VALUES)]
        script = []
        for _ in range(rng.randint(1, 14)):
            name = rng.choice([*EDITS, "stamp_circle", "stamp_circle", "decay"])
            script.append({"set": (name, at(w), at(h), rng.choice(few)), "add": (name, at(w), at(h), rng.choice(few)), "get": (name, at(w), at(h)),
                           "stamp_circle": (name, near(w), near(h), M.f32(rng.choice((0, .5, 1, 2.5, -1, rng.uniform(0, 7))) * size), rng.choice(few)),
                           "decay": (name, rng.choice((*FACTORS, M.f32(rng.random()), M.f32(rng.random())))), "sample": (name, near(w), near(h))}.get(name, (name,)))
        edit_row(m, w, h, size, script)


def documents(m, rng):
    """Maps written and read, and what 1.1.0 refuses for not fitting together. A value that is not finite is `null`, which it does not read."""
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), 0.5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    maps = []
    for _ in range(12):
        w, h = rng.randint(1, 5), rng.randint(1, 4)
        maps.append([w, h, rng.choice(SIZES), [number() for _ in range(w * h)]])
    docs = JSON.struct_docs("InfluenceMap", maps)
    of = lambda w, h, s, v: f'{{"width":{w},"height":{h},"cell_size":{s},"values":{v}}}'.encode()  # noqa: E731
    docs += [of(2, 2, "1.0", v) for v in ("[]", "[1]", "[1,2,3]", "[1,2,3,4]", "[1,2,3,4,5]", "[0,-0,1e-46,-1e39]", "[1,2,3,1e39]", "[1,2,3,1e400]", "[1,2,3,null]", '[1,2,3,"4"]', "[[1,2],[3,4]]", "null")]
    docs += [of(1, 1, s, "[0.0]") for s in ("0.0", "-0.0", "-1.0", "1e-46", "1e-45", "1e-8", "3.4028235e38", "1e39", "-1e39", "1e400", "null", '"1"')]
    docs += [of(w, h, "1", "[]") for w, h in ((0, 0), (0, 7), (7, 0), (0, 2 ** 63 - 1), (2 ** 63 - 1, 0), (2 ** 63, 0), (0, 2 ** 64 - 1), (2 ** 32, 2 ** 32), (2 ** 63 - 1, 2), (2 ** 62, 4),
                                              (2 ** 63 - 1, 2 ** 63 - 1), (-1, 0), ("1.0", 0), ("-0", 0), (2 ** 64, 0))]
    docs += [of(2 ** 32, 2 ** 32 + 1, "1", "[1]"), of(2 ** 63 - 1, 2 ** 63 - 1, "1", "[1]")]      # products that wrap round to how many there are
    for doc in docs + JSON.mutations(docs[:12], rng, 200):
        JSON.read_row(m, "InfluenceMap", doc)
    for k in range(12):
        v = [2, 2, rng.choice((1.0, INF, NAN)) if k else 1.0, [rng.choice(VALUES) for _ in range(4)] if k else [NAN, INF, -INF, -0.0]]
        size = paths.InfluenceMap(1, 1, v[2]).cell_size
        m.row("serde_json::to_string<InfluenceMap>", "A", [G.i(2), G.i(2), G.h(v[2]), *map(G.h, v[3])], [G.s(J.text("InfluenceMap", [2, 2, size, v[3]])[0])])


def emit():
    m = G.Module("influence")
    rng = random.Random(409)
    made(m)
    edits(m, rng)
    documents(m, rng)
    return m
