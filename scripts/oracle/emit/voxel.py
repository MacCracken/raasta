"""The golden module `voxel`: positions of voxels, and volumes: their voxels, costs, places, paths and documents (voxel.rs).

The answers are the model's (model/voxel.py), which `sweep.py --only volumes` and `--only voxel_places` hold to the truth.

`NavVolume` is a volume that is made and then changed: a text of steps with blanks between them. `N` and the sides and the cell size makes it, or `D` and
a document; `O2,0,1,0` closes the voxel (2, 0, 1) and `O2,0,1,1` opens it, `C2,0,1:` and an f32 is what it costs, `P0,0,0>4,4,4` asks for a path, and
`G2,0,1` looks at a voxel. Behind the answers stand the document, the least cost and how many voxels have it.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model import voxel as V
from model.rules import EPSILON, F32_MAX
from sweeps import baking as S
from sweeps.grid import beside

from . import json as JSON

NAN, INF, TINY = math.nan, math.inf, 2.0 ** -149
LOW, HIGH = -2 ** 31, 2 ** 31 - 1
SIZES = [M.f32(s) for s in (1, .1, .25, .3, .7, 2, 3.3, 1e-3, 1e6, 1 / 3, 1e-40, 3e38)]


def words(v):
    bits, n = sum(1 << i for i, on in enumerate(v.open) if on), (len(v.open) + 63) // 64
    bits |= (1 << 64 * n) - (1 << len(v.open))                  # the bits past the last voxel are 1
    return [bits >> 64 * k & 2 ** 64 - 1 for k in range(n)]


def document(v):
    return J.text("NavVolume", [*v.size, v.cell_size, words(v), v.costs])[0]


def script(m, steps, note=""):
    v, text, gave = None, [], []
    for what, *more in steps:
        if what == "N":
            v = V.NavVolume(*more[0], M.f32(more[1]))
            text.append("N" + ",".join(map(str, more[0])) + f":{M.bits32(M.f32(more[1])):08x}")
        elif what == "D":
            size, cell, is_open, costs = more
            v = V.NavVolume.loaded(size, M.f32(cell), is_open, [M.f32(c) for c in costs])
            text.append("D" + J.text("NavVolume", [*size, M.f32(cell), words(v), [M.f32(c) for c in costs]])[0])
        elif what == "O":
            p, on = more
            v.set_navigable(p, bool(on))
            text.append("O" + ",".join(map(str, (*p, int(on)))))
        elif what == "C":
            p, cost = more
            v.set_cost(p, M.f32(cost))
            text.append("C" + ",".join(map(str, p)) + f":{M.bits32(M.f32(cost)):08x}")
        elif what == "G":
            p, = more
            text.append("G" + ",".join(map(str, p)))
            gave.append(f"{int(v.navigable(p))}:{M.bits32(v.cost(p)):08x}")
        else:
            a, b = more
            text.append("P" + ",".join(map(str, a)) + ">" + ",".join(map(str, b)))
            path = v.find_path(a, b)
            gave.append(">".join(",".join(map(str, p)) for p in path) if path else "-")
    m.row("NavVolume", "S", [G.s(" ".join(text))], [G.s(" ".join(gave)), G.s(document(v)), G.h(v.least), G.i(v.least_cells)], note)


# ── volumes ─────────────────────────────────────────────────────────────────────────────────────────────────────────

def named(m):
    corner = lambda *s: ("P", (0, 0, 0), tuple(c - 1 for c in s))  # noqa: E731
    for size in ((1, 1, 1), (3, 1, 1), (1, 1, 5), (1, 4, 1), (2, 2, 2), (5, 4, 3), (10, 10, 10), (65, 1, 1), (4, 4, 4), (0, 0, 0), (0, 3, 3), (3, 0, 2), (2, 3, 0), (2 ** 31, 0, 0), (2 ** 31 + 1, 0, 0), (0, 2 ** 31, 2 ** 31), (2 ** 21, 2 ** 21, 2 ** 21), (2 ** 63 - 1, 2, 2), (2 ** 32, 2 ** 31, 2 ** 31)):
        ask = [corner(*size), ("P", tuple(c - 1 for c in size), (0, 0, 0)), ("G", (0, 0, 0)), ("G", size)] if max(size) <= HIGH else [("P", (0, 0, 0), (0, 0, 1)), ("G", (0, HIGH, HIGH))]
        script(m, [("N", size, 1), *ask], f"{size}")
    for cell in (0, -1, NAN, INF, -INF, TINY, EPSILON, EPSILON / 2, F32_MAX, .5):
        script(m, [("N", (2, 1, 1), cell)], f"a cell size of {cell}")
    three = (3, 3, 3)
    closed = lambda *some: [("O", p, 0) for p in some]  # noqa: E731
    every = [(x, y, z) for z in range(3) for y in range(3) for x in range(3)]
    script(m, [("N", (3, 1, 1), 1), *closed((1, 0, 0)), ("P", (0, 0, 0), (2, 0, 0))], "a wall in a row")
    script(m, [("N", three, 1), *closed(*every[1:-1]), corner(*three)], "nothing but the ends")
    script(m, [("N", three, 1), ("P", (1, 1, 1), (1, 1, 1)), ("P", (-1, 0, 0), (1, 1, 1)), ("P", (1, 1, 1), (3, 0, 0)), *closed((1, 1, 1)), ("P", (1, 1, 1), (1, 1, 1)), ("P", (0, 0, 0), (1, 1, 1)), ("P", (1, 1, 1), (0, 0, 0)), corner(*three)], "ends that are closed or outside")
    script(m, [("N", (2, 2, 1), 1), *closed((1, 0, 0), (0, 1, 0)), corner(2, 2, 1)], "between two solid voxels")
    for p in [q for q in ((x, y, z) for z in (0, 1) for y in (0, 1) for x in (0, 1)) if any(q) and not all(q)]:       # a step along three axes past one solid voxel
        script(m, [("N", (2, 2, 2), 1), *closed(p), corner(2, 2, 2), ("P", (1, 1, 1), (0, 0, 0)), ("P", (1, 0, 1), (0, 1, 0)), ("P", (0, 0, 1), (1, 1, 0))], f"past {p}")
    for d in every:                                             # each step, over ground that costs otherwise at its end
        script(m, [("N", three, 1), *(("C", q, 3 + .5 * k) for k, q in enumerate(every)), ("P", (1, 1, 1), d), ("P", d, (1, 1, 1))], f"a step to {d}")
    script(m, [("N", (10, 1, 10), 1), *(("C", (5, 0, z), 1000) for z in range(1, 10)), ("P", (0, 0, 5), (9, 0, 5))], "a dear wall")
    script(m, [("N", (10, 3, 1), 1), *(("C", (x, 2, 0), .1) for x in range(10)), ("P", (0, 0, 0), (9, 0, 0))], "a cheap row")
    for cost in (NAN, -5, -0.0, 0, INF, -INF, TINY, F32_MAX, 1, .5, 2):
        script(m, [("N", (3, 2, 1), 1), ("C", (1, 0, 0), cost), ("P", (0, 0, 0), (2, 0, 0)), ("P", (0, 0, 0), (1, 0, 0)), ("P", (1, 0, 0), (2, 1, 0)), ("G", (1, 0, 0)), ("C", (1, 0, 0), 1), ("P", (0, 0, 0), (2, 0, 0))], f"a cost of {cost}")
    script(m, [("N", (2, 2, 1), 1), ("C", (0, 0, 0), .5), ("C", (1, 0, 0), .5), ("C", (0, 0, 0), .5), ("C", (0, 0, 0), .75), ("C", (1, 0, 0), 9), ("C", (0, 0, 0), 3), ("C", (1, 1, 0), 0), ("C", (1, 1, 0), 0), ("C", (1, 1, 0), INF)], "costs that fall and rise")
    script(m, [("N", (2, 2, 2), 1), *(("O", p, on) for p in ((-1, 0, 0), (0, -1, 0), (0, 0, -1), (2, 0, 0), (0, 2, 0), (0, 0, 2), (HIGH, 1, 1), (1, LOW, 1)) for on in (0, 1)), *(("C", p, 9) for p in ((-1, 0, 0), (0, 2, 0), (0, 0, 2))), *(("G", p) for p in ((-1, 0, 0), (0, 0, 2), (1, 1, 1)))], "edits outside")
    for size, costs in (((3, 1, 1), [1.0, -2.0, INF]), ((2, 1, 1), [3.0, 3.0]), ((2, 2, 1), [.5, .5, 2.0, -0.0]), ((1, 1, 1), [-INF])):
        script(m, [("D", size, 2.0 ** -40, [True] * len(costs), costs), corner(*size), ("C", (0, 0, 0), 1)], "from a file")


def volumes(m, rng):
    """As in the sweep `volumes`: solid voxels, costs of every kind, and changes of them."""
    for case in range(260):
        v = S.volume(rng, V.PORT, 6 if case % 9 else 9)
        spots = [v.cell(i) for i in range(len(v.open))]
        steps = [("D", v.size, 1.0, v.open, v.costs)] if case % 3 == 0 else [("N", v.size, 1.0), *(("O", p, 0) for p in spots if not v.navigable(p)), *(("C", p, v.cost(p)) for p in spots if v.cost(p) != 1.0)]
        for _ in range(rng.choice((0, 3, 12))):
            p = tuple(rng.randint(-1, s) if rng.random() < .1 else rng.randrange(s) for s in v.size)
            steps.append(rng.choice((("O", p, rng.randrange(2)), ("C", p, rng.choice((.05, 1.0, 1.0, 2.0, -3.0, NAN))), ("G", p))))
        steps += [("P", *(tuple(rng.randint(-1, s) if rng.random() < .05 else rng.randrange(s) for s in v.size) for _ in "ab")) for _ in range(5)]
        script(m, steps)


# ── positions ───────────────────────────────────────────────────────────────────────────────────────────────────────

def positions(m, rng):
    ends = [(0, 0, 0), (3, 4, 5), (3, 3, 3), (-5, 2, 0), (LOW, LOW, LOW), (HIGH, HIGH, HIGH), (LOW, HIGH, 0), (0, 0, HIGH), (2 ** 24 + 1, 2 ** 24, 1)]
    pairs = [(a, b) for a in ends for b in ends]
    for _ in range(150):
        top = rng.choice((3, 9, 1000, 10 ** 6, 2 ** 31 - 1))
        pairs.append(tuple(tuple(rng.randint(-top, top) for _ in "xyz") for _ in "ab"))
    for a, b in pairs:
        told, far = [G.i(c) for c in (*a, *b)], V.chebyshev_distance(a, b)
        m.row("VoxelPos::chebyshev_distance", "A", told, [G.i(far)], "1.x overflows" if far > HIGH else "")
        m.row("VoxelPos::distance_3d", "B", told, [G.h(M.f32(V.distance_3d(a, b)))])
    for size in SIZES:
        v = V.NavVolume(1, 1, 1, size)
        for k in range(24):
            at = [rng.choice((0, -1, rng.randint(-9, 99), rng.randint(-10 ** 6, 10 ** 7), rng.randint(LOW, HIGH), LOW, HIGH)) for _ in "xyz"]
            m.row("NavVolume::voxel_to_world", "B", [G.h(size), *map(G.i, at)], [G.h(c) for c in v.voxel_to_world(at)])
            p = [beside(M.f32(c * v.cell_size), rng.randint(-1, 1)) for c in at]
            if k < 7:
                p[k % 3] = (NAN, INF, -INF, -0.0, F32_MAX, TINY, -TINY)[k]
            got = v.world_to_voxel(p)
            m.row("NavVolume::world_to_voxel", "A", [G.h(size), *map(G.h, p)], [G.NONE] if got is None else [G.i(c) for c in got])


def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    docs = JSON.struct_docs("VoxelPos", [[1, 2, 3], [LOW, HIGH, 0], [-7, 0, 7]])
    for doc in docs + JSON.mutations(docs[:3], rng, 60):
        JSON.read_row(m, "VoxelPos", doc)
    some = [[2, 1, 3, .5, [2 ** 64 - 1], [1.0, INF, 0.0, .25, 3.0, number()]], [5, 13, 1, 1e-9, [2 ** 64 - 1, 2 ** 63 + 5], [abs(number()) for _ in range(65)]], [0, 7, 1, 2.0, [], []]]
    some[1][3] = M.f32(1e-9)
    docs = JSON.struct_docs("NavVolume", some)
    whole = lambda w, h, d, size, bits, costs: f'{{"width":{w},"height":{h},"depth":{d},"cell_size":{size},"navigable":{bits},"costs":{costs}}}'.encode()  # noqa: E731
    docs += [whole(*x) for x in ((4, 4, 4, 1, "[]", "[]"), (1, 1, 1, 1, "[1]", "[-3]"), (1, 1, 1, 1, "[1]", "[null]"), (1, 1, 1, 0, "[1]", "[1]"), (1, 1, 1, -1, "[1]", "[1]"), (1, 1, 1, "1e39", "[1]", "[1]"), (1, 1, 1, "1e-40", "[1]", "[1]"), (0, 0, 0, 1, "[]", "[]"), (0, 0, 0, 1, "[1]", "[]"), (1, 1, 1, 1, "[1,1]", "[1]"),
                                 (1, 1, 1, 1, "[1]", "[1,1]"), (2 ** 31 + 1, 0, 1, 1, "[]", "[]"), (2 ** 32, 2 ** 32, 1, 1, "[]", "[]"), (2 ** 32, 2 ** 32, 0, 1, "[]", "[]"), (2 ** 22, 2 ** 21, 2 ** 21, 1, "[]", "[]"), (2 ** 21, 2 ** 21, 2 ** 21, 1, "[]", "[]"), (0, 2 ** 31, 2 ** 31, 1, "[]", "[]"), (1, 1, 1, 1, "[18446744073709551616]", "[1]"), (1, 1, 1, 1, "[-1]", "[1]"),
                                 (1, 1, 1, 1, "[1]", "[1e39]"), (1, 1, 1, 1, "[1]", '["1"]'), (-1, -1, 1, 1, "[1]", "[1]"))]
    for doc in docs + JSON.mutations(docs[:3], rng, 90):
        JSON.read_row(m, "NavVolume", doc)


def emit():
    m = G.Module("voxel")
    named(m)
    volumes(m, random.Random(3401))
    positions(m, random.Random(3402))
    documents(m, random.Random(3403))
    return m
