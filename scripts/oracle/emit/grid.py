"""The golden module `grid`: 1.1.0's GridPos, and NavGrid's cells, costs, places and JSON (grid.rs; the searches join with their parts).

The values are the model's (model/grid.py), which `sweep.py --only grid/` holds to the truth: `places`, `distances`, `areas`, and in
`least_paths` the least cost that is kept in step. A map is a text, row by row: `#` a closed cell and `.` an open one.

`NavGrid::edit` is a grid made and then changed: its sides and cell size, and the changes, each a method's name and its arguments. The
outputs are the answers to the questions among them, then the grid's JSON, the least cost, how many cells have it, and how many costs are
not 1. The bits past the last cell of a bitset are 1 in a new grid, and what the document had in one that is read.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import grid as model
from model import jsontext as J
from model.rules import EPSILON, F32_MAX

from . import json as JSON

NAN, INF, TINY = math.nan, math.inf, 2.0 ** -149
LOW, HIGH = -2 ** 31, 2 ** 31 - 1
SIZES = [M.f32(s) for s in (1, .1, .25, .3, .7, 2, 3.3, 1e-3, 1e6, 1 / 3, 1e-40, 3e38)]


def words(g):
    bits = sum(1 << i for i, on in enumerate(g.open) if on)
    n = (len(g.open) + 63) // 64
    bits |= (1 << 64 * n) - (1 << len(g.open))
    return [bits >> 64 * k & 2 ** 64 - 1 for k in range(n)]


def drawn(g):
    return G.s("".join(".#"[not on] for on in g.open))


def value(g):
    return [g.width, g.height, g.cell_size, words(g), g.costs, g.allow_diagonal]


# ── a grid that is changed ──────────────────────────────────────────────────────────────────────────────────────────

# By method: the kinds of its arguments, and what it does to the model's grid; a question gives its answer's tokens.
EDITS = {
    "set_walkable": ("iii", lambda g, x, y, on: g.set_walkable(x, y, bool(on))),
    "set_cost": ("iih", lambda g, x, y, c: g.set_cost(x, y, c)),
    "block_rect": ("iiii", lambda g, *r: g.fill_rect(*r, False)),
    "unblock_rect": ("iiii", lambda g, *r: g.fill_rect(*r, True)),
    "block_circle": ("hhh", lambda g, x, y, r: g.fill_circle((x, y), r, False)),
    "unblock_circle": ("hhh", lambda g, x, y, r: g.fill_circle((x, y), r, True)),
    "set_cost_rect": ("iiiih", lambda g, *a: g.set_cost_rect(*a)),
    "clear": ("", lambda g: g.__init__(g.width, g.height, g.cell_size)),
    "is_walkable": ("ii", lambda g, x, y: G.i(g.walkable(x, y))),
    "cost": ("ii", lambda g, x, y: G.h(g.cost(x, y))),
}


def edit_row(m, width, height, size, script):
    g = model.NavGrid(width, height, size)
    told, out = [G.i(width), G.i(height), G.h(size)], []
    for name, *args in script:
        kinds, act = EDITS[name]
        told += [G.s(name), *(G.h(a) if k == "h" else G.i(a) for k, a in zip(kinds, args, strict=True))]
        answer = act(g, *args)
        out += [answer] if answer else []
    assert (g.min_cost, g.min_cells, g.non_unit) == g.cost_stats()
    m.row("NavGrid::edit", "A", told, [*out, G.s(J.text("NavGrid", value(g))[0]), G.h(g.min_cost), G.i(g.min_cells), G.i(g.non_unit)])


def edits(m, rng):
    costs = [1.0, 1.0, .5, .25, 2.0, 0.0, -0.0, -5.0, NAN, INF, -INF, EPSILON, TINY, F32_MAX, M.from_bits32(0x3F7FFFFF), M.from_bits32(0x33FFFFFF)]
    # What 1.1.0's tests and documentation say, and each edge from both sides.
    whole = (LOW, LOW, HIGH, HIGH)
    for w, h, script in (
            (4, 4, [("set_cost", 1, 1, .5), ("set_cost", 2, 2, .5), ("set_cost", 3, 3, 4.0), ("set_cost", 1, 1, 1.0), ("set_cost", 2, 2, 3.0)]),
            (4, 4, [("set_cost_rect", 0, 0, 3, 3, .25), ("set_cost_rect", 0, 0, 3, 3, 1.0), ("set_cost", 0, 0, M.f32(.1)), ("clear",)]),
            (4, 1, [("set_cost", k, 0, c) for k, c in enumerate((NAN, -5.0, INF, 0.0))] + [("cost", k, 0) for k in range(-1, 5)]),
            (10, 10, [("block_rect", *whole), ("is_walkable", 5, 5), ("unblock_rect", *whole), ("set_cost_rect", *whole, 2.0), ("cost", 7, 3)]),
            (10, 10, [("block_circle", 0.0, 0.0, 1e6), ("is_walkable", 9, 9), ("unblock_circle", 0.0, 0.0, INF), ("block_circle", 0.0, 0.0, NAN)]),
            (3, 3, [("block_rect", 2, 2, 1, 1), ("block_rect", 1, 1, 1, 1), ("set_cost_rect", 0, 2, 2, 0, 5.0), ("set_cost_rect", 0, 0, 0, 0, NAN)]),
            (3, 2, [("is_walkable", x, y) for x, y in ((0, 0), (2, 1), (3, 1), (2, 2), (-1, 0), (0, -1), (HIGH, HIGH), (LOW, LOW))]),
            (3, 2, [(name, x, y, a) for name, a in (("set_walkable", 0), ("set_cost", 9.0)) for x, y in ((3, 0), (0, 2), (-1, 1), (1, -1), (LOW, HIGH))]),
            (64, 1, [("set_walkable", k, 0, 0) for k in (0, 31, 32, 62, 63)]), (65, 1, [("set_walkable", 64, 0, 0), ("set_walkable", 63, 0, 0)]),
            (13, 10, [("block_rect", 0, 0, 12, 9), ("unblock_rect", 11, 4, 12, 5)]), (0, 0, [("clear",), ("cost", 0, 0), ("is_walkable", 0, 0)]),
            (0, 3, [("block_rect", *whole), ("set_cost", 0, 0, 2.0)]), (3, 0, [("block_circle", 0.0, 0.0, 9.0)])):
        edit_row(m, w, h, 1.0, script)
    for x, y in ((INF, 0.0), (0.0, -INF), (NAN, 0.0), (0.0, NAN), (INF, INF)):
        edit_row(m, 3, 3, 1.0, [("block_circle", x, y, r) for r in (1.0, INF, -1.0)])
    for _ in range(180):
        w, h, size = rng.randint(1, 12), rng.randint(1, 9), rng.choice(SIZES[:6])
        at = lambda n: rng.choice((rng.randrange(n), rng.randrange(n), rng.randint(-2, n + 1)))  # noqa: E731
        few = [rng.choice(costs) for _ in range(3)]
        script = []
        for _ in range(rng.randint(1, 14)):
            name = rng.choice([*EDITS, "set_cost", "set_cost_rect", "set_cost"])
            x, y, cost = at(w), at(h), rng.choice(few)
            script.append({
                "set_walkable": (name, x, y, rng.randrange(2)), "set_cost": (name, x, y, cost), "clear": (name,), "cost": (name, x, y), "is_walkable": (name, x, y),
                "set_cost_rect": (name, x, y, x + rng.randint(-1, 5), y + rng.randint(-1, 4), cost),
            }.get(name) or ((name, x, y, x + rng.randint(-1, 5), y + rng.randint(-1, 4)) if name.endswith("rect") else
                            (name, *(M.f32(rng.choice((rng.uniform(-1, n + 1), rng.randint(0, 2 * n) / 2)) * size) for n in (w, h)),
                             M.f32(rng.choice((0, .5, 1, 2.5, -1, rng.uniform(0, 5))) * size))))
        edit_row(m, w, h, size, script)


# ── the rest ────────────────────────────────────────────────────────────────────────────────────────────────────────

def cells_apart(m, rng):
    g = model.NavGrid(1, 1)
    ends = [(0, 0), (3, 4), (3, 3), (-5, 2), (LOW, LOW), (HIGH, HIGH), (LOW, HIGH), (HIGH, 0), (2 ** 24 + 1, 2 ** 24), (7, 7)]
    pairs = [(a, b) for a in ends for b in ends]
    for _ in range(150):
        top = rng.choice((9, 1000, 10 ** 6, 2 ** 31 - 1))
        pairs.append(tuple((rng.randint(-top, top), rng.randint(-top, top)) for _ in "ab"))
    for a, b in pairs:
        told = [G.i(c) for c in (*a, *b)]
        far = max(abs(p - q) for p, q in zip(a, b)) + min(abs(p - q) for p, q in zip(a, b))
        m.row("GridPos::manhattan_distance", "A", told, [G.i(far)], "1.x overflows" if far > HIGH or max(abs(p - q) for p, q in zip(a, b)) > HIGH else "")
        m.row("GridPos::octile_distance", "B", told, [G.h(M.f32(g.octile(a, b)))])


def made(m):
    """New grids: `try_new`, which says what is wrong, and `new`, which has an answer for everything."""
    for size in (*SIZES, EPSILON, M.from_bits32(0x33FFFFFF), TINY, F32_MAX, 0.0, -0.0, -1.0, NAN, INF, -INF):
        for w, h in ((3, 2), (0, 0), (0, 5), (2 ** 31, 0), (2 ** 31 + 1, 0), (0, 2 ** 63 - 1), (2 ** 63 - 1, 2), (2 ** 33, 2 ** 31)):
            told, good = [G.i(w), G.i(h), G.h(size)], math.isfinite(size) and size > 0
            wide = max(w, h) > 2 ** 31
            note = "1.x makes it" if good and wide and w * h < 2 ** 64 else ""
            m.row("NavGrid::try_new", "A", told, [G.i(w), G.i(h), G.h(size)] if good and not wide else [G.err("GridOverflow" if good else "InvalidCellSize")], note)
            if good and not wide:
                m.row("NavGrid::new", "A", told, told)
            else:
                m.row("NavGrid::new", "A", told, [G.i(1), G.i(1), G.h(F32_MAX if size == INF else max(size, EPSILON) if math.isfinite(size) else EPSILON)], note)


def places(m, rng):
    """Positions on, before and after the edges of cells, up to where an i32 ends; and the middles of cells."""
    from sweeps.grid import beside, last_before
    seen = [(s, x) for s in (1.0, SIZES[1]) for x in (0.0, -0.0, TINY, -TINY, INF, -INF, NAN, F32_MAX, -F32_MAX)]
    for _ in range(420):
        size, k = rng.choice(SIZES), rng.choice((rng.randint(-9, 9), rng.randint(-10 ** 6, 10 ** 6), rng.randint(LOW, HIGH), LOW, HIGH))
        if abs(k * size) < F32_MAX:
            seen.append((size, beside(M.f32(k * size), rng.choice((-1, 0, 1)))))
    for _ in range(80):
        size, _, x = last_before(rng)
        if M.f32(x) == x:
            seen.append((size, x))
    for k, (size, x) in enumerate(seen):
        g, y = model.NavGrid(1, 1, size), seen[k - 1][1]
        at = g.world_to_grid((x, y))
        m.row("NavGrid::world_to_grid", "A", [G.h(size), G.h(x), G.h(y)], [G.NONE] if at is None else [G.i(c) for c in at], "" if at else "1.x: cell 0")
    for size in SIZES:
        for _ in range(14):
            cell = [rng.choice((rng.randint(-9, 9), rng.randint(-10 ** 7, 10 ** 7), LOW, HIGH)) for _ in "xy"]
            m.row("NavGrid::grid_to_world", "B", [G.h(size), *map(G.i, cell)], [G.h(c) for c in model.NavGrid(1, 1, size).grid_to_world(cell)])


def nearest(m, rng):
    far = [(LOW, LOW), (HIGH, HIGH), (LOW, HIGH), (HIGH, 0), (0, LOW), (LOW, 3), (-1, -1)]
    for k in range(330):
        g = model.NavGrid(rng.randint(1, 11), rng.randint(1, 11))
        wall = rng.choice((0, .5, .8, .95, .95, 1.0))
        g.open = [rng.random() >= wall for _ in g.open]
        at = far[k // 5 % 7] if k % 5 == 0 else (rng.randint(-3, 13), rng.randint(-3, 13)) if k % 5 < 4 else (rng.randint(-90, 90), rng.randint(-90, 90))
        found = g.nearest_walkable(at)
        m.row("NavGrid::nearest_walkable", "S", [G.i(g.width), G.i(g.height), drawn(g), *map(G.i, at)], [G.NONE] if found is None else [G.i(c) for c in found])
    for w, h in ((0, 0), (0, 4), (4, 0)):
        for x, y in ((0, 0), (LOW, HIGH)):
            m.row("NavGrid::nearest_walkable", "S", [G.i(w), G.i(h), G.s(""), G.i(x), G.i(y)], [G.NONE])


def documents(m, rng):
    """Grids written and read, and what 1.1.0 refuses for not fitting together."""
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), 0.5, 1.0, INF, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    grids = []
    for _ in range(12):
        g = model.NavGrid(rng.randint(1, 5), rng.randint(1, 4), rng.choice(SIZES))
        g.open, g.allow_diagonal = [rng.random() < .7 for _ in g.open], rng.random() < .5
        for i in range(len(g.costs)):
            g.costs[i] = max(abs(number()), EPSILON)
        grids.append(value(g))
    docs = JSON.struct_docs("NavGrid", grids)
    of = lambda w, h, s, bits, costs, diagonal="true": (f'{{"width":{w},"height":{h},"cell_size":{s},"walkable":{bits},'.replace(" ", "")  # noqa: E731
                                                        + f'"costs":{costs},"allow_diagonal":{diagonal}}}'.replace(" ", "")).encode()
    ones = "[1.0,1.0,1.0,1.0]"
    docs += [of(2, 2, "1.0", b, c) for b, c in (("[]", "[]"), ("[15]", "[1.0]"), ("[15]", ones), ("[0]", ones), ("[15,0]", ones), ("[]", ones),
                                                ("[15]", "[1.0,0.5,1.0,1.0]"), ("[15]", "[1,1,1,1,1]"), ("[15]", "[0,-1,1e-9,1e39]"), ("[15]", "[null,1,null,1]"),
                                                ("[15]", "[1,1,1,-1e39]"), ("[15]", "[1,1,1,1e400]"), ('[15]', '[1,1,1,"1"]'), ("[null]", ones))]
    docs += [of(2, 2, s, "[15]", ones) for s in ("0.0", "-0.0", "-1.0", "1e-46", "1e39", "1e-45", "3.4028235e38", "null")]
    docs += [of(2, 2, "1", f"[{b}]", ones, d) for b, d in (("18446744073709551615", "false"), ("18446744073709551616", "true"), ("9223372036854775808", "true"),
                                                          ("9223372036854775807", "true"), ("-1", "true"), ("-0", "true"), ("1.0", "true"), ("1e2", "true"),
                                                          ("15", "0"), ("15", '"true"'), ("15", "null"), ("15", "True"))]
    docs += [of(w, h, "1", "[]", "[]") for w, h in ((0, 0), (0, 7), (2 ** 31, 0), (2 ** 31 + 1, 0), (0, 2 ** 63 - 1), (2 ** 63, 0), (2 ** 32, 2 ** 32), (2 ** 32, 2 ** 31),
                                                   (2 ** 62, 4), (2 ** 63 - 1, 2 ** 63 - 1), (-1, 0), ("1.0", 0), (2 ** 64, 0))]
    docs += [of(w, 1, "1", bits, "[" + ",".join(["1"] * w) + "]") for w in (63, 64, 65, 128) for bits in ("[7]", "[7,7]", "[7,7,7]")]
    for doc in docs + JSON.mutations(docs[:12], rng, 200):
        JSON.read_row(m, "NavGrid", doc)
    cells = JSON.struct_docs("GridPos", [J.sample("GridPos", rng, number) for _ in range(12)])
    cells += [f'{{"x":{x},"y":0}}'.encode() for x in (HIGH, HIGH + 1, LOW, LOW - 1, "-0", "0.0", "1e2", 2 ** 63, -2 ** 63, 2 ** 64)]
    for doc in cells + JSON.mutations(cells[:12], rng, 120):
        JSON.read_row(m, "GridPos", doc)


def emit():
    m = G.Module("grid")
    rng = random.Random(1858)
    cells_apart(m, rng)
    made(m)
    edits(m, rng)
    places(m, rng)
    nearest(m, rng)
    documents(m, rng)
    return m
