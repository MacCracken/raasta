"""The golden modules `region_mesh` and `collider_nav`: cells joined into polygons, and the ground clear of colliders (region_mesh.rs, collider_nav.rs).

The answers are the model's (model/bake.py), which `sweep.py --only baking/` holds to the truth: `cell_meshes` for the polygons and their neighbours,
`clear_ground` and `reaches` for the cells, and `odd_bakes`. The baked mesh is a text of its bytes, as in `mesh`.

`region_mesh`: a row has the columns and the rows of a grid, the least size of a region, a cell's side, the grid's corner, how high a step may be, and
for each cell its ground: three characters, a number of quarters from 0 on in base 36 behind the region that it is given, or `...` where it is
closed. With the region `*` for all of them the cells find their own. `collider_nav`: a boundary, the colliders with blanks between them, and the
settings. A collider is the letter of its kind, `c`, `b` or `p`, and then its numbers, 8 digits each.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import bake as B
from model import jsontext as J
from sweeps import baking as S
from sweeps.mesh import comb, spiral, staircase, star

from . import json as JSON
from .mesh import token
from .triangulate import HUGE, INF, LEAST, NAN, f32s, points_token, square

DIGITS = "0123456789abcdefghijklmnopqrstuvwxyz"


# ── cells joined into polygons ──────────────────────────────────────────────────────────────────────────────────────

def joined(m, width, height, cells, climb=0.0, least=1, size=1.0, origin=(0.0, 0.0), note=""):
    """`cells`: for each its ground in quarters, or (its region, the ground), or None. With regions given nothing is looked for."""
    named = any(isinstance(c, tuple) for c in cells)
    names = [0 if c is None else c[0] if named else 1 for c in cells]
    tops = [math.nan if c is None else (c[1] if named else c) / 4 for c in cells]
    size, climb, origin = M.f32(size), M.f32(climb), tuple(map(M.f32, origin))

    def linked(a, b):
        return abs(tops[a] - tops[b]) <= climb
    ids = names if named else B.regions([c is not None for c in cells], width, linked, least)
    mesh = B.mesh_of_cells(ids, width, height, origin, size, linked)
    text = "".join("..." if c is None else (str(c[0]) if named else "*") + DIGITS[(q := int(c[1] if named else c)) // 36] + DIGITS[q % 36] for c in cells)
    m.row("mesh_from_cells", "S", [G.i(width), G.i(height), G.i(least), G.h(size), *map(G.h, origin), G.h(climb), G.s(text)], [token(mesh)], note)


def drawing(*rows):
    """Cells as a drawing, the first row the lowest: `.` closed, a digit its ground."""
    return len(rows[0]), len(rows), [None if c == "." else int(c) for row in rows for c in row]


def cells_named(m):
    for name, rows, climb in (("all of it", ("0000", "0000", "0000"), 0), ("a hole", ("00000", "0...0", "0...0", "00000"), 0), ("two that touch at a corner", ("0.", ".0"), 0), ("a run on another", ("00000", ".000."), 0),
                              ("a run under another", (".000.", "00000"), 0), ("side by side, of two heights", ("00.", "000", "000", ".00"), 0), ("nothing", ("...",), 0), ("one cell", ("0",), 0), ("a column", ("0",) * 9, 0), ("a row", ("000000000",), 0),
                              ("a cliff with a way round it", ("088", "448", "444"), 1), ("a cliff that ends", ("4400", "4488"), 1), ("a step in a run", ("0044", "0044"), .5), ("a stair", ("01234567", "76543210"), .25), ("a run at the edge after one beside a cliff", ("35", "34", "22"), .25),
                              ("a pit", ("44444", "40004", "40004", "44444"), .5), ("a ridge", ("00900", "00900", "00000"), 1), ("rows that part", ("0000", "4404", "0000"), .5), ("teeth", ("0.0.0.0", "0000000", "0.0.0.0"), 0),
                              ("a comb over a comb", ("0.0.0", "0.0.0", ".0.0.", ".0.0."), 0), ("steps to the right", ("000...", ".000..", "..000.", "...000"), 0)):
        for least in (0, 2, 5):
            joined(m, *drawing(*rows), climb, least, note=name)
    joined(m, 4, 1, [(1, 0), (1, 0), (2, 0), (2, 0)], note="regions that are given")
    joined(m, 3, 3, [(1, 0), (1, 0), (2, 0), (1, 0), (3, 0), (2, 0), (1, 0), (1, 0), (2, 0)], note="regions that are given")
    joined(m, 2, 2, [(1, 0), (1, 9), (1, 9), (1, 0)], 1.0, note="one region, all of it parted")
    for climb in (NAN, INF, 0.0, -1.0, 2.25):
        joined(m, 2, 2, [0, 9, 9, 0], climb, note=f"a climb of {climb}")
    for size, origin in ((.1, (.3, -.7)), (1e30, (-1e30, 1e38)), (LEAST, (0.0, -0.0)), (1e-7, (1000.0, 1.0)), (HUGE, (0.0, 0.0)), (.3, (16777216.0, -.1))):
        joined(m, *drawing("000", "0.0"), 0, 1, size, origin, note=f"cells of {size:.3g} from {origin}")


def cells_random(m, rng):
    for case in range(260):
        w, h = rng.randint(1, 12), rng.randint(1, 12)
        kind, holes = rng.randrange(4), rng.choice((0, .05, .2, .5))
        high = [0 if kind == 0 else rng.randrange(3) if kind == 1 else (3 * (x + y)) % 11 if kind == 2 else 4 * (x > w // 2) + rng.choice((0, 0, 0, 2)) for y in range(h) for x in range(w)]
        cells = [None if rng.random() < holes else q for q in high]
        if case % 5 == 4:
            cells = [None if c is None else (1 + x % 3 // 2, c) for x, c in enumerate(cells)]
        joined(m, w, h, cells, rng.choice((0, .25, .5, 1)), rng.choice((0, 1, 1, 2, 3, 6)), rng.choice((1, .5, .3, .1)), (rng.choice((0, rng.uniform(-9, 9))), rng.choice((0, rng.uniform(-1e4, 1e4)))))


def region_mesh():
    m = G.Module("region_mesh")
    cells_named(m)
    cells_random(m, random.Random(3201))
    return m


# ── colliders ───────────────────────────────────────────────────────────────────────────────────────────────────────

def binary(shape):
    kind, *of = shape
    return (kind, f32s(of[0])) if kind == "poly" else (kind, *f32s([of[0]]), M.f32(of[1]) if kind == "circle" else f32s([of[1]])[0])


def shape_text(shape):
    numbers = [c for v in (shape[1] if shape[0] == "poly" else shape[1:]) for c in (v if isinstance(v, tuple) else (v,))]
    return shape[0][0] + "".join(f"{M.bits32(c):08x}" for c in numbers)


def baked(m, boundary, colliders, size=.5, radius=0.0, least=4, note=""):
    boundary, colliders, size, radius = f32s(boundary), [binary(s) for s in colliders], M.f32(size), M.f32(radius)
    mesh = B.navmesh_from_colliders(boundary, colliders, size, radius, least)
    m.row("navmesh_from_colliders", "S", [points_token(boundary), G.s(" ".join(map(shape_text, colliders))), G.h(size), G.h(radius), G.i(least)], [token(mesh)], note)


def colliders_named(m):
    area, wide = square(0, 0, 10, 10), square(0, 0, 20, 20)
    ell = [(0, 0), (20, 0), (20, 10), (10, 10), (10, 20), (0, 20)]
    circle, box, poly = ("circle", (10, 10), 3), ("box", (8, 8), (12, 12)), ("poly", square(8, 8, 4, 4))
    for name, boundary in (("no boundary", []), ("two corners", area[:2]), ("a square", area), ("clockwise", area[::-1]), ("an L", ell), ("a line", [(0, 0), (5, 5), (10, 10)]), ("no width", [(0, 0), (0, 5), (0, 9)]), ("a corner twice", [*area, area[-1], area[0]]),
                           ("a bow", [(0, 0), (10, 10), (10, 0), (0, 10)]), ("a triangle", [(0, 0), (10, 0), (0, 7)]), ("one that is far", square(1e6, -1e6, 9, 9)), ("half a cell wider", square(0, 0, 10.25, 9.75)), ("a NaN", [(0, 0), (NAN, 0), (9, 9)]), ("an infinity", [(0, 0), (9, 0), (9, -INF)])):
        for size, least in ((1, 1), (.5, 4), (.3, 1)):
            baked(m, boundary, [], size, 0, least, name)
    teeth = [(0, 0)] + [(k / 2, 10 if k % 2 else 1.25) for k in range(1, 40)] + [(20, 0)]
    for name, boundary in (("from left to right", teeth), ("from right to left", teeth[::-1]), ("from its middle", teeth[23:] + teeth[:23]), ("from its middle back", teeth[17::-1] + teeth[:17:-1])):
        baked(m, boundary, [], .25, 0, 1, f"a comb, {name}")
    for shape in (circle, box, poly):
        for size, radius in ((1, 0), (.5, .5), (.25, 1), (.5, 0), (.5, -1), (.5, -3), (.5, -2), (1, INF), (1, -INF), (1, NAN), (.5, LEAST)):
            baked(m, wide, [shape], size, radius, 1, f"{shape[0]}, radius {radius}")
    baked(m, wide, [("circle", (10, 10), 3), ("box", (15, 2), (18, 8))], .5, .5, 4, "1.1.0's bench")
    baked(m, square(0, 0, 5, 5), [("box", (-1, -1), (6, 6))], 1, 0, 1, "all of it")
    for size in (0, -1, NAN, INF, LEAST, 1e-30, 1e30, HUGE):
        baked(m, area, [circle], size, 0, 1, f"cells of {size}")
    for name, shape in (("a wall", ("poly", [(-1, 5.2), (11, 5.2)])), ("a wall aslant", ("poly", [(1, 1), (9, 8)])), ("a post", ("poly", [(4.75, 4.75)])), ("a post on a side", ("poly", [(5, 5)])), ("a thin box", ("box", (-1, 5.05), (11, 5.1))), ("a wall between two cells", ("poly", [(-1, 5), (11, 5)])),
                        ("no corners", ("poly", [])), ("clockwise", ("poly", square(3, 3, 3, 3)[::-1])), ("a point as a circle", ("circle", (5.25, 5.25), 0)), ("a corner twice", ("poly", [(2, 2), (2, 2), (6, 2), (6, 6)])), ("not convex", ("poly", [(1, 1), (9, 1), (9, 9), (5, 3)])),
                        ("a box the wrong way round", ("box", (6, 2), (2, 6))), ("one side of it", ("box", (2, 6), (6, 2))), ("a box without width", ("box", (3.25, 2), (3.25, 8))), ("far away", ("circle", (1e6, 1e6), 5)), ("far away, and large", ("circle", (1e6, 0), 1e6)),
                        ("a NaN in a circle", ("circle", (NAN, 5), 2)), ("a NaN radius", ("circle", (5, 5), NAN)), ("a NaN in a box", ("box", (2, 2), (NAN, 6))), ("a NaN corner", ("poly", [(2, 2), (6, NAN), (6, 6)])), ("a corner without end", ("poly", [(2, 2), (INF, 2), (6, 6)])),
                        ("half of all there is", ("box", (-INF, 5), (INF, INF))), ("a box at the end", ("box", (INF, INF), (INF, INF))), ("a circle without end", ("circle", (5, 5), INF)), ("a circle at the end", ("circle", (INF, 5), 2)), ("both", ("circle", (INF, 5), INF)), ("a negative one", ("circle", (5, 5), -1)),
                        ("the largest", ("box", (-HUGE, 3), (HUGE, HUGE))), ("a circle on a side", ("circle", (0, 5), 2))):
        for radius in (0, .3, 1.5, -.5):
            baked(m, area, [shape], .5, radius, 1, f"{name}, radius {radius}")
    line, up = ("poly", [(0, 5), (10, 5)]), ("box", (4, 1), (4, 25))
    for name, shapes in (("one without a height", [("box", (-INF, 5), (INF, 5))]), ("as thick as a hair", [("box", (0, 4.99996), (10, 5.00004))]), ("upright, as thick as a hair", [("box", (4.99996, 0), (5.00004, 10))]), ("as thick as two", [("box", (0, 4.9999), (10, 5.0001))]), ("aslant by a hair", [("poly", [(0, 5), (10, 5.00004)])]),
                         ("across the line", [("poly", [(0, 4.99987), (10, 5.00012)])]), ("across it, and back", [("poly", [(10, 5.00012), (0, 4.99987), (0, 4.99987)])]), ("a wedge", [("poly", [(0, 5), (10, 5), (10, 5.0009)])]), ("a wedge the other way", [("poly", [(10, 5), (0, 5), (0, 5.0009)])]), ("a kite", [("poly", [(1, 5), (5, 4.99997), (9, 5), (5, 5.00003)])]),
                         ("upward, with an end", [up]), ("upward and aslant", [("poly", [(4, 1), (4.00004, 10)])]), ("downward", [("poly", [(4, 10), (4.00012, 6), (3.99987, 1)])]), ("two that cross", [line, up]), ("two that cross, the other way", [up, line]), ("two side by side", [line, ("poly", [(10, 5.5), (0, 5.5)])]), ("in pieces", [("poly", [(0, 5), (3.3, 5)]), ("poly", [(3.3, 5), (3.4, 5)]), ("poly", [(10, 5), (3.4, 5)])]),
                         ("beside a box", [("box", (0, 5), (10, 7)), line]), ("along the boundary", [("poly", [(0, 0), (10, 0)]), ("box", (10, 0), (10, 10))]), ("all but on its line", [("poly", [(0, 5.00006), (10, 5.00006)])]), ("less than a cell long", [("poly", [(5.2, 5), (5.3, 5)])]), ("posts", [("poly", [(5.25, 5)] * 3), ("poly", [(5.25, 6)]), ("box", (2.25, 5), (2.25, 5)), ("circle", (2.25, 6), 0)]), ("a corner twice", [("poly", [(0, 5), (0, 5), (10, 5), (10, 5)])]),
                         *((f"a wedge with its tip on it, {way}", [("poly", tip)]) for way, tip in (("along x", [(0, 5.0009), (10, 5), (0, 4.9991)]), ("back along x", [(0, 4.9991), (10, 5), (0, 5.0009)]), ("along y", [(5.0009, 0), (5, 10), (4.9991, 0)]), ("back along y", [(4.9991, 0), (5, 10), (5.0009, 0)])))):
        for radius, least in ((0, 1), (0, 200), (1e-5, 1), (4e-5, 1), (6e-5, 1), (-1e-5, 1)):
            baked(m, area, shapes, .5, radius, least, f"a wall on a line: {name}, radius {radius}")
    baked(m, area, [("box", (2, 4), (8, 6))], .5, -1, 1, "a box that its radius makes a line")
    baked(m, area, [("box", (2, 2), (4, 8)), ("circle", (7, 5), 1.5), ("poly", [(5, 0), (5, 3)])], .5, .25, 3, "three")
    baked(m, wide, [("box", (0, 3 * k), (18, 3 * k + 1)) if k % 2 else ("box", (2, 3 * k), (20, 3 * k + 1)) for k in range(1, 6)], .5, 0, 1, "a winding way")


def colliders_random(m, rng):
    for case in range(240):
        text = rng.choice(("0.1", "0.15", "0.2", "0.25", "0.3", "0.5", "0.7", "1"))
        size, n = M.from_decimal32(text), rng.randint(3, 13)
        make = rng.choice((star, staircase, comb, spiral))
        points = make(rng, rng.randint(5, 9), 1) if make is star else make(rng, 2)
        reach, far = max(abs(c) for v in points for c in v), rng.choice((0, 0, 100, -4096))
        boundary = [tuple(far + c / reach * size * n / 2 for c in v) for v in points]
        if case % 3 == 0:
            boundary = square(far, 0, size * n, size * n)
        shapes = []
        for _ in range(rng.choice((0, 1, 2, 4))):
            kind, *of = S.given(S.some_collider(rng, size * n))
            move = far - (size * n / 2 if case % 3 else 0), -(size * n / 2) if case % 3 else 0
            shift = lambda v: tuple(c + o for c, o in zip(v, move))  # noqa: E731
            shapes.append((kind, [shift(v) for v in of[0]]) if kind == "poly" else (kind, shift(of[0]), of[1] if kind == "circle" else shift(of[1])))
        baked(m, boundary, shapes, size, rng.choice((0, 0, .1, .25, .5, -.3)), rng.choice((0, 1, 1, 3, 8)))


def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    vector = lambda: [number(), number()]  # noqa: E731
    shapes = [("Circle", [vector(), number()]), ("Aabb", [vector(), vector()])] + [("ConvexPoly", [[vector() for _ in range(n)]]) for n in (0, 1, 4)]
    docs = [J.text("ColliderShape", s)[0].encode() for s in shapes]
    for name in ("Circle", "Aabb", "ConvexPoly"):
        for body in ("null", "{}", "[]", "[[1,2]]", "[[1,2],3]", "[[1,2],[3,4]]", "[[[1,2],[3,4]]]", "[[[1,2],3]]", "[[1,2],3,4]", "[[[1,2],[3,4]],5]", '{"center":[1,2],"radius":null}', '{"center":[1,2],"radius":1e39}', '{"radius":1,"center":[1,2],"x":0}', '{"min":[1,2],"max":[3,4,5]}', '{"max":[1,2],"min":[3,4]}', '{"vertices":[[1,2],[3,4]]}',
                     '{"vertices":[[1,null]]}', '{"vertices":null}', '{"vertices":[],"vertices":[]}', "7"):
            docs.append(f'{{"{name}":{body}}}'.encode())
        docs += [f'"{name}"'.encode(), f'{{"{name.lower()}":[[1,2],3]}}'.encode()]
    docs += [b'{"Unknown":[[1,2],3]}', b'{"Unknown":[[1,2],[3,4]]}', b'{"Unknown":[[[1,2]]]}', b'"Unknown"']
    for doc in docs + JSON.mutations(docs[:5], rng, 120):
        JSON.read_row(m, "ColliderShape", doc)
    docs = JSON.struct_docs("ColliderNavConfig", [[number(), number(), k] for k in (4, 0, 2 ** 63 - 1)])
    for doc in docs + JSON.mutations(docs[:3], rng, 60):
        JSON.read_row(m, "ColliderNavConfig", doc)


def collider_nav():
    m = G.Module("collider_nav")
    colliders_named(m)
    colliders_random(m, random.Random(3211))
    documents(m, random.Random(3212))
    return m
