"""The golden module `heightfield`: triangles in columns of voxels, where one can stand, erosion, and the mesh of the ground (heightfield.rs).

The answers are the model's (model/bake.py), which `sweep.py --only baking/` holds to the truth: `whole_triangles`, `filled`, `columns`, `kept_clear`,
`steps`, `rooms`, `slopes` and `odd_bakes`. Triangles are a text of f32s, 72 digits for each; a mesh is one of its bytes, as in `mesh`.

`Heightfield` has a script, a text of steps with blanks between them, that begins with `N` and the corners, the cell size and the voxel's height, or with
`D` and a document: `T` and triangles are rasterized, `I` and triangles as vertices and indices; `W` marks all, `M` and a slope what the triangles that
were rasterized last say, `C` with a climb too; `F` and a height, `E` and a radius, `R` with a climb. `B` and a climb, and the least area, bakes, and gives
the mesh. The last output is the document.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import bake as B
from model import jsontext as J
from sweeps import baking as S

from . import json as JSON
from .mesh import LAST, bytes_of, token
from .triangulate import HUGE, INF, LEAST, NAN

QUARTER = M.f32(math.pi / 4)


def bits(*numbers):
    return "".join(f"{M.bits32(M.f32(x)):08x}" for x in numbers)


def facets(tris):
    return bits(*(c for t in tris for v in t for c in v))


def f32t(tris):
    return [[tuple(M.f32(c) for c in v) for v in t] for t in tris]


def written(hf):
    spans = [[[s.min, s.max, s.walkable, s.top] for s in column] for column in hf.spans]
    return J.text("Heightfield", [hf.width, hf.depth, list(hf.origin), hf.cell_size, hf.cell_height, spans])[0]


def script(m, steps, note=""):
    hf, last, text, gave = None, [], [], []
    for what, *more in steps:
        if what == "N":
            low, high, size, height = tuple(map(M.f32, more[0])), tuple(map(M.f32, more[1])), M.f32(more[2]), M.f32(more[3])
            hf = B.Heightfield(low, high, size, height)
            text.append("N" + bits(*low, *high, size, height))
        elif what == "D":
            width, depth, low, size, height, spans = more[0]
            low, size, height = tuple(map(M.f32, low)), M.f32(size), M.f32(height)
            hf = B.Heightfield.loaded(width, depth, low, size, height, spans)
            text.append("D" + J.text("Heightfield", [width, depth, list(low), size, height, [[list(s) if s[3] is not None else list(s[:3]) for s in c] for c in spans]])[0])
        elif what in "TI":
            last = f32t(more[0])
            if what == "I":
                corners = [v for t in last for v in t]
                order = more[1] if len(more) > 1 else [*range(len(corners))]
                hf.rasterize_indexed(corners, order)
                text.append(f"I{facets(last)}:" + ",".join(map(str, order)))
            else:
                hf.rasterize(last)
                text.append("T" + facets(last))
        elif what == "W":
            hf.mark_walkable()
            text.append("W")
        elif what in "MC":
            slope, climb = M.f32(more[0]), M.f32(more[1]) if what == "C" else 0.0
            hf.mark_walkable_from_triangles(last, slope, climb)
            text.append(what + bits(slope, *([climb] if what == "C" else [])))
        elif what == "F":
            hf.filter_clearance(M.f32(more[0]))
            text.append("F" + bits(more[0]))
        elif what == "E":
            hf.erode_walkable(M.f32(more[0]))
            text.append("E" + bits(more[0]))
        elif what == "R":
            hf.erode_walkable_climb(M.f32(more[0]), M.f32(more[1]))
            text.append("R" + bits(*more))
        else:
            climb, least = more
            text.append(f"B{bits(climb)}{least}")
            gave.append(bytes_of(hf.bake(M.f32(climb), least)).hex())
    m.row("Heightfield", "B", [G.s(" ".join(text))], [G.s(" ".join(gave)), G.s(written(hf))], note)


CONFIG = {"cell_size": .3, "cell_height": .2, "max_slope": math.pi / 4, "agent_height": 2.0, "agent_radius": .6, "min_region_area": 8, "max_climb": .9}
EXACT = {"cell_size": 1.0, "cell_height": .2, "agent_height": 1.0, "agent_radius": 0.0, "min_region_area": 1}


def bake(m, tris, note="", **given):
    c = {**CONFIG, **given}
    tris, least = f32t(tris), c.pop("min_region_area")
    mesh = B.bake_navmesh_from_geometry(tris, min_region_area=least, **c)
    m.row("bake_navmesh_from_geometry", "S", [G.s(facets(tris)), *(G.h(M.f32(x)) for x in c.values()), G.i(least)], [token(mesh)], note)


# ── scripts ─────────────────────────────────────────────────────────────────────────────────────────────────────────

def named(m):
    floor = S.level(0.0, 0.0, 10.0, 10.0, 0.0)
    room = ("N", (-1, -1, -1), (11, 1, 11), 1, .5)
    after = [("W",), ("B", .9, 1)]
    for name, first in (("cells of 1", room), ("no size", ("N", (0, 0, 0), (9, 9, 9), 0, 0)), ("a NaN size", ("N", (0, 0, 0), (9, 9, 9), NAN, .2)), ("an infinite height", ("N", (0, 0, 0), (9, 9, 9), 1, INF)), ("a negative height", ("N", (0, 0, 0), (9, 9, 9), 2, -1)),
                        ("too many cells", ("N", (0, 0, 0), (1000, 1, 1000), 1e-6, 1)), ("an extent without end", ("N", (0, 0, 0), (INF, 1, 9), 1, 1)), ("corners the wrong way round", ("N", (9, 9, 9), (0, 0, 0), 1, 1)), ("a NaN corner", ("N", (0, 0, 0), (NAN, 1, 3), 1, 1)),
                        ("an origin that is nowhere", ("N", (0, NAN, 0), (4, 1, 4), 1, 1)), ("an origin without end", ("N", (0, -INF, 0), (4, 1, 4), 1, 1)), ("a hair more than ten", ("N", (0, 0, 0), (1, 1, .3), .1, .1))):
        script(m, [first, ("T", floor), *after], name)
        script(m, [first, ("T", S.block(1.5, 1.5, 3.25, 3.0, .25, 2.75, bottom=True)), ("C", QUARTER, .9), ("F", 1.0), ("R", .5, .9), ("B", .9, 1)], name)
    script(m, [room, ("T", []), *after], "nothing")
    wide = S.level(-300, -300, 300, 300, .3)                    # a world, of which a heightfield is a piece
    for lo, hi, size, note in ((0, 7, .7, "ten cells"), (7, 14, .7, "the next ten"), (0, 9, .9, "ten cells"), (-240, -235.2, .3, "sixteen cells"), (0, 7.001, .7, "ten cells and a part of one"), (0, 1e-9, 1, "hardly any")):
        script(m, [("N", (lo, 0, lo), (hi, 1, hi), size, .2), ("T", wide), ("M", QUARTER), ("B", 0, 1)], f"a piece of a world: {note}")
    for y in (M.f32(M.f32(M.f32(.7) - M.f32(.4)) - M.f32(.3)), -1e-5, -1.9e-5, -2.1e-5, -1e-4):
        script(m, [("N", (0, 0, 0), (2, 1, 2), 1, .2), ("T", S.level(0, 0, 2, 2, y)), ("M", QUARTER), ("B", 0, 1)], f"a floor {-y:.3g} under the lowest corner")
    low = ("N", (0, 0, 0), (6, 9, 6), 1, .5)
    for name, tris in (("a wall in a cell", S.upright(.5, 0, .5, 2, 0, 3)), ("a wall between two cells", S.upright(2, 0, 2, 4, 0, 3)), ("a wall aslant", S.upright(.3, .2, 5.7, 4.9, .2, 2.1)), ("a steep one", [[(0, 0, 0), (2, 0, 0), (0, 4, 2)]]),
                       ("steeper than is read from its plane", [[(0, 0, 0), (0, 0, 6), (6, 200, 0)]]), ("just as steep", [[(0, 0, 0), (0, 0, 6), (6, 192, 0)]]), ("a needle", [[(0, 1, 0), (6, 1, 6), (6, 1, 5.999)]]), ("under the ground", S.level(0, 0, 6, 6, -1)),
                       ("half under the ground", [[(0, -3, 0), (0, -3, 6), (6, 3, 0)]]), ("on the ground", S.level(0, 0, 6, 6, 0)), ("on a voxel's edge", S.level(0, 0, 6, 6, 1.5)), ("a hair over it", S.level(0, 0, 6, 6, 1.50004)), ("more than a hair", S.level(0, 0, 6, 6, 1.5001)),
                       ("from the edge down", S.upright(1.5, 0, 1.5, 6, .5, 1.0)), ("no area", [[(0, 0, 0), (5, 0, 0), (9, 0, 0)]]), ("a point", [[(1, 1, 1)] * 3]), ("a NaN", [[(0, 0, 0), (0, NAN, 6), (6, 0, 0)]]), ("an infinity", [[(0, 0, 0), (0, 0, INF), (6, 0, 0)]]),
                       ("beside it", S.level(20, 20, 30, 30, 1)), ("so far that no number counts the cells", S.level(1e25, 0, 2e25, 6, 1) + S.level(0, 1e25, 6, 2e25, 1)), ("far wider", S.level(-1e6, -1e6, 1e6, 1e6, 1)), ("over it, and past all voxels", S.level(0, 0, 6, 6, 1e30)), ("off by a hair at a side", S.level(1.00005, .99995, 3.00005, 2.99995, 1)), ("off by more", S.level(1.0002, .9998, 3.0002, 2.9998, 1)),
                       ("the largest", [[(-HUGE, 1, -HUGE), (-HUGE, 1, HUGE), (HUGE, 1, -HUGE)]]), ("the least", [[(1, 1, 1), (1, 1, 1 + 2 ** -23), (1 + 2 ** -23, 1, 1)]]), ("a zero below 0", S.level(-0.0, -0.0, 3, 3, -0.0))):
        script(m, [low, ("T", tris), ("M", QUARTER), ("B", .9, 1)], name)
        script(m, [low, ("I", tris), ("C", 1.5, .9), ("R", 1.0, .9), ("B", .9, 1)], name)
    corners = [(0, 0, 0), (0, 0, 4), (4, 0, 0), (4, 0, 4)]
    for order in ([0, 1, 2], [0, 1, 2, 2, 1, 3], [0, 1, 2, 2, 1, 4], [0, 1], [], [0, 1, 2, 3], [LAST, 1, 2, 2, 1, 3], [0, 0, 1], [6, 7, 8, 0, 1, 2], [6, 1, 2], [0, 6, 2], [0, 1, 6]):
        script(m, [low, ("I", [corners[:3], [corners[3]] * 3], order), *after], f"indices {order}")
    # Several solids in one column, in every order.
    layers = [S.level(0, 0, 2, 2, y) for y in (.6, 1.6, 2.1, 5.2)] + [S.upright(.5, 0, .5, 2, 2.2, 4.4)]
    small = ("N", (0, 0, 0), (2, 9, 2), 1, .5)
    for order in ((0, 1, 2, 3, 4), (4, 3, 2, 1, 0), (3, 1, 0, 4, 2), (0, 2, 4), (4, 2, 0), (3, 0), (1, 3, 0), (0, 0, 1)):
        script(m, [small, *(("T", layers[k]) for k in order), ("T", [t for k in order for t in layers[k]]), ("C", QUARTER, .4), ("F", 1.0), ("B", .5, 1)], f"layers {order}")
    ceiling = S.level(0, 0, 4, 4, 3, up=False)
    for name, tris in (("a floor under a ceiling", S.level(0, 0, 4, 4, 0) + ceiling), ("a ceiling alone", ceiling), ("a low ceiling", S.level(0, 0, 4, 4, 0) + S.level(0, 0, 4, 4, .8, up=False)), ("a slab", S.block(0, 0, 4, 4, 1, 2, bottom=True)),
                       ("a curb", S.level(0, 0, 4, 4, 0) + S.upright(1.5, 0, 1.5, 4, 0, .5)), ("a curb under a ceiling", S.level(0, 0, 4, 4, 0) + S.upright(1.5, 0, 1.5, 4, 0, .5) + S.level(1, 0, 2, 4, .55, up=False)), ("a wall down to the floor", S.level(0, 0, 4, 4, 0) + S.upright(1.5, 0, 1.5, 4, -3, 0))):
        for slope in (math.pi / 4, 0.0, -0.0, -.5, NAN, INF, math.pi / 2, 1.0, LEAST):
            script(m, [("N", (-1, -1, -1), (5, 4, 5), 1, .5), ("T", tris), ("M", slope), ("F", 1.5), ("B", .9, 1)], f"{name}, a slope of {slope}")
        for climb in (0, .4, .5, .6, NAN, INF, -1):
            script(m, [("N", (-1, -1, -1), (5, 4, 5), 1, .5), ("T", tris), ("C", QUARTER, climb), ("R", .5, climb), ("B", climb, 1)], f"{name}, a climb of {climb}")
    twelve = lambda n: [[(0, 1, True, None), (1 + n, 2 + n, True, None)]]  # noqa: E731
    for text, n in (("0.6", 5), ("0.36", 3), ("0.72", 6), ("1.2", 10)):
        for less in (0, 1):
            script(m, [("D", [1, 1, (0, 0, 0), 1, .12, twelve(n - less)]), ("F", M.from_decimal32(text)), ("B", .9, 1)], f"{n - less} voxels of 0.12 for {text}")
    for name, tris in (("a floor", S.level(0, 0, 4, 4, 0)), ("a floor in a voxel", S.level(0, 0, 4, 4, .125)), ("a ramp", [[(0, 0, 0), (0, 0, 4), (4, .75, 0)], [(4, .75, 0), (0, 0, 4), (4, .75, 4)]])):
        for over in (1.0, 1.125, 1.5, 1.51, 1.75, 2.0):
            script(m, [("N", (-1, -.5, -1), (5, 4, 5), 1, .5), ("T", tris + S.level(0, 0, 4, 4, over, up=False)), ("C", QUARTER, .9), ("F", 1.5), ("B", .9, 1)], f"{name} under a ceiling at {over} for 1.5")
    under = [[(0, 1, True, top), (4, 5, True, None)] for top in (None, 0.0, .5, .9999, 3.5)]
    for high in (1.5, 1.6, 1.75, 2.0, 2.01):
        script(m, [("D", [5, 1, (0, 0, 0), 1, .5, under]), ("F", high), ("B", 9, 1)], f"exact tops, an agent of {high}")
    for high in (0, -1, NAN, INF, HUGE, LEAST):
        script(m, [("D", [1, 1, (0, 0, 0), 1, .5, twelve(2)]), ("F", high)], f"an agent of {high}")


def fields(m, rng):
    """As in the sweep `columns`: a few triangles over a floor, in a small field."""
    for case in range(150):
        hf = S.field(rng, B.PORT, 4)
        tris = [S.some_triangle(rng, hf, rng.choice((6, 3))) for _ in range(rng.randint(1, 5))]
        if rng.random() < .7:
            n = (*(o - 1.0 for o in hf.origin[::2]), *(o + s * 8.0 for o, s in zip(hf.origin[::2], (hf.cell_size,) * 2)))
            tris += S.level(*map(M.f32, n), M.f32(hf.origin[1] + hf.cell_height * rng.choice((1, 1.5, rng.uniform(0, 3)))))
        rng.shuffle(tris)
        high = tuple(o + s * k for o, s, k in zip(hf.origin, (hf.cell_size, hf.cell_height, hf.cell_size), (hf.width, 9, hf.depth)))
        climb = rng.choice((0, .4, .9, 2))
        cut = rng.randrange(len(tris) + 1)
        steps = [("N", hf.origin, high, hf.cell_size, hf.cell_height), ("T", tris[:cut]), ("I" if case % 2 else "T", tris[cut:]), ("T", tris)]
        steps += [("M", rng.choice((QUARTER, 1.2, .2))) if rng.random() < .4 else ("C", rng.choice((QUARTER, 1.2)), climb), ("F", rng.choice((0, .3, 1, 2)) * hf.cell_height * 3)]
        steps += [("R", rng.choice((.5, 1, 1.5)) * hf.cell_size, climb)] * (rng.random() < .3) + [("B", climb, rng.choice((0, 1, 2)))]
        if case % 7 == 0:                                       # filled further once it is marked
            steps += [("T", [S.some_triangle(rng, hf)]), ("B", climb, 1)]
        script(m, steps)


def grounds(m, rng):
    """As in the sweeps `kept_clear` and `cell_meshes`: ground of every height in every cell, eroded and baked."""
    for case in range(260):
        hf, _, (w, d), size, _ = S.surfaces(rng, B.PORT, 13 if case % 4 == 0 else 9)
        spans = [[(s.min, s.max, s.walkable, s.top) for s in column] for column in hf.spans]
        for column in spans:                                    # more in a column than its ground
            if rng.random() < .1:
                column.append((900, 903, rng.random() < .5, None))
                rng.shuffle(column)
        radius = float(size) * rng.choice((0, .5, 1, 2, 2, 3, 4)) if rng.random() < .6 else rng.randint(1, 30) / 20
        climb = rng.choice((0, .1, .3, .5, .9, 1.5))
        steps = [("D", [w, d, hf.origin, hf.cell_size, hf.cell_height, spans]), ("B", climb, rng.choice((0, 1, 2, 4, 8)))]
        steps.append(("E", radius) if rng.random() < .2 else ("R", radius, climb))
        script(m, [*steps, ("B", climb, 1)])
    flat = [[(0, 1, True, None)] for _ in range(81)]
    cliff = [[(0, 1, True, .25 if i % 9 < 5 else None if i // 9 == 4 else 6.5)] for i in range(81)]
    for name, spans in (("level ground", flat), ("a cliff", cliff), ("one cell without ground", [c if i != 40 else [] for i, c in enumerate(flat)]), ("one that cannot be walked", [c if i != 40 else [(0, 1, False, None)] for i, c in enumerate(flat)])):
        for radius in (0, .5, 1, 1.01, 2, 4, 4.01, 5, 1e30, INF, NAN, -1, LEAST):
            for climb in (0, 1, 3.125, INF):
                script(m, [("D", [9, 9, (0, 0, 0), 1, .5, spans]), ("R", radius, climb), ("B", climb, 1)], f"{name}, radius {radius}, climb {climb}")
    for w, d in ((1, 1), (3, 1), (1, 3), (3, 3), (9, 2), (5, 7)):
        script(m, [("D", [w, d, (0, 0, 0), 1, .5, [[(0, 1, True, None)] for _ in range(w * d)]]), ("E", 1.0), ("B", 0, 1)], f"{w} by {d}")
    odd = [[(7, 9, True, None), (0, 3, True, None), (2, 8, False, 7.5), (0, 1, True, .5), (5, 5, True, None), (9, 4, True, None)], [(4, 6, True, None), (1, 2, False, None), (4, 5, True, 4.25)]]
    flat_out = [[(0, 0, True, None), (3, 4, True, None), (3, 4, True, 3.25)], [(2, 5, True, 4.5), (3, 5, True, None), (6, 6, True, 5.5)]]
    script(m, [("D", [2, 1, (0, 0, 0), 1, .5, flat_out]), ("B", 1, 1), ("B", 2.375, 1), ("B", 4, 1), ("F", .5), ("B", 9, 1)], "spans that are flat, or end alike")
    script(m, [("D", [2, 1, (0, 0, 0), 1, .5, odd]), ("B", 9, 1), ("F", 1.0), ("B", 9, 1), ("T", S.level(0, 0, 2, 1, 1.7)), ("W",), ("B", 9, 1), ("M", QUARTER), ("B", 9, 1)], "spans that overlap, in no order")


# ── bakes ───────────────────────────────────────────────────────────────────────────────────────────────────────────

def scenes(m, rng):
    floor = S.level(0.0, 0.0, 10.0, 10.0, 0.0)
    bake(m, [], "nothing")
    bake(m, floor, "a floor")
    for name, tris in (("a floor", floor), ("wound the other way", S.level(0.0, 0.0, 10.0, 10.0, 0.0, up=False)), ("an L", S.level(0, 0, 10, 5, 0) + S.level(0, 5, 5, 10, 0)), ("a hole", S.level(0, 0, 4, 10, 0) + S.level(6, 0, 10, 10, 0) + S.level(4, 0, 6, 4, 0) + S.level(4, 6, 6, 10, 0)),
                       ("a wall", floor + S.upright(5.5, 0, 5.5, 8, 0, 3)), ("a wall from side to side", floor + S.upright(5.5, 0, 5.5, 10, 0, 3)), ("a box", floor + S.block(4.5, 4.5, 6.5, 6.5, 0, 1.5)), ("a cliff", S.level(0, 0, 5.5, 4, 0) + S.level(5.5, 0, 10, 4, 1.5) + S.upright(5.5, 0, 5.5, 4, 0, 1.5)),
                       ("a pit under a roof", S.level(0, 0, 4, 10, 0) + S.level(6, 0, 10, 10, 0) + S.level(4, 0, 6, 10, 2.5, up=False)), ("a ramp up a cliff", S.level(0, 0, 10, 2, 0) + S.level(0, 2, 8, 8, 1.5) + [[(8, 0, 2), (8, 1.5, 8), (10, 0, 2)], [(10, 0, 2), (8, 1.5, 8), (10, 1.5, 8)]]),
                       ("a floor over a floor", floor + S.level(0, 0, 10, 10, 3)), ("a triangle", [[(0, 0, 0), (2.5, 0, 5), (5, 0, 0)]]), ("a lost corner", floor + [[(0, 0, 0), (1, -INF, 0), (1, 0, 1)], [(1e30, 0, 0)] * 3, [(NAN, 0, 0)] * 3]), ("nothing that counts", [[(NAN, 0, 0)] * 3])):
        for given in (EXACT, {**EXACT, "cell_size": .5, "agent_radius": .5}, {**EXACT, "max_climb": 2.0}, {**EXACT, "max_climb": .1}, {}):
            bake(m, tris, name, **given)
    for key, values in (("cell_size", (0, -1, NAN, INF, 1e-6, LEAST, 100)), ("cell_height", (0, NAN, INF, 1e-3, LEAST, 100)), ("max_slope", (NAN, -1, 0, 2, INF)), ("agent_height", (0, NAN, -1, INF)), ("agent_radius", (NAN, INF, -1, 1e30, 4, 6)), ("max_climb", (NAN, INF, -1, 0)), ("min_region_area", (0, 100, 101, LAST))):
        for x in values:
            if not (key == "cell_size" and x in (1e-6, LEAST)):
                bake(m, floor + S.block(4.5, 4.5, 6.5, 6.5, 0, .5), f"{key} {x}", **{**EXACT, key: x})
    for a in (0.0, 1000.0, -2000.0):
        bake(m, S.level(a, a, a + 1000, a + 1000, 0), "too many cells", **{**EXACT, "cell_size": 1e-6})
    small = M.f32(3.4e-4)
    bake(m, S.level(0, 0, small, small, 0), "a floor of 3.4e-4", **{**EXACT, "cell_size": small / 10, "cell_height": small, "agent_height": 0})
    bake(m, S.level(0, 0, 5e9, 5e9, 0), "a floor of 5e9", **{**EXACT, "cell_size": 5e8, "cell_height": 1e8})
    bake(m, S.level(-3e38, -3e38, 3e38, 3e38, 0), "nearly all there is", **{**EXACT, "cell_size": 1e38})
    bake(m, S.level(0, 0, 5, 10, 700) + S.level(5, 0, 10, 10, 900) + S.upright(5, 0, 5, 10, 700, 900) + S.level(0, 0, 1, 1, 0), "floors at 700 and 900", **{**EXACT, "cell_height": .01})
    for voxel in (.1, .2, .5, 1):                               # as in the sweep `headroom`
        for air in (2, 1.99, 2 + voxel):
            bake(m, floor + S.level(0, 0, 10, 10, air, up=False), f"{air} of air in voxels of {voxel}", agent_radius=0, cell_height=voxel)
    for high in (1.9, 2, 2.1):                                  # as in the sweep `odd_bakes`
        for name, given in (("over a floor", {}), ("with no floor beneath", {"beneath": False}), ("with a sheet beneath", {"sheet": 1})):
            bake(m, S.deck(high, **given), f"a deck of {high} {name}", **{**EXACT, "agent_height": 2.0})
    bench = S.level(0, 0, 20, 14, 0)
    for x, z in ((3.3, 3.3), (8.7, 3.1), (3.2, 9.4), (9.1, 8.8)):
        bench += S.block(x, z, x + 2.1, z + 1.9, 0, 1.5)
    bench += S.upright(14.2, 1, 14.2, 12, 0, 3)
    for k in range(6):
        bench += S.level(0, 14 + k, 20, 15 + k, .2 * (k + 1)) + S.upright(0, 14 + k, 20, 14 + k, .2 * k, .2 * (k + 1))
    bake(m, bench, "1.1.0's bench", cell_size=.5, agent_radius=.5, min_region_area=4)
    for x, y, u, v in ((1.0, 1.4, 3.0, 3.4), (1.0, 1.4, 3.1, 3.5), (1.0, 1.4, 3.0, 3.41), (-7.3, .7, -5.1, 2.9), (785.4, 9.4, 787.6, 11.6), (-560.97, 510.58, -558.96, 512.59)):  # as in the sweep `drawn_ramps`
        ramp = S.level(x - 3, 0, x, 3, y) + [[(x, y, 0), (x, y, 3), (u, v, 3)], [(x, y, 0), (u, v, 3), (u, v, 0)]] + S.level(u, 0, u + 3, 3, v)
        for slope in (math.pi / 4, .7853, 0):
            bake(m, ramp, f"a ramp from ({x}, {y}) to ({u}, {v}) for a slope of {slope:.4f}", agent_radius=0, max_slope=slope)
    for _ in range(110):                                        # as in the sweep `rooms`
        size, wide, tris = rng.choice((.2, .25, .3, .5)), 4.0, S.level(0.0, 0.0, 4.0, 4.0, 0.0)
        far = rng.choice((0, 0, 0, 512, -3e4))
        for _ in range(rng.randint(1, 3)):
            x, z = (rng.choice((rng.uniform(.5, 3), size * rng.randint(2, 7))) for _ in range(2))
            u, v = (c + rng.choice((rng.uniform(.1, 1.2), .5)) for c in (x, z))
            kind = rng.choice(("box", "low", "wall", "slab", "stair", "ramp"))
            if kind == "wall":
                tris += S.upright(x, z, u, rng.choice((z, v)), 0.0, 3.0)
            elif kind == "slab":
                tris += S.block(x, z, u, v, y := rng.choice((1.2, 2.6)), y + .5, bottom=True)
            elif kind == "stair":
                tris += [t for k in range(4) for t in S.block(x + .4 * k, z, x + .4 * (k + 1), v, 0, .3 * (k + 1))]
            elif kind == "ramp":
                tris += [[(x, 0, z), (x, 0, v), (u, rise := rng.uniform(.1, 1.5), z)], [(u, rise, z), (x, 0, v), (u, rise, v)]]
            else:
                tris += S.block(x, z, u, v, 0.0, 1.7 if kind == "box" else .6)
        rng.shuffle(tris)
        tris = [[(a + far, b, c - far) for a, b, c in t] for t in tris]
        bake(m, tris, cell_size=size, cell_height=rng.choice((.1, .2)), agent_height=1.8, agent_radius=rng.choice((0, .3, .5, .6)), min_region_area=rng.choice((1, 4, 8)), max_climb=rng.choice((.2, .5, .9)))


# ── documents ───────────────────────────────────────────────────────────────────────────────────────────────────────

def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    span = lambda *of: J.text("HeightSpan", list(of))[0]  # noqa: E731
    docs = [span(0, 1, True), span(65535, 65535, False), span(3, 4, True, 3.25), span(3, 4, True, 4.0), span(70000, 70001, True, 70000.123456789), span(0, 1, True, 0.0), span(LAST, LAST, True), span(9, 2, False, -1.5)]
    docs += ["[1,2,true]", "[1,2,true,1.5]", "[1,2]", "[4294967296,1,true]", "[-1,1,true]", "[1.0,2,true]", '{"min_y":1,"walkable":true}', '{"top":1.5,"walkable":true,"max_y":2,"min_y":1}']
    tops = ("null", '"1"', "true", "[1.5]", "{}", "1e400", "-1e400", "1e-400", "1e308", "-0", "-0.0", "2", "2.0", "1", "0.1", "0.30000000000000004", "9007199254740993", "18446744073709551615", "123456789012345678901234567890", "1.7976931348623157e308", "5e-324", "1e", "01")
    docs += [f'{{"min_y":1,"max_y":2,"walkable":true,"top":{x}}}' for x in tops]
    docs += ['{"min_y":1,"max_y":2,"walkable":true,"top":1.5,"top":1.5}', '{"min_y":1,"max_y":2,"walkable":true,"Top":7}', '{"min_y":1,"max_y":2,"walkable":true,"height":[1,{"top":3}],"top":1.25}', '{"min_y":1,"max_y":2,"walkable":1,"top":1.5}']
    docs += [span(k := rng.randrange(70000), k + 1, True, k + rng.random()) for _ in range(40)]
    docs = [d.encode() for d in docs]
    for doc in docs + JSON.mutations(docs[:5], rng, 90):
        JSON.read_row(m, "HeightSpan", doc)
    some = [[number() for _ in range(5)] + [k, number()] for k in (8, 0, 2 ** 63 - 1)]
    docs = JSON.struct_docs("HeightfieldConfig", some)
    old = J.text("HeightfieldConfig", some[0], without=("max_climb",))[0]
    docs += [old.encode(), old[:-1].encode() + b',"max_climb":null}', b"[1,2,3,4,5,6]", b"[1,2,3,4,5,6,7]", b"[1,2,3,4,5,6,7,8]", b"[1,2,3,4,5]", b"[1,2,3,4,5,-6]", b"[1,2,3,4,5,6,null]"]
    for doc in docs + JSON.mutations(docs[:3], rng, 60):
        JSON.read_row(m, "HeightfieldConfig", doc)
    column = lambda n: [[k := rng.randrange(60000), k + rng.randrange(1, 9), rng.random() < .5, *([k + rng.random()] if rng.random() < .5 else [])] for _ in range(n)]  # noqa: E731
    fields_ = [[1, 1, [number() for _ in "xyz"], 1.0, .5, [column(2)]], [2, 3, [0.0, -0.0, 1.5], M.f32(.3), M.f32(.2), [column(n) for n in (0, 1, 2, 3, 0, 9)]], [1, 2, [0.0] * 3, M.f32(1e-9), 1e9, [[], []]]]
    docs = JSON.struct_docs("Heightfield", fields_)
    whole = lambda w, d, size, height, spans: f'{{"width":{w},"depth":{d},"origin":[0,0,0],"cell_size":{size},"cell_height":{height},"spans":{spans}}}'.encode()  # noqa: E731
    docs += [whole(*x) for x in ((0, 0, 1, 1, "[]"), (0, 1, 1, 1, "[]"), (1, 1, 1, 1, "[]"), (1, 1, 1, 1, "[[],[]]"), (2, 1, 1, 1, "[[],[]]"), (1, 1, 0, 1, "[[]]"), (1, 1, 1, 0, "[[]]"), (1, 1, -1, 1, "[[]]"), (1, 1, "1e39", 1, "[[]]"), (1, 1, 1, "null", "[[]]"), (2 ** 32 + 1, 2 ** 32 - 1, 1, 1, "[[]]"),
                                 (3, 12297829382473034411, 1, 1, "[[]]"), (3, 6148914691236517206, 1, 1, "[[],[]]"), (2 ** 63 - 1, 1, 1, 1, "[[]]"), (1, 1, 1, 1, "[7]"), (1, 1, 1, 1, "[[7]]"), (1, 1, 1, 1, "[[[1,2,true],[0,9,false],[1,1,true]]]"), (1, 1, 1, 1, '{"0":[]}'), (1, 1, 1, 1, "null"), (-1, -1, 1, 1, "[[]]"))]
    for doc in docs + JSON.mutations(docs[:3], rng, 90):
        JSON.read_row(m, "Heightfield", doc)


def emit():
    m = G.Module("heightfield")
    named(m)
    fields(m, random.Random(3301))
    grounds(m, random.Random(3302))
    scenes(m, random.Random(3303))
    documents(m, random.Random(3304))
    return m
