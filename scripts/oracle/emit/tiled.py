"""The golden module `tiled`: worlds in tiles that come and go, what is joined over their borders, paths over them, and their documents (tiled.rs).

The answers are the model's (model/tiled.py), which `sweep.py --only tile` and `odd_families` hold to the truth. A world is what a script makes of an
empty one: a text of steps with blanks between them. `L1,-2:` and the bytes of a mesh, as in `mesh`, load a tile, `U1,-2` unloads it, and `B1,-2:` bakes
the outline whose points follow, 16 hexadecimal digits each. `A` joins all tiles afresh and `T1,-2` one of them; `D` and a document put another world in
the place of this one. `G1,-2` looks at a tile, and `P` asks for ways between pairs of points. Behind each step stands what it gave.
"""
import random
from itertools import product

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model.mesh import NavMesh, NavPoly
from model.rules import PORT
from model.tiled import TiledNavMesh, product32
from sweeps import families as S

from . import json as JSON
from .mesh import LAST, hexed, made, token
from .triangulate import HUGE, INF, LEAST, NAN, f32s, points_token, square

TOP, LOW = 2 ** 31 - 1, -2 ** 31


def value(mesh):
    return [[[p.id, [list(v) for v in p.vertices], p.neighbors, p.cost, p.layer] for p in mesh.polys]]


def document(world):
    """The world as jsontext has it."""
    return [world.size, [[list(k), [value(world.tiles[k]), list(world.origin(k))]] for k in sorted(world.tiles)],
            [[[list(a[0]), a[1]], [list(b[0]), b[1]], c] for a, b, c in world.joins]]


def written(world):
    return J.text("TiledNavMesh", document(world))[0]


def joined(world):
    """The pairs, one behind the other."""
    return ",".join(f"{a[0][0]}/{a[0][1]}/{a[1]}>{b[0][0]}/{b[0][1]}/{b[1]}:{M.bits32(c):08x}" for a, b, c in world.joins) or "-"


def read(doc):
    """The world of a document that was written with jsontext's values."""
    size, tiles, joins = doc
    world = TiledNavMesh(size)
    for at, (mesh, corner) in tiles:
        world.tiles[tuple(at)], world.said[tuple(at)] = NavMesh(), tuple(corner)
        for k, verts, beside, cost, layer in mesh[0]:
            world.tiles[tuple(at)].add_poly(NavPoly(k, [tuple(v) for v in verts], beside, cost, layer))
    world.joins = [((tuple(a[0]), a[1]), (tuple(b[0]), b[1]), c) for a, b, c in joins]
    return world


def script(m, size, steps, note=""):
    """A world of tiles of that size, and what each step gives. A step is its letter, its tile, and what it takes."""
    size = M.f32(size)
    world, text, gave = TiledNavMesh(size), [], []
    for what, *more in steps:
        at = more and what in "LUBTG" and f"{more[0][0]},{more[0][1]}"
        if what == "L":
            world.load_tile(more[0], copied(more[1]))
            text.append(f"L{at}:{token(more[1])[2:]}")
            gave.append(str(len(world.tiles)))
        elif what == "U":
            text.append(f"U{at}")
            gave.append(str(int(world.unload_tile(more[0]))))
        elif what == "B":
            ring = f32s(more[1])
            text.append(f"B{at}:{hexed(ring)}")
            gave.append(str(len(world.tiles)) if world.rebake_tile(more[0], ring) else "!")
        elif what == "A":
            world.rebuild_connections()
            text.append("A")
            gave.append(joined(world))
        elif what == "T":
            world.rebuild_tile_connections(more[0])
            text.append(f"T{at}")
            gave.append(joined(world))
        elif what == "D":
            world = read(more[0])
            text.append("D" + J.text("TiledNavMesh", more[0])[0])
            gave.append(joined(world))
        elif what == "G":
            text.append(f"G{at}")
            gave.append(f"{hexed([world.origin(more[0])])}:{len(world.tiles[more[0]].polys)}" if more[0] in world.tiles else "-")
        else:
            pairs = [tuple(f32s(p)) for p in more[0]]
            text.append("P" + hexed([p for pair in pairs for p in pair]))
            gave.append(";".join(hexed(way) if (way := world.find_path(a, b)) else "-" for a, b in pairs))
    m.row("TiledNavMesh", "A", [G.h(size), G.s(" ".join(text))], [G.s(" ".join(gave)), G.s(written(world))], note)
    return world


def copied(mesh):
    """A mesh of its own, as the port's is when it has been read from its bytes."""
    out = NavMesh()
    for p in mesh.polys:
        out.add_poly(NavPoly(p.id, list(p.vertices), list(p.neighbors), p.cost, p.layer))
    return out


# ── places ──────────────────────────────────────────────────────────────────────────────────────────────────────────

def places(m, rng):
    for case in range(60):
        size = M.f32(rng.choice((*S.SIZES, 1.0, LEAST, HUGE, rng.uniform(.01, 100), 10.0 ** rng.uniform(-6, 6))))
        ask = [(0.0, 0.0), (-0.0, -0.0), (size, -size), (HUGE, -HUGE), (LEAST, -LEAST), (NAN, 0.0), (0.0, NAN), (INF, 0.0), (0.0, -INF)] if case < 9 else []
        for _ in range(40):
            k = [rng.choice((0, -1, 1, rng.randint(-99, 99), rng.randint(-2 ** 22, 2 ** 22), rng.randint(LOW, TOP))) for _ in "xy"]
            p = [M.f32(size * rng.choice((c, c, c + rng.random()))) for c in k]
            ask.append(tuple(c if abs(c) >= HUGE else rng.choice((c, S.flat.next32(c, True), S.flat.next32(c, False))) for c in p))
        if case % 3 == 0:                                       # one part in 2⁵⁵ short of a tile's border
            s = rng.randrange(2 ** 23 + 1, 2 ** 24, 2)
            size, x = s * 2.0 ** -20, float((pow(s, -1, 2 ** 31) * s - 1) // 2 ** 31) * 2.0 ** 11
            ask += [(x, -x), (-x, x)]
        world = TiledNavMesh(size)
        m.row("TiledNavMesh::world_to_tile", "S", [G.h(size), points_token(ask)], [G.s(";".join("-" if (k := world.world_to_tile(p)) is None else f"{k[0]},{k[1]}" for p in ask))])
    one = made((square(0, 0, 1, 1), []))
    for _ in range(12):                                         # corners of tiles that a product in f64 puts in the middle between two f32s
        s, off = rng.randrange(2 ** 23 + 1, 2 ** 24, 2), rng.choice((1, -1))
        k = (2 ** 30 + off) * pow(s, -1, 2 ** 31) % 2 ** 31
        script(m, s * 2.0 ** rng.randint(-24, -18), [step for at in ((k, -k), (-k, k)) for step in (("L", at, one), ("G", at))], "all but between two f32s")


# ── worlds with one odd thing each ──────────────────────────────────────────────────────────────────────────────────

def rooms(*some):
    """A mesh of rectangles (x, y) to (u, v), each with its neighbours and its cost."""
    return made(*(([(x, y), (u, y), (u, v), (x, v)], list(beside), M.f32(more[0]) if more else 1.0) for x, y, u, v, beside, *more in some))


FULL = (0, 0, 10, 10, ())


def named(m):
    full, both = rooms(FULL), [((5, 5), (15, 5)), ((15, 5), (5, 5)), ((10, 5), (1, 1)), ((10, 5), (12, 5)), ((10, 10), (0, 0)), ((5, 5), (5, 5))]
    beside = lambda a, b, at=(1, 0): [("L", (0, 0), a), ("L", at, b), ("A",)]  # noqa: E731
    odd = [((NAN, 0), (5, 5)), ((5, 5), (0, INF)), ((-INF, 5), (5, 5)), ((5, 5), (25, 5)), ((25, 5), (5, 5)), ((HUGE, HUGE), (5, 5)), ((-0.0, -0.0), (5, 5)), ((-LEAST, 5), (5, 5)), ((LEAST, 5), (5, 5))]
    script(m, 10, [("P", both), ("U", (0, 0)), ("G", (0, 0)), ("A",), ("T", (3, 3))], "no tile")
    script(m, 10, [("L", (0, 0), full), ("P", both + odd), ("G", (0, 0)), ("G", (1, 0)), ("U", (1, 0)), ("U", (0, 0)), ("U", (0, 0)), ("P", both)], "one tile")
    script(m, 10, [("L", (0, 0), full), ("L", (1, 0), full), ("P", both), ("A",), ("P", both + odd), ("T", (1, 0)), ("T", (1, 0)), ("T", (0, 0)), ("L", (1, 0), full), ("P", both), ("T", (0, 0)), ("P", both), ("U", (0, 0)), ("P", both)], "two tiles")
    script(m, 10, [("L", (-1, 0), full), ("L", (0, 0), full), ("A",), ("P", [((-1e-30, 5), (1, 1)), ((LEAST, 5), (-1, 5)), ((-LEAST, 5), (1, 5)), ((0, 5), (-5, 5)), ((0, 5), (5, 5)), ((0, 10), (-1, 9))])], "a hair beside a border")
    script(m, 10, [("L", (0, 0), rooms((-4, -4, 14, 14, ()))), ("P", [(p, (5, 5)) for p in ((-3, -3), (13, 5), (-5, 5), (13, 13), (14, 14), (15, 5))])], "ground far over its border")
    script(m, 10, beside(rooms((0, 2, 10, 8, ())), full) + [("P", both)], "a part of the border")
    script(m, 10, beside(rooms((0, 0, 10, 5, ())), rooms((0, 5, 10, 10, ()))) + [("P", [((5, 2), (15, 8))])], "a corner on a corner")
    script(m, 10, beside(rooms((0, 0, 10, 4, ()), (0, 6, 10, 10, ())), full) + [("P", [((5, 2), (5, 8)), ((5, 8), (5, 2)), ((5, 2), (15, 5))])], "round through the next tile")
    script(m, 10, beside(rooms((0, 0, 10, 4, (2,)), (0, 6, 10, 10, (2,)), (0, 4, 9, 6, (0, 1), 100)), full) + [("P", [((5, 8), (5, 2)), ((5, 2), (5, 8)), ((5, 5), (5, 2)), ((15, 5), (5, 5))])], "a dear way in the tile, and a cheap one round")
    for cost in (INF, NAN, -3, 0, .25, 100, LEAST, HUGE):
        script(m, 10, [("L", (0, 0), full), ("L", (1, 0), rooms((0, 4, 10, 10, (1,), cost), (0, 0, 10, 4, (0,)))), ("L", (2, 0), full), ("A",), ("P", [((5, 5), (25, 5)), ((25, 5), (5, 5)), ((5, 5), (15, 7)), ((15, 7), (5, 5)), ((15, 4), (25, 5)), ((15, 4), (16, 4)), ((15, 7), (15, 1))])], f"a cost of {cost}")
    script(m, 10, [("L", (0, 0), rooms((0, 0, 4, 5, (2,), INF), (0, 5, 4, 10, (2,), INF), (4, 0, 10, 10, ()))), ("P", [((2, 5), (9, 5)), ((9, 5), (2, 5)), ((2, 5), (3, 5))])], "out of closed ground")
    script(m, 10, [("L", (0, 0), rooms((0, 0, 5, 10, (1,), 2), (5, 0, 10, 10, (0,)))), ("P", [((5, 1), (5, 9)), ((5, 1), (1, 1)), ((5, 1), (9, 9))])], "two that hold both points")
    script(m, 10, [("L", (0, 0), rooms((0, 0, 10, 1, (1,)), (0, 1, 10, 2, (0,), 1e-6))), ("P", [((0, 1), (5, .5)), ((5, .5), (0, 1)), ((0, 1), (5, 1.5))])], "one that holds both points")
    tip = made(([(10, 5), (0, 9), (0, 6)], []))
    script(m, 10, beside(tip, full) + [("P", [((10, 5), (1, 7)), ((10, 5), (15, 5)), ((1, 7), (15, 5))])], "a tip on the border")
    for near in (0, .49, .5, M.f32(.5000001), .51, -.5, -.51):  # a twentieth of the tile is on it
        script(m, 10, beside(rooms((0, 0, 10 - near, 10, ())), rooms((near, 0, 10, 10, ()))) + [("P", both)], "beside the border")
        script(m, 10, beside(rooms((0, 0, 10, 10 - near, ())), full, (0, 1)) + [("P", [((5, 5), (5, 15)), ((5, 10), (5, 15))])], "below the border")
    for off in (0, 1e-30, 1e-6, M.f32(1e-7)):
        script(m, 10, beside(rooms((0, 0, 10, 5, ())), rooms((0, M.f32(5 - off), 10, 10, ()))) + [("P", [((5, 2), (15, 8))])], "sides that hardly meet")
    row = [(0, 0, 2, 10, (1,)), (2, 0, 4, 10, (2,)), (4, 0, 10, 10, ())]
    for ids in ((0, 1, 2), (0, 7, 2), (0, 1, 0), (2, 1, 0), (5, 1, 2)):
        mesh = rooms(*row)
        for p, k in zip(mesh.polys, ids):
            p.id = k
        script(m, 10, beside(mesh, full) + [("P", [((1, 5), (15, 5)), ((3, 5), (15, 5)), ((9, 5), (15, 5)), ((15, 5), (1, 5)), ((15, 5), (9, 5)), ((10, 5), (12, 5)), ((4, 5), (15, 5))])], f"ids {ids}")
    for name, ring in (("no corners", []), ("a point", [(10, 5)]), ("a line", [(10, 0), (10, 10)]), ("a corner that is nowhere", [(5, 0), (10, 0), (10, 10), (NAN, 10)]), ("a corner without end", [(5, INF), (10, 0), (10, 10)]), ("a corner twice", [(5, 0), (10, 0), (10, 0), (10, 10), (10, 10), (5, 10)]), ("clockwise", [(5, 0), (5, 10), (10, 10), (10, 0)])):
        mesh = rooms((0, 0, 5, 10, (1,)))
        mesh.add_poly(NavPoly(1, f32s(ring), [0, 2]))
        mesh.add_poly(NavPoly(2, f32s([(0, 20), (5, 20), (5, 25)]), [1]))
        script(m, 10, beside(mesh, full) + [("P", [((1, 5), (15, 5)), ((15, 5), (1, 5)), ((9, 5), (15, 5)), ((1, 5), (4.5, 21)), ((1, 5), (1, 6))])], f"{name} at the border")
    ends = [step for k in ((TOP, 0), (LOW, 0), (0, TOP), (0, LOW), (TOP, LOW), (LOW, TOP), (TOP - 1, 0), (0, LOW + 1)) for step in (("L", k, full), ("T", k), ("G", k))]
    script(m, 10, ends + [("A",), ("U", (TOP, LOW)), ("P", [((HUGE, 5), (-HUGE, 5)), ((21474836480, 5), (21474836470, 5))])], "the last tiles")
    for outline in ([(0, 0), (10, 0), (5, 10)], [(0, 0), (10, 0), (10, 10), (0, 10)], [(0, 0), (10, 0), (10, 4), (4, 4), (4, 10), (0, 10)], [(0, 10), (10, 10), (10, 0), (0, 0)], [], [(0, 0), (10, 0)], [(0, 0), (10, 10), (10, 0), (0, 10)], [(0, 0), (10, 0), (NAN, 10)]):
        ask = [("P", both + [((1, 9), (15, 5)), ((9, 1), (5, 15))])]
        script(m, 10, [("B", (0, 0), outline)] + ask, "baked first")
        script(m, 10, [("L", (0, 0), full), ("L", (1, 0), full), ("L", (0, 1), full), ("A",), ("B", (0, 0), outline), *ask, ("B", (1, 1), outline), *ask], "baked again")


def foreign(m, rng):
    """Documents whose joins are in another order, stand there twice, or lead nowhere: they stay until the tiles are joined afresh."""
    grid = [(k, [value(rooms((0, 0, 10, 5, (1,)), (0, 5, 10, 10, (0,)))), [M.f32(10 * c) for c in k]]) for k in product(range(3), range(2))]
    ask = ("P", [((5, 2), (25, 12)), ((25, 12), (5, 2)), ((5, 7), (5, 12)), ((15, 2), (15, 17))])
    for case in range(24):
        world = TiledNavMesh(10.0)
        for k, _ in grid:
            world.load_tile(k, rooms((0, 0, 10, 5, (1,)), (0, 5, 10, 10, (0,))))
        world.rebuild_connections()
        joins = [[[list(a[0]), a[1]], [list(b[0]), b[1]], c] for a, b, c in world.joins]
        if case:
            rng.shuffle(joins)
        for _ in range(rng.choice((0, 2, 5)) if case else 0):
            odd = rng.choice(joins)
            joins.insert(rng.randrange(len(joins) + 1), rng.choice((odd, [odd[1], odd[0], 1.0], [odd[0], odd[0], INF], [[[9, 9], 0], odd[1], 5.0], [odd[0], [odd[1][0], 7], 0.0], [odd[0], [[2, 1], LAST], .5], [[[0, 0], 0], [[2, 1], 1], 1.0])))
        doc = [10.0, [[list(k), v] for k, v in grid], joins]
        k, other = rng.choice(grid)[0], rng.choice(grid)[0]
        script(m, 1, [("D", doc), ask, *rng.choice(([("T", k), ask], [("U", k), ask, ("T", other), ask], [("L", k, rooms(FULL)), ask, ("T", k), ask], [("T", (7, 7)), ask], [("A",), ask]))], "joins of a document")


def disorder(m, rng):
    """Documents whose tiles stand there in any order, some more than once, and at corners of their own: of one place the last counts. Some of
    their joins lead to a place without a tile. Then tiles are loaded, baked and taken out: a new one has the corner of its place, and one that is loaded is joined to nothing."""
    halves = lambda size: rooms((0, 0, size, M.f32(size / 2), (1,), rng.choice((1, 1, .5, 3))), (0, M.f32(size / 2), size, size, (0,)))  # noqa: E731
    for case in range(44):
        size = M.f32(rng.choice((10.0, 10.0, 1.5, .1)))
        w, h = (12, 10) if case == 0 else (rng.randint(1, 5), rng.randint(1, 5))
        x0, y0 = (rng.choice((0, 0, -2, -7, LOW, TOP - 12)) for _ in "xy")
        places = [(x0 + x, y0 + y) for x, y in product(range(w), range(h))]
        way = case % 5
        if way == 1:
            places.reverse()
        elif way == 2:
            places.sort(key=lambda k: k[::-1])
        elif way == 3 or case == 0:
            rng.shuffle(places)
        elif way == 4:
            places.insert(rng.randrange(len(places)), places.pop())
        for _ in range(rng.choice((0, 1, 2, 5))):               # more than once
            places.insert(rng.randrange(len(places) + 1), rng.choice(places))
        listed = [(k, halves(size), rng.choice((tuple(product32(c, size) for c in k), (0.0, 0.0), (M.f32(rng.uniform(-9, 9)), -0.0)))) for k in places]
        world = TiledNavMesh(size)
        for k, mesh, _ in listed:
            world.load_tile(k, mesh)
        away = [(x0 + w, y0 + rng.randrange(h)), (x0 + rng.randrange(w), y0 + h)]
        for k in away:                                          # beside the others, and not there
            world.load_tile(k, halves(size))
        world.rebuild_connections()
        joins = [[[list(a[0]), a[1]], [list(b[0]), b[1]], c] for a, b, c in world.joins]
        for (x, y), i in ((rng.choice(places), rng.randrange(2)) for _ in range(rng.choice((0, 1, 3)))):   # over a tile, where the next one counts as equal
            if x + 2 <= TOP:
                joins.insert(rng.randrange(len(joins) + 1), [[[x, y], i], [[x + 2, y], i], 1.0])
        some = [*away, *rng.sample(places, min(len(places), 3))]
        look, ask = [("G", k) for k in some], ("P", [(S.somewhere(rng, world), S.somewhere(rng, world)) for _ in range(6)])
        steps = [("D", [size, [[list(k), [value(mesh), list(corner)]] for k, mesh, corner in listed], joins]), *look, ask]
        for k in rng.sample(some, rng.randint(1, len(some))):
            steps += rng.choice(([("L", k, halves(size))], [("L", k, halves(size)), ("T", k)], [("B", k, f32s([(0, 0), (size, 0), (size, size), (0, size)]))], [("U", k), ("L", k, halves(size))], [("U", k)]))
            steps.append(ask)
        script(m, 1, [*steps, *look, *rng.choice(([], [("A",), ask]))], "a document in no order")


# ── worlds that come and go ─────────────────────────────────────────────────────────────────────────────────────────

def worlds(m, rng):
    """As in the sweep `tile_paths`: tiles of rooms, some of whose sides are on the border and some a little off it."""
    for case in range(150):
        size = M.f32(rng.choice(S.SIZES))
        x0, y0 = (rng.choice((0, 0, -1, rng.randint(-9, 9), rng.randint(-10 ** 5, 10 ** 5), rng.randint(-10 ** 7, 10 ** 7))) for _ in "xy")
        spots = [(x0 + x, y0 + y) for x, y in product(range(rng.randint(1, 3)), range(rng.randint(1, 3)))]
        rng.shuffle(spots)
        world, steps = TiledNavMesh(size), []

        def act(*step):
            steps.append(step)
            {"L": lambda k, v: world.load_tile(k, copied(v)), "U": world.unload_tile, "T": world.rebuild_tile_connections, "A": world.rebuild_connections, "B": world.rebake_tile}[step[0]](*step[1:])

        def ask():
            if world.tiles:
                steps.append(("P", [(S.somewhere(rng, world), S.somewhere(rng, world)) for _ in range(6)]))
        for k in spots:
            act("L", k, S.tile_mesh(rng, PORT, size, case % 3 > 0))
            if rng.random() < .4:
                act("T", k)
        if rng.random() < .8:
            act("A")
        ask()
        for _ in range(rng.choice((0, 1, 1, 3))):
            k, what = rng.choice(spots), rng.random()
            if what < .3:
                act("U", k)
            elif what < .7:
                act("L", k, S.tile_mesh(rng, PORT, size, case % 3 > 0))
                act("T", k)
            elif what < .9:
                act("B", k, f32s([(0, 0), (size, 0), (size, size / 2), (size / 2, size), (0, size)]))
            else:
                act("T", k)
            ask()
        script(m, size, steps)


def boards(m, rng):
    """Whole tiles of squares, on which many ways cost the same, and the two all but equal ways of the sweep `tile_ties`."""
    for case in range(40):
        n, w, h = rng.randint(1, 3), rng.randint(1, 4), rng.randint(1, 3)
        steps = []
        for x, y in product(range(w), range(h)):
            cells = []
            for k in range(n * n):
                i, j = k % n, k // n
                beside = [q for q, on in ((k - 1, i > 0), (k + 1, i < n - 1), (k - n, j > 0), (k + n, j < n - 1)) if on]
                rng.shuffle(beside)
                cells.append((i, j, i + 1, j + 1, beside, rng.choice((1, 1, 1, 2, INF)) if case % 2 else 1))
            steps.append(("L", (x - 1, y), rooms(*cells)))
        rng.shuffle(steps)
        ask = lambda: (rng.randint(-2 * n, 2 * n * (w - 1)) / 2, rng.randint(0, 2 * n * h) / 2)  # noqa: E731
        script(m, n, [*steps, ("A",), ("P", [(ask(), ask()) for _ in range(10)])], "a board")
    for _ in range(16):
        size, k = M.f32(rng.choice((8.0, 10.1, 3.3))), (rng.choice((0, 10 ** 3, 10 ** 5, 10 ** 6)), -rng.choice((0, 10 ** 3, 10 ** 5, 10 ** 6)))
        half = M.f32(size / 2)
        one, two = made((f32s([(half, 0), (size, 0), (size, size), (half, size)]), [])), made((f32s([(0, 0), (half, 0), (half, size), (0, size)]), []))
        ends = [((k[0], k[1]), one.polys[0]), ((k[0] + 2, k[1]), two.polys[0])]
        quad = lambda y: f32s([(0, a := size * (y + rng.randint(-99, 99) / 2000)), (size, a + size * rng.randint(-99, 99) / 2000), (size, size * (y + .25)), (0, size * (y + .25))])  # noqa: E731

        def cost(v):
            world, middle = TiledNavMesh(size), ((k[0] + 1, k[1]), S.flat.middle(v))
            a, b = ((at, S.flat.middle(p.vertices)) for at, p in ends)
            return world._apart(a, middle) + world._apart(middle, b)
        found = sorted((cost(v), s, v) for s in (.1, .7) for v in (quad(s) for _ in range(200)))
        _, over, under = min((r[0] - p[0], p[2], r[2]) for p, r in zip(found, found[1:]) if p[1] != r[1] and p[0] != r[0])
        a, b = (tuple(c * size + d for c, d in zip(at, (size * s, half))) for (at, _), s in zip(ends, (.75, .25)))
        script(m, size, [("L", (k[0], k[1]), one), ("L", (k[0] + 1, k[1]), made((over, []), (under, []))), ("L", (k[0] + 2, k[1]), two), ("A",), ("P", [(a, b), (b, a)])], "two ways that all but cost the same")


# ── documents ───────────────────────────────────────────────────────────────────────────────────────────────────────

def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    for ty in ("TileCoord", "GlobalPolyId"):
        some = [[[0, 0], [TOP, LOW], [-1, 7]], [[[0, 0], 0], [[TOP, LOW], LAST], [[-1, 7], 3]]][ty == "GlobalPolyId"]
        docs = JSON.struct_docs(ty, some)
        for doc in docs + JSON.mutations(docs[:3], rng, 60):
            JSON.read_row(m, ty, doc)
    mesh = lambda n: [[[k, [[number(), number()] for _ in range(rng.choice((0, 3, 4)))], [rng.randrange(9) for _ in range(rng.randrange(3))], rng.choice((number(), INF)), rng.randrange(3)] for k in range(n)]]  # noqa: E731
    tiles = [[mesh(n), [number(), number()]] for n in (1, 0, 2)]
    docs = JSON.struct_docs("NavTile", tiles)
    for doc in docs + JSON.mutations(docs[:3], rng, 60):
        JSON.read_row(m, "NavTile", doc)
    pair = lambda: [[[rng.randint(-2, 2), 0], rng.randrange(3)], [[rng.randint(-2, 2), 1], rng.randrange(3)], rng.choice((number(), INF))]  # noqa: E731
    some = [[10.0, [[[0, 0], tiles[0]], [[0, 1], tiles[2]]], [pair()]], [.5, [], []], [LEAST, [[[k, -k], tiles[1]] for k in (-3, 0, 5)], [pair() for _ in range(4)]], [HUGE, [[[LOW, TOP], tiles[2]]], []]]
    docs = JSON.struct_docs("TiledNavMesh", some)
    text = '{"tile_size":%s,"tiles":%s,"connections":%s}'
    tile = lambda x, y, n=0: f'[[{x},{y}],{{"mesh":{{"polys":[{",".join(f"[{k},[],[],1,0]" for k in range(n))}]}},"origin":[{n},0]}}]'  # noqa: E731
    more = [text % (s, "[]", "[]") for s in ("0", "-1", "-0", "1e39", "-1e39", "1e-46", "1e-45", "null", "1e400", "3.4028235e38")] + [text % (1, f"[{','.join(t)}]", "[]") for t in (
        (tile(1, 0), tile(0, 0)), (tile(0, 0, 1), tile(0, 0, 2)), (tile(0, 0, 2), tile(1, 0), tile(0, 0, 1), tile(0, -1)), ("[[0,0]]",), ("[]",), (tile(0, 0)[:-1] + ",1]",), ("[{},{}]",), ("{}",), (tile(2 ** 31, 0),), (tile(0, LOW - 1),), ("null",))]
    more += [text % (1, "[]", f"[{','.join(c)}]") for c in (("[[[0,0],0],[[0,0],0],1]",), ("[[[0,0],0],[[0,0],0],null]",), ("[[[0,0],-1],[[0,0],0],1]",), ("[[[0,0],0],[[0,0],0]]",), ("[[[0,0],0],[[0,0],4294967296],1]",), ("[[[0],0],[[0,0],0],1]",), ("{}",), ("0",))]
    more += [text % (1, "{}", "[]"), text % (1, "[]", "{}"), "[1,[],[]]", "[1,[],[],0]", "[1,[]]", '{"tile_size":1,"tiles":[],"connections":[],"index":7}']
    for doc in docs + [d.encode() for d in more] + JSON.mutations(docs[:4], rng, 120):
        JSON.read_row(m, "TiledNavMesh", doc)


def emit():
    m = G.Module("tiled")
    places(m, random.Random(3001))
    named(m)
    foreign(m, random.Random(3002))
    worlds(m, random.Random(3003))
    boards(m, random.Random(3004))
    documents(m, random.Random(3005))
    disorder(m, random.Random(3006))
    return m
