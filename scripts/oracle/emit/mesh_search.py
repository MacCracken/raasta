"""The golden module `mesh_search`: the paths over a mesh (mesh.rs), plain, partial, with an agent's factors, with a filter, over off-mesh links
and on some layers.

The answers are the model's (model/mesh.py), which `sweep.py --only mesh/` holds to the truth: `mesh_paths`, `near_ties`, `far_beside`,
`far_square`, `as_near` and `odd_inputs`. A mesh is its bytes, as in `mesh`. The row asks for several paths over it, and their starts and goals are a text of points in pairs;
the paths are one text, the ids with commas and the paths with semicolons between them, in which `-` stands for no path.

Many of the meshes are lattices, on which many paths cost the same, or would but for how each sum is rounded: which of them is the answer shows the
order of equal entries, and that of every operation.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model import mesh as model

from . import offmesh as O
from .mesh import LAST, made, token
from .triangulate import HUGE, INF, LEAST, NAN, points_token, square


def paths_text(paths):
    return G.s(";".join("-" if p is None else ",".join(map(str, p)) for p in paths))


def asked(m, rng, mesh, pairs, note="", ways=("", "partial", "with_costs", "filtered", "with_links", "on_layers"), links=None, factors=None, filters=None, layers=None):
    """The paths between each pair, by each of the searches."""
    t, points, n = token(mesh), points_token([p for pair in pairs for p in pair]), len(mesh.polys)

    def row(way, more, find):
        m.row("NavMesh::find_path" + (way and "_" + way), "S", [t, points, *more], [paths_text([find(a, b) for a, b in pairs])], note)
    if "" in ways:
        row("", [], mesh.find_path)
    if "partial" in ways:
        row("partial", [], mesh.find_path_partial)
    if "with_costs" in ways:
        held = factors if factors is not None else [(rng.randrange(n + 1), M.f32(rng.choice((.05, .5, 1.0, 4.0, 0.0, -1.0, INF, 1.0)))) for _ in range(rng.randint(0, n + 1))]
        row("with_costs", [G.s(J.text("AreaCostMultiplier", [[list(e) for e in held]])[0])], lambda a, b: mesh.find_path_with_costs(a, b, held))
    if "filtered" in ways:
        exclude, only = filters if filters is not None else ([rng.randrange(n + 2) for _ in range(rng.randint(0, 3))], [k for k in (*range(n), n, LAST) if rng.random() < .85] if rng.random() < .5 else [])
        row("filtered", [G.s(J.text("NavQueryFilter", [exclude, only])[0])], lambda a, b: mesh.find_path_filtered(a, b, exclude, only))
    if "with_links" in ways:
        reg = links or some_links(rng, mesh)
        row("with_links", [G.s(O.document(reg))], lambda a, b: mesh.find_path_with_links(a, b, reg))
    if "on_layers" in ways:
        own = layers if layers is not None else rng.choice(([], [0], [0, 1], [1, 2, 0], [2, 2, 1], [LAST, 0]))
        row("on_layers", [G.s(",".join(map(str, own)))], lambda a, b: mesh.find_path_on_layers(a, b, own))


def some_links(rng, mesh):
    """Links between corners of the polygons they name, or between any points; cheap and dear, one way and both ways, some disabled, and some of
    or to a polygon that there is not."""
    reg, n = model.LinkRegistry(), len(mesh.polys)
    points = [v for p in mesh.polys for v in p.vertices if all(abs(c) <= HUGE for c in v)] or [(0.0, 0.0)]
    for _ in range(rng.choice((0, 1, 2, 3, 6))):
        a, b = rng.randrange(n) if n else 0, rng.randrange(n) if n else 0
        start, end = (rng.choice([v for v in (mesh.polys[k].vertices if n else ()) if v in points] or points) if rng.random() < .8 else rng.choice(points) for k in (a, b))
        if rng.random() < .05:
            b = rng.choice((n, LAST))
        O.add(reg, start, end, a, b, M.f32(rng.choice((0.0, 0.0, .1, 1.0, 5.0, INF, 1e-3))), rng.random() < .5)
        reg.links[-1].enabled = rng.random() < .85
        if rng.random() < .1:
            reg.links[-1].cost = -1.0
    return reg


def lattice(rng, w, h, step=1.0, far=0.0, costs=(1.0,), gone=0.0, bent=0.0):
    """Squares in rows, each the neighbour of the four beside it, in any order."""
    xs, ys = ([M.f32(far + step * (k + (rng.uniform(-bent, bent) if bent else 0))) for k in range(size + 1)] for size in (w, h))
    there = [(x, y) for y in range(h) for x in range(w) if rng.random() >= gone] or [(0, 0)]
    at, mesh = {c: k for k, c in enumerate(there)}, model.NavMesh()
    for k, (x, y) in enumerate(there):
        beside = [at[c] for c in ((x, y - 1), (x + 1, y), (x, y + 1), (x - 1, y)) if c in at]
        rng.shuffle(beside)
        mesh.add_poly(model.NavPoly(k, [(xs[x], ys[y]), (xs[x + 1], ys[y]), (xs[x + 1], ys[y + 1]), (xs[x], ys[y + 1])], beside, M.f32(rng.choice(costs)), rng.choice((0, 0, 1, 2))))
    return mesh


def wild(rng, n):
    """Polygons in any place with any neighbours: themselves, some twice, some that there are not; and some polygons that are none."""
    mesh = model.NavMesh()
    for k in range(n):
        x, y, size = rng.randint(-4, 4), rng.randint(-4, 4), rng.choice((1.0, 1.0, 2.0, .3))
        ring = [tuple(map(M.f32, p)) for p in square(x, y, size, size)]
        ring = rng.choice((ring, ring, ring, ring, ring, ring, ring[:3], ring[:2], ring[:1], [], [ring[0]] * 3, [*ring[:2], (NAN, 0.0)], [(INF, 0.0), *ring[1:]]))
        mesh.add_poly(model.NavPoly(k if rng.random() < .95 else rng.choice((0, k + 1, LAST)), ring, [rng.choice((*range(n), *range(n), n, LAST)) for _ in range(rng.randint(0, 4))],
                                    M.f32(rng.choice((1.0, 1.0, 1.0, .5, 2.0, 0.0, -0.0, -3.0, LEAST, HUGE, INF, NAN))), rng.choice((0, 0, 1, 2, LAST))))
    return mesh


def between(rng, mesh, n, off=.12):
    from sweeps.mesh import spot
    whole = model.NavMesh()
    whole.polys = [p for p in mesh.polys if p.vertices and all(map(math.isfinite, (c for v in p.vertices for c in v)))]
    return [(spot(rng, whole, off), spot(rng, whole, off)) for _ in range(n)] if whole.polys else [((0.0, 0.0), (1.0, 1.0))]


def middles(rng, mesh, n):
    """Pairs of points inside polygons; the first row of a lattice and the last are far apart."""
    at = lambda k: tuple(M.f32(sum(c) / len(c)) for c in zip(*mesh.polys[k].vertices))  # noqa: E731
    last = len(mesh.polys) - 1
    return [(at(0), at(last)), (at(last), at(0))] + [(at(rng.randint(0, last)), at(rng.randint(0, last))) for _ in range(n - 2)]


def small(m, rng):
    """Meshes of a few squares, one matter at a time."""
    unit = lambda k, *more: (square(k, 0, 1, 1), *more)  # noqa: E731
    a, b, c = (.5, .5), (1.5, .5), (2.5, .5)
    odd = [(NAN, .5), (INF, .5), (.5, -INF), (INF, INF), (HUGE, HUGE)]
    ways = [(a, c), (c, a), (a, b), (a, a), (a, (9.0, .5)), ((9.0, .5), a), (a, (1.0, .5)), ((1.0, .5), (2.0, .5)), ((1.0, .5), (1.0, .5)), ((1.0, 0.0), c)] + [(a, p) for p in odd] + [(p, a) for p in odd]
    row = lambda *costs: made(*(unit(k, [j for j in (k - 1, k + 1) if 0 <= j < len(costs)], cost) for k, cost in enumerate(costs)))  # noqa: E731
    named = [("empty", made()), ("three", row(1.0, 1.0, 1.0)), ("one", row(1.0)), ("a NaN cost", row(1.0, NAN, 1.0)), ("a negative cost", row(1.0, -5.0, 1.0)), ("all free", row(0.0, 0.0, 0.0)), ("the largest costs", row(HUGE, HUGE, HUGE)), ("the least costs", row(LEAST, LEAST, LEAST)),
             ("a closed goal", row(1.0, 1.0, INF)), ("a closed start", row(INF, 1.0, 1.0)), ("closed between", row(1.0, INF, 1.0)), ("all closed", row(INF, INF, INF)), ("one way", made(unit(0, [1]), unit(1, [2]), unit(2, [])))]
    for name, ring in (("no corners between", []), ("a point between", [(1.5, .5)]), ("a line between", [(1.0, 0.0), (2.0, 1.0)]), ("a torn one between", [(1.0, 0.0), (INF, 0.0), (2.0, 1.0)]), ("a NaN between", [(1.0, NAN), (2.0, 0.0), (2.0, 1.0)])):
        named.append((name, made(unit(0, [1]), (ring, [0, 2]), unit(2, [1]))))
    for ids in ((5, 6, 7), (0, 7, 2), (0, 0, 0), (2, 1, 0), (0, 1, 7)):
        mesh = row(1.0, 1.0, 1.0)
        for p, k in zip(mesh.polys, ids):
            p.id = k
        named.append((f"ids {ids}", mesh))
    over = made((square(0, 0, 2, 2), [1]), (square(0, 0, 1, 2), [0, 2]), (square(2, 0, 1, 2), [1]))
    named += [("two that overlap", over), ("the first one closed", made((square(0, 0, 2, 2), [1], INF), (square(0, 0, 2, 2), [0, 2]), (square(2, 0, 1, 2), [1]))), ("a hidden one behind another id", made((square(0, 0, 2, 2), [1]), (square(0, 0, 2, 2), [0, 2]), (square(2, 0, 1, 2), [1])))]
    named[-1][1].polys[0].id = 9
    for name, mesh in named:
        asked(m, rng, mesh, ways, name)
        for k in range(3):
            reg = model.LinkRegistry()
            O.add(reg, a, c, 0, 2, (0.0, 3.0, INF)[k], bool(k % 2))
            asked(m, rng, mesh, ways, name + ", with a link", ("with_links",), links=reg)
        for exclude, only in (([], []), ([1], []), ([0], []), ([], [0, 1, 2]), ([], [0, 2]), ([2], [2, 1]), ([LAST, 9], [LAST, 9]), ([9], []), ([], [9, 1, 2])):
            asked(m, rng, mesh, ways, name + ", filtered", ("filtered",), filters=(exclude, only))
        for held in ([], [(1, 0.0)], [(1, -2.0), (1, 5.0)], [(1, INF)], [(0, INF), (2, .5)], [(9, 2.0 ** -10)], [(0, HUGE), (1, HUGE), (2, HUGE)]):
            asked(m, rng, mesh, ways, name + ", with factors", ("with_costs",), factors=held)
    ring = [square(1, 1, 1, 1), square(2, 1, 1, 1), square(2, 2, 1, 1), square(1, 2, 1, 1)]     # four round a point, and dearer ones among them
    for costs in ((1.0, 1.0, 1.0, 1.0), (4.0, 1.0, 1.0, 1.0), (INF, 1.0, 2.0, 1.0), (INF,) * 4, (2.0, 2.0, 1.0, 1.0)):
        mesh = made(*((r, [(k + 1) % 4, (k - 1) % 4], cost) for k, (r, cost) in enumerate(zip(ring, costs))), (square(3, 1, 3, 1), [1]), (square(0, 0, 6, 1), [0, 1, 4]))
        asked(m, rng, mesh, [((2.0, 2.0), p) for p in ((2.0, 2.0), (1.0, 1.0), (3.0, 1.0), (3.0, 2.0), (5.5, 1.5), (2.0, 1.0), (.5, .5))] + [((5.5, 1.5), (2.0, 2.0)), ((3.0, 1.0), (2.0, 2.0)), ((6.0, 1.0), (1.0, 3.0))], "round a point")


def many(m, rng):
    from sweeps.mesh import any_mesh
    for k in range(110):
        mesh = any_mesh(rng, model.PORT)
        for p in mesh.polys:
            p.layer = rng.randrange(3)
            rng.shuffle(p.neighbors)
            if rng.random() < .04:
                p.neighbors = p.neighbors[1:]
        asked(m, rng, mesh, between(rng, mesh, 9))
    for k in range(60):
        w, h = rng.randint(2, 7), rng.randint(2, 6)
        mesh = lattice(rng, w, h, *rng.choice(((1.0, 0.0), (.1, 0.0), (.1, 0.0), (.3, 7.0), (1 / 3, -1.0), (1.0, 1e6), (.1, 100.0), (1e-3, 0.0), (1e4, 0.0))), rng.choice(((1.0,), (1.0,), (.7,), (.3, .6), (1.0, 2.0), (.1, .2, .3), (3.0, 1.0, INF))),
                       rng.choice((0.0, 0.0, .15)), rng.choice((0.0, 0.0, 1e-7)))
        asked(m, rng, mesh, middles(rng, mesh, 7) + between(rng, mesh, 3))
    for k in range(120):
        mesh = wild(rng, rng.choice((1, 2, 4, 7, 12)))
        asked(m, rng, mesh, between(rng, mesh, 6))
    for mesh, note in ((lattice(rng, 18, 16, .1, 3.0), "large"), (lattice(rng, 20, 15, .7, 0.0, (.3, .6, .9), .1), "large"), (lattice(rng, 280, 1, 2.0), "a row")):
        asked(m, rng, mesh, middles(rng, mesh, 6) + between(rng, mesh, 4), note)


def ties(m, rng):
    """Small boards of few costs, on which many paths cost the same, or would but for how each sum is rounded. They start and end on corners and
    sides that up to four polygons share, so that one end waits for another; some neighbours are missing, and links lead across."""
    for k in range(260):
        w, h = rng.randint(2, 4), rng.randint(2, 4)
        step, far = rng.choice(((1.0, 0.0), (1.0, 0.0), (2.0, -3.0), (.1, 0.0), (.1, 100.0), (.3, 1e4), (.7, 1e6)))
        mesh = lattice(rng, w, h, step, far, rng.choice(((1.0,), (1.0, 2.0), (1.0, 1.0, 3.0), (.5, 1.0, INF), (.1, .3), (0.0, 1.0))), rng.choice((0.0, 0.0, .15)))
        for p in mesh.polys:
            p.neighbors = [j for j in p.neighbors if rng.random() < .85]
        corners = [v for p in mesh.polys for v in p.vertices]
        halves = [tuple(M.f32((a + b) / 2) for a, b in zip(rng.choice(p.vertices), rng.choice(p.vertices))) for p in mesh.polys]
        pairs = [(rng.choice((corners, halves)[rng.random() < .4]), rng.choice((corners, halves)[rng.random() < .4])) for _ in range(12)]
        asked(m, rng, mesh, pairs, "", ("", "partial"))
        for way in ("with_costs", "filtered", "with_links", "with_links"):
            asked(m, rng, mesh, pairs, "", (way,))


def close(m, rng):
    """Two ways that cost the same, one the mirror image of the other: the first polygon's, as long as each distance is taken as it is here."""
    axis = 2.0 ** 20                                            # f64 is finer below it than above, so a middle that is rounded there is no mirror image
    for k in range(24):
        x, turned = rng.choice((0.0, 1e6, -axis)), (1, -1)[k % 2]

        def two(*ring):
            """A ring of eighths about (x, axis), and its mirror image; every other time with x and y exchanged."""
            return [[(M.f32(x + a / 8), M.f32(axis + sign * b / 8))[::turned] for a, b in ring] for sign in (1, -1)]
        ends = [two((at - 9, 0), (at, -9), (at + 9, 0), (at, 9))[0] for at in (0, 80)]
        r = lambda: rng.randint(-5, 5)  # noqa: E731
        over, under = two((30 + r(), 20 + r()), (50 + r(), 20 + r()), (50 + r(), 40 + r()), (30 + r(), 40 + r()))
        mesh = made((ends[0], [1, 2]), (over, [0, 3]), (under, [0, 3]), (ends[1], [1, 2]))
        a, b = ((M.f32(x + at / 8), axis)[::turned] for at in (0, 80))
        asked(m, rng, mesh, [(a, b), (b, a)], "two ways round", ("",))
        over, under = two((-10, 0), (10, 0), (10 + r(), 20 + r()), (-10 + r(), 20 + r()))
        mesh = made((over, [2]), (under, [2]), (ends[1], [0, 1]))
        asked(m, rng, mesh, [(a, b), (b, a)], "two ends", ("", "partial"))
    for _ in range(40):                                         # over links whose parts are the same, in another order
        mesh = made((square(-1, -1, 2, 2), []), (square(3, 1, 2, 2), [3]), (square(3, -3, 2, 2), [3]), (square(7, -1, 2, 2), []))
        reg, (a, b, c, d) = model.LinkRegistry(), (rng.randint(-3000, 3000) / 8 for _ in range(4))
        cost = M.f32(rng.uniform(1, 400))
        O.add(reg, (a, b), (4.0 + c, 2.0 + d), 0, 1, cost, False)
        O.add(reg, (c, d), (4.0 + a, -2.0 + b), 0, 2, cost, False)
        asked(m, rng, mesh, [((0.0, 0.0), (8.0, 0.0))], "two links", ("with_links",), links=reg)
    for _ in range(24):                                         # so many links that a polygon has several, some of them of one cost, to itself, or there twice
        mesh, reg = lattice(rng, 5, 4, gone=.1), model.LinkRegistry()
        n = len(mesh.polys)
        for p in mesh.polys:
            p.neighbors = [j for j in p.neighbors if rng.random() < .3]
        for _ in range(rng.choice((20, 60))):
            i, j = rng.randrange(n), rng.randrange(n)
            O.add(reg, *(tuple(M.f32(sum(c) / 4) for c in zip(*mesh.polys[k].vertices)) for k in (i, j)), i, rng.choice((j, j, j, j, j, i, n)), rng.choice((0.0, 1.0, 1.0, 2.0)), rng.random() < .5)
            reg.links[-1].enabled = rng.random() < .85
        asked(m, rng, mesh, middles(rng, mesh, 8), "many links", ("with_links",), links=reg)
    # An end that waits, because another may be cheaper, and one that costs as much: found while it waits too, or in its turn.
    beside = made((square(1, 0, 2, 1), [1, 2]), (square(1, 1, 1, 1), [0], 4.0), (square(2, 1, 1, 1), [0], 4.0), (square(2, 2, 1, 1), []))
    asked(m, rng, beside, [((2.0, .5), (2.0, 2.0)), ((2.0, 2.0), (2.0, .5))], "two ends that wait", ("",))
    row = made((square(0, 0, 1, 1), [1, 3]), (square(1, 0, 1, 1), [], 8.0), (square(2, 0, 1, 1), []), (square(-4.75, 0, 1, 1), [2]))
    asked(m, rng, row, [((.5, .5), (2.0, .5))], "an end that waits, and one in its turn", ("",))


def nearest(m, rng):
    """Partial paths to a point far off, square to a side, and to one that is as near to several polygons as to each other."""
    from sweeps.mesh import TIPS, as_near_as_each_other, spot, square_to_a_side
    for some, note in ((square_to_a_side(rng, model.PORT, 120), "square to a side"), (as_near_as_each_other(rng, model.PORT, 220), "as near as each other")):
        for mesh, p in some:
            asked(m, rng, mesh, [(spot(rng, mesh, 0), p) for _ in range(3)], note, ("partial",))
    tips = made((TIPS[0], [1]), (TIPS[1], [0]))
    for k in range(52, 60):
        asked(m, rng, tips, [((100005.0, 15.0), (2.0 ** k,) * 2), ((100002.0, 18.0), (2.0 ** k,) * 2)], "two corners as far to f64", ("partial",))
    wall = made(([(6, -2), (13, 19), (10, 20), (3, -1)], [2]), ([(-3, 1), (4, 22), (1, 23), (-6, 2)], [2]), ([(13, 19), (14, 22), (2, 26), (1, 23)], [0, 1]))
    asked(m, rng, wall, [((-1.0, 12.0), (2.25, 6.75)), ((8.0, 9.0), (2.25, 6.75))], "in the middle between two walls", ("partial",))


def emit():
    m = G.Module("mesh_search")
    small(m, random.Random(2401))
    many(m, random.Random(2402))
    ties(m, random.Random(2403))
    close(m, random.Random(2404))
    nearest(m, random.Random(2405))
    return m
