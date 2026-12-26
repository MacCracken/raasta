"""The golden module `smooth`: waypoints left out, the portals of a path, and the strings through portals, for a point and for a radius (smooth.rs).

The answers are the model's: model/smooth.py, which `sweep.py --only mesh/` holds to the truth in `simplified`, `strung`, `sleeves`, `crossings` and
`odd_inputs`, and model/pull.py, which `--only radius` does in `rounded` and `odd_radii`. Points are a text as in `triangulate`, 16 digits for each,
and portals are points in pairs, the left one first. A path is a text of ids with commas between them, `-` for none, as its portals are when there is no way.
"""
import math
import random
from itertools import product

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model import mesh as model
from model import smooth
from model.pull import funnel_portals
from model.rules import PORT
from sweeps import mesh as S
from sweeps import radius as R

from . import json as JSON
from .mesh import LAST, made, token
from .mesh_erode import wound
from .mesh_search import between, lattice, wild
from .triangulate import HUGE, INF, LEAST, NAN, f32s, points_token, square


def flat(portals):
    return points_token([p for ends in portals for p in ends])


def ids(path):
    return G.s(",".join(map(str, path)) or "-")


def crossed(m, mesh, path, a, b, note=""):
    portals = smooth.extract_portals(mesh, path, a, b)
    m.row("extract_portals", "A", [token(mesh), ids(path), points_token([a, b])], [G.s("-") if portals is None else flat(portals)], note)
    return portals


def string(m, portals, radius, note=""):
    radius = M.f32(radius)
    line, clear = funnel_portals(portals, radius)
    m.row("funnel_portals", "A", [flat(portals), G.h(radius)], [points_token(line), G.h(clear)], note)


# ── waypoints ───────────────────────────────────────────────────────────────────────────────────────────────────────

def waypoints(m, rng):
    def row(points, note=""):
        points = f32s(points)
        m.row("funnel_smooth", "A", [points_token(points)], [points_token(smooth.funnel_smooth(points))], note)
    for note, points in (("nothing", []), ("one", [(3, 4)]), ("two", [(0, 0), (0, 0)]), ("a line", [(k, 0) for k in range(6)]), ("a corner", [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]), ("back again", [(0, 0), (5, 0), (0, 0)]),
                         ("back again, and on", [(0, 0), (5, 0), (0, 0), (5, 0), (6, 0)]), ("one point thrice", [(1, 1)] * 3), ("a point twice, then a corner", [(0, 0), (1, 0), (1, 0), (1, 1)]), ("a small corner", [(0, 0), (3e-4, 0), (3e-4, 3e-4)]),
                         ("the least corner", [(0, 0), (LEAST, 0), (LEAST, LEAST)]), ("the largest", [(-HUGE, 0), (HUGE, 0), (HUGE, HUGE)]), ("a NaN", [(0, 0), (1, NAN), (2, 5), (0, 0), (9, 0)]), ("a point without end", [(0, 0), (INF, 0), (2, 5), (0, 0)]),
                         ("the first one a NaN", [(NAN, 0), (1, 0), (1, 1), (0, 1)]), ("zeros of either sign", [(0, -0.0), (-0.0, 1), (-0.0, 0)])):
        row(points, note)
    for sine in (.26, .2599999, .2600001, .25, .27):            # about the least turn that is kept
        for size, turn in product((1.0, 1e-3, 1e5), (1, -1)):
            row([(0, 0), (size, 0), (size + size * math.sqrt(1 - sine * sine), turn * size * sine)], "about the least turn")
    for _ in range(150):
        n, at, heading, points = rng.randint(3, 40), [rng.uniform(-9, 9), rng.uniform(-9, 9)], 0.0, []
        for _ in range(n):
            points.append(tuple(at))
            heading += rng.choice((0.0, 0.0, .05, -.05, .2, .262, .263, .264, -.263, 1.5, math.pi)) * rng.choice((1.0, 1.0, rng.random()))
            step = rng.choice((1.0, 1.0, .01, 30.0, 0.0))
            at = [at[0] + step * math.cos(heading), at[1] + step * math.sin(heading)]
        row(points)


# ── portals ─────────────────────────────────────────────────────────────────────────────────────────────────────────

def portals_of(m, rng):
    a, b, two = (.5, .5), (1.5, .5), made((square(0, 0, 1, 1), [1]), (square(1, 0, 1, 1), [0]))
    for path in ([], [0], [1], [0, 1], [1, 0], [0, 0], [0, 1, 0], [7], [0, 7], [7, 0], [0, LAST], [LAST, LAST]):
        for one in (two, wound(random.Random(3), made(*((p.vertices, p.neighbors) for p in two.polys)), 1.0)):
            crossed(m, one, path, a, b)
    for bad in ((NAN, .5), (INF, -INF)):
        crossed(m, two, [0, 1], a, bad, "to nowhere")
        crossed(m, two, [], bad, bad, "from nowhere")
    for name, ring in (("no corners", []), ("a point", [(1., .5)]), ("a line", [(1., 0.), (1., 1.)]), ("a NaN corner", [(1., 0.), (NAN, .5), (1., 1.)]), ("a corner without end", [(1., 0.), (INF, .5), (1., 1.)]),
                       ("no area", [(1., 0.), (1., 1.), (1., .5)]), ("no area, the other way", [(1., 1.), (1., 0.), (1., .5)]), ("a sliver", [(1., 0.), (1. + 2.0 ** -20, .5), (1., 1.)])):
        mesh = made((square(0, 0, 1, 1), []), (square(1, 0, 1, 1), []), (ring, []))
        for path in ([0, 2, 1], [2, 1], [1, 2], [2], [2, 2]):
            crossed(m, mesh, path, a, b, "past a polygon with " + name)
    for bad in (NAN, INF, -INF):                                # a corner that is nowhere, away from the border, before the lowest one and behind it
        for ring in ([(1., 0.), (bad, .5), (2., 1.), (1., 1.)], [(1., 0.), (2., 0.), (2., bad), (1., 1.)], [(2., bad), (1., 1.), (1., 0.), (2., 0.)], [(1., 1.), (1., 0.), (1.5, -1.), (bad, bad)]):
            for one in (square(0, 0, 1, 1), square(0, 0, 1, 1)[::-1]):
                for path in ([0, 1], [1, 0]):
                    crossed(m, made((one, []), (ring, [])), path, a, b, "past a polygon with a bad corner")
    for low, high in ((0, 1), (.25, .75), (-1, 2), (.5, 3), (1, 2), (1 - 2e-4, 2), (1 - 1e-4, 2)):                       # whole, in part, and at a corner
        for hair in (0.0, 5e-5, -5e-5, 9.9e-5, 1.1e-4):
            mesh = made((square(0, 0, 1, 1), []), ([(1. + hair, low), (2., low), (2., high), (1. + hair, high)], []))
            crossed(m, mesh, [0, 1], a, b, "borders in part")
            crossed(m, wound(random.Random(4), mesh, .6), [1, 0], b, a, "borders in part, turned")
    for _ in range(60):                                         # corners along the border, one side in several parts
        cuts = sorted({0.0, 1.0, *(rng.random() for _ in range(rng.randint(0, 3)))})
        more = sorted({rng.uniform(-.5, .4), rng.uniform(.6, 1.5), *(rng.random() for _ in range(rng.randint(0, 2)))})
        turn, far, size = rng.choice((0.0, math.pi / 2, math.pi, rng.uniform(0, math.tau))), rng.choice((0.0, 0.0, 1e3, 1e6)), rng.choice((1.0, 1.0, 1e-2, 50.0))

        def put(x, y):
            return far + size * (x * math.cos(turn) - y * math.sin(turn)), far + size * (x * math.sin(turn) + y * math.cos(turn))
        mesh = wound(rng, made(([put(-1, .5), *(put(0, y) for y in cuts)], []), ([put(1, .5), *(put(0, y) for y in more[::-1])], [])))
        for path in ([0, 1], [1, 0]):
            crossed(m, mesh, path, *f32s([put(-.5, .5), put(.5, .5)]))
    for case in range(200):
        mesh = S.any_mesh(rng, PORT) if case % 2 else R.crack(rng, PORT)[0] if case % 20 == 0 else lattice(rng, 5, 4, .7, rng.choice((0.0, 1e4)), bent=.2) if case % 4 == 0 else wild(rng, 7)
        wound(rng, mesh, rng.choice((0.0, .5)))
        for a, b in between(rng, mesh, 3):
            if path := mesh.find_path(a, b):
                crossed(m, mesh, path, a, b)
        crossed(m, mesh, [rng.randrange(-1, len(mesh.polys)) % 2 ** 32 for _ in range(rng.randint(1, 4))], (0.0, 0.0), (1.0, 1.0), "in any order")


# ── strings ─────────────────────────────────────────────────────────────────────────────────────────────────────────

def fixed(m):
    a, b = (0.0, 0.0), (3.0, 1.0)
    door = [(a, a), ((1.0, 2.0), (1.0, 0.5)), (b, b)]
    for radius in (0.0, -0.0, -1.0, -INF, NAN, INF, HUGE, LEAST, 1e-30, .1, .5, .7499999, .75, .76, 1.0, 1e6):
        for some in (door, [(a, a), (b, b)], [(a, a), (a, a)], [(a, a)], [(a, b)], [], [(a, a), (a, a), (b, b), (b, b)], [(p, r) for r, p in door], [*door, *door], [(a, b), (b, a)]):
            string(m, some, radius)
    for bad in (NAN, INF, -INF):
        for k in range(6):
            points = [p for ends in door for p in ends]
            points[k] = (bad, 1.0) if k % 2 else (1.0, bad)
            for radius in (0.0, .25):
                string(m, [*zip(points[::2], points[1::2])], radius, "not finite")
    far = M.f32(1e20)
    for p, r in (((far, 0.0), (M.f32(1e-20), 1.0)), ((-0.0, -0.0), (1.0, -0.0)), ((HUGE, HUGE), (-HUGE, -HUGE))):
        string(m, [(p, p), (r, r)], 1.0, "ends as they are")
    # What an end of the string sees: past portals that fold back, and a goal behind a wall, which is nearer than the wall's end but hidden.
    fold = [((-1.0, -7.0),) * 2, ((0.0, 7.0), (0.0, -5.0)), ((2.0, -7.0), (0.0, -5.0)), ((-5.0, -7.0), (0.0, -5.0)), ((-11.0, -8.0), (0.0, -5.0)), ((-4.0, -4.0),) * 2]
    hide = [((6.0, 4.0),) * 2, ((10.0, 14.0), (10.0, 8.0)), ((18.0, 22.0), (18.0, 13.0)), ((19.0, 11.0),) * 2]
    wide = [((0.0, 0.0),) * 2, *(((float(k), .5), (float(k), -.5)) for k in range(1, 7)), ((50.0, 40.0), (50.0, -40.0)), ((60.0, 100.0),) * 2]      # a radius that only the last one has room for
    for some, radius in ((fold, 6.0), (hide, 2.875), (wide, 1e6), (wide, 30.0)):
        for one in (some, [((p[0], -p[1]), (r[0], -r[1])) for r, p in some]):
            string(m, one, radius, "what an end sees")
            string(m, [(p, r) for r, p in one[::-1]], radius, "what an end sees, and back")
    for radius in (.1, .25, .5, .6):                            # round a fan of gates about one corner, by a quarter up to nearly a whole turn and more
        for n, step in product((2, 5, 9, 17), (math.pi / 8, -math.pi / 8, math.pi / 5)):
            rays = [f32s([(math.cos(step * k), math.sin(step * k))])[0] for k in range(n + 1)]
            gates = [((0.0, 0.0), p) if step < 0 else (p, (0.0, 0.0)) for p in rays[1:-1]]
            string(m, [(rays[0],) * 2, *gates, (rays[-1],) * 2], radius, "round a corner")
            string(m, [(rays[-1],) * 2, *((r, p) for p, r in gates[::-1]), (rays[0],) * 2], radius, "and back")
    for turns, radius in product((1, 2), (.05, .2)):            # whole turns
        rays = [f32s([((1 + k / 40) * math.cos(k * math.pi / 6), (1 + k / 40) * math.sin(k * math.pi / 6))])[0] for k in range(12 * turns + 6)]
        string(m, [(rays[0],) * 2, *((p, (0.0, 0.0)) for p in rays[1:-1]), (rays[-1],) * 2], radius, "whole turns")
        down = [(x, -y) for x, y in rays]
        string(m, [(down[0],) * 2, *(((0.0, 0.0), p) for p in down[1:-1]), (down[-1],) * 2], radius, "whole turns, the other way")


def sleeves(m, rng):
    """Triangles in a row, as the sweeps `sleeves` and `rounded` have them; then portals that belong to nothing."""
    for case in range(700):
        reach = rng.choice((2, 4, 12))
        a, portals, b = S.sleeve(rng, rng.randint(1, 14), reach)
        for k in range(len(portals)):
            if rng.random() < .1:
                portals.insert(k, portals[k])
            if rng.random() < .03:
                portals[k] = (portals[k][0],) * 2
        b = rng.choice(portals[-1]) if rng.random() < .12 else b
        a = rng.choice(portals[0]) if rng.random() < .12 else a
        size, shift = rng.choice(((1, 0), (1, 0), (2.0 ** -20, 0), (1, 65536), (2.0 ** 12, 0), (2.0 ** -3, 1024), (.1, 0.0), (.37, -12.3)))
        turn = rng.uniform(0, math.tau) if rng.random() < .3 else 0.0

        def put(p):
            x, y = p
            if turn:
                x, y = x * math.cos(turn) - y * math.sin(turn), x * math.sin(turn) + y * math.cos(turn)
            return M.f32(x * size + shift), M.f32(y * size + shift)
        gates = [(put(a),) * 2, *((put(p), put(r)) for p, r in portals), (put(b),) * 2]
        string(m, gates, 0.0)
        for _ in range(2):
            string(m, gates, size * rng.choice((.1, .2, .25, .5, .5, 1.0, 1.5, rng.uniform(.05, 2.0))))
    for case in range(900):                                     # a wall on either side of each cell, as in the sweep `straits`
        reach = rng.choice((2, 4, 8))
        a, portals, b = R.strait(rng, rng.randint(1, 6), reach)
        size, shift = rng.choice(((1, 0), (1, 0), (2.0 ** -20, 0), (1, 65536), (.37, -12.3)))
        put = lambda p: tuple(M.f32(c * size + shift) for c in p)  # noqa: E731
        string(m, [(put(a),) * 2, *((put(p), put(r)) for p, r in portals), (put(b),) * 2], size * reach * rng.choice((.0, .125, .25, .25, .375, .5, .75, 1.0)), "a wall on either side")
    for some, radius in (((6, -1), (7, 4), (7, -2), (8, 8), (8, 3), (9, 7)), 2.625), (((5, -2), (13, 9), (13, 1), (17, 13), (17, 6), (18, 11)), 2.375), (((2, 4), (0, 5), (6, 5), (9, 6), (14, 6), (8, 8), (14, 8), (21, 15)), 4.0):
        some = f32s([some[0], *some, some[-1]])
        string(m, [*zip(some[::2], some[1::2])], radius, "what a leg, an end, or an end hidden by another comes too close to")
        string(m, [*zip(some[::-1][::2], some[::-1][1::2])], radius, "and back")
    for _ in range(300):
        n = rng.randint(2, 7)
        some = [tuple((float(rng.randint(0, 3)), float(rng.randint(0, 3))) for _ in "lr") for _ in range(n)]
        for radius in (0.0, rng.choice((.1, .25, .5, 1.0))):
            string(m, some, radius, "portals of nothing")


def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    docs = JSON.struct_docs("Portal", [J.sample("Portal", rng, number) for _ in range(8)])
    for doc in docs + JSON.mutations(docs[:8], rng, 150):
        JSON.read_row(m, "Portal", doc)


def emit():
    m = G.Module("smooth")
    waypoints(m, random.Random(2701))
    portals_of(m, random.Random(2702))
    fixed(m)
    sleeves(m, random.Random(2703))
    documents(m, random.Random(2704))
    return m
