"""The golden module `smooth`: waypoints left out, the portals of a path, and the strings through portals, for a point and for a radius (smooth.rs).

The answers are the model's: model/smooth.py, which `sweep.py --only mesh/` holds to the truth in `simplified`, `strung`, `aligned`, `at_an_angle`,
`in_a_door`, `long_bends`, `sleeves`, `crossings` and `odd_inputs`, and model/pull.py, which `--only radius` does in `rounded` and `odd_radii`. Points are a text as in `triangulate`, 16 digits for each,
and portals are points in pairs, the left one first. A path is a text of ids with commas between them, `-` for none, as its portals are when there is no way.
"""
import math
import random
import struct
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
from .mesh_erode import door_of_needles, wound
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


def hard_ways(m, rng):
    """What the sweep `awkward` holds to the truth, sleeves whose ends alternate freely, as `alternating` has them, and sleeves that wind round one corner."""
    for what, text, radii in R.SLEEVES:
        for some in R.four_ways([tuple(R.places(ends)) for ends in text.split(";")]):
            for radius in radii:
                string(m, some, radius, what)
    for n, radius in product((5, 9, 17, 29), (.05, .3, .75)):   # up to more than two whole turns, to the left and to the right
        rays = [f32s([((1 + k / 40) * math.cos(k * math.pi / 6), (1 + k / 40) * math.sin(k * math.pi / 6))])[0] for k in range(n + 1)]
        for some in R.four_ways([(rays[0],) * 2, *(((0.0, 0.0), p) for p in rays[1:-1]), (rays[-1],) * 2]):
            string(m, some, radius, "round and round one corner")
    for _ in range(300):
        a, gates, b = R.mingled(rng)
        some = [tuple(tuple(map(float, p)) for p in ends) for ends in ((a, a), *gates, (b, b))]
        string(m, some, rng.choice((.25, .5, 1.0, 1.5, 2.0, 3.0)), "ends that alternate")
    for _ in range(300):                                        # gates close to each other, so that one circle holds several, also of the other side's corners
        a, gates, b = S.sleeve(rng, rng.randint(5, 14), rng.choice((2, 3, 5)))
        size, shift = rng.choice(((1, 0), (1, 0), (.37, -12.3)))
        some = [tuple(tuple(M.f32(c * size + shift) for c in p) for p in ends) for ends in ((a, a), *gates, (b, b))]
        string(m, some, size * rng.choice((.75, 1.0, 1.5, 2.0, 3.0, 5.0)), "many gates in one circle")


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


def along_walls(m, rng):
    """For a point, along walls: doors on the line of the wall that the way follows, an end on its own door's line, portals there twice and points of one
    between two, as in the sweep `aligned`."""
    for near, far in ((1., 0.), (1., -3.), (1., -19.)):         # out of one room into a hall and through the next one, which is so wide
        string(m, [((2.5, 1.5),) * 2, ((3., 1.), (2., 1.)), ((far, 1.), (near, 1.)), ((1., 2.), (1., 1.)), ((1.5, 1.5),) * 2], 0.0, "the near end of a door")
    corner, shut = [((.5, 2.),) * 2, ((0., -1.), (0., 0.)), ((-3., 0.), (-1., 0.)), ((-3., 2.), (-1., 0.)), ((-1.25, 1.5),) * 2], [((10., 11.),) * 2, ((10., 20.), (10., 10.)), ((20., 10.), (10., 10.)), ((12., 1.),) * 2]
    line = [((p, 0.), (r, 0.)) for p, r in ((0., 0.), (2., 1.), (2., 1.), (4., 3.), (5., 5.))]
    on = [((0., 0.),) * 2, ((0., -2.), (0., 1.)), ((-1., 3.), (0., 1.)), ((1., 4.),) * 2]                                   # the agent stands on its own door
    for some in (corner, shut, line, line[1:], [*line[:3], line[0]], on):
        for one in (some, [((p[0], -p[1]), (r[0], -r[1])) for r, p in some]):
            string(m, one, 0.0, "ends on one line")
            string(m, [(r, p) for p, r in one[::-1]], 0.0, "ends on one line, and back")
    for _ in range(300):
        mesh = S.board(rng, PORT)
        path = S.roaming(rng, mesh)
        a, b = (S.beside_a_wall(rng, mesh.polys[i].vertices) for i in (path[0], path[-1]))
        string(m, S.along(rng, smooth.extract_portals(mesh, path, a, b)), 0.0, "along walls")


def at_an_angle(m, rng):
    """For a point, along the walls of floors that are turned by an angle, as in the sweep `at_an_angle`: ends a hair off one line, also with gaps between the
    polygons. Then a hall 20 wide with doors in one wall, at some angles, and ways that turn back by about as much as counts for a hair."""
    for case in range(300):
        was, _, put, (_, _, gap) = S.angled(rng, PORT)
        path = S.roaming(rng, was)
        a, b = (S.beside_a_wall(rng, was.polys[i].vertices) for i in (path[0], path[-1]))
        gates = [S.moved(put, gap, ends) for ends in S.along(rng, smooth.extract_portals(was, path, a, b))]
        string(m, gates[:-1] if case % 5 == 0 and len(gates) > 2 else gates, 0.0, "along walls at an angle")
    house = [((2.5, 1.5),) * 2, ((3., 1.), (2., 1.)), ((-19., 1.), (1., 1.)), ((1., 2.), (1., 1.)), ((1.5, 1.5),) * 2]
    for angle in range(5, 360, 15):
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        turned = [tuple((M.f32(x * c - y * s), M.f32(x * s + y * c)) for x, y in ends) for ends in house]
        string(m, turned, 0.0, "the near end of a door, at an angle")
        string(m, [(r, p) for p, r in turned[::-1]], 0.0, "the near end of a door, at an angle, and back")
    for size, off in product((1.0, .01, 1000.0), (2e-6, 1.5e-6, 1e-6, 9.9e-5, 1.01e-4, 2e-4, 1e-3)):        # the third portal begins so far before the second
        gates = [((0., -1.),) * 2, ((-size, 0.), (0., 0.)), ((3 * size, -off), (size, -off)), ((4 * size, 1.), (2 * size, 0.)), ((3 * size, 2.),) * 2]
        for some in (gates, [((p[0], -p[1]), (r[0], -r[1])) for r, p in gates]):
            string(m, f32s_of(some), 0.0, "back by a hair")
            string(m, [(r, p) for p, r in f32s_of(some)[::-1]], 0.0, "back by a hair, and back")



# Doors beside each other in one wall, whose ends are a hair off its line. The string is another one when the hair is taken for less or for more than it is: than 64
# times what the way turns back by, than what rounding can make, than the borders of polygons may be apart, or as one end sees it that sees less than another.
WIDTHS = (
    [(8., 0.), ((11., -1e-6), (6., -1e-6)), ((3., -1e-4), (4., 1e-6)), (6., 0.)],                                           # 64 times, not 32
    [(8., 0.), ((9., 0.), (4., 0.)), ((0., 2e-6), (1., 0.)), ((10., 2e-5), (7., 1e-4)), (4., 0.)],
    [(7., 0.), ((14., 1e-6), (8., 0.)), ((0., 0.), (1., -1e-4)), (3., 0.)],                                                 # nor 90
    [(10., 1.), ((13., -3e-6), (8., 0.)), ((5., 3e-6), (6., -2e-4)), (7., 0.)],
    [(1., 0.), ((6., 1e-10), (2., -3e-6)), ((9., -1e-10), (14., 0.)), (0., 1.)],                                            # the least, not half of it
    [(0., 0.), ((12., -2e-9), (9., 0.)), ((3., -3e-6), (5., 3e-9)), (5., 0.)],
    [(9., 0.), ((10., -1e-6), (9., 0.)), ((3., -2e-6), (6., 3e-6)), (4., 0.)],                                              # nor twice
    [(0., 0.), ((7., -3e-9), (3., -3e-6)), ((7., 0.), (12., -3e-9)), (2., 1.)],
    [(8., 1.), ((10., -2e-6), (7., -2e-6)), ((0., 2e-6), (6., -1e-4)), (10., 0.)],                                          # as the end sees it that sees the most
    [(6., 1.), ((11., 0.), (7., -2e-6)), ((1., -2e-6), (4., -9e-5)), ((8., -1e-4), (6., 3e-5)), (6., 0.)],
    [(10., 0.), ((7., 0.), (2., 0.)), ((9., -7e-5), (15., 2e-4)), (8., 0.)],
    [(7., 0.), ((11., -4e-6), (8., 0.)), ((5., 0.), (8., -2e-4)), ((12., 4e-6), (8., 1e-4)), (5., -1.)],                    # what turns back by more is no hair
    [(1., 1.), ((10., 6e-6), (5., 0.)), ((1., 2e-4), (5., -2e-4)), (6., 0.)],
    [(6., 1.), ((7., 0.), (3., -9e-7)), ((8., -3e-5), (9., -9e-5)), (3., 0.)],                                              # and what does by less is one
    [(2., 1.), ((4., 0.), (1., -1e-6)), ((7., 7e-5), (11., -6e-7)), (6., 0.)],
    [(-1., 0.), ((3., 1e-5), (9., -1e-6)), ((3., 0.), (9., 0.)), (2., 1.)])                                                 # the near end is but a hair away


def hairs(m, rng):
    """For a point, through doors beside each other in one wall, to and fro, whose ends are off its line by hairs of any width, more than counts for one too;
    then doors one behind the other. Then ways that do not turn back, on which the string bends or not by a sign that f64 cannot tell."""
    for a, *gates, b in WIDTHS:
        some = f32s_of([(a, a), *gates, (b, b)])
        string(m, some, 0.0, "how wide a hair is")
        string(m, [((-p[0], p[1]), (-r[0], r[1])) for r, p in some], 0.0, "how wide a hair is, in a mirror")
        string(m, [(r, p) for p, r in some[::-1]], 0.0, "how wide a hair is, and back")
    for _ in range(200):
        size, spots, gates = rng.choice((1.0, 1.0, .02, 300.0)), sorted(rng.sample(range(24), 2 * rng.randint(2, 5))), []
        wide, doors = (10.0 ** rng.uniform(-8, -3.5), 1e-6, 1e-8, 0.0), [*zip(spots[::2], spots[1::2])]
        rng.shuffle(doors)
        for k, door in enumerate(doors):
            gates.append(tuple((x, rng.choice(wide) * rng.uniform(-1, 1)) for x in (door if k % 2 else door[::-1])))
        a, b = ((rng.randint(0, 24), rng.choice((0.0, 1.0, wide[0])) * up) for up in (1, (-1) ** len(gates)))
        string(m, f32s_of([tuple((x * size, y * size) for x, y in ends) for ends in ((a, a), *gates, (b, b))]), 0.0, "doors a hair off one wall")
    for _ in range(100):
        wide = 10.0 ** rng.uniform(-8, -3.5)
        up = [tuple((x, k * wide + rng.uniform(-2, 2) * wide) for x in (0.0, rng.choice((2.0, 3.0)))) for k in range(4)]
        string(m, f32s_of([(rng.choice(((1.0, -1.0), (-1.0, 0.0), (5.0, 0.0))),) * 2, *up, ((rng.choice((-1.0, 1.0, 5.0)), 1.0),) * 2]), 0.0, "doors one behind the other, but for a hair")
    way = [((-2.0 ** -65, 0.),) * 2, ((38., 46.), (42., 4.)), ((210., 20.), (214., -22.)), ((240., 150.),) * 2]
    for some in (way, [*way[:3], *way[2:]], [((p[0], -p[1]), (r[0], -r[1])) for r, p in way]):
        string(m, some, 0.0, "a sign that f64 cannot tell")
        string(m, [(r, p) for p, r in some[::-1]], 0.0, "a sign that f64 cannot tell, and back")


def in_a_door(m, rng):
    """For a point that stands in a door, or in front of it by up to two hairs, as in the sweep `in_a_door`: over floors at an angle, and through doors in
    one wall that come one after another."""
    for case in range(120):
        was, mesh, put, (_, size, gap) = S.angled(rng, PORT, S.rooms_in_a_row)
        if len(was.polys[0].neighbors) < 2:
            continue
        path, a, b = S.from_a_door(rng, was, mesh, size)
        gates = [S.moved(put, gap, ends) for ends in S.along(rng, smooth.extract_portals(was, path, a, b))]
        string(m, gates[:-1] if case % 5 == 0 and len(gates) > 2 else gates, 0.0, "from a door, or to one")
    for _ in range(160):
        far, turn, up, last, gates = rng.choice((0.0, 60.0, 60.0, 1e4)), rng.choice((0.0, rng.random() * math.tau)), 0, (-1, -1), []
        slack = S.flat.border_slack([(far, 24.0)])
        for _ in range(rng.randint(2, 6)):
            while True:
                low = rng.randrange(24)
                high = low + rng.randint(1, 6)
                if high <= last[0] or low >= last[1]:           # beside the door before it
                    break
            last, up = (low, high), 1 - up
            gates.append(((float(low), 0.0), (float(high), 0.0))[::-1 if up else 1])
            if rng.random() < .2:                               # there twice, but for a hair
                gates.append(tuple((x, rng.uniform(-.4, .4) * slack) for x, _ in gates[-1]))
        a, b = (rng.randrange(24), rng.choice((0, .3, .6, .9, 1.2, 2, 4, 1e4)) * slack), (rng.randrange(24), rng.choice((0, 1)) * (-1) ** up)
        c, s = math.cos(turn), math.sin(turn)
        string(m, f32s_of([tuple((x * c - y * s + far, x * s + y * c + far) for x, y in ends) for ends in ((a, a), *gates, (b, b))]), 0.0, "doors in one wall, from a hair in front of it")
    door = [((0.0, .00012),) * 2, ((20.0, 0.0), (-.25, 0.0)), ((20.0, 0.0), (-.25, 5e-5)), ((20.0, 0.0), (-.25, -.002)), ((18.0, -.01),) * 2]
    wall = [((0.0, 6e-5),) * 2, ((1.0, 0.0), (-1.0, 0.0)), ((-20.0, 0.0), (-3.0, 0.0)), ((-3.0, 1.0), (-3.0, 0.0)), ((-2.0, 1.0), (-2.0, 0.0)), ((-2.00001, 1.0), (-2.0, 0.0)), ((-1.5, .5),) * 2]
    for some in (door, wall):
        for gates in (some, [((-p[0], p[1]), (-r[0], r[1])) for r, p in some]):
            string(m, f32s_of(gates), 0.0, "in front of a door")
            string(m, [(r, p) for p, r in f32s_of(gates)[::-1]], 0.0, "in front of a door, and back")


# Short ways of which each gets another string when one thing is left out of the funnel, or a hair is taken for twice as wide or half: the ends of their portals, 16
# digits for each point. Most are doors in one wall, some of them there twice, that lie nearer than the one before, or are seen from a hair behind.
ONE_THING = (
    "408e78cbc0b5854e408e78cbc0b5854e3f26e7a6c08d94503fcb4699bfc97e263f26e721c08d94823ce486cac0ca62103eb95ad4c0a9d4d23eb95ad4c0a9d4d2",
    "426c5cbe4253f35d426c5cbe4253f35d425a98484222eab4425ff23642363007425a982f4222eaba425ff2254236300b4270000f426ffffc426ddbf542684ab1425ff22b4236300a425ff22b4236300a",
    "42f7cfee4411312f42f7cfee4411312f42f7e5ee4411394742f7db404411351242f7db2a4411350a42f7db454411351242f7db444411351242f7db4444113512",
    "c02d0d2e410958f3c02d0d2e410958f3c066bc3d41372144c02d0d2e410958f3c09035214164e9aac0c9e50541a03d15c09038c64164e917c09038c64164e917",
    "427c000042700069427c00004270006942900000426fffef428600004270001242740000427000004286000042700000427400004270001042860000426fffee428e0000427000004288000042700000"
    "42a600004270000042a6000042700000",
    "41400a2240e69f9f41400a2240e69f9f41ab76cb414de9d7419dbf61413d70d141ab76c0414de9fb419dbf1e413d710a40db794b4083c8ed41400a2240e69f9fb8018cbf3857c064b8018cbf3857c064",
    "c0ddd285c0e6a3ddc0ddd285c0e6a3ddc185183bc18a6203c15dd30dc166a35ac185182ac18a6213c15dd2e3c166a382c1265e15c12cfab6c13c8d33c1440aa6c1265e0ac12cfa6fc13c8ccdc1440b08"
    "c168ea67c1722b85c13c8cfec1440ad9c031758ec03882c3c0ddd342c0e6a327c125ed79c1439a09c125ed79c1439a09",
    "c298c67e42868074c298c67e42868074c29473ed429c12acc29b86ac42718c9fc29475db4287ad47c296083e427faa65c294da674285b73fc294da674285b73f",
    "3fb0d3dd40a68efd3fb0d3dd40a68efd3ffd432840c03a10bed1e73f40331bae4085c2af40b3ad674018de8a404d58854052328e408d2cb04052328e408d2cb0",
    "c70bb64a471314f9c70bb64a471314f9c70bbaa047131146c70bbaa1471314f9c70bbaa147132ffcc70bbaa147131572c70bba97471322b8c70bba97471318c3c70bba97471318abc70bba97471318c3"
    "c70bbac3471318b0c70bbac3471318b0",
    "c7409f04c6ded2a9c7409f04c6ded2a9c7409ed8c6decbffc7409ebdc6decc04c7409ed8c6decbffc7409ebdc6decc04c7409ed7c6decbe5c7409ecac6decabdc7409ed7c6decbe5c7409ed9c6decc09"
    "c7409ed9c6decc07c7409ed9c6decc07",
    "40ad69f23f3d5a9340ad69f23f3d5a934057d6a7b800f5a3409bd219b68e08a24032ae93b94925e640b231f3b842ec7d0000000000000000c0090d26bf21752abf22801ac01bc0a3bf22801ac01bc0a3",
    "bfcdcb3abfa0508cbfcdcb3abfa0508cc0c70ecf3f699e8b0000000000000000411772dbb7c82ed84111f54438fb89134146bac93875a6064104d74cb868362a40d90d353f6b30f740d90d353f6b30f7",
    "412f7816bf69dc90412f7816bf69dc90409f665fb875d853408459ce370c7567411af14bb800cbd440966ff438d5a84d0000000000000000c0ec487ebf7f7a55bfc94983bfb588f2bfc94983bfb588f2",
    "4319fb4ec41a3ae14319fb4ec41a3ae1431a124ec41a41d44319fb40c41a3ae4431a0092c41a3cb84319fdaec41a3bda4319fd8ec41a3bcf4319fdaec41a3bda431a0028c41a3b49431a0043c41a3b51"
    "431a004fc41a3b4f431a004fc41a3b4f",
    "41e474f74181e04241e474f74181e04241e47e7d41821a9341e47b8e4181dc0841e47e9641821ca741e47e9c41821d2841e47ea741821e1341e47e9c41821d2841e4820941821dea41e57e1241821219"
    "41e53f1c4182161d41e55e9d418214a341e53f1c4182161d41e55e9d418214a341e53f1c4182161d41e55e9d418214a341e53e254182162841e53ae84182164f41e53d50418215b741e53ce8418215bc"
    "41e53d50418215b741e53d50418215b7",
    "b81b751f3e88ba70b81b751f3e88ba7036a6f94f3ed5c8e133085e2e3dfee213389a525a3ed5c9d1b6d2c9513dfeeb38390a7e723ed5c90d380245563dfeeab2392faeec3ed5c866386078813dfed8a7"
    "397553ff3ed5c3b63847139d3dfed73a3993e1253ed5c92238df44003dfee53839ae0ccc3ed5c7a5389c6f203dfee5fe39db7f0a3ed5c6fb38d4ffb13dfedb6239fdaf893ed5c805391064ee3dfee64b"
    "3a09a7f83ed5c6603926009e3dfee2893a16e0d13ed5c77939169efb3dfeeb963a2d20c23ed5c2543931d52c3dfef32f3a2a18eb3ed5c214393bea093dfeee1d3a3652273ed5c9b1395211f93dfeea7f"
    "3a4b276f3ed5c23e3975303b3dfee2f03a59b4893ed5c5593984f61e3dfedc443a5cdc2a3ed5c6203982b4753dfeee593a6e7dc23ed5c636399143013dfede973a81048e3ed5c7663995aa7c3dfede05"
    "3a8aa5ef3ed5c559399d55a13dfef2bf3a8d36053ed5c61d39b6d81f3dfedb363a95c2d73ed5c75d39bcf38d3dfed80939d3c5af3e0de92139d3c5af3e0de921")


def one_thing(m):
    """The same ways there, back and in a mirror."""
    for digits in ONE_THING:
        ends = [tuple(struct.unpack(">f", bytes.fromhex(digits[k + j:k + j + 8]))[0] for j in (0, 8)) for k in range(0, len(digits), 16)]
        way = [*zip(ends[::2], ends[1::2])]
        string(m, way, 0.0, "one thing that counts")
        string(m, [(r, p) for p, r in way[::-1]], 0.0, "one thing that counts, and back")
        string(m, [((-r[0], r[1]), (-p[0], p[1])) for p, r in way], 0.0, "one thing that counts, in a mirror")


def many_portals(m, rng):
    """For a point, round bends of which many portals are in sight at once, one of which turns back by a hair, and across halls in strips that are
    narrower than a hair, as in the sweep `long_bends`."""
    for sight in (20, 60, 100, 60):
        way = S.bend(rng, 10.0 ** rng.uniform(3, 5), sight, 130)[0]
        string(m, way, 0.0, "round a long bend")
        string(m, [(r, p) for p, r in way[::-1]], 0.0, "round a long bend, and back")
    for _ in range(12):
        string(m, S.narrow_strips(rng, rng.randint(8, 40))[0], 0.0, "across narrow strips")


def f32s_of(portals):
    return [tuple(f32s(ends)) for ends in portals]


def to_an_end(m, rng):
    """For a point, to the left end of a last portal that has a width, from a point and from a portal with a width: the last leg bends too. Then
    portals of nothing, whose goal lies beside the funnel more often than not."""
    door = [((0., 0.),) * 2, ((1., 1.), (1., 0.)), ((2., 5.), (2., 0.))]
    for some in (door, [((0., 0.), (0., -4.)), ((1., -1.), (1., -2.)), ((2., 1.), (2., -3.)), ((3., 5.), (3., 0.))], [*door[:2], ((2., 1.), (2., -5.))], [*door[:2], ((1., 5.), (1., 1.))]):
        for one in (some, [((p[0], -p[1]), (r[0], -r[1])) for r, p in some]):
            string(m, one, 0.0, "to an end of the last portal")
            string(m, [(r, p) for p, r in one[::-1]], 0.0, "to an end of the last portal, and back")
    for _ in range(120):
        a, portals, _ = S.sleeve(rng, rng.randint(2, 10), rng.choice((2, 4, 12)))
        size, shift = rng.choice(((1, 0), (1, 0), (2.0 ** -20, 0), (1, 65536), (.37, -12.3)))
        gates = [tuple(tuple(M.f32(c * size + shift) for c in p) for p in ends) for ends in ((a, a), *portals)]
        string(m, gates[rng.randrange(2):], 0.0, "to an end of the last portal")
    for case in range(120):
        some = [tuple((float(rng.randint(-2, 2)), float(rng.randint(-2, 2))) for _ in "lr") for _ in range(rng.randint(3, 6))]
        string(m, [*some[:-1], (some[-1][0],) * 2] if case % 2 else some, 0.0, "a goal beside the funnel")


def side_by_side(m, rng):
    """Slivers between two rooms, each polygon's corners a step off: the outer sides of two of them are as near to each other as borders may be apart,
    and longer now and then than the side that they have in common."""
    for one, two in (                                           # needles that cross each other but for a hair, or have an end that leans
            ([(7.6293945e-06, 100.00005), (-.16141327, 100.000046), (-.16141327, 100.00003)], [(0., 100.00004), (-7.6293945e-06, 100.00006), (-5.9999924, 100.00005), (-6., 100.00004)]),
            ([(.0019521713, .005859852), (-2.3841858e-07, -4.7683716e-07), (.001953125, .005859375)], [(.0019533634, .0058600903), (.001953125, .005861044), (-7.1525574e-07, -2.3841858e-07)]),
            ([(0., 3.0000014), (-2.3841858e-07, 3.0000021), (-2.9999998, 3.0000021), (-3.0000002, 3.0000014)], [(-2.9999998, 5.0000024), (-3.0000002, 3.0000021), (2.3841858e-07, 3.000002), (0., 5.000002)]),
            [p.vertices for p in door_of_needles().polys[2:]]):  # the first of these crosses itself at its tip
        for path, k in product(([0, 1], [1, 0]), range(4)):
            mesh = made((one[k % len(one):] + one[:k % len(one)], []), (two[k:] + two[:k], []))
            crossed(m, wound(random.Random(k), mesh, .3), path, (0.0, 0.0), (1.0, 1.0), "needles side by side")
    for case in range(60):
        mesh = wound(rng, R.side_by_side(rng, PORT)[0], rng.choice((0.0, 0.0, .4)))
        a, b = (tuple(M.f32(sum(c) / 4) for c in zip(*p.vertices)) for p in (mesh.polys[0], mesh.polys[-1]))
        for start, goal in ((a, b), (b, a)):
            crossed(m, mesh, mesh.find_path(start, goal), start, goal, "slivers side by side")


def past_slivers(m, rng):
    """Two polygons that are farther apart than borders may be: where the first lists the second they have one all the same, as far apart as erosion
    leaves two pieces with a sliver between them. By how many hairs of f32, near the origin and far; with doors not much longer than that; in a mesh
    that reaches far out, where they may be farther apart, but no side more than three times as far as the nearest; then over what erosion leaves of
    floors that slivers cut, as in the sweeps `past_slivers` and `slivers`."""
    a, b, sides = (.5, .5), (1.5, .5), ((.0, 1.), (.4, .6), (.5, .5 + 2e-4), (.5, .5 + 2.5e-4), (.5, .5 + 1e-6))
    for x, gaps in ((1.0, (9e-5, 1.1e-4, 1.9e-4, 2.1e-4, 2.9e-4, 3.1e-4, 1e-3)), (1024.0, (2.0 ** -12, 2.0 ** -11, 5 * 2.0 ** -13, 2.0 ** -10, 9 * 2.0 ** -13, 6 * 2.0 ** -12, 13 * 2.0 ** -13, 1.0))):
        for gap, (low, high) in product(gaps, sides):
            size = 1.0 if x == 1.0 else 4.0
            for beside in (([1], [0]), ([1], []), ([], [0])):
                mesh = made((square(x - 1, 0, 1, 1), beside[0]), ([(x + gap, low), (x + 1, low), (x + 1, low + (high - low) * size), (x + gap, low + (high - low) * size)], beside[1]))
                for path in ([0, 1], [1, 0]):
                    crossed(m, wound(random.Random(5), mesh, .4), path, a, b, "apart, by some hairs")
    for case in range(240):
        x, far = rng.choice((8.0, 1024.0)), rng.choice((4000.0, 20000.0, 1e5)) if case % 2 else 0.0
        hair = max(1e-4, 2.0 ** -21 * (x + 8), 2.0 ** -21 * far if rng.random() < .8 else 0.0)
        gap = hair * rng.uniform(.9, 3.2 if case % 4 else 1.5)
        low, long = rng.choice((0.0, 1.0)), rng.choice((gap * rng.uniform(.9, 3.5), rng.uniform(1, 6)))
        if case % 5 < 3:                                        # a side that leans away above the door
            ring = [(x + gap, low), (x + 8, low), (x + 8, 8.0), (x + gap * rng.uniform(1, 5), low + 2 * long), (x + gap, low + long)]
        elif case % 5 == 3:                                     # a door that leans
            ring = [(x + gap * rng.uniform(.3, 1), low), (x + 8, low), (x + 8, 8.0), (x + gap * rng.uniform(.3, 1), low + long)]
        else:                                                   # a needle that lies over the other's side
            wide = gap * rng.uniform(.3, 1.5)
            ring = [(x - gap, low), (x - gap + wide, low), (x - gap + wide, low + long), (x - gap, low + long)]
        some = [square(x - 8, 0, 8, 8), ring, square(-3, -3, 1, 1), *([square(far - 8, 0, 8, 8)] if far else []), *([[(9e5, 0.0), (9e5, 1.0), (rng.choice((INF, NAN)), 1.0)]] if case % 10 == 9 else [])]
        if rng.random() < .5:
            some = [[(-v, u) for u, v in ring] for ring in some]
        order = rng.sample(range(len(some)), len(some))
        one, two = order.index(0), order.index(1)
        mesh = made(*((some[k], [two] if k == 0 else [one] if k == 1 else []) for k in order))
        for path in ([one, two], [two, one]):
            crossed(m, wound(rng, mesh, .3), path, a, b, "apart, by some hairs, in a mesh that reaches far out" if far else "a door as long as some hairs")
    for case in range(120):
        if case % 4 == 0:
            mesh, _, size = R.strip(rng, PORT)
        elif case % 4 == 1:
            mesh, _, size = R.side_by_side(rng, PORT)
        elif case % 4 == 2:
            mesh, _, _, size = R.rooms_in_a_row(rng, PORT)
        else:
            mesh, _, _, size = R.beside_a_road(rng, PORT)       # an agent's radius
            size *= 5
        mesh = R.erode_navmesh(wound(rng, mesh, rng.choice((0.0, 0.0, .4))), M.f32(size * rng.choice((.05, .1, .2, .3))), PORT)
        for start, goal in between(rng, mesh, 2) if mesh.polys else ():
            if path := mesh.find_path(start, goal):
                crossed(m, mesh, path, start, goal, "over what erosion leaves past slivers")
    for _ in range(20):
        mesh, radius, start, goal = R.tight_door(rng, PORT)
        mesh = R.erode_navmesh(mesh, radius, PORT)
        if path := mesh.find_path(start, goal):
            crossed(m, mesh, path, start, goal, "through a tight door between slivers")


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
    in_a_door(m, random.Random(2710))
    many_portals(m, random.Random(2711))
    one_thing(m)
    hard_ways(m, random.Random(2707))
    along_walls(m, random.Random(2705))
    to_an_end(m, random.Random(2706))
    side_by_side(m, random.Random(2707))
    at_an_angle(m, random.Random(2707))
    hairs(m, random.Random(2708))
    past_slivers(m, random.Random(2709))
    documents(m, random.Random(2704))
    return m
