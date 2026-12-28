"""The golden module `corridor`: path corridors, what becomes of them step by step, and the strings through them (corridor.rs).

The answers are the model's (model/smooth.py and model/pull.py), which `sweep.py --only mesh/` holds to the truth in `corridors`, `aligned`,
`at_an_angle`, `in_a_door`, `pushed_off`, `turned_round`, `floors` and `odd_inputs`, and `--only radius` in `walled` and `odd_radii`. A mesh is its bytes, as in `mesh`, and a corridor its document. What is done to it is
a text of steps with blanks between them: `m` moves the agent, to the point whose 16 hexadecimal digits follow, and `g` the goal; `t` trims, `r` plans
anew, `l7` does so as far as place 7; `w3:3f800000` gives polygon 3 a cost. Behind each comes what it gave, `-` for nothing, and where the agent is then.
"""
import random
from itertools import product

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model.erode import Ground, erode_navmesh
from model.mesh import NavMesh
from model.pull import smooth_path
from model.rules import PORT
from model.smooth import PathCorridor
from sweeps import mesh as S
from sweeps import radius as R

from . import json as JSON
from .mesh import LAST, hexed, made, token
from .mesh_erode import found, rooms, twisted, wound
from .mesh_search import between, lattice, middles, wild
from .smooth import ids
from .triangulate import HUGE, INF, LEAST, NAN, f32s, gon, points_token, square


def document(way):
    return J.text("PathCorridor", [way.polys, list(way.position), list(way.goal), way.current])[0]


def done(m, mesh, way, steps, note=""):
    """What the steps give and leave."""
    before, bytes_, text, gave = document(way), token(mesh), [], []
    for what, *more in steps:
        got = None
        if what == "m":
            way.move_position(mesh, more[0])
        elif what == "t":
            way.trim_passed()
        elif what == "r":
            got = way.replan(mesh)
        elif what == "l":
            got = way.replan_local(mesh, more[0])
        elif what == "g":
            got = way.set_goal(mesh, more[0])
        else:
            mesh.set_poly_cost(*more)
        text.append(what + (hexed(more) if what in "mg" else f"{more[0]}:{M.bits32(more[1]):08x}" if what == "w" else "".join(map(str, more))))
        rest = len(way.polys) - way.current
        gave.append(f"{'-' if got is None else int(got)}{way.current}/{rest}{'!' if way.current >= max(len(way.polys) - 1, 0) else ''}")
    m.row("PathCorridor", "S", [bytes_, G.s(before), G.s(" ".join(text))], [G.s(document(way)), G.s(" ".join(gave))], note)


def looked(m, mesh, a, b, note=""):
    way = PathCorridor.find(mesh, a, b)
    m.row("PathCorridor::find", "S", [token(mesh), points_token([a, b])], [G.s("-") if way is None else G.s(document(way))], note)
    return way


def strung(m, mesh, way, radii, note="", ground=None):
    """The strings through what is left of a corridor for some radii, each with its clearance behind it."""
    out, ground = [], ground or Ground(mesh, PORT)
    for radius in map(M.f32, radii):
        line, clear = smooth_path(way, mesh, radius, ground)
        out.append(f"{hexed(line)}:{M.bits32(clear):08x}")
    m.row("PathCorridor::smooth_path", "A", [token(mesh), ids(way.polys), G.i(way.current), points_token([way.position, way.goal]), G.s("".join(f"{M.bits32(M.f32(r)):08x}" for r in radii))], [G.s(",".join(out))], note)


# ── corridors ───────────────────────────────────────────────────────────────────────────────────────────────────────

def small(m):
    line = lambda n: made(*((square(k, 0, 1, 1), [j for j in (k - 1, k + 1) if 0 <= j < n]) for k in range(n)))  # noqa: E731
    at = lambda k: (k + .5, .5)  # noqa: E731
    for a, b in ((at(0), at(3)), (at(3), at(0)), (at(1), at(1)), ((1.0, .5), (1.0, .5)), ((9.0, 9.0), at(0)), (at(0), (9.0, 9.0)), ((NAN, .5), at(0)), (at(0), (INF, .5))):
        looked(m, line(4), a, b)
    ways = [[], [("t",)], [("m", at(2))], [("m", at(2)), ("t",)], [("m", at(3)), ("m", at(1))], [("m", (2.0, .5))], [("m", at(3)), ("m", (2.0, .5))], [("m", (9.0, 9.0))], [("m", at(2)), ("t",), ("m", at(1)), ("r",)], [("m", (9.0, 9.0)), ("r",)],
            [("g", at(0))], [("g", (9.0, 9.0))], [("m", at(2)), ("g", at(4))], [("m", at(2)), ("g", (4.0, 9.0)), ("t",)], [("w", 2, INF), ("r",)], [("w", 2, INF), ("g", at(1))], [("w", 4, INF), ("l", 2)], [("w", 2, INF), ("l", 2)], [("w", 2, INF), ("l", 4)]]
    ways += [[("m", at(k)), ("l", j)] for k in range(5) for j in (0, 1, 2, 4, 5, 2 ** 63 - 1)]
    board = lambda: made(*((square(k % 3, k // 3, 1, 1), [j for j in range(9) if abs(j % 3 - k % 3) + abs(j // 3 - k // 3) == 1]) for k in range(9)))  # noqa: E731
    for here, to, back in product(((1.5, .5), (1.5, 1.5), (1.5, 1.0), (.5, 1.5)), (2, 3, 4, 5), ((.5, .5), (1.5, .5))):        # pushed off, and then back
        done(m, board(), PathCorridor([0, 1, 2, 5, 8, 7], at(0), (1.5, 2.5)), [("m", (1.5, .5)), ("m", here), ("l", to), ("m", back), ("l", 3)], "pushed back")
    for steps in ways:
        done(m, line(5), PathCorridor([0, 1, 2, 3, 4], at(0), at(4)), steps)
        done(m, line(5), PathCorridor([0, 1, 2, 3, 4], at(1), at(4), 1), steps, "from the second")
        done(m, line(5), PathCorridor([], at(0), at(4)), steps, "without polygons")
        done(m, line(5), PathCorridor([0, 9, 2, LAST, 4], at(0), at(4)), steps, "polygons that there are not")
        done(m, line(5), PathCorridor([0, 1, 5, 3, 5], at(0), at(4)), steps, "an id that is one more than the last")
        done(m, line(5), PathCorridor([4, 0, 2, 3, 2, 1, 2, 4], at(0), at(4), 1), steps, "one polygon thrice")
    for ring in ([], [(2.0, 0.0)], [(2.0, 0.0), (NAN, 0.0), (3.0, 1.0)], [(2.0, 0.0), (3.0, 1.0)]):
        mesh = line(5)
        mesh.polys[2].vertices = ring
        for steps in ([("l", 2)], [("l", 3)], [("m", at(2))], [("m", (2.0, 0.0)), ("l", 4)], [("r",)]):
            done(m, made(*((p.vertices, p.neighbors) for p in mesh.polys)), PathCorridor([0, 1, 2, 3, 4], at(0), at(4)), steps, "a polygon that is none")


def walks(m, rng):
    """An agent pushed about while polygons open and close, as in the sweep `corridors`; and on two floors, as in `floors`."""
    for case in range(330):
        kind = case % 6
        mesh = (S.priced(rng, S.any_mesh(rng, PORT), "unit") if kind < 2 else lattice(rng, rng.randint(3, 7), rng.randint(3, 6), costs=(1.0, 1.0, 2.0), gone=.1) if kind < 4 else stacked(rng, rng.randint(3, 6)) if kind == 4 else wild(rng, rng.randint(2, 7)))
        spots = [p for pair in between(rng, mesh, 9) for p in pair]
        spots = [p for p in spots if all(abs(c) <= HUGE for c in p)] or [(0.0, 0.0)]
        way = PathCorridor.find(mesh, rng.choice(spots), rng.choice(spots))
        if way is None or rng.random() < .1:
            way = PathCorridor([rng.randrange(len(mesh.polys) + 1) for _ in range(rng.randint(1, 6))], rng.choice(spots), rng.choice(spots), rng.randint(0, 3))
        steps = []
        for _ in range(rng.randint(1, 9)):
            what = rng.choice("mmmtrlllggw")
            steps.append((what, *((rng.choice(spots),) if what in "mg" else (rng.randrange(8),) if what == "l" else (rng.randrange(len(mesh.polys)), rng.choice((INF, INF, 1.0, 5.0))) if what == "w" else ())))
        done(m, mesh, way, steps)


def turned_round(m, rng):
    """The polygon ahead of an agent shuts, and its new way leads back, as in the sweep `turned_round`; then it is pushed back, too."""
    for _ in range(400):
        mesh = S.board(rng, PORT)
        way = PathCorridor.find(mesh, *(S.beside_a_wall(rng, rng.choice(mesh.polys).vertices) for _ in "ab"))
        if way is None or len(way.polys) < 4:
            continue
        k = rng.randrange(1, len(way.polys) - 2)
        at = [tuple(map(float, S.flat.centroid(mesh.polys[i].vertices))) for i in way.polys]
        done(m, mesh, way, [("m", f32s([at[k]])[0]), ("w", way.polys[k + 1], INF), ("l", k + 2), ("m", f32s([at[k - 1]])[0]), ("l", k + 2)], "turned round")


def stacked(rng, n):
    """Two rows of rooms, one above the other and joined at one end."""
    some = []
    for k in range(2 * n + 1):
        i, beside = (n if k == 2 * n else k % n), [n - 1, 2 * n - 1] if k == 2 * n else [j for j in (k - 1, k + 1) if j >= 0 and j // n == k // n]
        some.append((square(i, 0, 1, 1), beside + [2 * n] * (k % n == n - 1), rng.choice((1.0, 1.0, 3.0)), k // n % 2))
    return made(*some)


# ── strings ─────────────────────────────────────────────────────────────────────────────────────────────────────────

RADII = (.05, .1, .2, .25, .4, .5, .5, .75, 1.0, 1.5)


def odd_strings(m):
    a, b, two = (.5, .5), (1.5, .5), made((square(0, 0, 1, 1), [1]), (square(1, 0, 1, 1), [0]))
    odd = (0.0, -0.0, -1.0, -INF, NAN, INF, HUGE, LEAST, 1e-30, .1, .25, .5, .5000001, 1.0, 1e6)
    for polys in ([], [0], [0, 1], [1, 0], [0, 0], [0, 7], [7], [0, 1, 0]):
        for ends in ((a, b), (a, a), (b, a), ((0.0, 0.0), (2.0, 1.0)), ((9.0, 9.0), b), ((NAN, .5), b), (a, (INF, .5)), ((-0.0, .5), (1.0, -0.0))):
            strung(m, two, PathCorridor(polys, *ends), odd)
    strung(m, two, PathCorridor([0, 1], a, b, 1), odd, "behind the first")
    for ring in ([], [(1., .5)], [(1., 0.), (NAN, .5), (1., 1.)], [(1., 0.), (INF, .5), (1., 1.)], [(1., 0.), (1., 1.), (1., .5)]):
        for beside in ([], [0, 1]):
            mesh = made((square(0, 0, 1, 1), [2]), (square(1, 0, 1, 1), [2]), (ring, beside))
            for polys in ([0, 2, 1], [2], [0], [2, 1]):
                strung(m, mesh, PathCorridor(polys, a, b), (0.0, .1, .25), "past a polygon that is none")
    for name, mesh in twisted():
        reach = [k for k, p in enumerate(mesh.polys) if len(p.vertices) > 2]
        for i in reach:
            for j in [i, *(j for j in mesh.polys[i].neighbors if j in reach)]:
                ends = [tuple(M.f32(sum(c) / len(c)) for c in zip(*mesh.polys[k].vertices)) for k in (i, j)]
                size = min(max(c) - min(c) for c in zip(*mesh.polys[i].vertices)) or 1.0
                strung(m, mesh, PathCorridor([i, j][:1 + (i != j)], *ends), (0.0, .1 * size, .3 * size, size), name)
    for name, radius, mesh in found():
        for i, p in enumerate(mesh.polys):
            for j in p.neighbors:
                strung(m, mesh, PathCorridor([i, j], p.vertices[0], mesh.polys[j].vertices[-1]), (radius, radius / 3), name)
    # What the sweep `odd_radii` holds to the truth, one matter at a time.
    up = 2.0 ** -17
    for hair in (0.0, up, -up):
        for x, y in ((.5, 1.5), (1.5, .5)):
            strung(m, rooms((0., 0., 1., 1., [2]), (0., 1., 1. + hair, 2., [2]), (1., 0., 2., 2., [0, 1])), PathCorridor([0, 2, 1] if x < 1 else [1, 2, 0], (.5, x), (.5, y)), (.125, .25, .5, .375), "round the end of a door")
    some = [(rooms((0., 0., 2., 1., [1]), (-1., -1., 2., 0., [0, 2]), (-1., 0., 0., 1., [1])), [0, 1], (.5, .75), (M.f32(-.2), 0.0), .25),
            (rooms((1., .5, 2.625, 1.5, [1]), (2.625, .5, 8.25, 1.5, [0, 2, 4]), (6., 0., 6.625, .5, [1, 3]), (6.625, 0., 7.75, .5, [2, 4]), (7.75, 0., 9.25, .5, [1, 3])), [0, 1, 4], (1.25, .875), (8.25, .25), .5),
            (rooms((999998., -2., 1000000., 2., [1]), (1000000., 0., 1000002., 2., [0])), [0, 1], (999999.75, -1.), (1000000.1875, .0625), .5),
            (made(([(1000000., -.5), (1000002., -.5), (1000002., 4.), (1000000.5, 4.), (1000000., .1875)], [])), [0], (1000000.0625, 0.), (1000001.5, 1.4375), .5),
            (rooms((0., 0., 1., 1., [1, 2]), (1., 0., 2., 1., [0, 3]), (0., 1., 1., 2., [0, 3]), (1., 1., 2., 2., [1, 2])), [0, 1, 3], (.5, .5), (1.5, 1.5), .25),
            (rooms((0., -2., 2., 1., [1, 3]), (2., -2., 4., 1., [0, 3]), (0., 1., 1.875, 3., [3]), (1.875, 1., 3., 3., [0, 1, 2, 4]), (3., 1., 4., 3., [3])), [3, 1], (2.375, 2.0), (3.25, 0.0), .75),
            (made(([(3.651643783086911e-05, -2.6210924261249602e-05), (3.776037192437798e-05, -2.6299361707060598e-05), (8.1355006841477e-05, -2.939871592388954e-05)], [1]),
                  ([(5.8595767768565565e-05, 5.283046266413294e-05), (2.2411950340028852e-07, -2.363072599109728e-05), (3.651643783086911e-05, -2.6210924261249602e-05), (8.1355006841477e-05, -2.939871592388954e-05)], [0])),
             [0, 1], (5.955768938292749e-05, -2.784903881547507e-05), (3.118921085842885e-05, -2.5832185201579705e-05), 1.945038457051851e-05)]
    for off in (2.0 ** -16, 2.0 ** -12):
        some.append((made(([(0., 0.), (2., 0.), (2., 1.), (0., 1.)], [1]), ([(2., min(off, 2.0 ** -16)), (4., off), (4., 1.), (2., 1.)], [0])), [0, 1], (.5, .5), (3., .5), .5))
    for one in (0.0, up, -up):
        for two_ in (0.0, up, -up):
            some.append((rooms((0., 0., 1. + one, 1., [2]), (0., 1., 1. + two_, 2., [2]), (1., 0., 2., 2., [0, 1])), [1, 2, 0], (.625, 1.125), (.75, .125), .375))
        some.append((rooms((0., 0., 1.5, 1., [1]), (1.5, 0., 4., 1., [0, 2, 3]), (0., 1., 2.0625, 2., [1, 3, 5, 6]), (2.0625, 1., 4., 2., [1, 2, 6]), (0., 2. - one, 1., 3., [5]), (1., 2. - one, 2., 3., [2, 4, 6]), (2., 2. + one, 4., 3., [2, 3, 5])),
                     [6, 2], (3.0, 2.0), (.5, 2.0), .3125))
    low = (2.0, 2.0 - 2.0 ** -23)
    some.append((made(([(0., 0.), (4., 0.), (4., 2.), (0., 2.)], [1, 2]), ([(0., 2.), low, (2., 3.), (0., 3.)], [0]), ([low, (4., 2.), (4., 3.), (2., 3.)], [0])), [0], (.5, 2.0), (3.5, 2.0), .5))
    for mesh, polys, a, b, radius in some:
        strung(m, mesh, PathCorridor(polys, a, b), (radius, radius / 2, .9 * radius, 2 * radius))
        strung(m, mesh, PathCorridor(polys[::-1], b, a), (radius, radius / 2, .9 * radius, 2 * radius), "and back")


def beside_each_other(n):
    """For each of n polygons in a row the ones next to it."""
    return [[j for j in (k - 1, k + 1) if 0 <= j < n] for k in range(n)]


def many_walls(m):
    """Ways with far more walls within the radius than the string can touch: a staircase through rooms with a door to each neighbour, a hall cut into thin slabs, and
    thin triangles round one corner."""
    n, some, at = 5, [], {}
    for j, i in product(range(n), repeat=2):
        at[i, j] = len(some)
        some.append((square(i, j, .9, .9), []))
    for j, i in product(range(n), repeat=2):
        for u, v, door in ((i + 1, j, square(i + .9, j + .25, .1, .4)), (i, j + 1, square(i + .25, j + .9, .4, .1))):
            if (u, v) in at:
                at[i, j, u, v] = len(some)
                some.append((door, [at[i, j], at[u, v]]))
                some[at[i, j]][1].append(at[i, j, u, v])
                some[at[u, v]][1].append(at[i, j, u, v])
    steps = [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2)]
    way = [at[0, 0], *(k for a, b in zip(steps, steps[1:]) for k in (at[*a, *b], at[b]))]
    for polys, ends in ((way, ((.4, .4), (2.5, 2.5))), (way[::-1], ((2.5, 2.5), (.4, .4))), (way[:5], ((.1, .7), (1.8, 1.7)))):
        strung(m, made(*some), PathCorridor(polys, *f32s(ends)), (.15, .3, 1.0, 5.0, 1000.0), "a staircase through many rooms")
    slabs = made(*zip((square(.5 * k, 0, .5, 10) for k in range(40)), beside_each_other(40)))
    for ends in (((5.25, 5.0), (14.75, 5.0)), ((5.25, 9.0), (14.75, 2.0))):
        strung(m, slabs, PathCorridor([*range(10, 30)], *ends), (1.0, 4.0, 4.95, 6.0), "a hall of thin slabs")
    # Between two ends of walls the line by the middles goes through and back, and on: rooms in columns and rows, all of them open to each other.
    for xs, ys, polys, ends, radius in (((0, 1.78125, 2.21875, 3.28125, 4.328125, 4.453125, 5.296875), (0, 1.078125, 1.5), [6, 7, 8, 9, 10, 11, 5], ((.9502498, 1.3526064), (2.8985522, .41064626)), 5.5),
                                        ((0, .09375, 2.53125, 2.65625), (0, .578125, 3.09375), [4, 5, 2], ((1.1856955, 2.5068715), (2.6060615, .33134097)), 5.0)):
        wide, high = len(xs) - 1, len(ys) - 1
        board = made(*((square(xs[i], ys[j], xs[i + 1] - xs[i], ys[j + 1] - ys[j]), [v * wide + u for u, v in ((i, j - 1), (i - 1, j), (i + 1, j), (i, j + 1)) if 0 <= u < wide and 0 <= v < high])
                       for j, i in product(range(high), range(wide))))
        strung(m, board, PathCorridor(polys, *f32s(ends)), (.05, .25, 1.0, radius), "rooms in columns and rows")
    rim, inner = gon(28, 5.0)[:25], gon(56, 3.0)[1:48:2]
    fan = made(*zip(([(0.0, 0.0), *ends] for ends in zip(rim, rim[1:])), beside_each_other(24)))
    for turn in (1, -1):
        strung(m, fan, PathCorridor([*range(24)][::turn], *inner[2:22:19][::turn]), (.3, 1.4, 3.0, 6.0), "round one corner")


def hard_ways(m, rng):
    """What the sweep `awkward` holds to the truth; corridors through the meshes of the sweep `wider`; an agent or a goal that a wall stands before, for it lies
    outside its polygon; and a way to and fro through one door."""
    for what, rooms, beside, ids, ends, radii in R.CORRIDORS:
        mesh, (a, b) = R.scene(rooms, beside, PORT), R.places(ends)
        for way in (PathCorridor(ids, a, b), PathCorridor(ids[::-1], b, a)):
            strung(m, mesh, way, radii, what)
    rooms = ("16 4.80000019, 16 16, 12.7644444 16, 14.7555552 6.04444456; 12.7644444 16, 4.80000019 16, 14.7555552 6.04444456; 15.014266 5.78573418, 9.49090862 11.3090906, 11.0690107 3.41858149"
             "; 11.7527275 0, 16 0, 16 4.80000019, 15.014266 5.78573418, 11.0690107 3.41858149; 8.5664978 9.17932987, 9.63257408 10.6007652, 9.49090862 11.3090906, 4.80000019 16, 0 16, 0 9.17932987; 0 0, 1.68200004 0, 8.5664978 9.17932987, 0 9.17932987; 1.68200004 0, 11.7527275 0, 9.63257408 10.6007652")
    way = PathCorridor([4, 1, 2, 6, 3, 0], *f32s([(5.82755232, 11.6109285), (14.8399639, 15.0910149)]))
    beside = [[1, 2, 3], [0, 2, 4], [0, 1, 3, 4, 6], [0, 2, 6], [1, 2], [6], [2, 3, 5]]
    strung(m, made(*(([tuple(map(float, p.split())) for p in ring.split(",")], j) for ring, j in zip(rooms.split(";"), beside))), way, (1.0, 2.5, 6.0), "where a gate leaves a circle")
    thin = made(([(0., 0.), (.1875, 0.), (.1875, 8.), (0., 8.)], [1]), ([(.1875, -1.1875), (.75, -1.1875), (.75, 3.9375), (.1875, 3.9375)], [0, 2]),
                ([(.75, 3.0625), (1.25, 3.0625), (1.25, 3.875), (.75, 3.875)], [1]))
    for ids_, ends in (([0, 1, 2], ((.125, 3.8125), (.875, 3.625))), ([2, 1, 0], ((.875, 3.625), (.125, 3.8125)))):
        strung(m, thin, PathCorridor(ids_, *ends), (.1, .3, .6, 5.0), "an end of the string behind a wall")
    # The room at the corner (0, 0) of a hall hangs on a point of the lowest room, whatever else was asked for before that.
    rooms = ("2.30395579 -13.4165678, 2.13803196 -12.3689661, -6.31544256 -15.4976673, 2.79999995 -21.5, 3.29999995 -20.3999996; "
             "2.13803196 -12.3689661, 2.30395579 -13.4165678, 12.0815716 -11.8679457, 13.4783735 -11.6467133, 13.3124504 -10.5991125; "
             "12.0815716 -11.8679457, 12 -15, 18 -15, 18 -13, 13.4783735 -11.6467133; 18 -15, 20 -15, 20 14.6999998, 18 14.6999998; "
             "0.100000001 13.6999998, 18 13.6999998, 18 14.6999998, 0.100000001 14.6999998; "
             "0.100000001 12.6999998, 0.699999988 12.6999998, 0.699999988 13.6999998, 0.100000001 13.6999998; "
             "0 0, 11.3262377 -8.22899342, 14.8529491 -3.37489152, 15 12.6999998, 0 12.6999998, -0.00999999978 11.5; "
             "10.193614 -7.40609407, 8.62871742 -9.73012066, 11.4223213 -9.28765678, 11.0026312 -7.99387932; "
             "1.01614487 -10.935833, 2.13803196 -12.3689661, 12.9632492 -10.6544199, 12.5397635 -9.11067104; "
             "0.00999999978 -1.20000005, 0.00999999978 -2.5999999, 0.550000012 -7.5, 1.01614487 -10.935833, 2.76214767 -10.6592932, 3.20000005 -5.5999999; "
             "-6.31544256 -15.4976673, -5.1319561 -15.0596495, 0.150000006 -4.5999999, -0.600000024 -4.5; "
             "0.550000012 -7.5, -1.09641147 -13.4181919, 1.01614487 -10.935833; 1.01614487 -10.935833, -1.09641147 -13.4181919, 2.13803196 -12.3689661; "
             "12.942647 -6.00419664, 13.3124504 -10.5991125, 13.4783735 -11.6467133, 13.3834867 -5.39743423; "
             "-0.300000012 -0.25, -0.300000012 -0.5, 8.50226974 -6.6716876, 8.81828499 -6.4068594, 8.5755806 -6.23052359; "
             "2.76214767 -10.6592932, 3.48202205 -9.32821083, 3.20000005 -5.5999999; 2.76214767 -10.6592932, 8.0001564 -9.82967472, 3.48202205 -9.32821083")
    beside = [[1, 10], [0, 2, 13], [1, 3], [2, 4], [3, 5], [4, 6], [5, 7, 14, 13], [6, 8], [7, 9, 12, 16], [8, 11, 15], [0], [9, 12], [8, 11], [1, 6], [6], [9, 16], [8, 15]]
    twice = made(*(([tuple(map(float, p.split())) for p in ring.split(",")], j) for ring, j in zip(rooms.split(";"), beside)))
    strung(m, twice, PathCorridor([*range(10)], *f32s([(1.0, -16.0), (.04, -1.9)])), (6.4, 6.6, 6.8), "past one corner in two rooms")
    # Circles about corners of walls that lie over each other, the first in a way three times narrower than the agent, where no string is taut for it.
    for rooms, beside, ids_, ends, radii in (
            ("5.01587296 16, 0 16, 0 7.11111116, 1.46031749 7.11111116; 9.64590931 10.148962, 12.5714283 16, 5.7452178 16; 8.1269846 7.11111116, 9.64590931 10.148962, 5.7452178 16, "
             "5.01587296 16, 1.46031749 7.11111116; 0 0, 4.57142878 0, 8.1269846 7.11111116, 0 7.11111116; 12.6984129 10, 12.6984129 16, 12.5714283 16, 9.5714283 10; 4.57142878 0, "
             "8.04100513 0, 10.0410051 10, 9.5714283 10; 8.04100513 0, 12.6984129 0, 12.6984129 10, 10.0410051 10; 12.6984129 0, 16 0, 16 16, 12.6984129 16",
             [[], [2, 4], [1, 3, 4, 5], [2, 5], [1, 2, 6, 7], [2, 3], [4, 7], [4, 6]], [6, 7, 4, 1, 2, 3, 5], ((10.395992279052734, 4.568483352661133), (7.860307693481445, 6.0979743003845215)),
             (1.3, 2.75, 8.0)),
            ("11.4742861 16, 4.48000002 16, 7.58857155 12.1142855; 16 1.60000002, 16 16, 11.4742861 16, 7.58857155 12.1142855; 11.6501884 7.03726482, 4.48000002 16, 0 16, 0 12.862359; "
             "11.8186665 6.82666683, 11.6501884 7.03726482, 0 12.862359, 0 6.82666683; 10.9546671 5.77889538, 10.9546671 6.82666683, 0 6.82666683, 0 1.39702857; 0 0, 10.9546671 0, "
             "10.9546671 5.77889538, 0 1.39702857; 10.9546671 0, 16 0, 16 1.60000002, 11.8186665 6.82666683, 10.9546671 6.82666683",
             [[1, 2], [0, 2, 3, 6], [0, 1], [1, 6], [5, 6], [4], [1, 3, 4]], [3, 6, 1, 2, 0], ((3.780696153640747, 9.250221252441406), (8.449418067932129, 14.695497512817383)), (.24, .275, .3))):
        over = made(*(([tuple(map(float, p.split())) for p in ring.split(",")], j) for ring, j in zip(rooms.split(";"), beside)))
        strung(m, over, PathCorridor(ids_, *f32s(ends)), radii, "circles over each other")
    for case in range(240):
        mesh = (R.in_a_row, R.slashed, S.board)[case % 3](rng, PORT)
        path = S.roaming(rng, mesh) if case % 3 else [*range(len(mesh.polys))]
        a, b = (R.inside(rng, mesh.polys[i].vertices) for i in (path[0], path[-1]))
        radii = [size * rng.uniform(.8, 1.2) for size in (.1, .25, .5, .75, 1.0, 1.5, 2.0, 3.0, 5.0, 40.0)]
        strung(m, mesh, PathCorridor(path, a, b), radii, "slanted rooms, thin ones and whole ones")
        if case % 5 == 0 and len(path) > 2:                     # back into the room before, and on again
            k = rng.randrange(1, len(path) - 1)
            strung(m, mesh, PathCorridor([*path[:k + 1], path[k - 1], *path[k:]], a, b), radii[1::3], "back through one door, and on")
    row = lambda n: made(*((square(k, 0, 1, 1), [j for j in (k - 1, k + 1) if 0 <= j < n]) for k in range(n)))  # noqa: E731
    shut = made(*((square(k, 0, 1, 1), [j for j in (k - 1, k + 1) if 0 <= j < 4 and k < 4]) for k in range(5)))
    for ends in (((4.5, .5), (.5, .5)), ((.5, .5), (4.5, .5)), ((1.5, 3.0), (.5, .5)), ((.5, .5), (4.5, 3.0)), ((1.5, .5), (.5, .5))):
        strung(m, shut, PathCorridor([1, 0], *ends), (.125, .25, .5, 2.0), "an agent or a goal outside its polygon")
    for n in (2, 3, 6, 15):
        for polys, ends in (([k % 2 for k in range(n)], ((.5, .5), (1.5 - n % 2, .5))), ([1 + k % 2 for k in range(n)], ((1.5, .25), (2.5 - n % 2, .75)))):
            strung(m, row(4), PathCorridor(polys, *ends), (.25, .5, .75), "to and fro through a door")


def worn(m, rng, kind, ways):
    """Strings for some radii over one floor of the sweep `worn`."""
    mesh, size = R.worn_floor(rng, PORT, kind)
    ground = Ground(mesh, PORT)
    for _ in range(ways if 0 < len(mesh.polys) < 60 else 0):
        way = PathCorridor.find(mesh, R.round_a_corner(rng, mesh, size), R.round_a_corner(rng, mesh, size))
        if way:
            strung(m, mesh, way, [size * r for r in rng.sample((.15, .3, .5, .7, 1.0, 1.5, 2.5), 4)], "worn floors", ground)


def worn_floors(m, rng):
    """What the sweep `worn` holds to the truth: agents wider than the way over floors as the bakers make them, nearly all of them eroded, where many ends of walls lie
    close together round a corner; a room behind the wall of a hall, turned, whose corner stands on that wall; and rooms round a point that one of them has twice."""
    door = rooms((0., 0., 2., 2., [1]), (2., 0., 4., 1., [0]))   # from beside a room to beside it no string is taut for a wide agent: it is a point's
    strung(m, door, PathCorridor([0, 1], (3.0, -1.0), (3.0, 3.0)), (.5, 1.0, 20.0), "past the end of a door, from outside to outside")
    # Corners that rooms have each for itself, a step or some more apart: by two ends of gates on one side, through one that is no wall's own end, by one
    # that is as good as the next one's, past the tips of two needles that cross, and round the end of a wall by two doors on one line. The rooms, who
    # is beside whom, the way, its ends, and radii.
    for text, beside, way, ends, radii in (
            ("3.82292128 3.22262406, 4.94767666 8.09448242, 2.02455473 8.76933479, 0.89980346 3.89747047; "
             "-6.81845677e-06 -1.35885273e-06, 2.69940519 11.6924477, 0.750677824 12.1423378, -1.94874656 0.449893296; "
             "3.37301517 1.27389348, 3.82292295 3.22263312, 0.899807334 3.89748454, 0.449899763 1.9487412",
             [[1], [0, 2], [1]], [0, 1, 2], "1.6420173645 5.7787351608, 1.2144850492 2.5932655334", (.001, .3, .8, 2.0)),
            ("57.2999992 31.6999989, 56.4613304 32.2446404, 54.8274117 29.7286263, 55.6660805 29.1839886; "
             "55.6660805 29.1839886, 53.9887428 30.2732658, 52.3548241 27.7572536, 54.0321655 26.6679764; "
             "53.9887428 30.2732658, 48.9567184 33.5410995, 47.3228035 31.0250893, 52.3548241 27.7572536; "
             "48.9567184 33.5410995, 46.4407043 35.1750183, 44.8067894 32.6590042, 47.3227997 31.0250893; "
             "46.4407082 35.1750183, 44.7633629 36.2642937, 43.1294479 33.7482834, 44.8067894 32.6590042",
             [[1], [0, 2], [1, 3], [2, 4], [3]], [0, 1, 2, 3, 4], "56.063705444 30.714313507, 43.946407318 35.006290436", (.001, .2, .5, 1.0, 2.5)),
            ("1.4173702 1.41104889, 4.96079493 4.9386754, 2.84422064 7.06472921, -0.699203908 3.53710437; "
             "4.96079493 4.9386754, 5.66948032 5.64420033, 3.55290556 7.77025557, 2.84422016 7.06472969; "
             "5.66948032 5.64420033, 9.21290588 9.17182541, 7.09633064 11.2978792, 3.55290627 7.77025557; "
             "2.13553572 6.35920429, 2.84422135 7.06472921, 2.13869548 7.77341413, 1.43001127 7.06788969; "
             "4.9702754 9.18130493, 7.09633112 11.2978792, 6.3908062 12.0065651, 4.26475048 9.8899889; "
             "0.0126407482 5.65683985, 2.13869572 7.77341604, 1.4331708 8.48210049, -0.692883849 6.36552572; "
             "2.13869572 7.77341604, 4.26475143 9.88999081, 3.55922627 10.5986738, 1.43316972 8.48209953; "
             "4.26475096 9.88998985, 6.39080667 12.0065651, 5.68528175 12.71525, 3.55922627 10.5986757; "
             "-3.52762413 3.54342532, 0.724486351 7.77657604, -0.686563671 9.19394588, -4.9386754 4.96079445; "
             "0.724485159 7.77657413, 2.14185548 9.18762493, 0.730805159 10.6049957, -0.686563551 9.19394493",
             [[3], [2], [1, 4], [0, 5], [2, 7], [3, 9], [7, 9], [4, 6], [9], [5, 6, 8]], [0, 3, 5, 9, 6], "1.7074803114 4.6631011963, 2.8489607871 9.1860450506",
             (.001, .2, .3, .4, 1.0)),
            ("-812.706299 400.56662, -812.569214 398.760864, -812.359863 404.757141, -812.559753 404.76413; "
             "-812.797241 401.765381, -812.706299 400.56662, -812.662659 401.815704; "
             "-812.569214 398.760864, -812.706299 400.567169, -812.810974 397.568542, -812.611084 397.561554; "
             "-812.742981 399.517578, -812.706299 400.567169, -812.797668 401.77063, -812.814331 401.77121, -812.890625 399.584869; "
             "-812.891113 399.57254, -812.814331 401.77121, -813.663818 401.800842, -813.740601 399.602203",
             [[1, 2, 3], [0, 2, 3], [3, 0, 1], [2, 0, 1, 4], [3]], [0, 3, 4], "-812.585022 401.666382, -813.317505 401.688721", (.001, .05, .1, .5, 5.0)),
            ("1.4173702 1.41104889, 4.96079493 4.9386754, 2.84422064 7.06472921, -0.699203908 3.53710437; "
             "2.13553572 6.35920429, 2.84422135 7.06472921, 2.13869548 7.77341413, 1.43001127 7.06788969; "
             "0.0126407482 5.65683985, 2.13869572 7.77341604, 1.4331708 8.48210049, -0.692883849 6.36552572; "
             "0.724485159 7.77657413, 2.14185548 9.18762493, 0.730805159 10.6049957, -0.686563551 9.19394493; "
             "2.13869572 7.77341604, 4.26475143 9.88999081, 3.55922627 10.5986738, 1.43316972 8.48209953",
             [[1], [0, 2], [1, 3], [2, 4], [3]], [0, 1, 2, 3, 4], "1.7074803114 4.6631011963, 2.8489607871 9.1860450506", (.2, .3, .35, .4, .45, 1.0)),
            ("-8.57223404e-06 2.56688054e-06, 3.00001097 3.99998832, 2.19999433 4.60000181, -0.800010741 0.60000056; "
             "1.0000037 2.99999666, 1.59998214 3.80001926, 0.799988151 4.40001678, 0.199992478 3.59998083; "
             "1.59998035 3.79998255, 2.19999361 4.60000277, 0.600000262 5.80001307, 0.799982727 4.40000677",
             [[1, 2], [0], [0]], [2, 0, 1], "1.26662791 4.10889912, 0.791350305 4.24130344", (.02, .5, 2.35888314, 5.0)),
            ("3994.24487 998.461548, 3996.62646 996.874084, 3997.10278 996.814636, 3997.47949 999.831116, 3994.46313 1000.20795; "
             "3992.70679 998.411865, 3994.64185 997.122009, 3996.62646 996.874084, 3994.69141 998.16394; 3994.64185 997.122009, 3995.11401 996.807373, 3995.39722 997.027649; "
             "3995.08838 996.824402, 3992.70679 998.411865, 3992.23047 998.471313, 3991.85376 995.454834, 3993.36206 995.266357, 3994.87036 995.077942",
             [[1], [2, 0, 3], [1, 3], [1, 2]], [0, 1, 3], "3996.96729 996.876831, 3994.06689 996.536438", (.03, .0958015174, .3, 1.0))):
        apart, ends = ([[tuple(map(float, p.split())) for p in ring.split(",")] for ring in some.split(";")] for some in (text, ends))
        strung(m, made(*zip(apart, beside)), PathCorridor(way, *f32s(ends[0])), radii, "corners a step apart")
    whole = [(0., 0.), (6., 0.), (6., 1.), (5.5, 1.), (5.5, 2.), (1., 2.), (1., 1.), (0., 1.)]
    small = erode_navmesh(NavMesh.bake(whole, PORT), M.f32(.05), PORT)
    for a, b in (((5.7, .8), (1.25, 1.5)), ((1.25, 1.5), (5.7, .8))):
        strung(m, small, PathCorridor.find(small, *f32s([a, b])), (.1, .3, .4, 1.0, 10.0), "a hall and a room, worn")
    for seed in (11, 373, 439, 935, 1165):                      # one rule about these ends tells another string on each
        worn(m, random.Random(seed), 1, 3)
    for case in range(30):
        worn(m, rng, case % 5 % 3, 3)
    for turn in (.4, .9, 2.3, 4.5):
        mesh, way = R.behind_a_wall(turn, 12.0, 9.0, PORT)
        strung(m, mesh, way, (.4, .6, 1.1, 1.5), "a room behind the wall of a hall")
    for _ in range(8):
        mesh, size = R.round_a_point(rng, PORT)
        a, b = (R.inside(rng, p.vertices) for p in rng.sample(mesh.polys, 2))
        way = PathCorridor.find(mesh, a, b)
        strung(m, mesh, way, (.1 * size, .3 * size, .9 * size), "rooms round a point that one has twice")


def over_boxes(m, rng):
    """Over two boxes, the second one lower, and up behind a wall that hangs, as in the sweep `walled`: a leg goes down through the border of two slabs, which
    ends far from the box that it goes round. As they are and turned; and back."""
    hung = made(([(0., 0.), (10.5, 0.), (10.5, 2.), (0., 2.)], [1]), ([(0., 2.), (24., 2.), (24., 2.25), (0., 2.25)], [0, 2, 3]), ([(0., 2.25), (24., 2.25), (24., 2.5), (0., 2.5)], [1, 5, 6]),
                ([(12., 1.75), (24., 1.75), (24., 2.), (12., 2.)], [1, 4, 7]), ([(12., 0.), (16.5, 0.), (16.5, 1.75), (12., 1.75)], [3]), ([(0., 2.5), (18.75, 2.5), (18.75, 8.), (0., 8.)], [2]),
                ([(19.25, 2.5), (24., 2.5), (24., 8.), (19.25, 8.)], [2]), ([(17.5, 0.), (24., 0.), (24., 1.75), (17.5, 1.75)], [3]))
    some = [(hung, PathCorridor([0, 1, 2, 6], (1.0, .75), (20.0, y)), .4375) for y in (2.75, 5.0)]
    some += [R.over_boxes(rng, PORT, case % 2 == 1) for case in range(40)]
    for mesh, way, radius in some:
        for one in (way, PathCorridor(way.polys[::-1], way.goal, way.position)):
            strung(m, mesh, one, (.5 * radius, radius, 1.5 * radius, 4.0 * radius), "over two boxes and behind a wall")


def strings(m, rng):
    """The meshes of the sweep `walled`, and some that are none."""
    for case in range(520):
        k = case % 8
        mesh = (R.hall(rng, PORT, (1, 2, 4)) if k == 0 else R.street(rng, PORT, case % 16 == 1) if k == 1 else R.crack(rng, PORT)[0] if case % 80 == 2 else lattice(rng, 5, 4, rng.choice((1.0, .1)), rng.choice((0.0, 1e3)), gone=.15, bent=.2) if k == 3
                else wild(rng, rng.randint(1, 7)) if k == 4 else S.any_mesh(rng, PORT))
        if not mesh.polys or len(mesh.polys) > 40:
            continue
        plain = k != 4
        size = R.unit(mesh) if plain else 1.0
        if plain:
            R.shut_some(rng, mesh) if rng.random() < .3 else None
            R.turned(rng, mesh) if rng.random() < .3 else None
            R.loose(rng, mesh) if rng.random() < .3 and k != 3 else None
        wound(rng, mesh, rng.choice((0.0, 0.0, .4)))
        ground = Ground(mesh, PORT)
        for a, b in between(rng, mesh, 3, .05) + (middles(rng, mesh, 2) if k == 3 else []):
            if rng.random() < .2 and plain:
                b = R.near_side(rng, mesh, size / 2)
            way = PathCorridor.find(mesh, a, b)
            if way is None:
                way = PathCorridor([rng.randrange(len(mesh.polys)) for _ in range(rng.randint(1, 3))], a, b)
            if rng.random() < .1 and len(way.polys) > 1:
                way.current = rng.randrange(len(way.polys))
            strung(m, mesh, way, [0.0, *(size * rng.choice(RADII) * rng.choice((1.0, 1.0, rng.uniform(.5, 1.2))) for _ in range(2))], ground=ground)
            if rng.random() < .4:
                strung(m, mesh, PathCorridor(way.polys[way.current:][::-1], b, a), [size * rng.choice(RADII)], "and back", ground)


def along_walls(m, rng):
    """For a point, along the walls of rooms of whole numbers, as in the sweep `aligned`; the agent has moved on, onto a border as often as not."""
    for _ in range(200):
        mesh = S.board(rng, PORT)
        path = S.roaming(rng, mesh)
        way = PathCorridor(path, *(S.beside_a_wall(rng, mesh.polys[i].vertices) for i in (path[0], path[-1])))
        if rng.random() < .5:
            way.move_position(mesh, S.beside_a_wall(rng, mesh.polys[rng.choice(path)].vertices))
        strung(m, mesh, way, (0.0,), "along walls")


def at_an_angle(m, rng):
    """The same on floors that are turned by an angle, as in the sweep `at_an_angle`, some with gaps between their polygons."""
    for _ in range(160):
        was, mesh, put, _ = S.angled(rng, PORT)
        path = S.roaming(rng, was)
        way = PathCorridor(path, *(put(S.beside_a_wall(rng, was.polys[i].vertices)) for i in (path[0], path[-1])))
        if rng.random() < .5:
            way.move_position(mesh, put(S.beside_a_wall(rng, was.polys[rng.choice(path)].vertices)))
        strung(m, mesh, way, (0.0,), "along walls at an angle")


def past_slivers(m, rng):
    """Over what erosion leaves of floors that slivers cut, as in the sweep `past_slivers`. For a radius too, though such pieces are shut from each other
    by the walls: then the string is a point's."""
    tower = R.erode_navmesh(R.past_a_tower(PORT)[0], M.f32(.3), PORT)
    some = [(tower, (1499.0, 701.0), (1501.5, 701.0), 1.0)]
    for case in range(80):
        mesh, size = (R.strip, R.rooms_in_a_row, R.rooms_in_a_row, R.beside_a_road)[case % 4](rng, PORT)[::2 if case % 4 == 0 else 3]
        size *= 5 if case % 4 == 3 else 1                       # a road has an agent's radius there
        mesh = R.erode_navmesh(mesh, M.f32(size * rng.choice((.05, .1, .2, .3))), PORT)
        some += [(mesh, a, b, size) for a, b in (between(rng, mesh, 2) if mesh.polys else ())]
    for mesh, a, b, size in some:
        if way := PathCorridor.find(mesh, a, b):
            strung(m, mesh, way, (0.0, .1 * size), "over what erosion leaves past slivers")
            strung(m, mesh, PathCorridor(way.polys[::-1], b, a), (0.0,), "over what erosion leaves past slivers, and back")


def in_a_door(m, rng):
    """And from a door on such floors, or from a hair in front of it, as in the sweep `in_a_door`."""
    for _ in range(40):
        was, mesh, put, (_, size, _) = S.angled(rng, PORT, S.rooms_in_a_row)
        if len(was.polys[0].neighbors) > 1:
            path, a, b = S.from_a_door(rng, was, mesh, size)
            strung(m, mesh, PathCorridor(path, put(a), put(b)), (0.0,), "from a door, or to one")


def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    docs = JSON.struct_docs("PathCorridor", [J.sample("PathCorridor", rng, number) for _ in range(8)])
    for doc in docs + JSON.mutations(docs[:8], rng, 200):
        JSON.read_row(m, "PathCorridor", doc)
    for polys in ("", "0", "3,4,5", f"{LAST}", f"{2 ** 32}", "-1", "1.0", "null"):
        for at in ("0", "1", "2", "3", "99", str(2 ** 63 - 1), str(2 ** 63), str(2 ** 64), "-1", "-0", "1.0", "null"):
            JSON.read_row(m, "PathCorridor", f'{{"polys":[{polys}],"position":[1.0,2.0],"goal":[3.0,4.0],"current_idx":{at}}}'.encode())


def emit():
    m = G.Module("corridor")
    small(m)
    walks(m, random.Random(2801))
    turned_round(m, random.Random(2804))
    in_a_door(m, random.Random(2808))
    odd_strings(m)
    many_walls(m)
    hard_ways(m, random.Random(2806))
    worn_floors(m, random.Random(2807))
    strings(m, random.Random(2802))
    along_walls(m, random.Random(2805))
    at_an_angle(m, random.Random(2806))
    past_slivers(m, random.Random(2807))
    over_boxes(m, random.Random(2809))
    documents(m, random.Random(2803))
    return m
