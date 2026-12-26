"""The golden module `corridor`: path corridors, what becomes of them step by step, and the strings through them (corridor.rs).

The answers are the model's (model/smooth.py and model/pull.py), which `sweep.py --only mesh/` holds to the truth in `corridors`, `pushed_off`, `floors`
and `odd_inputs`, and `--only radius` in `walled` and `odd_radii`. A mesh is its bytes, as in `mesh`, and a corridor its document. What is done to it is
a text of steps with blanks between them: `m` moves the agent, to the point whose 16 hexadecimal digits follow, and `g` the goal; `t` trims, `r` plans
anew, `l7` does so as far as place 7; `w3:3f800000` gives polygon 3 a cost. Behind each comes what it gave, `-` for nothing, and where the agent is then.
"""
import random
from itertools import product

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model.erode import Ground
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
from .triangulate import HUGE, INF, LEAST, NAN, points_token, square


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
    odd_strings(m)
    strings(m, random.Random(2802))
    documents(m, random.Random(2803))
    return m
