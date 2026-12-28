"""The golden module `mesh_carve`: obstacles over a mesh, which of its polygons they block, the paths round them, and their documents (mesh.rs).

The answers are the model's (model/mesh.py), which `sweep.py --only mesh/` holds to the truth: `carved` and `obstacles`. A mesh is its bytes, as in
`mesh`; a carver is a text, its document. What is done to it is a text of steps with blanks between them: `c` adds a disc, whose centre and radius
are 24 hexadecimal digits, `r` a rectangle, 32 digits for its least corner and its greatest, `-3` takes an obstacle out, and `~` every one.
"""
import random

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model import mesh as model
from model.plane import nearest_on_polygon
from sweeps import mesh as S

from . import json as JSON
from .mesh import LAST, made, token
from .mesh_erode import door_of_needles
from .mesh_search import between, lattice, paths_text, wild
from .triangulate import HUGE, INF, LEAST, NAN, points_token, square


def value(shape):
    kind, a, b = shape
    return ("Circle", [list(a), b]) if kind == "circle" else ("Rect", [list(a), list(b)])


def document(carver):
    return J.text("ObstacleCarver", [carver.blocked, [[k, value(s)] for k, s in carver.obstacles], carver.next_id])[0]


def step(shape):
    kind, a, b = shape
    return kind[0] + "".join(f"{M.bits32(c):08x}" for c in (*a, *((b,) if kind == "circle" else b)))


def told(shape):
    """Whether the shape's document can be read back."""
    return all(abs(c) <= HUGE for c in (*shape[1], *(shape[2:] if shape[0] == "circle" else shape[2])))


def done(m, mesh, carver, steps, note=""):
    """What the steps give and leave: the id of each obstacle and whether one was taken out; the carver; which of the ids 0 to 9 it blocks."""
    before, text, gave = document(carver), [], []
    for what in steps:
        if what == "~":
            carver.clear()
            text.append(what)
        elif isinstance(what, int):
            text.append(f"-{what}")
            gave.append(str(int(carver.remove(mesh, what))))
        else:
            text.append(step(what))
            gave.append(str(carver.add(mesh, what)))
    m.row("ObstacleCarver", "A", [G.s(before), token(mesh), G.s(" ".join(text))],
          [G.s(document(carver)), G.s(" ".join(gave)), G.s("".join(str(int(k in carver.blocked)) for k in range(10))), G.i(len(carver.obstacles))], note)


def round_them(m, mesh, carver, pairs, note=""):
    m.row("NavMesh::find_path_carved", "S", [token(mesh), points_token([p for pair in pairs for p in pair]), G.s(document(carver))],
          [paths_text([mesh.find_path_carved(a, b, carver) for a, b in pairs])], note)


def shapes_over(rng, mesh, n):
    """Obstacles of any size about the mesh; some that touch a side of a polygon, or end on a corner's line."""
    out, points = [], [v for p in mesh.polys for v in p.vertices if all(abs(c) <= 1e30 for c in v)] or [(0.0, 0.0)]
    size = max(1.0, *(abs(c) for v in points for c in v)) if max(abs(c) for v in points for c in v) < 100 else max(max(v[k] for v in points) - min(v[k] for v in points) for k in (0, 1)) or 1.0
    for _ in range(n):
        v, w = rng.choice(points), rng.choice(points)
        c = v if rng.random() < .4 else tuple(M.f32(x + size * rng.uniform(-.3, .3)) for x in v)
        if rng.random() < .5:
            out.append(("circle", c, M.f32(rng.choice((((c[0] - w[0]) ** 2 + (c[1] - w[1]) ** 2) ** .5, size * rng.uniform(.02, .4), size * rng.uniform(.02, .4), abs(c[0] - w[0]), 0.0, -1.0)))))
        else:
            lo, hi = zip(*(sorted((a, b)) for a, b in zip(c, w if rng.random() < .5 else (M.f32(x + size * rng.uniform(-.4, .4)) for x in c))))
            out.append(("rect", lo if rng.random() < .95 else hi, hi))
    return out


def small(m):
    """One matter at a time, over a few squares and what is no square."""
    a, tri = square(0, 0, 1, 1), [(0.0, 0.0), (2.0, 0.0), (0.0, 2.0)]
    mesh = made((a, [1]), (square(1, 0, 1, 1), [0, 2]), (square(2, 0, 1, 1), [1]), (tri[::-1], []), ([(5.0, 0.0), (6.0, 1.0)], []), ([(5.0, 0.0), (5.0, 1.0)], []), ([(5.0, 5.0)], []),
                ([], []), ([(0.0, 0.0), (NAN, 0.0), (1.0, 1.0)], []), ([(-INF, 0.0), (1.0, 0.0), (1.0, 1.0)], []))
    h = .5
    for shape in ([("circle", c, r) for c in ((h, h), (0.0, 0.0), (-1.0, h), (-1.0, -1.0), (1.0, h), (1.0, 1.0), (2.0, 2.0), (5.5, .5), (6.0, 0.0), (5.0, 5.0), (5.0, 0.5), (4.0, .5)) for r in (.25, h, 1.0, 1.5, M.f32(2 ** .5), M.f32(M.f32(2 ** .5) + 2.0 ** -22), 0.0, -0.0, -1.0, NAN, INF, LEAST, HUGE, -INF)]
                  + [("circle", (-3.0, -4.0), M.from_bits32(M.bits32(5.0) + d)) for d in (-1, 0, 1)]                 # it ends at a corner, to the last bit
                  + [("circle", c, 1.0) for c in ((NAN, h), (h, NAN), (INF, h), (h, -INF), (HUGE, h), (LEAST, 0.0))]
                  + [("rect", lo, hi) for lo in ((h, h), (0.0, 0.0), (-1.0, -1.0), (1.0, 1.0), (1.0, 0.0), (-INF, -INF), (5.0, 0.0), (5.5, .5), (-1.0, h), (NAN, 0.0)) for hi in ((.75, .75), (1.0, 1.0), (0.0, 0.0), (INF, INF), (2.0, INF), (6.0, 1.0), (5.0, 5.0), (5.5, 5.5), (NAN, 1.0), (1.0, NAN), (h, h))]):
        done(m, mesh, model.ObstacleCarver(), [shape])
    knot = [(2.0, 0.0), (4.0, 2.0), (0.0, 2.0), (2.0, 4.0)]                                       # it crosses itself, and its two halves are wound against each other
    odd = made((knot, []), (knot[::-1], []), ([(0.0, 0.0), (0.0, 0.0), (4.0, 0.0), (2.0, 3.0), (2.0, 3.0)], []), ([(2.0, 3.0), (4.0, 0.0), (4.0, 0.0), (0.0, 0.0)], []))
    for lo, hi in (((3.25, 0.0), (4.0, .5)), ((0.0, 3.25), (.5, 4.0)), ((3.0, 0.0), (4.0, 1.0)), ((0.0, 3.0), (1.0, 4.0)), ((3.0, .5), (4.0, 1.5)), ((0.0, 3.0), (1.5, 4.0)), ((1.5, 1.5), (2.5, 2.5)),
                   ((3.0, 3.0), (4.0, 4.0)), ((0.0, 0.0), (1.0, 1.0)), ((0.0, 2.0), (1.0, 3.0)), ((3.5, 1.0), (4.0, 2.0)), ((-1.0, -1.0), (5.0, 5.0))):
        done(m, odd, model.ObstacleCarver(), [("rect", lo, hi)], "over a knot, and a corner that is there twice")
    for lo, hi in (((264.5, -277.0), (264.75, -276.75)), ((264.5, -276.75), (264.75, -276.5)), ((265.25, -276.75), (265.375, -276.625)), ((263.25, -277.5), (263.5, -277.125))):
        done(m, door_of_needles(), model.ObstacleCarver(), [("rect", lo, hi)], "over a needle that crosses itself at its tip")
    big, room = ("circle", (h, h), .25), ("rect", (1.25, .25), (1.75, .75))
    for last in (0, 5, LAST - 1, LAST):
        for steps in ([], [big], [big, room], [big, room, 0], [big, room, 1], [big, big, last, last], [big, room, big, last, "~", big], ["~", 3], [LAST, 0, big, LAST, 0], [big, room, big, room, (last + 1) % 2 ** 32]):
            carver = model.ObstacleCarver()
            carver.next_id = last
            done(m, mesh, carver, steps)
    carver = model.ObstacleCarver()
    carver.obstacles, carver.blocked = [(3, big), (4, room), (3, room), (3, big)], [9, 7]       # as only a document has it
    ways = [((h, h), (2.5, h)), ((1.5, h), (h, h)), ((h, h), (h, h)), ((1.0, h), (1.0, h)), ((9.0, h), (h, h)), ((NAN, h), (h, h))]
    for steps in ([], [3], [4], [5], [3, 4], [big]):
        some = model.ObstacleCarver()
        some.obstacles, some.blocked, some.next_id = [*carver.obstacles], [*carver.blocked], 4
        done(m, mesh, some, steps, "an id twice")
        round_them(m, mesh, some, ways)
    for blocked in ([], [1], [0], [2], [0, 1, 2], [7, LAST], [1, 1]):
        some = model.ObstacleCarver()
        some.blocked = blocked
        round_them(m, mesh, some, ways, "a list as it is written")
    named = made((a, [1]), (square(1, 0, 1, 1), [0]))
    named.polys[0].id = named.polys[1].id = 7
    done(m, named, model.ObstacleCarver(), [("circle", (h, h), .25), ("circle", (1.5, h), .25)], "two polygons of one id")


def any_carver(m, rng):
    """Obstacles come and go over any mesh, and paths lead round what is left."""
    for case in range(300):
        kind = case % 5
        mesh = (S.any_mesh(rng, model.PORT) if kind < 2 else lattice(rng, rng.randint(2, 6), rng.randint(2, 6), costs=(1.0, 1.0, 2.0)) if kind == 2
                else lattice(rng, 4, 3, .1, rng.choice((0.0, 1e3, -1e5)), bent=.2) if kind == 3 else wild(rng, rng.randint(1, 7)))
        some, carver, steps = shapes_over(rng, mesh, rng.randint(1, 6)), model.ObstacleCarver(), []
        carver.next_id = rng.choice((0, 0, 0, 7, LAST))
        for shape in some:
            steps.append(shape)
            if rng.random() < .3:
                steps.append((carver.next_id + rng.randrange(len(steps))) % 2 ** 32)
        if rng.random() < .05:
            steps.insert(rng.randrange(len(steps)), "~")
        done(m, mesh, carver, steps)
        if all(told(s) for _, s in carver.obstacles):
            round_them(m, mesh, carver, between(rng, mesh, 6))
    for case in range(400):                                     # near to touching: a disc about any point that ends about a corner or a side
        ring = [tuple(M.f32(rng.uniform(-2, 2)) for _ in "xy") for _ in range(3)]
        c = tuple(M.f32(rng.uniform(-4, 4)) for _ in "xy")
        near = nearest_on_polygon(c, ring)
        r = M.f32(((c[0] - near[0]) ** 2 + (c[1] - near[1]) ** 2) ** .5)
        steps = [("circle", c, M.from_bits32(M.bits32(r) + d)) for d in (-1, 0, 1)] if r > 0 else [("circle", c, LEAST)]
        a, b = ring[0], ring[1]
        x, y = (M.f32(p + q - o) for p, q, o in zip(a, b, ring[2]))     # a corner of a box about the side a b, on its other side
        at = tuple(M.f32((p + q) / 2) for p, q in zip(a, b))
        steps += [("rect", tuple(map(min, at, (x, y))), tuple(map(max, at, (x, y))))]
        done(m, made((ring if case % 2 else ring[::-1], [])), model.ObstacleCarver(), steps)


def touching(m, rng):
    """Discs that touch a slanted side, or miss that by a step of f32: only an exact answer tells them apart."""
    for ring, shape in S.touching_discs(rng, 160):
        done(m, made((ring, [])), model.ObstacleCarver(), [shape], "beside a side")
    for ring, c, r in (([(-2.0, 1.0), (1.0, -3.0), (2.0, 3.0)], (0.0, 0.0), 1.0), ([(-190.0, -72.0), (-52.0, 112.0), (-250.0, 90.0)], (-93.0, 24.0), 20.0),
                       ([(1.0, 0.0), (3.0, 0.0), (1.0, 2.0)], (2.0 ** -60, .5), 1.0), ([(0.0, 1.0), (3.0, 1.0), (1.0, 2.0)], (.5, 2.0 ** -60), 1.0)):
        done(m, made((ring, []), (ring[::-1], [])), model.ObstacleCarver(), [("circle", c, r)], "it touches, or is over by less than f64 has room for")


def crowded(m, rng):
    """So many obstacles that each polygon is asked about a few of them only: small ones everywhere, some as long as the mesh, some without end, some
    that are nowhere, and some at one place."""
    for case in range(24):
        w, h = rng.randint(5, 9), rng.randint(5, 9)
        mesh = lattice(rng, w, h, *((1.0, 0.0), (1.0, 0.0), (.1, 1e3), (1e4, 0.0))[case % 4], bent=.2 * (case % 3)) if case % 6 else wild(rng, 12)
        points = [v for p in mesh.polys for v in p.vertices if all(abs(c) <= 1e30 for c in v)] or [(0.0, 0.0)]
        (x0, y0), (x1, y1) = (tuple(f(v[k] for v in points) for k in (0, 1)) for f in (min, max))
        wide = max(x1 - x0, y1 - y0, 1e-3)
        steps, carver = [], model.ObstacleCarver()
        for _ in range(rng.choice((9, 40, 90))):
            c, way = tuple(M.f32(rng.uniform(a - wide / 9, b + wide / 9)) for a, b in ((x0, x1), (y0, y1))), rng.random()
            size = M.f32(wide * rng.choice((.01, .02, .05)))
            far = tuple(M.f32(v + size * rng.random()) for v in c)
            if way < .45:
                steps.append(("circle", rng.choice((c, c, c, points[0])), size))
            elif way < .85:
                steps.append(("rect", c, far))
            elif way < .9:                                      # a wall along the mesh, flat or upright, and at times without end
                end, thin = rng.choice((M.f32(wide * 2), INF)), M.f32(c[0] + size * .1)
                steps.append(rng.choice((("rect", (-end, c[1]), (end, M.f32(c[1] + size * .1))), ("rect", (c[0], -end), (thin, end)))))
            else:
                steps.append(rng.choice((("circle", (NAN, c[1]), size), ("circle", (INF, c[1]), INF), ("circle", c, -size), ("circle", c, NAN), ("circle", (HUGE, c[1]), size), ("rect", far, c),
                                         ("rect", (NAN, c[1]), far), ("rect", c, (far[0], NAN)), ("circle", c, 0.0))))
            if rng.random() < .1:
                steps.append(rng.randrange(len(steps)))
        done(m, mesh, carver, steps, "many obstacles")


def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    vector = b"[1.0,2.0]"
    shapes = [d.replace(b"1.5", vector) for d in JSON.enum_docs("CarveShape")]
    for names in (("Circle", "center", "radius"), ("Rect", "min", "max")):
        for a in ("[1.0,2.0]", "[1.0]", "[1,2,3]", "[]", "null", "1.5", "[null,1]", "[1e39,-1e39]", "[1e400,0]", '{"x":1,"y":2}'):
            for b in ("[3.0,4.0]", "1.5", "-1", "1e39", "1e400", "null", '"1"'):
                shapes += [f'{{"{names[0]}":{{"{names[1]}":{a},"{names[2]}":{b}}}}}'.encode()]
        shapes += [f'{{"{names[0]}":{t}}}'.encode() for t in ("[[1,2],[3,4]]", "[[1,2],3]", "[[1,2]]", "[[1,2],3,4]", "[]", f'{{"{names[1]}":[1,2]}}', f'{{"{names[2]}":3}}', f'{{"{names[2]}":3,"{names[1]}":[1,2]}}', f'{{"{names[2]}":[3,4],"x":{{}},"{names[1]}":[1,2]}}')]
    for doc in shapes + JSON.mutations(shapes, rng, 200):
        JSON.read_row(m, "CarveShape", doc)
    for text in ("0", "42", str(LAST), str(2 ** 32), "-1", "-0", "1.0", "[1]", "null", '"1"', '{"0":1}', "1e2"):
        JSON.read_row(m, "CarvedObstacleId", text.encode())
    for ty, n in (("CarvedObstacle", 8), ("ObstacleCarver", 8)):
        docs = JSON.struct_docs(ty, [J.sample(ty, rng, number) for _ in range(n)])
        for doc in docs + JSON.mutations(docs[:n], rng, 200):
            JSON.read_row(m, ty, doc)
    one = '{"id":%s,"shape":{"Circle":{"center":[1.0,2.0],"radius":3.0}}}'
    for blocked, some, last in (("", "", 0), ("", "", LAST), ("", "", 2 ** 32), ("", "", -1), (2 ** 32, "", 0), (-1, "", 0), ("1,1", one % 0 + "," + one % 0, 0), ("", one % LAST, 5), ("", one % 2 ** 32, 5), ("", one % -1, 5), ("", "null", 1)):
        JSON.read_row(m, "ObstacleCarver", f'{{"blocked":[{blocked}],"obstacles":[{some}],"next_id":{last}}}'.encode())


def emit():
    m = G.Module("mesh_carve")
    small(m)
    any_carver(m, random.Random(2501))
    documents(m, random.Random(2502))
    touching(m, random.Random(2503))
    crowded(m, random.Random(2504))
    return m
