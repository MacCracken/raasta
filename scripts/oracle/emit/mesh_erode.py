"""The golden module `mesh_erode`: a mesh without what an agent's radius takes from it (mesh.rs).

The answers are the model's (model/erode.py), which `sweep.py --only radius` holds to the truth: `eroded`, `slivers`, `smallest` and
`own_corners` and `odd_radii`. A row is a mesh as its bytes, a radius, and the bytes of the mesh that is left. The meshes are those of the sweeps: halls with
pillars, streets with doors half shut, plans of rooms and what is baked from an outline, some of them moved to where f32 is coarse, turned so
that no corner is quite on its line, or with a hair between the corners that belong together; then lattices, and polygons that are none; and
floors whose parts have ground between them that is too thin to keep, with corners that are there twice but for a hair or a few steps of f32,
or hardly larger than a hair; and floors whose polygons have each their own corners, a few steps of f32 from where they belong.
"""
import math
import random
from itertools import product

import golden as G
import mpfr_ref as M
from model.erode import erode_navmesh
from model.mesh import NavMesh, NavPoly
from model.rules import PORT
from sweeps import mesh as S
from sweeps import radius as R

from .mesh import made, token
from .mesh_search import lattice, wild
from .triangulate import HUGE, INF, LEAST, NAN, square


def row(m, mesh, radius, note=""):
    radius = M.f32(radius)
    m.row("erode_navmesh", "S", [token(mesh), G.h(radius)], [token(erode_navmesh(mesh, radius))], note)


def rooms(*some):
    return made(*(([(x, y), (u, y), (u, v), (x, v)], beside) for x, y, u, v, beside in some))


def wound(rng, mesh, often=.3):
    """Some of the polygons the other way round, and with another corner first."""
    for p in mesh.polys:
        if rng.random() < often:
            p.vertices = p.vertices[::-1]
        if p.vertices and rng.random() < often:
            k = rng.randrange(len(p.vertices))
            p.vertices = p.vertices[k:] + p.vertices[:k]
    return mesh


def twisted():
    """Meshes on which two rules give different ground, that random ones hardly ever ask for."""
    h, far, t, s = 2.0 ** -17, 4096.0, 2.0 ** -14, 2.0 ** -12
    out = [("two floors on one side of a room", rooms((0., 0., 4., 1., [1, 2]), (0., 1., 4., 2., [0]), (1., 1., 2., 2., [0]))),
           ("the same, the other one first", rooms((0., 0., 4., 1., [1, 2]), (1., 1., 2., 2., [0]), (0., 1., 4., 2., [0]))),
           ("two floors, one longer than the other", rooms((0., 0., 4., 1., [1, 2]), (1., 1., 3., 2., [0]), (1., 1. + h, 2., 2., [0]))),
           ("two floors, one a hair higher", rooms((0., 0., 4., 1., [1, 2]), (1., 1. + h, 3., 2., [0]), (1., 1., 3., 2., [0]))),
           ("another floor over the room", made(([(1., 0.), (4., 0.), (4., 4.), (0., 4.), (0., 0.)], []), (square(1.5, 1.5, 1, 1), []), (square(8, 0, 1, 1), []))),
           ("a way that comes back over the room", rooms((0., 0., 10., 10., [1]), (10., 4., 12., 6., [0, 2]), (10., 2., 12., 4., [1, 3]), (8., 2., 10., 4., [2, 4]), (6., 2., 8., 4., [3]))),
           ("a corner at the middle of a wide door", rooms((0., 0., 1., 1., [1]), (-5., 1., 6., 1.2, [0, 2]), (-5., 1.2, 6., 1.3, [1]))),
           ("a flat one a hair away", made(([(1. + h, 0.), (1. + h, 1.), (1. + h, 2.)], [1]), (square(0, 0, 1, 1), [0]))),
           ("a corner twice, a hair away", made((square(1, 0, 1, 1), [1]), ([(0., 0.), (1. - h, 0.), (1. - h, 0.), (1., 1.), (0., 1.)], [0]))),
           ("a door aslant in two", made(([(0., 0.), (1., 1.), (0., 1.)], [1, 2]), ([(0., 0.), (.5, 0.), (.5, .5)], [0]), ([(.5, .5 + h), (1., .5), (1., 1.)], [0]))),
           ("sides of one length, each off the other's line", made(([(0., -1.), (4., -1.), (4., t), (0., 0.)], [1]), ([(2., 1.5 * t), (6., .5 * t), (6., 1.), (2., 1.)], [0]))),
           ("a door as long as two may be apart", rooms((far - 1, 0., far, 1., [1]), (far + 2.0 ** -11, .5, far + 1, .5 + 2.0 ** -10, [0]))),
           ("a small room beside a large one, and far", rooms((999., 0., 1000., 1., [1]), (1000., 1.25 * s, 2000., 1., [0]))),
           ("a sliver whose point is near a corner", made(([(8., 0.), (10., 0.), (10., 2.), (10., 4.), (8., 4.)], [1]), ([(10., 0.), (10. + h / 4, 2.), (10., 4.)], [0, 2, 3]),
                                                          ([(10., 0.), (12., 0.), (12., 2.), (10. + h / 4, 2.)], [1, 3]), ([(10. + h / 4, 2.), (12., 2.), (12., 4.), (10., 4.)], [1, 2])))]
    for swap, turned, first in ((1, 1, 0), *product((0,), (1, -1), range(4))):     # rooms that list each other over two slivers, which would cross themselves
        some = [square(0, -4, 4, 4), square(0, 0, 4, h / 16), square(0, h / 16, 4, h / 16)[::turned], square(0, h / 8, 4, 4)]
        some[2] = some[2][first:] + some[2][:first]
        out.append(("two slivers between two that list each other", made(*(([(y, x) for x, y in p][::-1] if swap else p, beside) for p, beside in zip(some, ([1, 3], [0, 2], [1, 3], [0, 2]))))))
    for mid in ([], [(10. + h / 2, 2.)]):                       # a sliver with a corner in a side, which would lose the side that it has on top
        tip = 10. + h, 4.
        out.append(("a sliver that would lose a side", made(([(8., -2.), (10., -2.), (10., 0.), (10., 4.), (8., 4.)], [1, 2]), ([(10., -2.), (12., -2.), (12., 4.), tip, *mid, (10., 0.)], [0, 2]),
                                                            ([(10., 0.), *mid, tip, (10., 4.)], [0, 1]))))
    for low in (-h / 2, 0.0):                                   # a sliver that would turn over, or lie flat, if its corner were that of another
        out.append(("a sliver under a room", made(([(.5, low), (0., -1.), (1., -1.)], [1]), ([(0., 0.), (1., 0.), (.5, h / 2)], [0, 2]), (square(0, 0, 1, 1), [1]))))
    for hair in (0.0, h):                                       # corners at zeros of either sign
        out.append(("zeros of either sign", made(([(-2., -2.), (0., -2.), (-0., 0.), (-2., -0.)], [1, 2]), ([(-0., -2.), (2., -2.), (2., 0.), (hair, -0.)], [0]), ([(-2., 0.), (-0., -0.), (-0., 2.), (-2., 2.)], [0]))))
    for size, wide in ((1.0, .1), (1.0, .2), (s, .1), (s, .2)):        # a sharp room with its tip in a hall, which goes round it
        a = M.f32(wide)
        out.append((f"a sharp room in a hall, {size:.4}", made(*(([(x * size, y * size) for x, y in ring], beside) for ring, beside in (
            ([(-2., -1.), (-1., -1.), (-1., 1.), (-2., 1.)], [1, 2, 3]), ([(-1., a), (0., 0.), (1., 0.), (1., 1.), (-1., 1.)], [0, 2]),
            ([(-1., -1.), (1., -1.), (1., 0.), (0., 0.), (-1., -a)], [0, 1]), ([(0., 0.), (-1., a), (-1., -a)], [0]))))))
    out.append(("corners a quarter of a side apart", rooms((0., 0., s, s, [1]), (s + t, 0., 2 * s + t, s, [0]))))
    for bad in (INF, NAN):
        out.append(("a torn one of five corners", made((square(-1, 0, 1, 1), [1]), ([(0., 0.), (1., 0.), (2., 1.), (bad, 2.), (0., 1.)], [0]))))
    spokes = [(3., 0.), (3., 3.), (0., 3.), (-3., 3.), (-3., 0.), (-3., -3.), (0., -3.), (3., -3.)]
    for shut in ((0, 2), (0, 3, 5), (1, 2, 4), (0, 1, 2, 3, 4, 5, 6, 7), (6,)):                                 # walls that all begin where they meet
        out.append(("eight rooms round a point, some doors shut", made(*(([(0., 0.), spokes[k], spokes[(k + 1) % 8]], [j % 8 for j, d in ((k - 1, k), (k + 1, (k + 1) % 8)) if d not in shut]) for k in range(8)))))
    return out


def found():
    """Meshes that random ones were made smaller to, each until one fault in the port no longer showed: its name, its radius, the mesh."""
    x, y, far, hair = -524288.0, 131072.0, 2.0 ** 24, 2.0 ** -17
    return [
        ("a border as long as two sides may be apart", .25, made(
            ([(x + 8.0625, y), (x + 8.0625, y + 1), (x + 3.8125, y + 1)], [1, 3]), ([(x + 9.21875, y), (x + 9.21875, y + 1), (x + 8.0625, y + 1)], [0, 3]),
            ([(x + 10, y), (x + 10, y + 1), (x + 9.34375, y + 1)], [3]), ([(x + 3.8125, y + 1), (x + 10, y + 1), (x + 10, y + 2), (x + 3.8125, y + 2)], [0, 1, 2, 5]),
            ([(x + .65625, y + 2), (x + .65625, y + 3), (x, y + 3)], []), ([(x + 8.5, y + 2), (x + 10, y + 2), (x + 8.5, y + 3)], [3]))),
        ("corners apart by more and less", .5, made(
            ([(1.0769353, 3.8846197), (.6153715, 4.0769136), (-.726854, .85551685)], [2]), ([(-.13195616, 2.2833185), (.2525261, 3.2061188), (-.6705486, 3.590734)], [2]),
            ([(.61537534, 4.076929), (.25253487, 3.2060933), (-.670532, 3.5907288), (-.307709, 4.4615512)], [0, 1]))),
        ("corners that are one by way of a third", .6354717, made(
            ([(2.777837, 1.7781934), (2.7778647, 2.8696504), (2.2621305, 2.8696394)], [2]), ([(2.7778366, 2.8696558), (2.7778451, 4.245971), (2.2621546, 4.2459574)], [3]),
            ([(4.138742, 1.7781838), (4.138742, 2.869639), (2.777855, 2.869639)], [3, 0]), ([(2.777855, 2.869639), (4.138742, 2.869639), (4.138742, 4.2459707), (2.777855, 4.2459707)], [1, 2]))),
        ("a sliver that is spoiled by a corner that is one with another by then", .25, made(
            ([(100., 0.), (100., 2.), (96., 2.)], []), ([(100. + 5 * hair, 0.), (100. + 5 * hair, 5.), (100., 5.)], []),
            ([(100. + 5 * hair, -8.95559e-09), (100., 5.), (100. + hair, 3.8642578)], [1]), ([(100., 5.), (100., 0.), (100. + hair, 4.)], [0, 2]))),
        ("a border between two that are wound otherwise", .2, made(([(1., 1.), (1., 0.), (0., 0.)], [1]), ([(1., 2. - 2.0 ** -16), (1., 1. - 2.0 ** -16), (2., 1. - 2.0 ** -16)], [0]))),
        ("a dent that shows once another is gone", .05, made(([(2., 0.), (3., 3.), (3., 0.), (0., 1.), (2., 1.), (0., 2.)], []))),
        ("a piece that fits once two others are one", .1, made(([(3., 4.), (0., 1.), (1., 1.), (2., 0.), (1., 1.), (4., 0.)], []))),
        ("the longer of two walls that fold back first", .75, made(
            ([(2.367207, -1.8408467e-05), (2.3671768, 1.0000111), (1.7461873e-05, .99998736)], [1, 2]), ([(2.367194, 1.5969690e-05), (4.0000134, 1.0000099), (2.3671904, 1.0000025)], [0]),
            ([(-1.8352001e-05, .9999981), (2.3711054, .9999916), (1.1389392e-06, 2.000011)], [0]))),
        ("two walls from one corner, both turning the same way", .4, made(([(0., 2.), (1., 3.), (3., 1.), (1., 2.)], [1, 0]), ([(0., 3.), (3., 1.), (1., 3.), (1., 2.), (2., 0.)], []))),
        ("a border that a corner alone is near", .25, made(([(2., 2.), (0., 2.), (1., 1.), (3., 1.)], [2, 0]), ([(3., 0.), (0., 2.), (3., 3.)], [0, 2]), ([(0., 2.), (1., 3.), (3., 0.), (3., 2.)], []))),
        ("a border that is near on one axis", .05, made(([(3., 2.), (1., 2.), (0., 3.)], []), ([(2., 3.), (0., 3.), (3., 2.), (1., 1.)], [0]), ([(2., 2.), (1., 1.), (2., 3.)], [1, 0, 2]))),
        *((f"a door whose sides are {hair:g} apart, far out", 256.0, rooms((far, 0., far + 4096, 4096., [1]), (far + 4096 + hair, 1024., far + 8192, 5120., [0]))) for hair in (2.0, 4.0, 6.0)),
        *((f"a shut door, its far end a long way off, {size:.3}", .25, made(([(0., -1.), (1., -1.), (1., size), (0., 0.)], [2]), ([(0., 0.), (4096., 0.), (4096., 1.), (0., 1.)], [2]),
                                                                             ([(-1., -1.), (0., -1.), (0., 0.), (0., 1.), (-1., 1.)], [0, 1]))) for size in (2.0 ** -13, 2.0 ** -11, -2.0 ** -11))]


def small(m):
    """One matter at a time."""
    one, line = rooms((0., 0., 1., 1., [])), lambda n, *gone: made(*((square(k, 0, 1, 1), [j for j in (k - 1, k + 1) if 0 <= j < n and (min(j, k) not in gone)]) for k in range(n)))
    named = [("one room", one), ("two", line(2)), ("two, the door shut", line(2, 0)), ("four", line(4)), ("four, one door shut", line(4, 1)), ("nothing", made()),
             ("a square and four beside it", rooms((1., 1., 2., 2., [1, 2, 3, 4]), (0., 1., 1., 2., [0]), (2., 1., 3., 2., [0]), (1., 0., 2., 1., [0]), (1., 2., 2., 3., [0]))),
             ("four round a point", rooms((0., 0., 1., 1., [1, 2]), (1., 0., 2., 1., [0, 3]), (0., 1., 1., 2., [0, 3]), (1., 1., 2., 2., [1, 2]))),
             ("three round a corner", rooms((0., 0., 2., 2., [1, 2]), (2., 0., 4., 2., [0]), (0., 2., 2., 4., [0]))),
             ("a door in a long wall", rooms((0., 0., 4., 2., [1]), (1., 2., 2., 4., [0]))), ("one that does not list back", rooms((0., 0., 1., 1., [1]), (1., 0., 2., 1., []))),
             ("beside itself, and beside one twice", rooms((0., 0., 1., 1., [0, 1, 1]), (1., 0., 2., 1., [0]))), ("beside what there is not", rooms((0., 0., 1., 1., [1, 7]), (1., 0., 2., 1., [0, 2 ** 32 - 1]))),
             ("listed, but not beside", rooms((0., 0., 1., 1., [1]), (3., 0., 4., 1., [0]))), ("at a corner", rooms((0., 0., 1., 1., [1]), (1., 1., 2., 2., [0]))),
             ("a triangle", made(([(0., 0.), (4., 0.), (0., 3.)], []))), ("a corner on a side", made(([(0., 0.), (1., 0.), (2., 0.), (2., 2.), (0., 2.)], []))),
             ("a corner twice", made(([(0., 0.), (0., 0.), (2., 0.), (2., 2.), (0., 2.), (0., 2.)], []))), ("a needle", made(([(0., 0.), (1., 0.), (.5, 1e-14)], []))),
             ("a pillar", rooms((0., 0., 3., 1., [1, 2]), (0., 1., 1., 2., [0, 3]), (2., 1., 3., 2., [0, 3]), (0., 2., 3., 3., [1, 2]))),
             ("a pillar as wide as nothing", made((square(0, 0, 2, 2), [1, 3]), (square(2, 0, 2, 2), [0, 2]), (square(2, 2, 2, 2), [1]), (square(0, 2, 2, 2), [0]))),
             ("walls that fold back", made(([(0., 0.), (4., 0.), (4., 4.), (2., 4.), (2., 2.), (2., 4.), (0., 4.)], []), ([(1., 1.), (3., 2.), (1., 1.), (4., 3.)], []))),
             ("the same read backwards", made(([(1., 0.), (0., 0.), (0., 1.), (0., 0.), (1., 0.)], []), ([(0., 1.), (0., 0.), (1., 0.), (0., 0.), (0., 1.)], []))),
             ("it crosses itself", made(([(0., 0.), (2., 2.), (2., 0.), (0., 2.)], []))), ("a dent", made(([(0., 0.), (4., 0.), (4., 4.), (2., 1.), (0., 4.)], [])))]
    for hair in (2.0 ** -17, -2.0 ** -17, 2.0 ** -12, 2.0 ** -14):
        named += [("a hair between", rooms((0., 0., 1., 1., [1]), (1. + hair, 0., 2., 1., [0]))), ("a hair between two floors", rooms((0., 0., 1., 1., [1]), (1., hair, 2., 1., [0]))),
                  ("the end of a door, but for a hair", rooms((0., 0., 1., 1., [2]), (0., 1., 1. + hair, 2., [2]), (1., 0., 2., 2., [0, 1]))),
                  ("a crack", rooms((0., 0., 1., 1., [1]), (1., 1. - abs(hair), 2., 2., [0])))]
    size, low = (0.0, 1.0, 2.0, 3.0), 1.0 - 2.0 ** -16
    nine = rooms(*((size[k % 3], (0.0, 1.0, 2.0)[k // 3], size[k % 3 + 1], (low, 2.0, 3.0)[k // 3], [j for j in range(9) if abs(j % 3 - k % 3) + abs(j // 3 - k // 3) == 1]) for k in range(9)))
    nine.polys[4].vertices.insert(1, (1.5, 1.0))
    named.append(("a dent of a hair", nine))
    for bad in (INF, -INF, NAN):
        torn = ([(.9, 1.1), (bad, 2.0), (2.1, 1.1)], [0, 1])
        named.append(("a torn one beside", made((square(0, 0, 1, 1), [1, 2]), (square(1, 0, 1, 1), [0, 2]), torn)))
    named += [("no corners", made(([], [1]), (square(0, 0, 1, 1), [0]))), ("a point and a line", made(([(0., 0.)], [2]), ([(0., 0.), (0., 1.)], [2]), (square(0, 0, 1, 1), [0, 1]))),
              ("flat", made(([(0., 0.), (1., 1.), (2., 2.)], [1]), (square(0, 0, 1, 1), [0])))]
    other = line(3)
    other.polys[0].id, other.polys[2].id = 5, 0
    named.append(("ids that are no places", other))
    for name, radius, mesh in found():
        row(m, mesh, radius, name)
    for name, mesh in twisted():
        size = min(max(c) - min(c) for c in zip(*(v for v in mesh.polys[0].vertices))) or 1.0
        for radius in (.1, .25, .5, 1.0):
            row(m, mesh, radius * size, name)
            row(m, wound(random.Random(11), made(*((p.vertices, p.neighbors) for p in mesh.polys)), .5), radius * size, name + ", some turned")
    for name, mesh in named:
        for radius in (.1, .25, .3, .5, .75, 1.0, 2.0 ** -20, 0.49999997):
            row(m, mesh, radius, name)
            row(m, wound(random.Random(5), made(*((p.vertices, p.neighbors) for p in mesh.polys)), 1.0), radius, name + ", turned") if radius in (.25, .3) and mesh is not other else None
    mesh = S.priced(random.Random(7), S.plan(random.Random(6), PORT, (0, 1)), "mixed")
    for radius in (0.0, -0.0, -1.0, -INF, NAN, INF, HUGE, LEAST, 2.0 ** -126, 1e6, 1e-30, 7.9, 8.0):
        for some in (mesh, one, other, made()):
            row(m, some, radius, "no radius, or wider than the world")


def halls(m, rng):
    """The sweeps' meshes, as `eroded` makes them."""
    for case in range(420):
        k = case % 6
        mesh = R.hall(rng, PORT, (0, 1, 1)) if k == 0 else R.street(rng, PORT, case % 12 == 1) if k == 1 else R.crack(rng, PORT)[0] if case % 60 == 2 else S.any_mesh(rng, PORT)
        if len(mesh.polys) > 30:
            continue
        S.priced(rng, mesh)
        if rng.random() < .4:
            R.shut_some(rng, mesh)
        size = R.unit(mesh)
        if rng.random() < .15:
            R.moved(rng, mesh)
        elif rng.random() < .3:
            R.turned(rng, mesh)
        if rng.random() < .35:
            R.loose(rng, mesh)
        wound(rng, mesh, rng.choice((0.0, 0.0, .4)))
        for _ in range(2):
            row(m, mesh, size * rng.choice(R.RADII) * rng.choice((1.0, 1.0, rng.uniform(.5, 1.2))))


def rows_of(m, rng):
    """Squares in rows, some missing; and what is no mesh."""
    for case in range(60):
        mesh = lattice(rng, rng.randint(2, 6), rng.randint(2, 5), rng.choice((1.0, .1, 7.0)), rng.choice((0.0, 0.0, 1e3, -1e5)), (1.0, .5, INF), .2, rng.choice((0.0, 0.0, .15)))
        step = mesh.polys[0].vertices[1][0] - mesh.polys[0].vertices[0][0]
        row(m, wound(rng, mesh, .2), abs(step) * rng.choice((.1, .25, .5, .7, 1.0, 1.4)) or 1.0)
    for _ in range(260):
        row(m, wild(rng, rng.randint(1, 7)), rng.choice((.05, .1, .25, .5, 1.0)))
    for _ in range(260):                                        # polygons of a few whole numbers: most cross themselves
        n, mesh = rng.randint(1, 4), NavMesh()
        for k in range(n):
            ring = [(float(rng.randint(0, 3)), float(rng.randint(0, 3))) for _ in range(rng.randint(3, 6))]
            mesh.add_poly(NavPoly(k, ring, [rng.randrange(n) for _ in range(rng.randint(0, 3))]))
        row(m, mesh, rng.choice((.05, .1, .25, .4)))


def fans(m, rng):
    """Two rooms with a corner between them that the ground turns round by any angle: an arc of one part to eight, and folds of a hair."""
    for turn in [k * math.pi / 16 for k in range(1, 32)] + [rng.uniform(0, math.tau) for _ in range(40)]:
        rays, mesh = [0.0, *(turn * (k + 1) / 4 for k in range(4))], NavMesh()
        out = [(M.f32(3 * math.cos(a)), M.f32(3 * math.sin(a))) for a in rays]
        for k, (a, b) in enumerate(zip(out, out[1:])):
            mesh.add_poly(NavPoly(k, [(0.0, 0.0), a, b], [j for j in (k - 1, k + 1) if 0 <= j < 4]))
        for radius in (.3, 1.1):
            row(m, mesh, radius, f"round a corner by {turn:.4}")
    for hair, off in product((2.0 ** -18, -2.0 ** -18, 2.0 ** -13, 2.0 ** -11), (0.0, 1.0, 2.0)):      # a shut door whose sides are a hair apart
        mesh = rooms((-2., -2., 2., 0., [1]), (2., -2., 4., 2., [0, 2]), (-2., 0., 2., 2., [1]))
        mesh.polys[2].vertices[0] = (-2., M.f32(hair))
        mesh.polys[2].vertices[1] = (2., M.f32(hair * off))
        for radius in (.25, .5):
            row(m, mesh, radius, "a shut door, its sides a hair apart")


def slivers(m, rng):
    """Floors of cells at an angle, as they are baked; strips of slivers between rooms, some of them closed, on a layer of their own or behind a
    shut door; corners that are there twice, but for what f64 leaves of a sum; triangles as small as borders may be apart; and halls with more
    doors on a side than an agent fits through, whose pieces are joined again and again."""
    t, u = 2.0 ** -59, 2.0 ** -20
    for radius in (.1, .3):
        row(m, made(([(1., -1.), (1., 0.), (t, -t), (-1., -1.)], [1]), ([(-1., -1.), (t, -t), (0., 0.)], [0, 2]), ([(0., 0.), (0., 1.), (-1., 1.), (-1., -1.)], [1])), radius,
            "a needle that a cut leaves nothing of")
        row(m, made((square(0, 0, 1, 4), [2]), (square(1.25, 0, 8.75, 4), [2]), ([(0., 0.), (10., -10 * u), (10., 0.)], [0, 1, 3, 4]),
                    ([(0., 0.), (0., -4.), (1., -4.), (1., -u)], [2]), ([(1.25, -1.25 * u), (1.25, -4.), (10., -4.), (10., -10 * u)], [2])), radius, "a wedge whose thin end is gone")
    for turned, low in product((0, 1), (0., 2.)):               # where f32 is coarse
        x = 2.0 ** 19
        mesh = rooms((x, 0., x + 4, 5., [1]), (x + 4, 0., x + 4.1875, 5., [0, 2]), (x + 4.1875, 0., x + 4.5625, 5., [1, 3]), (x + 4.5625, low, x + 8, 5., [2]))
        mesh.polys[2].vertices = mesh.polys[2].vertices[::-1 if turned else 1]
        row(m, mesh, .4, "a sliver that is kept, or some of it, behind one that is not")
    for radius in (.05, .3):                                    # its two sides meet nowhere else, and no wall is near it for the smaller one
        row(m, made(([(-1., -1.), (1., -1.), (1., 1.), (.5, .5), (0., 0.)], [1, 2, 4]), ([(0., 0.), (.5, .5), (-t, t)], [0, 2, 3]), ([(-1., -1.), (0., 0.), (-t, t), (-1., 1.)], [0, 1, 3]),
                    ([(-t, t), (.5, .5), (.5, 1.), (-1., 1.)], [1, 2, 4]), ([(.5, .5), (1., 1.), (.5, 1.)], [0, 3])), radius, "a needle in the middle of a floor")
    count = 0
    while count < 60:
        mesh, size = R.turned_floor(rng, PORT)
        if mesh.polys and len(mesh.polys) < 9 and any(R.thin(ring) <= 9 * R.spread(mesh) ** 2 for ring in R.rings(mesh)):
            row(m, wound(rng, mesh, rng.choice((0.0, 0.0, .4))), size * rng.choice((.05, .1, .2, .3, .4)), "a floor of cells at an angle")
            count += 1
    for k in range(160):
        mesh, _, size = R.strip(rng, PORT, k % 5 == 0)
        small = k % 10 == 0                                     # for an agent hardly wider than f32 is coarse
        radius = float(R.spread(mesh)) * rng.uniform(1.1, 6) if small else size * rng.choice((.1, .2, .3, .5))
        row(m, wound(rng, mesh, rng.choice((0.0, 0.0, .4))), radius, "a strip of slivers")
    for _ in range(30):
        mesh, size = R.doubled(rng, PORT)
        row(m, mesh, size * rng.choice((.1, .2, .3, .4)), "a corner twice, but for a hair")
    for _ in range(40):
        mesh, size = R.stepped(rng, PORT)
        row(m, wound(rng, mesh, rng.choice((0.0, 0.0, .4))), size * rng.choice((.1, .2, .3, .4)), "a corner twice, a few steps apart")
    for (radius, ring), turned in product(R.THIN, (0.0, 1.0)):
        row(m, wound(rng, NavMesh.bake(ring, PORT), turned), radius, "a border that lost a strip on either side")
    for _ in range(50):
        mesh, size = R.wedges(rng, PORT)
        row(m, mesh, size * rng.choice((.01, .02, .05, .1)), "triangles as small as a hair")
    for n, wide, radius in ((6, .5, .3), (12, .5, .3), (9, .75, .4), (12, .5, .1), (10, 1.0, .2)):
        doors = [(float(k), 10.0, k + wide, 11.0, [0]) for k in range(n)]
        row(m, rooms((0.0, 0.0, float(n), 10.0, list(range(1, n + 1))), *doors), radius, f"a hall with {n} doors")


def round_points(m, rng):
    """Rooms round a point in the middle of a floor, one of which has that corner twice, a step apart: what lies between is no wall."""
    for _ in range(24):
        mesh, size = R.round_a_point(rng, PORT)
        row(m, wound(rng, mesh, rng.choice((0.0, 0.0, .4))), size * rng.choice((.1, .2, .3, .4)), "rooms round a point that one has twice")
    for _ in range(16):
        mesh, size = R.four_tips(rng, PORT)
        row(m, wound(rng, mesh, rng.choice((0.0, 0.0, .4))), size * rng.choice((.1, .2, .3, .4)), "tips that cross by a few steps")


def own_corners(m, rng):
    """Floors whose polygons have each their own copy of a corner, a few steps of f32 from where it belongs: needles at the inner corner of an L,
    which the others cannot be moved to; slivers side by side whose common side is not on one line; and floors in random parts."""
    for mesh in R.lost_corners(PORT):
        for often in (0.0, 1.0):
            row(m, wound(random.Random(3), mesh, often), .4, "a corner that is a step apart")
    needle = made(([(2., -3.), (3.250628709793091, -3.0713858604431152), (2.221667528152466, -.2533658444881439)], [1]),
                  ([(2.2216670513153076, -.25336581468582153), (2.907641887664795, -2.1320457458496094), (2.2216672897338867, -.25336578488349915)], [0, 2]),
                  ([(2.221667528152466, -.25336578488349915), (2.9076414108276367, -2.1320462226867676), (4., -2.)], [1]))
    for radius in (.05, .2):
        row(m, needle, radius, "a needle that ends at a corner")
    for name, radius, mesh in (                                 # found among random ones: each tells two rules apart that hardly ever differ
            ("two walls from about one place, both straight on", .009882118, made(
                ([(.031250477, .09374905), (-4.7683716e-07, 0.), (.01171875, -.0039057732), (.021485806, .04492283)], [2, 5]), ([(.109375, .015625), (.07421827, .027344227), (.06250048, .03125), (.062499046, .031249046), (.09375, -.031249046)], [3, 4]),
                ([(.021485806, .0449214), (.0605464, .08398485), (.03125, .09375)], [0, 5]), ([(.01171875, -.0039072037), (.062499046, .031249046), (.062499046, .031249523)], [1, 4, 5]), ([(.06250095, .03125), (.011719704, -.0039057732), (.09375048, -.031250954)], [1, 3]),
                ([(.021484852, .044923306), (.011717796, -.00390625), (.06250095, .031249523), (.07812452, .078125), (.06054735, .08398533)], [0, 2, 3]))),
            ("a step straight back, and no wall beyond it", .0005524272, made(
                ([(.0078125, .0078125), (.003906727, .011719704), (0., .0078110695), (9.536743e-07, -4.7683716e-07)], [6, 7]), ([(-2.3841858e-06, .0078125), (9.536743e-07, .0078115463), (-.0029292107, .010740757)], [2, 4]),
                ([(-4.7683716e-07, .007812977), (-1.9073486e-06, .007812023), (-4.7683716e-07, -1.4305115e-06)], [1, 4, 7]), ([(-.007812023, .007812977), (4.7683716e-07, -1.4305115e-06), (-.003417015, .010253906)], [4, 5]),
                ([(-.0029301643, .010743141), (-.003417492, .010251999), (-4.7683716e-07, 1.4305115e-06), (-2.3841858e-06, .0078110695)], [1, 2, 3, 5]), ([(-.003417492, .010252476), (-.0029306412, .010741234), (-.0039076805, .011719704), (-.007812977, .0078125)], [3, 4]),
                ([(0., .0078110695), (.0039076805, .0117201805), (4.7683716e-07, .007813454)], [0, 7]), ([(4.7683716e-07, -4.7683716e-07), (0., .0078115463), (-4.7683716e-07, .0078115463)], [0, 2, 6]))),
            ("a step that turns to another wall than the first", .009375, made(
                ([(.031230927, .03127289), (7.6293945e-06, -3.8146973e-06), (.031238556, .03125763)], [3, 4, 6]), ([(0., 3.8146973e-06), (.06249237, -7.6293945e-06), (.062496185, .03125763)], [2]), ([(7.6293945e-06, 3.8146973e-06), (.062496185, .031246185), (.039066315, .03125), (.03125, .031246185)], [1, 3]),
                ([(0., 0.), (.03124237, .03125), (.031234741, .03125763)], [0, 2, 5]), ([(-7.6293945e-06, 3.8146973e-06), (.031246185, .031261444), (.031246185, .062496185), (7.6293945e-06, .062496185)], [0, 6]), ([(.031253815, .062503815), (.031230927, .03126526), (.031246185, .031253815)], [3, 6]),
                ([(.03125763, .06249237), (.031238556, .031269073), (.03124237, .03125)], [0, 4, 5])))):
        row(m, mesh, radius, name)
    s = 2.0 ** -22
    for i, j, k, often in product(range(1, 4), range(-3, 4), range(4), (0.0, 1.0)):                             # a room and a needle over a hall, at the corner (2, 2)
        mesh = made(([(0., 2.), (2. + j * s, 2. - k * s), (2., 4.), (0., 4.)], [1]), ([(0., 2.), (4., 2.), (2., 2. + i * s)], [0, 2]), (square(0, 0, 4, 2), [1]))
        if (i + j + k) % 3 == 0:
            row(m, wound(random.Random(3), mesh, often), .4, "a needle at a corner")
    count = 0
    while count < 90:
        mesh, size = R.nudged_floor(rng, PORT)
        if len(mesh.polys) < 10:
            row(m, wound(rng, mesh, rng.choice((0.0, 0.0, .4))), size * rng.choice((.05, .1, .2, .3, .4)), "corners a few steps apart")
            count += 1
    for _ in range(50):
        mesh, _, size = R.side_by_side(rng, PORT)
        row(m, wound(rng, mesh, rng.choice((0.0, 0.0, .4))), size * rng.choice((.1, .2, .3, .5)), "slivers side by side")


def door_of_needles():
    """Two rooms and two needles in a door 0.02 wide between them, as they are baked, with each corner a step off at most: the third polygon, one of
    the needles, crosses itself at its tip, where its lowest corner is."""
    return made(([(265.57205, -277.6836), (267.49466, -277.13254), (267.22186, -276.18088), (265.29926, -276.73193)], [3]),
                ([(265.04376, -275.87662), (263.1212, -276.4277), (263.3506, -277.228), (265.28418, -276.7154)], [2]),
                ([(263.35056, -277.22806), (263.34955, -277.2283), (265.28964, -276.73462), (265.29932, -276.73193), (265.28415, -276.7154)], [1, 3]),
                ([(265.2938, -276.71268), (265.28415, -276.71545), (265.29932, -276.73193), (267.22183, -276.18088), (267.22208, -276.1808)], [0, 2]))


def not_quite(m, rng):
    """Floors whose polygons do not quite meet: two rooms a gap apart, with a sliver between them or without; rooms in a row, doors and slivers, each
    of which is moved a little; doors that are baked and have needles in them, whose corners are a step off; and strips side by side that one polygon
    has lost."""
    for gap, wide, turned in product((-9e-5, 1e-6, 2e-6, 2e-5, 9e-5, 1.1e-4, 2e-4), (0.0, 4.8e-7, 1e-5), (0.0, 1.0)):
        x, some = 1.0 + gap, [(square(0, 0, 1, 1), [1])]
        if wide:
            some.append(([(x, .3), (x + wide, .3), (x + wide, .7), (x, .7)], [0, 2]))
            x += wide + gap
        some.append(([(x, .2), (2.0, .2), (2.0, .8), (x, .8)], [len(some) - 1]))
        for radius in (.1, 5e-5):
            row(m, wound(random.Random(3), made(*some), turned), radius, "two rooms a gap apart")
    for radius, x in product((.1, .2), (0.0, 2.0)):
        row(m, made(([(0., 0.), (4., 0.), (4., 1. - 8e-5), (0., 1.)], [1, 2]), (square(.25, 1, 1.25, 1), [0]), (square(x + .25, 1, 1.5, 1), [0])), radius, "a hall that leans away from two rooms")
    for turned in (0.0, 1.0):
        row(m, wound(random.Random(3), door_of_needles(), turned), .002, "a needle that crosses itself at its tip")
    row(m, made(([(0.059172004, 2.3654919), (0.059168667, 4.285927), (-0.9405842, 4.2859263), (-1.231206, 2.3654919)], [3]),
                ([(-2.8792043, 4.286028), (-0.9410785, 4.286024), (-0.9405799, 4.2860293), (0.022388976, 4.286022), (0.022387546, 6.733477), (-2.8792052, 6.7334766)], [4]),
                ([(-1.9408284, 4.28593), (-1.9408346, 2.365491), (-1.2313504, 2.3654938), (-0.94107896, 4.2859297)], [3]),
                ([(-1.2313528, 2.3654923), (-1.2313538, 2.3654835), (-1.2311999, 2.365491), (-0.9405799, 4.2859244), (-0.94058514, 4.2860293), (-0.9410823, 4.2859263)], [0, 2, 4]),
                ([(-0.9405823, 4.286027), (-0.9410823, 4.286027), (-0.9410828, 4.2859287)], [1, 3])), .000225, "a door of five hairs")
    for radius, *some in (
            (1.5e-4, ([(1.0000029, 2.000001), (1.9964643, 2.084013), (1.9124498, 3.0804768), (.9159851, 2.9964647)], [1]), ([(1.9544773, 2.581997), (2.9929314, 2.168026), (2.9089155, 3.1644897), (1.9544368, 2.5824957)], [0])),
            (2.25e-4, (square(0, 0, 1, 1), [1]), ([(1.0000019, .49975014), (1.0009995, .49975204), (1.0009985, .5002508), (1.000001, .50024796)], [0, 2]), ([(1.0010014, 0.), (2.0009995, 0.), (2.0009995, 1.), (1.0009995, .99999905)], [1]))):
        for often in (0.0, 1.0):
            row(m, wound(random.Random(3), made(*some), often), radius, "two strips side by side that are gone")
    for _ in range(90):
        mesh, _, size = R.ajar(rng, PORT)
        row(m, wound(rng, mesh, rng.choice((0.0, 0.0, .4))), size * rng.choice((.05, .1, .2)), "rooms in a row, a gap apart")
    count = 0
    while count < 40:
        mesh, _, wide = R.doorways(rng, PORT)
        if len(mesh.polys) < 14:
            row(m, wound(rng, mesh, rng.choice((0.0, 0.0, .4))), wide * rng.choice((.1, .25, .3, .4, .43)), "doors with needles in them")
            count += 1


def past_a_strip(m):
    """Two pieces of one hall with a strip between them that is kept: thicker than a hair, and thinner than two. Each lists the strip, and not the
    other piece. Far from the origin, below needles whose corners lie in the middle of the hall's side."""
    y, x, u, v = 1e5, -14.21275806427002, -17.208568572998047, -61.93513488769531
    some = [([(0., y - 64.), (0., y), (x, y), (v, y), (v, y - 64.)], [2, 3]), ([(0., y), (0., y + .03125), (u, y + .03125)], [2, 4]),
            ([(0., y), (u, y + .03125), (u, y)], [0, 1]), ([(u, y), (u, y + .03125), (-80., y + .03125), (-80., y)], [0, 4]),
            ([(-80., y + .03125), (0., y + .03125), (0., y + .046875)], [1, 3, 5]), ([(0., y + .046875), (-80., y + .046875), (-80., y + .03125)], [4, 7]),
            ([(0., y + .078125), (-80., y + .078125), (-80., y + .046875)], [7, 8, 9]), ([(0., y + .046875), (0., y + .078125), (-80., y + .046875)], [5, 6]),
            ([(x, y + .078125), (u, y + .1171875), (u, y + .078125)], [6, 9]), ([(-80., y + .078125), (u, y + .078125), (u, y + .1171875)], [6, 10]),
            ([(u, y + .1171875), (-80., y + .1171875), (-80., y + .078125)], [9, 11]),
            ([(0., y + .1171875), (0., y + 64.1171875), (-80., y + 64.1171875), (-80., y + .1171875), (v, y + .1171875)], [10])]
    for radius, turned in product((3.2, 2.0, 0.5), (0.0, 1.0)):
        mesh = wound(random.Random(3), made(*some), turned)
        for k, layer, cost in ((1, 1, INF), (2, 1, 1.0), (5, 1, 1.0), (8, 1, 1.0), (10, 0, INF), (11, 1, 1.0)):
            mesh.polys[k].layer, mesh.polys[k].cost = layer, cost
        row(m, mesh, radius, "past a strip that is kept")


def emit():
    m = G.Module("mesh_erode")
    small(m)
    halls(m, random.Random(2601))
    rows_of(m, random.Random(2602))
    fans(m, random.Random(2603))
    slivers(m, random.Random(2604))
    round_points(m, random.Random(2606))
    own_corners(m, random.Random(2605))
    not_quite(m, random.Random(2606))
    past_a_strip(m)
    return m
