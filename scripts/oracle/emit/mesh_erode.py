"""The golden module `mesh_erode`: a mesh without what an agent's radius takes from it (mesh.rs).

The answers are the model's (model/erode.py), which `sweep.py --only radius` holds to the truth: `eroded` and `odd_radii`. A row is a mesh as its
bytes, a radius, and the bytes of the mesh that is left. The meshes are those of the sweeps: halls with pillars, streets with doors half shut,
plans of rooms and what is baked from an outline, some of them moved to where f32 is coarse, turned so that no corner is quite on its line, or
with a hair between the corners that belong together; then lattices, and polygons that are none.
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
           ("a small room beside a large one, and far", rooms((999., 0., 1000., 1., [1]), (1000., 1.25 * s, 2000., 1., [0])))]
    for low in (-h / 2, 0.0):                                   # a sliver that turns over, or lies flat, once its corner is that of another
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
    x, y, far = -524288.0, 131072.0, 2.0 ** 24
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


def emit():
    m = G.Module("mesh_erode")
    small(m)
    halls(m, random.Random(2601))
    rows_of(m, random.Random(2602))
    fans(m, random.Random(2603))
    return m
