"""The sweeps of `triangulate`, `mesh`, `offmesh`, `smooth` and `corridor`: everything but an agent's radius, which `radius` has."""
import math
from fractions import Fraction as F
from itertools import product

import mpfr_ref as M
from model import mesh as model, plane as flat, smooth
from model.rules import EPSILON
from truth import mesh as truth, plane
from truth.exact import Roots, Wrong, distance, point, q, root

from . import HAIR, INF, NAN, needs, sweep

COSTS = {"unit": (1.0,), "mixed": (.25, .5, 1.0, 3.0), "roads": (.01, 1.0, 1.0), "walls": (1.0, 1.0, .5, INF), "tiny": (EPSILON, 1e-6, 1.0)}
# Where a mesh lies and how large its unit is.
FRAMES = ((0, 1), (0, 1), (0, 1), (100, 1), (1e4, 1), (1e6, 1), (0, 1e-2), (0, 1e-5), (0, 1e4))


# ── outlines and meshes ─────────────────────────────────────────────────────────────────────────────────────────────

def star(rng, n, size):
    turns = sorted(rng.random() for _ in range(n))
    return [(size * r * math.cos(t * math.tau), size * r * math.sin(t * math.tau)) for t in turns for r in [rng.uniform(.25, 1)]]


def staircase(rng, n):
    """Right angles, and vertices in the middle of straight sides."""
    out, x = [], 0
    for _ in range(n):
        y, wide = rng.randint(-3, 0), rng.randint(1, 3)
        out += [(x, y), (x + wide, y)]
        x += wide
    out += [(x, 4), *((k, 4) for k in range(x - 1, 0, -1) if rng.random() < .4), (0, 4)]
    return [p for k, p in enumerate(out) if p != out[k - 1]]


def comb(rng, n):
    """Teeth one unit wide, as deep as they like."""
    out = [(2 * n - 1, 0), (2 * n - 1, 1)]
    for k in range(n - 1, 0, -1):
        deep = rng.randint(2, 9)
        out += [(2 * k, 1), (2 * k, deep), (2 * k - 1, deep), (2 * k - 1, 1)]
    return [(0, 0), *out, (0, 1)]


def spiral(rng, n):
    """A band that winds inwards."""
    out, back, x, y = [], [], 0.0, 0.0
    for k in range(n):
        r, a = 3 + (n - k) * rng.uniform(.9, 1.1), k * .7
        out.append((r * math.cos(a), r * math.sin(a)))
        back.append(((r - .6) * math.cos(a), (r - .6) * math.sin(a)))
    return out + back[::-1]


def needle(rng, n):
    """Points an ulp or so beside a straight line, closed far away."""
    x = sorted(rng.uniform(0, 10) for _ in range(n))
    a, b = rng.uniform(-1, 1), rng.uniform(-3, 3)
    return [(u, a * u + b) for u in x] + [(rng.uniform(4, 6), a * 5 + b + 8)]


def outline(rng, frame=None):
    """A simple outline of f32 vertices, in either winding."""
    while True:
        make, n = rng.choice(((star, rng.randint(3, 12)), (staircase, rng.randint(1, 4)), (comb, rng.randint(2, 4)),
                              (spiral, rng.randint(4, 12)), (needle, rng.randint(2, 8))))
        far, size = frame or rng.choice(FRAMES)
        shift = (far * rng.choice((1, -1)), far * rng.choice((1, -1, 0)))
        points = make(rng, n, 5) if make is star else make(rng, n)
        points = [tuple(M.f32(c * size + s) for c, s in zip(p, shift)) for p in points]
        if plane.is_simple(exactly := [point(p) for p in points]) and plane.area2(exactly):
            k = rng.randrange(len(points))
            points = points[k:] + points[:k]
            return points[::-1] if rng.random() < .3 else points


def exact_polys(mesh):
    return [truth.Poly([point(v) for v in p.vertices], p.neighbors, INF if math.isnan(p.cost) else p.cost, p.layer) for p in mesh.polys]


def plan(rng, rules, frame=None):
    """Rooms of a random plan, as rectangles beside each other, joined where they share a side: with corners in the middle of sides,
    vertices in the middle of straight ones, and either winding."""
    w, h, owner, rooms = rng.randint(2, 6), rng.randint(2, 5), {}, []
    for x, y in product(range(w), range(h)):
        if (x, y) in owner or rng.random() < .15:
            continue
        a, b = rng.randint(1, 3), rng.randint(1, 3)
        cells = list(product(range(x, min(x + a, w)), range(y, min(y + b, h))))
        if any(c in owner for c in cells):
            cells = [(x, y)]
        owner.update(dict.fromkeys(cells, len(rooms)))
        rooms.append((x, y, max(c[0] for c in cells) + 1, max(c[1] for c in cells) + 1))
    far, size = frame or rng.choice(FRAMES)
    xs = [M.f32(far + size * (k + rng.choice((0, 0, rng.uniform(-.3, .3))))) for k in range(w + 1)]
    ys = [M.f32(-far + size * (k + rng.choice((0, 0, rng.uniform(-.3, .3))))) for k in range(h + 1)]
    mesh = model.NavMesh(rules)
    around = rng.random() < .3
    for k, (x0, y0, x1, y1) in enumerate(rooms):
        ring = [(x0, y0), *((x, y0) for x in range(x0 + 1, x1) if rng.random() < .3), (x1, y0),
                *((x1, y) for y in range(y0 + 1, y1) if rng.random() < .3), (x1, y1), (x0, y1)]
        ring = [(xs[x], ys[y]) for x, y in ring]
        mesh.add_poly(model.NavPoly(k, ring[::-1] if around or rng.random() < .1 else ring))
    for (x, y), k in owner.items():
        for d in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)):
            if d in owner and owner[d] != k and owner[d] not in mesh.polys[k].neighbors:
                mesh.polys[k].neighbors.append(owner[d])
    return mesh


def baked(rng, rules, frame=None):
    while True:
        mesh = model.NavMesh.bake(outline(rng, frame), rules)
        if mesh.polys:
            return mesh


def priced(rng, mesh, kind=None):
    """The mesh with random costs; some raised again, for the least one that is kept in step."""
    costs = COSTS[kind or rng.choice(list(COSTS))]
    for _ in range(rng.choice((1, 1, 2))):
        for k in range(len(mesh.polys)):
            mesh.set_poly_cost(k, M.f32(rng.choice(costs)))
    return mesh


def any_mesh(rng, rules, frame=None):
    return priced(rng, rng.choice((plan, baked))(rng, rules, frame))


def spot(rng, mesh, off=.08):
    """A point of a mesh: anywhere inside, on a vertex, in the middle of a side, or off the mesh."""
    poly = rng.choice(mesh.polys).vertices
    way = rng.random()
    if way < off:
        return tuple(M.f32(c + rng.uniform(-3, 3) * (abs(c - poly[0][0]) + 1)) for c in poly[0])
    if way < off + .2:
        return rng.choice(poly)
    k = rng.randrange(len(poly))
    if way < off + .3:
        return tuple(M.f32((a + b) / 2) for a, b in zip(poly[k], poly[k - 1]))
    weights = [rng.random() for _ in poly]
    return tuple(M.f32(sum(w * v[c] for w, v in zip(weights, poly)) / sum(weights)) for c in (0, 1))


def shown(mesh, *more):
    text = "; ".join(f"{p.id}:{[tuple(float(f'{c:.9g}') for c in v) for v in p.vertices]}→{p.neighbors}×{p.cost:.4g}" for p in mesh.polys)
    return f"{more} {text}"


# ── triangulation ───────────────────────────────────────────────────────────────────────────────────────────────────

def judge_parts(points, parts, whole=None):
    exact = [point(p) for p in points]
    plane.judge_parts(whole or plane.ccw(exact), [[exact[i] for i in part] for part in parts])


def judge_merge(points, parts, whole):
    judge_parts(points, parts, whole)
    plane.judge_joined([point(p) for p in points], parts)


@sweep(12)
def outlines(rng, rules, t):
    """Triangles, convex parts and their neighbours of every kind of simple outline, wherever it lies and however small it is."""
    for _ in range(45):
        frame = rng.choice(FRAMES)
        points = outline(rng, frame)
        says = f"{frame} {points}"
        ring = [p for p in points for _ in range(rng.choice((1, 1, 1, 1, 1, 2)))] + points[:rng.choice((0, 0, 1))]
        triangles = model.triangulate(ring, rules)
        t.judge("triangulate", says, judge, judge_triangles, ring, points, triangles)
        whole = plane.ccw([point(p) for p in points])
        parts = model.merge_convex(ring, triangles or [], rules)
        t.judge("merge_convex", says, judge, judge_merge, ring, parts, whole)
        mesh = model.NavMesh.bake(points, rules)
        t.judge("bake", says, judge, judge_bake, mesh, whole)


def judge(fn, *args):
    fn(*args)
    return 0


def judge_triangles(ring, points, triangles):
    if triangles is None:
        raise Wrong("a simple outline is refused")
    if len(triangles) != len(points) - 2:
        raise Wrong(f"{len(triangles)} triangles of {len(points)} vertices")
    judge_parts(ring, triangles, plane.ccw([point(p) for p in points]))


def judge_bake(mesh, whole):
    polys = exact_polys(mesh)
    plane.judge_parts(whole, [p.verts for p in polys])
    plane.judge_neighbours([p.verts for p in polys], [p.neighbors for p in polys])


@sweep(4)
def patches(rng, rules, t):
    """Triangles that also meet inside: squares cut in two or in four, and rings round a point. Merged, they stay convex and cover
    the same ground."""
    for _ in range(60):
        points, triangles = [], []

        def at(p):
            p = tuple(M.f32(c) for c in p)
            if p not in points:
                points.append(p)
            return points.index(p)
        if rng.random() < .5:
            for x, y in product(range(rng.randint(1, 3)), range(rng.randint(1, 3))):
                a, b, c, d = (at(v) for v in ((x, y), (x + 1, y), (x + 1, y + 1), (x, y + 1)))
                m = at((x + .5, y + .5)) if rng.random() < .4 else None
                triangles += [(a, b, m), (b, c, m), (c, d, m), (d, a, m)] if m is not None else rng.choice(
                    ([(a, b, c), (a, c, d)], [(a, b, d), (b, c, d)]))
        else:
            n = rng.randint(3, 9)
            ring = [at((M.f32(4 * math.cos(k * math.tau / n)), M.f32(4 * math.sin(k * math.tau / n)))) for k in range(n)]
            triangles = [(a, b, at((0, 0))) for a, b in zip(ring, ring[1:] + ring[:1])]
        rng.shuffle(triangles)
        exact = [point(p) for p in points]
        parts = model.merge_convex(points, triangles, rules)

        def ground():
            polys = [[exact[i] for i in part] for part in parts]
            if any(not plane.is_convex(p) for p in polys):
                raise Wrong(f"not convex: {parts}")
            if any(not plane.apart(p, r) for k, p in enumerate(polys) for r in polys[:k]):
                raise Wrong("overlap")
            if sum(map(plane.area2, polys)) != sum(plane.area2([exact[i] for i in tri]) for tri in triangles):
                raise Wrong("another area")
            plane.judge_joined(exact, parts)
        t.judge("merge_convex, points inside", f"{points} {triangles}", judge, ground)


@sweep(6)
def tangled(rng, rules, t):
    """Outlines that may touch or cross themselves, or lie on one line. What is refused is not simple; what is not has triangles that all
    run counter-clockwise and add up to the outline's area, and convex parts that do."""
    for _ in range(900):
        n, side = rng.randint(3, 9), rng.choice((2, 3, 3, 4, 6))
        points = [(float(rng.randint(0, side)), float(rng.randint(0, side) if rng.random() < .95 else 0)) for _ in range(n)]
        if rng.random() < .4:                                   # one that is simple at first, with a vertex pulled somewhere else
            points = [tuple(float(round(c)) for c in p) for p in outline(rng, (0, 1))]
            points[rng.randrange(len(points))] = rng.choice(points)
        ring = [p for k, p in enumerate(points) if p != points[k - 1]]
        exact = [point(p) for p in ring]

        def whole():
            got = model.triangulate(points, rules)
            level = len(ring) < 3 or all(plane.orient(exact[0], exact[1], p) == 0 for p in exact)
            if got is None:
                if level or plane.is_simple(exact) and plane.area2(exact):
                    raise Wrong("refused")
                return
            if level or not got:
                if got or not level:
                    raise Wrong(f"{got}")
                return
            sizes = [plane.area2([point(points[i]) for i in tri]) for tri in got]
            if len(got) != len(ring) - 2 or min(sizes) <= 0:
                raise Wrong(f"{got}, with areas {[float(a) for a in sizes]}")
            if sum(sizes) != abs(plane.area2(exact)):
                raise Wrong(f"{got} cover {float(sum(sizes))}, not {float(abs(plane.area2(exact)))}")
        t.judge("triangulate, tangled", f"{points}", judge, whole)

        def parts():
            polys = [[exact_of[i] for i in part] for part in model.merge_convex(points, model.triangulate(points, rules) or [], rules)]
            if any(not plane.is_convex(p) for p in polys):
                raise Wrong(f"not convex: {polys}")
            if polys and sum(map(plane.area2, polys)) != abs(plane.area2(exact)):
                raise Wrong("another area")
        exact_of = [point(p) for p in points]
        t.judge("merge_convex, tangled", f"{points}", judge, parts)


@sweep(4)
def heaps(rng, rules, t):
    """Triangles thrown on a heap: they overlap, or lie on the same side of an edge; some have no area, and some name a vertex twice. What is
    merged is convex, and the sum of the areas is as it was. In one heap of five some run clockwise, and the sum says nothing."""
    for _ in range(1500):
        points = [(float(rng.randint(0, 4)), float(rng.randint(0, 4))) for _ in range(rng.randint(4, 7))]
        exact = [point(p) for p in points]
        triangles, any_way = [], rng.random() < .2
        for _ in range(rng.randint(2, 7)):
            tri = rng.sample(range(len(points)), 3) if rng.random() < .97 else rng.choices(range(len(points)), k=3)
            if plane.orient(*(exact[i] for i in tri)) < 0 and not (any_way and rng.random() < .5):
                tri.reverse()
            triangles.append(tuple(tri))

        def ground():
            parts = [[exact[i] for i in part] for part in model.merge_convex(points, triangles, rules)]
            if any(len(p) > 3 and not plane.is_convex(p) for p in parts):
                raise Wrong(f"not convex: {parts}")
            if not any_way and sum(map(plane.area2, parts)) != sum(plane.area2([exact[i] for i in tri]) for tri in triangles):
                raise Wrong("another area")
        t.judge("merge_convex, on a heap", f"{points} {triangles}", judge, ground)


# ── points ──────────────────────────────────────────────────────────────────────────────────────────────────────────

def ulp(x):
    x = abs(M.f32(x))
    return flat.next32(x, True) - x


@sweep(12)
def spots(rng, rules, t):
    """What holds a point, the mesh's nearest point to it, and the end of a ray."""
    for _ in range(35):
        mesh = any_mesh(rng, rules)
        polys, says = [p.verts for p in exact_polys(mesh)], shown(mesh)
        for _ in range(12):
            p = spot(rng, mesh, .4)
            if rng.random() < .3:                               # a hair beside a side
                verts = rng.choice(mesh.polys).vertices
                k, w = rng.randrange(len(verts)), rng.random()
                p = tuple(M.f32(a + w * (b - a)) for a, b in zip(verts[k], verts[k - 1]))
            want = next((i for i, v in enumerate(polys) if plane.contains(v, point(p))), None)
            got = mesh.find_poly_at(p)
            t.add("find_poly_at", wrong="" if got == want else f"{got}, not {want}", says=f"{p} {says}")
            t.judge("closest_point", f"{p} {says}", judge, judge_closest, polys, p, mesh.closest_point(p))
            far = tuple(rng.choice((c, 1e20, -3e38, INF, -INF, NAN)) for c in p)
            far = tuple(map(M.f32, far))
            if all(map(math.isfinite, far)):
                t.judge("closest_point, far away", f"{far} {says}", judge, judge_closest, polys, far, mesh.closest_point(far))
            else:
                nowhere = mesh.closest_point(far) is None and mesh.raycast(far, (1.0, 0.0)) is None and mesh.raycast(p, far) is None
                t.add("no point, no direction", wrong="" if nowhere else f"{mesh.closest_point(far)}", says=f"{far} {says}")
            d = tuple(M.f32(rng.choice((0, 1, -1, rng.uniform(-1, 1))) * rng.choice((1, 1, 1e-12, 1e20))) for _ in range(2))
            if rng.random() < .4:                               # straight at a vertex
                v = rng.choice(rng.choice(mesh.polys).vertices)
                d = tuple(M.f32(a - b) for a, b in zip(v, p))
            t.judge("raycast", f"{p} {d} {says}", judge, judge_ray, polys, p, d, mesh.raycast(p, d))


def turned(rng, rules):
    """A room that was turned in f32 by one, two or three right angles, so that a wall at zero is not quite level or upright. Half of them have
    a larger room round them, whose walls a ray goes on to that has lost the first."""
    w, h = (rng.choice((1.0, 5.0, 7.5, 10.0, 50.0, M.f32(rng.uniform(.1, 60)))) for _ in range(2))
    angle, (x0, y0) = rng.randint(1, 3) * math.pi / 2, rng.choice(((0, 0), (w, 0), (w, h), (0, h), (w / 2, h / 2)))
    c, s = M.f32(math.cos(angle)), M.f32(math.sin(angle))
    mesh = model.NavMesh(rules)
    for k, by in enumerate((0, 20)[:rng.randint(1, 2)]):
        ring = ((-by, -by), (w + by, -by), (w + by, h + by), (-by, h + by))
        mesh.add_poly(model.NavPoly(k, [(M.f32(c * (x - x0) - s * (y - y0)), M.f32(s * (x - x0) + c * (y - y0))) for x, y in ring]))
    return mesh


def slanted(rng, rules):
    """A square room on a slope of 1 in a power of two, whose corner at zero is a hair off it. The f32 points of a line through zero that is as
    steep lie so near to the two walls there that f64 puts the point where a ray meets such a wall right at its start."""
    w, hair = M.f32(rng.choice((1.0, 8.0, rng.uniform(.1, 60))) * rng.choice((1, -1))), 2.0 ** -rng.randint(40, 70)
    h = w * rng.choice((1, -1)) * 2.0 ** rng.randint(-2, 2)
    mesh = model.NavMesh(rules)
    mesh.add_poly(model.NavPoly(0, [(hair * rng.randint(-1, 1), hair * rng.randint(-1, 1)), (w, h), (M.f32(w - h), M.f32(h + w)), (-h, w)]))
    if rng.random() < .5:
        mesh.add_poly(model.NavPoly(1, [(-999.0, -999.0), (999.0, -999.0), (999.0, 999.0), (-999.0, 999.0)]))
    return mesh


def from_a_wall(rng, mesh):
    """A ray that starts on a wall of the first room, or a hair before it or behind, for its start is an f32 point: the nearest one, or one that
    the room holds. It leads anywhere, or to a corner across from that wall."""
    v, k, part = mesh.polys[0].vertices, rng.randrange(4), rng.random()
    p = tuple(a + part * (b - a) for a, b in zip(v[k], v[k - 1]))
    p = flat.placed(p, v) if rng.random() < .5 else tuple(map(M.f32, p))
    if rng.random() < .8:
        return p, tuple(M.f32(rng.uniform(-1, 1)) for _ in range(2))
    return p, tuple(M.f32(a - b) for a, b in zip(v[k - rng.randint(2, 3)], p))


@sweep(4)
def beside_walls(rng, rules, t):
    """The first wall that a ray meets is the one that it starts a hair before."""
    for case in range(330):
        mesh = (turned, turned, slanted)[case % 3](rng, rules)
        polys, says = [p.verts for p in exact_polys(mesh)], shown(mesh)
        for _ in range(12):
            p, d = from_a_wall(rng, mesh)
            t.judge("raycast, from beside a wall", f"{p} {d} {says}", judge, judge_ray, polys, p, d, mesh.raycast(p, d))


def on_a_board(rng, rules):
    """Rooms of a board that was turned about one of their corners, which lies at zero or a hair off it; how large they are; and rays from
    hit to hit, each along some wall."""
    size, turn, hair = rng.choice((1.0, 10.0, 12.5, 100.0)), rng.choice((math.pi / 4, math.pi / 3, rng.uniform(0, math.tau))), rng.choice((0, 2.0 ** -rng.randint(20, 60)))
    c, s, (x, y) = size * math.cos(turn), size * math.sin(turn), (hair * rng.uniform(-1, 1) for _ in range(2))
    mesh, rays = model.NavMesh(rules), []
    for i, j in rng.sample(list(product(range(-3, 3), range(-1, 1))), rng.randint(2, 12)):
        ring = [(M.f32(c * u - s * v + x), M.f32(s * u + c * v + y)) for u, v in ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))]
        mesh.add_poly(model.NavPoly(len(mesh.polys), ring))
    p = None
    while len(rays) < 12:
        p, ring, k = p or rng.choice(rng.choice(mesh.polys).vertices), rng.choice(mesh.polys).vertices, rng.randrange(4)
        rays.append((p, tuple(M.f32(b - a) for a, b in zip(ring[k - 1], ring[k]))))
        p = mesh.raycast(*rays[-1])
    return mesh, size, rays


def past_zero(rng, rules):
    """A room of whole numbers with a wall on a line through zero, before it, behind it or round it, and maybe a room on the other side of that
    wall and one round them all; how large the first is; and rays along the wall, from f32 points of its line near zero or from a hair beside
    it. f64 puts the ends of the wall now on one side of such a ray, now on the other."""
    p, q, low, wide = rng.randint(1, 99), rng.randint(-99, 99), rng.randint(-99, 60), rng.randint(1, 60)
    high, size = low + rng.randint(1, 60), max(abs(p), abs(q)) * wide
    a, b, mesh = (low * p, low * q), (high * p, high * q), model.NavMesh(rules)
    rooms = [(a, b, (b[0] - wide * q, b[1] + wide * p), (a[0] - wide * q, a[1] + wide * p)), (b, a, (a[0] + wide * q, a[1] - wide * p), (b[0] + wide * q, b[1] - wide * p)),
             ((-20000, -20000), (20000, -20000), (20000, 20000), (-20000, 20000))]
    for ring in rooms[:1] + [r for r in rooms[1:] if rng.random() < .5]:
        mesh.add_poly(model.NavPoly(len(mesh.polys), [tuple(map(float, v)) for v in ring]))
    rays = []
    for _ in range(12):
        many, part, hair = rng.choice((1, -1)) * rng.randint(1, 5), rng.uniform(-1, 1) * 2.0 ** -rng.randint(8, 40), rng.choice((0, 2.0 ** -rng.randint(36, 48)))
        rays.append((tuple(M.f32(part * c + hair * rng.uniform(-1, 1)) for c in (p, q)), (float(many * p), float(many * q))))
    return mesh, size, rays


def cut_across(rng, rules):
    """Squares that were turned by one, two or three right angles about a corner that lies at zero or a hair off it, each cut in two along a
    diagonal; how large they are; and rays along the walls and the diagonals, both ways, from their middle or from anywhere on them. The turn
    leaves the ends of a diagonal so little off its line that f64 has a ray along it cross it, now ahead of the start and now behind."""
    size, turn, hair = rng.choice((1.0, 3.0, 10.0, 12.5, 100.0)), rng.randint(1, 3) * math.pi / 2, rng.choice((0, 0, 2.0 ** -rng.randint(20, 60)))
    c, s, (x, y) = size * math.cos(turn), size * math.sin(turn), (hair * rng.uniform(-1, 1) for _ in range(2))
    mesh, rays = model.NavMesh(rules), []
    for i, j in rng.sample(list(product(range(-2, 2), repeat=2)), rng.randint(1, 6)):
        ring = [(M.f32(c * u - s * v + x), M.f32(s * u + c * v + y)) for u, v in ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))]
        k = rng.randrange(2)
        for part in (ring[k:k + 3], ring[k + 2:] + ring[:k + 1]):
            mesh.add_poly(model.NavPoly(len(mesh.polys), part))
    while len(rays) < 12:
        ring, k, part = rng.choice(mesh.polys).vertices, rng.randrange(3), rng.choice((.5, rng.randint(1, 63) / 64, rng.random()))
        a, b = rng.sample((ring[k - 1], ring[k]), 2)
        rays.append((tuple(M.f32(p + part * (r - p)) for p, r in zip(a, b)), tuple(M.f32(r - p) for p, r in zip(a, b))))
    return mesh, size, rays


def judge_along(polys, o, d, got):
    """A ray that runs along a wall, or all but along it: which wall f64 has it meet, and where, may turn on rounding. But it ends nowhere behind
    its start, but for the rounding of the point to f32, and one from inside a room meets something when f64 has corners of the room on both
    sides of it."""
    (x, y), (u, v) = point(o), point(d)
    if got:
        along, near = (q(got[0]) - x) * u + (q(got[1]) - y) * v, q(max(map(abs, got))) / 2 ** 23
        if along < 0 and along ** 2 > near ** 2 * (u * u + v * v):
            raise Wrong(f"{got} is behind the start")
        return
    for ring in polys:
        sides = [d[0] * (float(b) - o[1]) - d[1] * (float(a) - o[0]) for a, b in ring]
        if min(sides) < 0 < max(sides) and plane.place(ring, (x, y)) == 1:
            raise Wrong("nothing is met from inside a room")


@sweep(4)
def along_walls(rng, rules, t):
    """What a ray along a wall must hold however f64 rounds; and how many are not where they should be, without a limit."""
    for make in (on_a_board, past_zero) * 165 + (cut_across,) * 165:
        mesh, size, rays = make(rng, rules)
        polys, says = [p.verts for p in exact_polys(mesh)], shown(mesh)
        for p, d in rays:
            got, along = mesh.raycast(p, d), plane.ray_hit(polys, point(p), point(d))
            t.judge(f"raycast along a wall, {make.__name__}", f"{p} {d} {says}", judge, judge_along, polys, p, d, got)
            off = (got is None) != (along is None) or got and any(abs(q(g) - a - along * b) > q(size) / 10000 for g, a, b in zip(got, point(p), point(d)))
            t.add(f"... ends elsewhere, {make.__name__}", bool(off), None)
            if any(plane.place(ring, point(p)) == 1 for ring in polys):
                t.add("... from inside a room, meets nothing", got is None, None)


@sweep(4)
def far_beside(rng, rules, t):
    """A point level with a plan of rooms, however far away: the nearest point of the mesh is level with it, and a partial path ends
    in a room that has it."""
    for _ in range(60):
        mesh = priced(rng, plan(rng, rules), "unit")
        polys = [p.verts for p in exact_polys(mesh)]
        p, k = list(spot(rng, mesh, 0)), rng.randrange(2)
        p[k] = M.f32(rng.choice((1, -1)) * 10.0 ** rng.randint(3, 38) * (1 + abs(p[k])) ** rng.choice((0, 0, .1)))
        p = tuple(p)
        if not math.isfinite(p[k]) or mesh.find_poly_at(p) is not None:
            continue
        got, (_, near) = mesh.closest_point(p), plane.nearest_points(polys, point(p))
        t.add("closest_point, level with it", wrong="" if got and point(got) in near else f"{got}, not {[tuple(map(float, v)) for v in near]}",
              says=f"{p} {shown(mesh)}")
        a = spot(rng, mesh, 0)
        t.judge("find_path_partial, level with it", f"{a} {p} {shown(mesh)}", truth.judge_partial, mesh.find_path_partial(a, p), exact_polys(mesh),
                point(a), point(p))


def judge_nearest(rng, mesh, p, t, label):
    """The nearest point of a mesh to p, and where a partial path to p ends, from anywhere on the mesh."""
    polys, says = exact_polys(mesh), f"{p} {shown(mesh)}"
    t.judge(f"closest_point, {label}", says, judge, judge_closest, [v.verts for v in polys], p, mesh.closest_point(p))
    a = spot(rng, mesh, 0)
    t.judge(f"find_path_partial, {label}", f"{a} {says}", truth.judge_partial, mesh.find_path_partial(a, p), polys, point(a), point(p))


def square_to_a_side(rng, rules, n):
    """`n` times a mesh and a point square to a slanted side of it, from beside the mesh to as far away as an f32 can be. The corners are eighths, whose
    products f64 mostly holds, or have all the digits of an f32. Some are of a triangle with a side that runs as two small whole numbers do: only to
    such a one an f32 point can be square from any distance, and there f64 has no digit left for the place. A mesh whose nearest place has a coordinate
    close to 0 is left out: from far away that is as good as 2⁻³⁰ of the side, and not as an f32 there."""
    while n:
        way, far = rng.randrange(4), rng.choice((1, -1)) * 2.0 ** rng.randint(0, 120)
        if way == 0:
            (u, v), a, turn = (rng.randint(1, 4) / 4 for _ in range(2)), tuple(-rng.randrange(1, 2 ** 24) / 2 ** 24 for _ in range(2)), rng.choice(TURNS)
            wide, p = rng.uniform(.5, 2), turn(abs(far) * v, -abs(far) * u)
            ring = [turn(*map(M.f32, c)) for c in (a, (a[0] + u, a[1] + v), (a[0] + u * rng.random() - wide * v, a[1] + v * rng.random() + wide * u))]
        else:
            ring = [tuple(M.f32(c) if way == 1 else round(c * 8) / 8 for c in v) for v in star(rng, rng.randint(3, 9), 5)]
        if not plane.is_simple(exactly := [point(v) for v in ring]) or not plane.area2(exactly):
            continue
        mesh = priced(rng, model.NavMesh.bake(ring, rules), "unit")
        if way:
            verts = rng.choice(mesh.polys).vertices
            k, w = rng.randrange(len(verts)), rng.random()
            a, b = verts[k], verts[k - 1]
            p = M.f32(a[0] + w * (b[0] - a[0]) + far * (b[1] - a[1])), M.f32(a[1] + w * (b[1] - a[1]) - far * (b[0] - a[0]))
        if way < 2 and any(0 < abs(c) < 1 / 16 for at in plane.nearest_points([v.verts for v in exact_polys(mesh)], point(p))[1] for c in at):
            continue
        if mesh.find_poly_at(p) is None:
            yield mesh, p
            n -= 1


TURNS = (lambda x, y: (x, y), lambda x, y: (-x, -y), lambda x, y: (-y, x), lambda x, y: (y, -x), lambda x, y: (y, x), lambda x, y: (-y, -x), lambda x, y: (-x, y),
         lambda x, y: (x, -y))


# Two squares on their tips. Seen from far away along the diagonal both begin on one line square to the way, and the second's upper corner is the nearest.
TIPS = ([(100005, 14), (100006, 15), (100005, 16), (100004, 15)], [(100002, 17), (100003, 18), (100002, 19), (100001, 18)])


def as_near_as_each_other(rng, rules, n):
    """`n` times a mesh and a point that is as near to some of its polygons as to each other, exactly: they are one polygon, turned and mirrored about
    the point, or mirrored about a line that leads to a point far away. A corner of some is moved by a step of f32. All are joined by way of
    one that is farther off."""
    while n:
        base, far = [(rng.randint(-12, 12), rng.randint(-12, 12)) for _ in range(rng.choice((3, 3, 4)))], rng.random() < .2
        unit, at = rng.choice((1.0, .25, 2.0 ** -20)), rng.choice(((0, 0), (0, 0), (1000, -77), (40000, 40000), (3, 1000000)))
        turns, p = [TURNS[0], *rng.sample(TURNS[1:], rng.randint(1, 3))], tuple(M.f32(o * unit) for o in at)
        if far:
            at, turns, p = (0, 0), [TURNS[0], TURNS[4]], (rng.choice((1.0, -1.0)) * 2.0 ** rng.randint(6, 120),) * 2
        rng.shuffle(turns)
        rings = [[tuple((c + o) * unit for c, o in zip(turn(*v), at)) for v in base] for turn in turns]
        rings.append([tuple((c + o) * unit for c, o in zip(v, at)) for v in ((90, 90), (95, 90), (95, 95), (90, 95))])
        mesh, last = model.NavMesh(rules), len(turns)
        for k, ring in enumerate(rings):
            ring = [tuple(map(M.f32, v)) for v in ring]
            if k < last and rng.random() < .15:
                j, c = rng.randrange(len(ring)), rng.randrange(2)
                ring[j] = tuple(flat.next32(x, rng.random() < .5) if i == c else x for i, x in enumerate(ring[j]))
            mesh.add_poly(model.NavPoly(k, ring, [last] if k < last else list(range(last)), rng.choice((1.0, 1.0, .5, 3.0))))
        if all(plane.is_convex(plane.ccw([point(v) for v in r.vertices])) for r in mesh.polys) and mesh.find_poly_at(p) is None:
            yield mesh, p
            n -= 1


@sweep(4)
def far_square(rng, rules, t):
    """A point square to a slanted side, however far away: the side's nearest point lies between its ends. f64 has no digits left for the corners
    there, so only an exact answer tells the place."""
    for mesh, p in square_to_a_side(rng, rules, 220):
        judge_nearest(rng, mesh, p, t, "square to a side")


@sweep(4)
def as_near(rng, rules, t):
    """Of polygons that are as near as each other the first has the nearest point, and a partial path ends in the one that is cheapest to reach.
    One that is nearer by a step of f32 is nearer."""
    for mesh, p in as_near_as_each_other(rng, rules, 400):
        judge_nearest(rng, mesh, p, t, "as near")


@sweep(4)
def middles(rng, rules, t):
    """A polygon's centroid, as it is returned: the f32 nearest its area's. And the distance of two of them, which a search adds up:
    as good far from the origin as near it. Two ways 10⁻¹¹ apart in cost are decided by that."""
    for _ in range(40):
        polys = any_mesh(rng, rules).polys
        for p, r in zip(polys, polys[1:]):
            got = flat.between(flat.middle(p.vertices, rules), flat.middle(r.vertices, rules), rules.e)
            want = distance(*(plane.centroid([point(v) for v in s.vertices]) for s in (p, r)))
            wide = max(max(x) - min(x) for x in zip(*p.vertices, *r.vertices))
            off = abs(got - float(want)) / max(float(want), wide)
            t.close("distance of two centroids", off, HAIR, f"{got}", f"{p.vertices} {r.vertices}")
        for poly in polys:
            got = flat.centroid(poly.vertices, rules)
            want = plane.centroid([point(v) for v in poly.vertices])
            noise = max(abs(c) for v in poly.vertices for c in v) * q(HAIR)
            off = [abs(a - b) for a, b in zip(point(got), want)]
            t.close("centroid", max(off), noise, f"{got}, not {tuple(map(float, want))}", f"{poly.vertices}")


@sweep(4)
def scales(rng, rules, t):
    """Triangles and quads whose vertices lie from 2⁻⁴⁰ to 2²⁰ from the origin, and points on their sides or a hair beside them."""
    def far():
        return M.f32(math.ldexp(rng.choice((1, -1)) * rng.choice((1.0, 1.5, rng.uniform(1, 2))), rng.choice((-40, 20, rng.randint(-40, 20)))))
    for _ in range(400):
        points = [(far(), far()) for _ in range(rng.choice((3, 3, 4)))]
        exact = [point(p) for p in points]
        if not plane.is_simple(exact) or not plane.area2(exact):
            continue
        t.judge("triangulate, mixed scales", f"{points}", judge, judge_triangles, points, points, model.triangulate(points, rules))
        if len(points) == 3:
            mesh = model.NavMesh(rules)
            mesh.add_poly(model.NavPoly(0, points))
            k = rng.randrange(3)
            for p in ((far(), far()), tuple(M.f32((a + b) / 2) for a, b in zip(points[k], points[k - 1])), tuple(-c for c in points[k])):
                got, want = mesh.find_poly_at(p) is not None, plane.contains(exact, point(p))
                t.add("find_poly_at, mixed scales", wrong="" if got == want else f"{got}, not {want}", says=f"{p} {points}")


def judge_closest(polys, p, got):
    if got is None or not all(map(math.isfinite, got)):
        raise Wrong(f"{got} for the nearest point")
    least, _ = plane.nearest_points(polys, point(p))
    if not any(plane.contains(v, point(got)) for v in polys):
        # A corner sharper than an f32 can fill holds none of the nine points about the one wanted.
        if all(plane.nearest_points(polys, point(c))[0] for c in nine(got, polys)):
            return
        raise Wrong(f"{got} is not on the mesh")
    if distance(point(p), point(got)) > root(least) + q(3 * max(map(ulp, got))):
        raise Wrong(f"{got} is {float(distance(point(p), point(got))):.9g} away, the nearest {float(root(least)):.9g}")
    # From far away every point of a mesh is about as far as any other, so the place itself is asked for too. Of polygons that are as near as
    # each other it is the first one's. What is given is the f32 point nearest to it, or one of the eight beside that.
    first = next(v for v in polys if plane.point_gap2(point(p), v) == least)
    _, (at,) = plane.nearest_points([first], point(p))
    room = max(abs(c) for v in first for c in v) / 2 ** 46
    if any(abs(q(c) - a) > 2 * max(q(ulp(c)), room) for c, a in zip(got, at)):
        raise Wrong(f"{got}, where {tuple(map(float, at))} is nearest")


def beside(p, polys):
    """For each coordinate of an f32 point the ones a step to either side. A step is one of f32, but at least 2⁻⁴⁶ of the largest coordinate
    of the polygons, which is more than f64 is off by."""
    room = max(abs(c) for v in polys for x in v for c in x) / 2 ** 46
    return [(min(flat.next32(c, False), M.f32(float(q(c) - room))), c, max(flat.next32(c, True), M.f32(float(q(c) + room)))) if abs(c) < 1e38 else (c,)
            for c in p]


def nine(p, polys):
    return list(product(*beside(p, polys)))


def judge_ray(polys, o, d, got):
    want = None if d == (0.0, 0.0) else plane.ray_hit(polys, point(o), point(d))
    if (got is None) != (want is None):
        raise Wrong(f"{got}, where {want and [float(a + want * b) for a, b in zip(point(o), point(d))]} is right")
    if got:
        hit = tuple(a + want * b for a, b in zip(point(o), point(d)))
        noise = max(abs(c) for p in (hit, point(o), *(v for r in polys for v in r)) for c in p) * q(HAIR)
        if any(abs(a - b) > q(ulp(float(b))) / 2 + noise for a, b in zip(point(got), hit)):
            raise Wrong(f"{got} is {float(max(abs(a - b) for a, b in zip(point(got), hit))):.3g} off")


@sweep(4)
def chances(rng, rules, t):
    """A random point lies on the mesh, and as many as its share of the area on either side of a line."""
    for _ in range(9):
        mesh = any_mesh(rng, rules)
        polys, says = [p.verts for p in exact_polys(mesh)], shown(mesh)
        for _ in range(40):
            r = [rng.choice((0.0, 1 - 2.0 ** -24, .5, M.f32(rng.random() * (1 - 2 ** -24)))) for _ in range(3)]
            got = mesh.random_point(*r)
            on = got is not None and any(plane.contains(v, point(got)) for v in polys)
            if got and not on and all(plane.nearest_points(polys, point(c))[0] for c in nine(got, polys)):
                on = True                                       # a needle's tip
            t.add("random_point, on the mesh", wrong="" if on else f"{got} for {r}", says=says)
        ring = at_zero(rng)
        alone = model.NavMesh(rules)
        alone.add_poly(model.NavPoly(0, ring))
        for r in on_a_side(rng, 1024):
            got = alone.random_point(*r)
            t.add("random_point, on a side at zero", wrong="" if plane.contains([point(c) for c in ring], point(got)) else f"{got} for {r}", says=f"{ring}")
        n = 4096
        points = [mesh.random_point(M.f32((k + .5) / n), radical(k, 2), radical(k, 3)) for k in range(n)]
        whole = sum(abs(plane.area2(v)) for v in polys)
        for axis, part in product((0, 1), range(1, 8)):
            lo, hi = (f(p[axis] for v in polys for p in v) for f in (min, max))
            cut = lo + (hi - lo) * F(part, 8)
            share = float(sum(below(v, axis, cut) for v in polys) / whole)
            got = sum((p[axis] < cut) + (p[axis] <= cut) for p in points if p) / (2 * n)      # one on the cut lies on both sides
            t.add("random_point, evenly spread", wrong="" if abs(got - share) < .02 else f"{got:.3f} below {float(cut)}, not {share:.3f}", says=says)


def folded_ring(rng):
    """A ring that runs to its last corner and back the same way, or a thin polygon that f32 may have folded up, or a triangle as thin as f32 has
    them, whose sum is as small as what rounding leaves; from any corner on."""
    far, way = rng.choice((0, 0, 1e4, 1e6)), rng.random()
    a, b, *more = ([s * far + rng.uniform(-9, 9) for s in (1, -1)] for _ in range(rng.randint(2, 6)))
    if way < .1:
        n = 2 ** 24 - rng.randint(1, 9)
        ring = [(0, 0), (n, n - 1), (n - 1, n - 2)][::rng.choice((1, -1))]
    elif way < .6:
        ring = [a, *more, b, *more[::-1]]
    else:
        n, thin = rng.randint(3, 9), 2.0 ** -rng.randint(6, 40)
        turns, off = [math.tau * k / n for k in range(n)], [rng.uniform(-9, 9) * thin for _ in range(2)]
        ring = [[u + math.cos(t) * (v - u) + math.sin(t) * o for u, v, o in zip(a, b, off)] for t in turns]
    k = rng.randrange(len(ring))
    return [tuple(map(M.f32, p)) for p in ring[k:] + ring[:k]]


@sweep(4)
def folded_flat(rng, rules, t):
    """A polygon without area gets no random point: there is none, or it is on the other ground there is. A convex one with an area gets some,
    however thin it is."""
    for _ in range(700):
        ring = folded_ring(rng)
        exact, r = [point(v) for v in ring], [M.f32(rng.random()) for _ in range(3)]
        mesh = model.NavMesh(rules)
        mesh.add_poly(model.NavPoly(0, ring))
        got = mesh.random_point(*r)
        if plane.is_convex(exact) or plane.is_convex(exact[::-1]):
            t.add("random_point on a thin polygon", wrong="" if got else "none", says=f"{ring}")
        if plane.area2(exact):
            continue
        t.add("random_point on no area", wrong=f"{got} for {r}" if got else "", says=f"{ring}")
        x, y = ring[0]
        mesh.add_poly(model.NavPoly(1, [(x, y), (M.f32(x + 8), y), (M.f32(x + 8), M.f32(y + 8)), (x, M.f32(y + 8))]))
        for _ in range(4):
            got = mesh.random_point(*(M.f32(rng.random()) for _ in range(3)))
            t.add("random_point beside no area", wrong="" if got and plane.contains([point(v) for v in mesh.polys[1].vertices], point(got)) else f"{got}",
                  says=f"{mesh.polys[1].vertices} {ring}")


def at_zero(rng):
    """A rectangle with a side or two on the axes, from any corner on."""
    w, h = (M.f32(rng.uniform(.1, 9)) for _ in range(2))
    x, y = rng.choice(((0.0, 0.0), (-w, 0.0), (0.0, -h), (-w, -h), (0.0, 1.0), (1.0, -h)))
    ring = [tuple(map(M.f32, c)) for c in ((x, y), (x + w, y), (x + w, y + h), (x, y + h))]
    k = rng.randrange(4)
    return ring[k:] + ring[:k]


def on_a_side(rng, n):
    """Numbers for random points of a rectangle that come to lie on the side opposite its first corner, or beside that."""
    for _ in range(30):
        k = rng.randint(n // 2, n - 1)
        yield (.5, k / n, 2 - 2 * k / n)
        yield (.5, k / n / 2, 1 - k / n)


def radical(k, base):
    x, f = 0.0, 1.0
    while k:
        f /= base
        x += f * (k % base)
        k //= base
    return M.f32(min(x, 1 - 2.0 ** -24))


def below(verts, axis, cut):
    """Twice the area of the part of a convex polygon with a coordinate below a value."""
    out = []
    for a, b in plane.edges(verts):
        if a[axis] <= cut:
            out.append(a)
        if (a[axis] < cut < b[axis]) or (b[axis] < cut < a[axis]):
            w = (cut - a[axis]) / (b[axis] - a[axis])
            out.append(tuple(u + w * (v - u) for u, v in zip(a, b)))
    return abs(plane.area2(out)) if len(out) > 2 else F(0)


# ── searches ────────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(16)
def mesh_paths(rng, rules, t):
    """Every search of a mesh, from and to points inside polygons, on their borders and off the mesh."""
    for _ in range(26):
        mesh = any_mesh(rng, rules)
        n, polys = len(mesh.polys), None
        for p in mesh.polys:
            p.layer = rng.randrange(3)
            rng.shuffle(p.neighbors)
        if rng.random() < .15:
            rng.choice(mesh.polys).neighbors.clear()
        if rng.random() < .2:                                   # as only a file and add_poly can bring it in
            rng.choice(mesh.polys).cost = mesh.min_cost = -1.0
        polys = exact_polys(mesh)
        least = min(p.cost for p in mesh.polys)
        t.add("the least cost of a mesh", wrong="" if mesh.min_cost == least else f"{mesh.min_cost}, not {least}", says=shown(mesh))
        for _ in range(3):
            a, b = spot(rng, mesh), spot(rng, mesh)
            ea, eb, says = point(a), point(b), shown(mesh, a, b)

            def ask(name, path, **how):
                t.judge(name, says, lambda: truth.judge_between(path, polys, ea, eb, **how))
            ask("find_path", mesh.find_path(a, b))
            factor = {k: M.f32(rng.choice((.05, .5, 1.0, 4.0, 0.0, -1.0, -9.0, INF))) for k in range(n) if rng.random() < .5}
            ask("find_path_with_costs", mesh.find_path_with_costs(a, b, factor), multiplier=lambda i: factor.get(i, 1.0))
            shut = {k for k in range(n) if rng.random() < .15}
            only = {k for k in range(n) if rng.random() < .8} if rng.random() < .5 else set()
            ask("find_path_filtered", mesh.find_path_filtered(a, b, shut, only), allowed=lambda i: i not in shut and (not only or i in only))
            layers = rng.sample(range(3), rng.randint(0, 3))
            ask("find_path_on_layers", mesh.find_path_on_layers(a, b, layers), allowed=lambda i: polys[i].layer in layers)
            links, exact = model.LinkRegistry(rules), []
            for _ in range(rng.randint(1, 4)):
                i, j = rng.randrange(n), rng.randrange(n)
                s, e = (rng.choice(mesh.polys[k].vertices) for k in (i, j))
                cost, both, on = M.f32(rng.choice((0.0, .1, 1.0, 5.0))), rng.random() < .5, rng.random() < .85
                links.set_enabled(links.add(s, e, i, j, cost, both), on)
                exact.append(truth.Link(point(s), point(e), i, j, cost, both, on))
            ask("find_path_with_links", mesh.find_path_with_links(a, b, links), links=exact)
            t.judge("find_path_partial", says, truth.judge_partial, mesh.find_path_partial(a, b), polys, ea, eb)


@sweep(1)
def odd_inputs(rng, rules, t):
    """Outlines without area, meshes without polygons, costs that are no costs, ids that are no index."""
    def says(label, got, want):
        t.add("odd inputs", wrong="" if got == want else f"{label}: {got}, not {want}", says=label)
    line = [(0.0, 0.0), (1.0, 1.0), (2.0, 2.0), (3.0, 3.0)]
    for name, points, want in (("nothing", [], []), ("a point", line[:1], []), ("two points", line[:2], []), ("a line", line, []),
                               ("a line and back", line + line[1:3][::-1], []), ("one point again and again", line[:1] * 5, []),
                               ("a NaN", [(0.0, 0.0), (1.0, NAN), (1.0, 1.0)], None), ("an infinity", [(0.0, 0.0), (INF, 0.0), (1.0, 1.0)], None)):
        says(f"triangulate {name}", model.triangulate(points, rules), want)
        says(f"bake {name}", len(model.NavMesh.bake(points, rules).polys), 0)
    corner = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (2.0, 1.0), (2.0, 2.0), (1.0, 2.0), (1.0, 1.0), (0.0, 1.0)]
    hole = [(0.0, 0.0), (6.0, 0.0), (6.0, 6.0), (0.0, 6.0), (0.0, 0.0), (2.0, 2.0), (2.0, 4.0), (4.0, 4.0), (4.0, 2.0), (2.0, 2.0)]
    says("two squares that touch, and a hole on a slit", [model.triangulate(p, rules) for p in (corner, hole)], [None, None])
    empty, here = model.NavMesh(rules), (.5, .5)
    says("nowhere", [empty.find_poly_at(here), empty.closest_point(here), empty.raycast(here, (1.0, 0.0)), empty.random_point(.5, .5, .5),
                     empty.find_path(here, here), empty.find_path_partial(here, here)], [None] * 6)

    # One bad corner, wherever it is, takes the whole polygon away, and nothing else.
    for bad in (NAN, INF, -INF):
        for k in range(4):
            ring = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
            ring[k] = (bad, ring[k][1]) if k % 2 else (ring[k][0], bad)
            torn = model.NavMesh(rules)
            torn.add_poly(model.NavPoly(0, ring))
            alone = [torn.find_poly_at(here), torn.closest_point(here), torn.raycast((-1.0, .5), (1.0, 0.0)), torn.random_point(.5, .5, .5)]
            torn.add_poly(model.NavPoly(1, [(2.0, 0.0), (3.0, 0.0), (3.0, 1.0), (2.0, 1.0)]))
            says(f"a corner {k} of {bad}", [*alone, torn.find_poly_at(here), torn.closest_point(here), torn.raycast((-1.0, .5), (1.0, 0.0)), torn.random_point(0.0, 0.0, 0.0)],
                 [None] * 5 + [(2.0, .5), (2.0, .5), (2.0, 0.0)])
    pair = model.NavMesh.bake([(0.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (1.0, 2.0), (0.0, 2.0)], rules)
    for k in range(3):
        for r, end in ((-1.0, 0.0), (-INF, 0.0), (NAN, 0.0), (2.0, 1.0), (INF, 1.0)):
            odd, held = ([.25] * k + [x] + [.25] * (2 - k) for x in (r, end))
            says(f"a random point for {odd}", pair.random_point(*odd), pair.random_point(*held))

    def row(*costs, ids=None):
        """Unit squares from left to right."""
        mesh = model.NavMesh(rules)
        for k, c in enumerate(costs):
            square = [(float(k), 0.0), (k + 1.0, 0.0), (k + 1.0, 1.0), (float(k), 1.0)]
            mesh.add_poly(model.NavPoly(ids[k] if ids else k, square, [j for j in (k - 1, k + 1) if 0 <= j < len(costs)], c))
        return mesh
    far = (2.5, .5)
    mesh = row(1.0, 1.0, 1.0)
    mesh.set_poly_cost(1, NAN)
    says("a NaN cost is refused", mesh.polys[1].cost, 1.0)
    mesh.set_poly_cost(1, -3.0)
    says("a cost below the least is the least", mesh.polys[1].cost, EPSILON)
    mesh.set_poly_cost(7, 2.0)
    says("no such polygon", [p.cost for p in mesh.polys], [1.0, EPSILON, 1.0])
    says("a NaN cost in a file is closed", row(1.0, NAN, 1.0).find_path(here, far), None)
    says("a negative cost in a file is free", row(1.0, -5.0, 1.0).find_path(here, far), [0, 1, 2])
    says("a closed goal", row(1.0, 1.0, INF).find_path(here, far), None)
    says("a closed start can be left", row(INF, 1.0, 1.0).find_path(here, far), [0, 1, 2])
    says("start and goal in one closed polygon", row(INF).find_path(here, here), [0])
    says("ids that are no index", row(1.0, 1.0, 1.0, ids=(5, 6, 7)).find_path(here, far), None)
    mesh = row(1.0, 1.0, 1.0)
    links = model.LinkRegistry(rules)
    says("a link of NaN cost", links.add(here, far, 0, 2, NAN, True), None)
    apart = row(1.0, 1.0, 1.0)
    apart.polys[1].neighbors = []
    apart.polys[0].neighbors = []
    says("a link of negative cost is free", (links.add(here, far, 0, 2, -4.0, False), apart.find_path_with_links(here, far, links)), (0, [0, 2]))
    says("one way only", apart.find_path_with_links(far, here, links), None)
    for k, (cost, start, end) in enumerate(((INF, here, far), (0.0, (NAN, .5), far), (0.0, here, (.5, INF)), (0.0, (-INF, INF), (NAN, NAN)))):
        lost = model.LinkRegistry(rules)
        says(f"a link that leads nowhere {k}", (lost.add(start, end, 0, 2, cost, True), apart.find_path_with_links(here, far, lost)), (0, None))
    for costs in ((INF, 1.0, 1.0), (1.0, 1.0, INF)):            # the walk in a closed polygon cannot be made, though it has no length
        shut, free = row(*costs), model.LinkRegistry(rules)
        shut.polys[0].neighbors = []
        says("a link at a closed polygon", (free.add(here, far, 0, 2, 0.0, True), shut.find_path_with_links(here, far, free)), (0, None))
    last = model.LinkRegistry(rules)
    last.next_id = 2 ** 32 - 1
    says("ids after the last", [last.add(here, far, 0, 2, 1.0, False) for _ in range(3)], [2 ** 32 - 1, 0, 1])
    says("a link taken out", (last.remove(0) is None, last.remove(0), [k.id for k in last.links]), (False, None, [2 ** 32 - 1, 1]))
    for name, ring in [("no corners", [])] + [(f"a corner of {bad}", [(1.0, 0.0), (bad, 0.0), (2.0, 1.0), (1.0, 1.0)]) for bad in (NAN, INF, -INF)]:
        gone = row(1.0, 1.0, 1.0)
        gone.polys[1].vertices = ring
        round_it = model.LinkRegistry(rules)
        round_it.add(here, far, 0, 1, 0.0, True)
        round_it.add(here, far, 1, 2, 0.0, True)
        says(f"no way by {name}", [gone.find_path(here, far), gone.find_path_partial(here, far), gone.find_path_with_links(here, far, round_it)], [None, [0], None])
    for bad in ((INF, .5), (-INF, .5), (NAN, .5), (.5, INF), (INF, INF), (NAN, NAN)):
        says(f"to and from {bad}", [mesh.find_path(here, bad), mesh.find_path_partial(here, bad), mesh.find_path(bad, here), mesh.find_path_partial(bad, here)], [None, [0], None, None])
    says("a factor of NaN closes", mesh.find_path_with_costs(here, far, {1: NAN}), None)
    says("a factor below 0 is 0", mesh.find_path_with_costs(here, far, {1: -2.0}), [0, 1, 2])
    says("a closed polygon stays closed", [row(1.0, INF, 1.0).find_path_with_costs(here, far, {1: f}) for f in (-2.0, 0.0, INF)], [None] * 3)
    says("a factor closes a polygon that is free", [row(1.0, c, 1.0).find_path_with_costs(here, far, {1: f}) for c in (-5.0, 0.0) for f in (INF, NAN)], [None] * 4)
    ring = model.NavMesh(rules)                                 # by way of 1, which is free, or of 2
    for k, (x, y, beside, c) in enumerate(((0, 0, [1, 2], 1.0), (1, 0, [0, 3], -1.0), (0, 1, [0, 3], 1.0), (1, 1, [1, 2], 1.0))):
        ring.add_poly(model.NavPoly(k, [(float(x + a), float(y + b)) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))], beside, c))
    says("a cost and a factor below 0 are 0 each", ring.find_path_with_costs(here, (1.5, 1.5), {1: -9.0}), [0, 1, 3])
    says("an empty list allows all", mesh.find_path_filtered(here, far, set(), set()), [0, 1, 2])
    says("no layer", mesh.find_path_on_layers(here, far, []), None)
    says("no portals", (smooth.funnel([], rules), smooth.extract_portals(mesh, [], here, far)), ([], []))
    says("no polygons left", smooth.PathCorridor([], here, far).smooth_path(mesh), [here])
    says("polygons apart", smooth.extract_portals(mesh, [0, 2], here, far), None)
    for bad in ((INF, .5), (NAN, .5), (.5, -INF)):
        says(f"no string to or from {bad}, nor through it", [smooth.PathCorridor([0, 1, 2], *ends).smooth_path(mesh) for ends in ((here, bad), (bad, far))]
             + [smooth.PathCorridor([], bad, far).smooth_path(mesh), smooth.funnel([(here, here), (bad, here), (far, far)], rules)], [[]] * 4)
    # Between two squares one that is nowhere, or flat along their border: it has no left, and no middle where it has a corner without end or none.
    for name, ring, by in (("no corners", [], []), ("a NaN corner", [(1.0, 0.0), (NAN, .5), (1.0, 1.0)], []), ("a corner without end", [(1.0, 0.0), (INF, .5), (1.0, 1.0)], []),
                           ("no area", [(1.0, 0.0), (1.0, 1.0), (1.0, .5)], [(1.0, .5)]), ("no area, the other way", [(1.0, 1.0), (1.0, 0.0), (1.0, .5)], [(1.0, .5)])):
        torn = row(1.0, 1.0)
        torn.add_poly(model.NavPoly(2, ring, [0, 1]))
        way = smooth.PathCorridor([0, 2, 1], (.25, .25), (1.75, .75))
        says(f"past a polygon with {name}", [smooth.extract_portals(torn, way.polys, way.position, way.goal), way.smooth_path(torn)],
             [None, [(.25, .25), here, *by, (1.5, .5), (1.75, .75)]])
    small, hair = 1e-5, 2.0 ** -16
    one, two = [(0.0, 0.0), (small, 0.0), (small, small), (0.0, small)], [(small / 2, 2 * small), (2 * small, 2 * small), (2 * small, 3 * small)]
    says("nearer than borders may be apart, but no longer than that", smooth.shared_border(one, two, rules), None)
    one, two = [(0.0, -2 * hair), (1.0, -2 * hair), (.75, -hair), (.25, -hair)], [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    says("the way out of a needle", [x for x, _ in smooth.shared_border(one, two, rules) or ()], [0.0, 1.0])
    one, two = [(0.0, -hair), (1.0, -hair), (.75, 0.0), (.25, 0.0)], [(.25, 0.0), (.75, 0.0), (1.0, hair), (0.0, hair)]
    says("two needles that seem to meet on both sides", [x for x, _ in smooth.shared_border(one, two, rules) or ()], [0.0, 1.0])
    one, two = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (1 - hair, 2.0), (0.0, 2.0)], [(1.0, 0.0), (2.0, 0.0), (2.0, 2.0), (1.0, 2.0)]
    says("a border of which half is exact", [y for _, y in smooth.shared_border(one, two, rules) or ()], [2.0, 0.0])


@sweep(4)
def near_ties(rng, rules, t):
    """Two ways round, far from the origin, whose costs are all but equal."""
    for _ in range(25):
        far, step = rng.choice(((0, 2.0 ** -8), (1e4, 2.0 ** -10), (1e6, .0625), (1e6, .0625), (8e6, .5)))

        def quad(x, y):
            return [(M.f32(far + (x + dx + rng.randint(-4, 4) / 8) * 8 * step), M.f32(-far + (y + dy + rng.randint(-4, 4) / 8) * 8 * step))
                    for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]

        def cost(quads):
            middles = [flat.centroid(v) for v in quads]
            return sum(math.dist(p, r) for p, r in zip(middles, middles[1:]))
        first, last = quad(0, 0), quad(8, 0)
        ways = sorted((cost([first, v, last]), y, v) for y in (4, -4) for v in (quad(4, y) for _ in range(400)))
        pairs = [(r[0] - p[0], p[2], r[2]) for p, r in zip(ways, ways[1:]) if p[1] != r[1] and p[0] != r[0]]
        _, over, under = min(pairs)
        mesh = model.NavMesh(rules)
        for k, (v, beside) in enumerate(((first, (1, 2)), (over, (0, 3)), (under, (0, 3)), (last, (1, 2)))):
            mesh.add_poly(model.NavPoly(k, v, beside))
        a, b = (tuple(M.f32(sum(c) / 4) for c in zip(*v)) for v in (first, last))
        t.judge("find_path, near ties", shown(mesh, a, b), truth.judge_between, mesh.find_path(a, b), exact_polys(mesh), point(a), point(b))


@sweep(6)
def carved(rng, rules, t):
    """What an obstacle blocks, and the way round it; obstacles that touch, that hold a polygon, that lie in one, without bounds."""
    for _ in range(40):
        mesh = any_mesh(rng, rules)
        polys, carver, shapes = exact_polys(mesh), model.ObstacleCarver(rules), {}
        size = max(max(v[k] for p in mesh.polys for v in p.vertices) - min(v[k] for p in mesh.polys for v in p.vertices) for k in (0, 1))
        for _ in range(rng.randint(1, 4)):
            c = spot(rng, mesh, .2)
            if rng.random() < .5:
                shape = ("circle", c, M.f32(size * rng.choice((.02, .1, .3, 0.0, -.2, rng.random()))))
            else:
                far = [M.f32(x + size * rng.choice((.05, .3, rng.random(), -.1))) for x in c]
                shape = ("rect", c, tuple(rng.choice((x, x, x, INF)) for x in far))
            if rng.random() < .3:                               # one that touches a side of a room
                v = rng.choice(mesh.polys).vertices
                k = rng.randrange(len(v))
                hi = tuple(max(x, y) for x, y in zip(v[k], v[k - 1]))
                shape = ("rect", v[k], (hi[0], M.f32(hi[1] + size))) if rng.random() < .5 else ("circle", v[k], M.f32(math.dist(v[k], v[k - 1])))
            shapes[carver.add(mesh, shape)] = shape
        if rng.random() < .4:
            k = rng.choice(list(shapes))
            del shapes[k]
            carver.remove(mesh, k)
        says = shown(mesh, *shapes.values())
        want = [i for i, p in enumerate(polys) if any(overlaps(p.verts, s) for s in shapes.values())]
        t.add("blocked polygons", wrong="" if carver.blocked == want else f"{carver.blocked}, not {want}", says=says)
        a, b = spot(rng, mesh), spot(rng, mesh)
        t.judge("find_path_carved", f"{a} {b} {says}", lambda: truth.judge_between(
            mesh.find_path_carved(a, b, carver), polys, point(a), point(b), allowed=lambda i: i not in want))


@sweep(1)
def obstacles(rng, rules, t):
    """What an obstacle blocks that is a line, a point or nowhere; and a carver's list of obstacles, whose ids can come twice."""
    def says(label, got, want):
        t.add("obstacles", wrong="" if got == want else f"{label}: {got}, not {want}", says=label)

    def blocked(rings, *shapes):
        mesh, carver = model.NavMesh(rules), model.ObstacleCarver(rules)
        for k, ring in enumerate(rings):
            mesh.add_poly(model.NavPoly(k, ring))
        for shape in shapes:
            carver.add(mesh, shape)
        return mesh, carver
    for _ in range(3000):
        grid = rng.choice((1.0, 1.0, .1, 1e6))

        def at():
            return tuple(M.f32(rng.randint(-3, 3) * grid) for _ in "xy")
        a, b, c = at(), at(), at()
        ring = rng.choice(([a], [a, a], [a, b], [a, b, a], [a, b, a, b], [b, a, a]))
        shape = ("rect", c, at()) if rng.random() < .7 else ("circle", c, M.f32(grid * rng.choice((.5, 1.0, 1.5, 2.5))))
        want = line_meets([point(v) for v in ring], *map(point, shape[1:])) if shape[0] == "rect" else plane.disc_blocks([point(v) for v in ring], point(c), q(shape[2]))
        says(f"{shape} over {ring}", blocked([ring], shape)[1].blocked, [0] if want else [])
    for ring, shape in touching_discs(rng, 3000):
        want = plane.disc_blocks([point(p) for p in ring], point(shape[1]), q(shape[2]))
        says(f"{shape} beside {ring}", blocked([ring], shape)[1].blocked, [0] if want else [])
    square = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    torn = [[(bad, 0.0) if j == k else v for j, v in enumerate(square)] for k in range(4) for bad in (NAN, INF, -INF)]
    big, all_ = ("circle", (.5, .5), 1e6), ("rect", (-INF, -INF), (INF, INF))
    for shape in (big, all_):
        says(f"{shape} over what is nowhere", blocked([*torn, [], square], shape)[1].blocked, [13])
    for shape in (("circle", (NAN, .5), 1.0), ("circle", (.5, INF), INF), ("circle", (.5, .5), NAN), ("circle", (.5, .5), 0.0), ("circle", (.5, .5), -1.0),
                  ("rect", (NAN, 0.0), (1.0, 1.0)), ("rect", (0.0, 0.0), (1.0, NAN)), ("rect", (1.0, 1.0), (0.0, 0.0))):
        says(f"{shape} blocks nothing", blocked([square], shape)[1].blocked, [])
    says("a disc without end", blocked([square], ("circle", (.5, .5), INF))[1].blocked, [0])
    mesh, carver = blocked([square], big, all_)
    carver.next_id = 2 ** 32 - 1
    says("ids after the last", ([carver.add(mesh, big) for _ in range(2)], [k for k, _ in carver.obstacles]), ([2 ** 32 - 1, 0], [0, 1, 2 ** 32 - 1, 0]))
    says("both of one id go", (carver.remove(mesh, 0), carver.remove(mesh, 0), [k for k, _ in carver.obstacles], carver.blocked), (True, False, [1, 2 ** 32 - 1], [0]))
    says("the last ones go", (carver.remove(mesh, 2 ** 32 - 1), carver.blocked, carver.remove(mesh, 1), carver.blocked), (True, [0], True, []))
    carver.add(mesh, big)
    carver.clear()
    says("cleared", (carver.obstacles, carver.blocked, carver.next_id), ([], [], 2))


def touching_discs(rng, n):
    """`n` triangles, each with a disc that touches a slanted side of it from outside, or misses that by a step of f32."""
    for _ in range(n):
        (u, v, size), off = rng.choice(((3, 4, 5), (5, 12, 13), (8, 15, 17), (7, 24, 25), (20, 21, 29))), rng.randint(1, 40)
        u, v = rng.choice(((u, v), (v, u), (-u, v), (v, -u), (-u, -v)))
        x, y, long, unit = rng.randint(-300, 300), rng.randint(-300, 300), rng.randint(2, 60), rng.choice((1.0, 1.0, .125, 2.0 ** -30, 2.0 ** 90))
        a, b, c, along = (x, y), (x + u * long, y + v * long), (x - v * rng.randint(1, 5), y + u * rng.randint(1, 5)), rng.randint(1, long - 1)
        ring = [tuple(M.f32(w * unit) for w in p) for p in rng.choice(((a, b, c), (c, b, a)))]
        r = size * off * unit
        yield ring, ("circle", ((x + u * along + v * off) * unit, (y + v * along - u * off) * unit), rng.choice((r, r, flat.next32(r, False), flat.next32(r, True))))


def line_meets(points, lo, hi):
    """Whether a point of the line between points in a row lies inside a box: the open stretch of its parameter that does, cut to [0, 1]."""
    a, b = min(points), max(points)
    first, last = F(-1), F(2)
    for u, v, low, high in zip(a, b, lo, hi):
        if u == v:
            if not low < u < high:
                return False
            continue
        s, e = sorted(((low - u) / F(v - u), (high - u) / F(v - u)))
        if low >= high:
            return False
        first, last = max(first, s), min(last, e)
    return first < last and first < 1 and last > 0


def overlaps(verts, shape):
    kind, a, b = shape
    if kind == "circle":
        return plane.disc_blocks(verts, point(a), q(b))
    big = q(1e30)
    return plane.box_blocks(verts, *(tuple(big if c == INF else q(c) for c in p) for p in (a, b)))


# ── strings ─────────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(12)
def strung(rng, rules, t):
    """The borders between the polygons of a path, and the string through them, on meshes of every kind and place."""
    for _ in range(45):
        frame = rng.choice(FRAMES)
        mesh = priced(rng, rng.choice((plan, baked))(rng, rules, frame), rng.choice(("unit", "mixed")))
        polys, a, b = exact_polys(mesh), spot(rng, mesh, 0), spot(rng, mesh, 0)
        path = mesh.find_path(a, b)
        says = f"{frame} {shown(mesh, a, b, path)}"
        if path is None:
            continue
        portals = smooth.extract_portals(mesh, path, a, b)
        want = [(point(a), point(a)), *truth.corridor(polys, path), (point(b), point(b))]
        got = portals and [(point(p), point(r)) for p, r in portals]
        t.add("extract_portals", wrong="" if got == want else f"{portals}, not {[[tuple(map(float, v)) for v in p] for p in want]}", says=says)
        if not all(plane.contains(polys[path[k]].verts, point(p)) for k, p in ((0, a), (-1, b))):
            continue                                            # as 1.1.0 finds polygons, an end may lie outside its own
        line = smooth.PathCorridor(path, a, b).smooth_path(mesh)
        judge_line(t, "smooth_path", says, line, a, want[1:-1], b)


def judge_line(t, label, says, line, a, portals, b, limit=F(1, 2 ** 42)):
    def excess():
        got, best = truth.judge_string([point(p) for p in line], point(a), portals, point(b)), truth.shortest_string(point(a), portals, point(b))[0]
        over = got - best
        return 0.0 if not over.terms else float(over) / float(best) if best.terms else INF
    t.judge(label, says, excess, limit=limit)
    t.add(f"{label}, no waypoint twice", wrong=f"{line}" if any(p == r for p, r in zip(line, line[1:])) else "", says=says)


@sweep(8)
def aligned(rng, rules, t):
    """The string along walls: rooms of whole numbers, whose doors lie on one line as often as not, and outlines of right angles. An end
    is anywhere in its polygon, on whole numbers, on a side, a door's line among them, or on a corner. The ways are cheapest ones and any
    that go through no polygon twice; then the same portals bare, some of them there twice, and some with a point of one between two."""
    for _ in range(9):
        mesh = board(rng, rules) if rng.random() < .8 else model.NavMesh.bake([tuple(map(float, p)) for p in rng.choice((staircase, comb))(rng, 4)], rules)
        polys = exact_polys(mesh)
        for k in range(12):
            path = roaming(rng, mesh)
            a, b = (beside_a_wall(rng, mesh.polys[i].vertices) for i in (path[0], path[-1]))
            path = path if k % 3 else mesh.find_path(a, b)
            portals, says = truth.corridor(polys, path), f"{a} {path} {b}"
            judge_line(t, "smooth_path along walls", says, smooth.PathCorridor(path, a, b).smooth_path(mesh), a, portals, b)
            gates = along(rng, [(a, a), *(tuple(tuple(map(float, p)) for p in ends) for ends in portals), (b, b)])
            judge_line(t, "funnel_portals along walls", f"{gates}", smooth.funnel(gates, rules), a, [(point(p), point(r)) for p, r in gates[1:-1]], b)
            to_an_end(t, gates[:-1], rules)


@sweep(8)
def at_an_angle(rng, rules, t):
    """The string along the walls of a floor that is turned by an angle, so that doors in one wall lie on one line only as far as f32 can
    tell. Turning a floor changes no length, so the truth is the exact shortest string of the floor as it was. Half a hair is allowed for
    each portal, and to come within a hair of each: what f32 and the gaps can move their ends by."""
    for _ in range(12):
        was, mesh, put, (far, size, gap) = angled(rng, rules)
        polys = exact_polys(was)
        for _ in range(12):
            path = roaming(rng, was)
            a, b = (beside_a_wall(rng, was.polys[i].vertices) for i in (path[0], path[-1]))
            ends, portals, says = (put(a), put(b)), truth.corridor(polys, path), f"{far, size, gap}"
            hair = 2 * EPSILON * max(abs(c) for i in path for p in [*mesh.polys[i].vertices, *ends] for c in p) + 4 * gap
            judge_angled(t, "smooth_path at an angle", f"{says} {path} {[p.vertices for p in mesh.polys]} {ends}", smooth.PathCorridor(path, *ends).smooth_path(mesh),
                         [(put(p), put(r)) for p, r in portals], (a, portals, b), size, hair)
            straight = along(rng, [(point(a),) * 2, *portals, (point(b),) * 2])
            gates = [moved(put, gap, ends) for ends in straight]
            judge_angled(t, "funnel_portals at an angle", f"{says} {gates}", smooth.funnel(gates, rules), gates[1:-1], (a, straight[1:-1], b), size, hair)
            if len(gates) > 2:                                  # to the left end of a last portal with a width
                judge_angled(t, "funnel_portals to a portal's end", f"{says} {gates[:-1]}", smooth.funnel(gates[:-1], rules), gates[1:-2],
                             (a, straight[1:-2], straight[-2][0]), size, hair)


# Where a floor of `at_an_angle` lies, how large a whole number is there, and how far the corners are moved.
ANGLED = ((0, 1, 0.0), (0, 1, 0.0), (100, 1, 0.0), (1e4, 1, 0.0), (1e6, 1, 0.0), (0, 1e4, 0.0), (0, 1e-2, 0.0), (0, 1e-3, 0.0), (0, 1, 3e-5), (100, 1, 2e-5))


def angled(rng, rules, floor=None):
    """(was, mesh, put, frame): a floor of whole numbers; the same turned by an angle, somewhere of `ANGLED`; and what puts a point of the first
    one there. The corners of some are moved a little, and in each polygon on their own, so that there are gaps between neighbours: any way,
    or only along one axis of the floor as it was."""
    was, (far, size, gap) = (floor or (board if rng.random() < .4 else rooms_in_a_row))(rng, rules), rng.choice(ANGLED)
    angle, x, y = rng.choice((rng.random(), rng.random(), rng.randrange(4) / 4)) * math.tau, far * rng.uniform(-1, 1), far * rng.uniform(-1, 1)
    c, s, (wide, deep), mesh = size * math.cos(angle), size * math.sin(angle), rng.choice(((1, 1), (1, 0), (0, 1))), model.NavMesh(rules)

    def put(p, gap=0.0):
        u, v = (float(k) + rng.uniform(-gap, gap) * of / size for k, of in zip(p, (wide, deep)))
        return M.f32(u * c - v * s + x), M.f32(u * s + v * c + y)
    for p in was.polys:
        mesh.add_poly(model.NavPoly(p.id, [put(v, gap) for v in p.vertices], p.neighbors))
    return was, mesh, put, (far, size, gap)


def moved(put, gap, ends):
    """A portal put on a turned floor, each end moved on its own, but for one without a width."""
    return (put(ends[0]),) * 2 if ends[0] == ends[1] else (put(ends[0], gap), put(ends[1], gap))


def judge_angled(t, label, says, line, portals, straight, size, hair):
    """`straight` has the start, the portals and the goal before the floor was turned and scaled by `size`."""
    a, before, b = straight
    best = size * float(truth.shortest_string(point(a), before, point(b))[0])
    t.close(label, sum(map(math.dist, line, line[1:])) - best, hair / 2 * (len(before) + 2), "too long", says)
    t.add(f"{label}: to each portal", wrong="" if truth.comes_within(line, portals, hair) else f"{line} passes one by", says=says)


def rooms_in_a_row(rng, rules):
    """A hall that is one polygon, with rooms of whole numbers side by side along two of its sides: most are open to it over their whole width,
    and some to the next room."""
    wide = rng.randint(3, 40)
    mesh = model.NavMesh(rules)

    def room(x0, y0, x1, y1, beside):
        k = len(mesh.polys)
        mesh.add_poly(model.NavPoly(k, [tuple(map(float, p)) for p in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))], beside))
        for i in beside:
            mesh.polys[i].neighbors.append(k)
    room(0, 0, wide, 2, [])
    for low, high in ((2, 6), (-4, 0)):
        x, last = rng.randint(0, 2), None
        while x < wide:
            end = min(wide, x + rng.randint(1, rng.choice((4, 4, 20))))
            room(x, low, end, high, [0] * (rng.random() < .75) + [last] * (last is not None and rng.random() < .6))
            x, last = (end, len(mesh.polys) - 1) if rng.random() < .8 else (end + 1, None)
    return mesh


@sweep(4)
def in_a_door(rng, rules, t):
    """The same for an agent that stands in the door of a room beside a hall, or a hair in front of it, and goes to another room there, or comes
    from one: the door is half a turn wide for it, or almost. What it is off by counts like a gap, so as much as borders may be apart is allowed."""
    for _ in range(40):
        was, mesh, put, (far, size, gap) = angled(rng, rules, rooms_in_a_row)
        polys = exact_polys(was)
        for _ in range(8 if len(was.polys[0].neighbors) > 1 else 0):
            path, a, b = from_a_door(rng, was, mesh, size)
            ends, portals, says = (put(a), put(b)), truth.corridor(polys, path), f"{far, size, gap}"
            room = flat.border_slack([*ends, *(v for i in path for v in mesh.polys[i].vertices)]) + 4 * gap
            judge_angled(t, "smooth_path in a door", f"{says} {path} {[p.vertices for p in mesh.polys]} {ends}", smooth.PathCorridor(path, *ends).smooth_path(mesh),
                         [(put(p), put(r)) for p, r in portals], (a, portals, b), size, room)
            straight = along(rng, [(point(a),) * 2, *portals, (point(b),) * 2])
            gates = [moved(put, gap, ends) for ends in straight]
            judge_angled(t, "funnel_portals in a door", f"{says} {gates}", smooth.funnel(gates, rules), gates[1:-1], (a, straight[1:-1], b), size, room)


def from_a_door(rng, was, mesh, size):
    """(path, a, b): a way over `rooms_in_a_row` from a place in the door of one room, or in front of it by up to twice what borders may be apart
    on the floor `mesh` that it becomes, to another room, or the other way round."""
    doors = was.polys[0].neighbors
    path = rng.sample(doors, 1)
    path += [0, rng.choice([j for j in doors if j != path[0]])]
    while (more := [j for j in was.polys[path[-1]].neighbors if j not in path]) and rng.random() < .85:
        path.append(rng.choice(more))
    slack = flat.border_slack([v for i in path for v in mesh.polys[i].vertices]) / size
    (x0, low), _, (x1, high), _ = was.polys[path[0]].vertices
    off = slack * rng.choice((0, .2, .4, .6, .8, 1, 1.5, 2, 10.0 ** rng.uniform(-3, 0)))
    a = (x0 + (x1 - x0) * rng.choice((.25, .5, .75, rng.random())), low + off if low > 0 else high - off)
    b = beside_a_wall(rng, was.polys[path[-1]].vertices)
    return (path, a, b) if rng.random() < .5 else (path[::-1], b, a)


@sweep(4)
def long_bends(rng, rules, t):
    """The string along a road of hundreds of portals round a wide bend, there and back, of which one turns back by a hair: a door behind the road's end
    in the same line, or a portal that is there twice. The truth is the shortest way along the corners of the inner wall. A hair that adds up from
    portal to portal would show here. Then straight across halls that are cut into strips narrower than a hair."""
    for _ in range(7):
        sight = rng.choice((5, 40, 200, 500))
        way, walls, says = bend(rng, 10.0 ** rng.uniform(1.5, 5), sight, int(min(rng.choice((300, 1000, 4000)), 20000 / sight + 1.2 * sight)))
        best, room = truth.taut(walls), flat.border_slack([p for ends in way for p in ends])
        for label, some in (("round a long bend", way), ("round a long bend, and back", [(r, p) for p, r in way[::-1]])):
            line = smooth.funnel(some, rules)
            t.close(label, sum(map(math.dist, line, line[1:])) - best, room, "too long", says)
            t.add(f"{label}: to each portal", wrong="" if truth.comes_within(line, some, room) else "passes one by", says=says)
    for case in range(60):
        way, says = narrow_strips(rng, rng.randint(200, 1000) if case < 10 else rng.randint(4, 60))
        line, room = smooth.funnel(way, rules), 2 * flat.border_slack([p for ends in way for p in ends])
        t.close("across narrow strips", sum(map(math.dist, line, line[1:])) - math.dist(way[0][0], way[-1][0]), room, "too long", says)
        t.add("across narrow strips: to each portal", wrong="" if truth.comes_within(line, way, room) else "passes one by", says=says)


def bend(rng, radius, sight, many):
    """(portals, corners, says): a road that is 4 wide round a bend, with up to `many` portals, of which one sees `sight` ahead; and the start, the
    corners of its inner wall and the goal, in a frame in which that wall is on the left. Either the last portal is a door beside the road's end,
    in one line with that, from a hall behind it into a room; or one is there twice, the second time back by a part of what borders may be apart."""
    wide, turned, far, turn = 4.0, rng.choice((1, -1)), rng.choice((0, radius, 1e5)), rng.random() * math.tau
    x, y, step = far * rng.uniform(-1, 1), far * rng.uniform(-1, 1), math.sqrt(8 * radius * wide) / sight
    slack = flat.border_slack([(max(abs(x), abs(y), radius if radius > 1e3 else 0),)])
    gap = slack * rng.choice((0, 0, .1))

    def put(r, a, on=0.0):                                      # at the radius r and the angle a, and `on` further along the road there
        return r * math.cos(a) - on * math.sin(a), r * math.sin(a) + on * math.cos(a)

    def seen(p):
        u, v = p[0] + rng.uniform(-gap, gap), turned * (p[1] + rng.uniform(-gap, gap))
        return M.f32(u * math.cos(turn) - v * math.sin(turn) + x), M.f32(u * math.sin(turn) + v * math.cos(turn) + y)
    angles = [k * step / radius for k in range(int(min(many, 1.5 * radius / step)) + 1)]
    a, walls = put(radius + rng.uniform(0, wide), 0.0, -step), [put(radius, k) for k in angles]
    gates = [(p, put(radius + wide, k)) for p, k in zip(walls, angles)]
    if rng.random() < .5:
        gates.append((put(radius - wide, angles[-1]), put(radius - 3 * wide, angles[-1])))
        walls.append(gates[-1][0])
        b = put(radius - 2 * wide, angles[-1], -rng.uniform(0, wide))
    else:
        k = rng.randrange(len(angles))
        gates.insert(k + 1, (put(radius, angles[k], -rng.uniform(.01, .4) * slack), gates[k][1]))
        b = put(radius + rng.uniform(0, wide), angles[-1], step)
    way = [(seen(a),) * 2, *(tuple(map(seen, ends[::turned])) for ends in gates), (seen(b),) * 2]
    return way, [a, *walls, b], f"{radius, step, len(angles), far, gap}"


def narrow_strips(rng, n):
    """(portals, says): straight through a hall that is cut into `n` strips, about as wide each as borders may be apart; one begins too early by a
    part of that, and in some halls each corner is off by a part of it. The start and the goal are anywhere on its ends; some goals are near a
    wall, so that the way there goes along the ends of the strips, but for a hair."""
    far = rng.choice((0, 1e4, 1e5, 1e6))
    slack = flat.border_slack([(far,)])
    step = slack * rng.choice((.1, .2, .5, .8, .95, 1.1, 2))
    wide = max(n * step * rng.choice((.2, 1, 3, 30)), 20 * slack)
    gates = [((far + k * step, wide), (far + k * step, 0.0)) for k in range(1, n)]
    k = rng.randrange(n - 1)
    gates.insert(k + 1, ((gates[k][0][0] - rng.uniform(.1, .5) * slack, wide), gates[k][1]))
    a, b = ((x, wide * rng.choice((0, 1, rng.random()))) for x in (far, far + n * step))
    if rng.random() < .3:
        a, b = (a[0], wide * rng.uniform(.2, .45)), (b[0], wide * rng.uniform(0, .05))
    gap = slack * rng.choice((0, .1, .3))
    gates = [tuple(tuple(c + rng.uniform(-gap, gap) for c in p) for p in ends) for ends in gates]
    return [tuple(tuple(map(M.f32, p)) for p in ends) for ends in ((a, a), *gates, (b, b))], f"{far, step, wide, n, gap, a, b}"


def to_an_end(t, gates, rules):
    """The string that stops at the left end of a last portal with a width, from a point and from the left end of the portal behind that."""
    for some in (gates, gates[1:]):
        if len(some) > 1:
            judge_line(t, "funnel_portals to a portal's end", f"{some}", smooth.funnel(some, rules), some[0][0], [(point(p), point(r)) for p, r in some[1:-1]], some[-1][0])


def roaming(rng, mesh):
    """A way from any polygon on, through none twice."""
    path = [rng.randrange(len(mesh.polys))]
    while (more := [j for j in mesh.polys[path[-1]].neighbors if j not in path]) and rng.random() < .85:
        path.append(rng.choice(more))
    return path


def along(rng, gates):
    """Portals with some of them there twice, and with a point of one between two."""
    return [gates[0], *(q for p in gates[1:-1] for q in rng.choice([[p]] * 8 + [[p, p], [p, (p[0],) * 2], [(p[1],) * 2, p]])), gates[-1]]


def board(rng, rules):
    """Rooms of whole numbers beside each other, some of them cut into two triangles, with some of the doors between them shut."""
    w, h, most, cut, shut = rng.randint(2, 6), rng.randint(1, 5), rng.randint(1, 4), rng.choice((0, .3, 1)), rng.choice((0, .3))
    mesh, taken = model.NavMesh(rules), set()
    for x, y in product(range(w), range(h)):
        u, v = min(w, x + rng.randint(1, most)), min(h, y + rng.randint(1, most))
        if (x, y) in taken or rng.random() < .07 and mesh.polys:
            continue
        if taken & {*product(range(x, u), range(y, v))}:
            u, v = x + 1, y + 1
        taken |= {*product(range(x, u), range(y, v))}
        ring, k = [(4.0 * p, 4.0 * r) for p, r in ((x, y), (u, y), (u, v), (x, v))], rng.randrange(2)
        ring = ring[k:] + ring[:k]
        for part in (ring[:3], [ring[2], ring[3], ring[0]]) if rng.random() < cut else (ring,):
            mesh.add_poly(model.NavPoly(len(mesh.polys), part))
    polys = exact_polys(mesh)
    for i, j in product(range(len(polys)), repeat=2):
        if i < j and plane.border(polys[i].verts, polys[j].verts) and rng.random() >= shut:
            mesh.polys[i].neighbors.append(j)
            mesh.polys[j].neighbors.append(i)
    return mesh


def beside_a_wall(rng, verts):
    """A point of a polygon of whole numbers: a corner, on a side, or a whole number inside or on the border."""
    k = rng.randrange(len(verts))
    if rng.random() < .5:
        w = rng.choice((0, .25, .5, .75))
        return tuple(a + w * (b - a) for a, b in zip(verts[k - 1], verts[k]))
    spots = product(*(range(int(min(c)), int(max(c)) + 1) for c in zip(*verts)))
    return rng.choice([tuple(map(float, p)) for p in spots if plane.contains([point(v) for v in verts], point(p))])


@sweep(6)
def sleeves(rng, rules, t):
    """The string through hand-made portals: triangles in a row, of whole numbers and then moved and shrunk; some repeated, and
    some that begin or end on a corner."""
    for _ in range(90):
        a, portals, b = sleeve(rng, rng.randint(1, 14), rng.choice((2, 4, 12)))
        for k in range(len(portals)):
            if rng.random() < .1:
                portals.insert(k, portals[k])
        if rng.random() < .15:
            b = rng.choice(portals[-1])
        if rng.random() < .15:
            a = rng.choice(portals[0])
        size, shift = rng.choice(((1, 0), (1, 0), (2.0 ** -20, 0), (1, 65536), (2.0 ** 12, 0), (2.0 ** -3, 1024))), 0
        size, shift = size

        def put(p):
            return tuple(M.f32(c * size + shift) for c in p)
        a, b, portals = put(a), put(b), [(put(p), put(r)) for p, r in portals]
        line = smooth.funnel([(a, a), *portals, (b, b)], rules)
        judge_line(t, "funnel_portals", f"{a} {portals} {b}", line, a, [(point(p), point(r)) for p, r in portals], b)
        to_an_end(t, [(a, a), *portals], rules)


def sleeve(rng, n, reach):
    while True:
        left, right = (0, rng.randint(1, reach)), (0, -rng.randint(1, reach))
        a, portals = (-rng.randint(1, reach), rng.randint(-reach, reach)), [(left, right)]
        while True:
            p = tuple((u + v) // 2 + rng.randint(-reach, reach) for u, v in zip(left, right))
            if plane.orient(right, left, p) >= 0:
                continue
            if len(portals) == n:
                return a, portals, p
            left, right = (p, right) if rng.random() < .5 else (left, p)
            portals.append((left, right))


@sweep(4)
def crossings(rng, rules, t):
    """Two polygons side by side of which one has its corner in the middle of the other's long side, as near to it as an f32 can be:
    they still have a border, and its ends are theirs."""
    for _ in range(150):
        far, size = rng.choice(((0, 1), (0, 100), (1e3, 10), (1e4, 10), (1e5, 100), (1e6, 1000), (0, 1e5)))
        turn = rng.random() * math.tau
        u, o = (math.cos(turn), math.sin(turn)), [far * rng.uniform(-1, 1) for _ in range(2)]

        def put(x, y):                                          # x along the border, y across it
            return M.f32(o[0] + size * (x * u[0] - y * u[1])), M.f32(o[1] + size * (x * u[1] + y * u[0]))
        lo, hi = sorted((rng.uniform(.05, .4), rng.uniform(.6, .95)))
        mesh = model.NavMesh(rules)
        a0, a1 = put(0, 0), put(1, 0)
        ends = [tuple(M.f32(p + w * (r - p)) for p, r in zip(a0, a1)) for w in (hi, lo)]
        mesh.add_poly(model.NavPoly(0, [a0, a1, put(1, 1), put(0, 1)], [1]))
        mesh.add_poly(model.NavPoly(1, [ends[0], ends[1], put(lo, -1), put(hi, -1)], [0]))
        a, b = put(.5, .5), put(.5, -.5)
        got = smooth.extract_portals(mesh, [0, 1], a, b)
        right = got and got[1] == tuple(ends)
        if got and not rules.exact_border:                      # as 1.1.0 gives a point of the first one's side
            right = all(math.dist(p, r) < 1e-2 * size for p, r in zip(got[1], ends))
        t.add("a corner in the middle of a side", wrong="" if right else f"{got and got[1]}, not {ends}", says=shown(mesh, (far, size)))


# ── corridors ───────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(8)
def corridors(rng, rules, t):
    """An agent on its way, pushed about, given new goals, while polygons open and close. After every step the corridor is a chain of
    neighbours, the goal is in its last polygon, and its string is the shortest through it."""
    for _ in range(22):
        mesh = priced(rng, rng.choice((plan, baked))(rng, rules, rng.choice(FRAMES[:4])), "unit")
        a, b = spot(rng, mesh, 0), spot(rng, mesh, 0)
        way = smooth.PathCorridor.find(mesh, a, b)
        if not way:
            continue
        polys, told = exact_polys(mesh), []
        for _ in range(10):
            act = rng.choice(("move", "move", "trim", "replan", "local", "local", "goal", "world", "pushed", "pushed"))
            told.append(act)
            mended = False
            if act in ("move", "pushed"):
                verts = mesh.polys[rng.choice(way.polys[way.current:]) if act == "move" else rng.randrange(len(mesh.polys))].vertices
                w = [rng.random() for _ in verts]
                way.move_position(mesh, tuple(M.f32(sum(x * v[c] for x, v in zip(w, verts)) / sum(w)) for c in (0, 1)))
                held = [plane.contains(polys[i].verts, point(way.position)) for i in way.polys]
                t.add("the agent is in its polygon", wrong="" if held[way.current] or not any(held) else f"{way.current} of {held}",
                      says=f"{told} {way.polys} {shown(mesh, way.position)}")
                if act == "pushed":                             # off its way, and back to it
                    mended = way.replan_local(mesh, way.current + rng.randint(1, 3))
            elif act == "trim":
                way.trim_passed()
            elif act == "replan":
                way.replan(mesh)
            elif act == "local":
                mended = way.replan_local(mesh, rng.randrange(len(way.polys) + 1))
            elif act == "goal":
                way.set_goal(mesh, spot(rng, mesh, .1))
            else:
                k = rng.randrange(len(mesh.polys))
                mesh.set_poly_cost(k, INF if mesh.polys[k].cost == 1 else 1.0)
            says = f"{told} {way.polys} at {way.current} {shown(mesh, way.position, way.goal)}"
            rest = way.polys[way.current:]
            chain = all(j in mesh.polys[i].neighbors for i, j in zip(rest, rest[1:])) and way.current < len(way.polys)
            ends = plane.contains(polys[rest[-1]].verts, point(way.goal))
            t.add("a chain that ends at the goal", wrong="" if chain and ends else f"after {act}: {way.polys}, goal {way.goal}", says=says)
            if mended:
                twice = len(set(way.polys)) < len(way.polys)
                t.add("replan_local, no polygon twice", wrong=f"{way.polys}" if twice else "", says=says)
            if chain and ends and plane.contains(polys[rest[0]].verts, point(way.position)):
                portals = truth.corridor(polys, rest)
                line = way.smooth_path(mesh)
                judge_line(t, "smooth_path on the way", says, line, way.position, portals, way.goal)
                if mended:
                    straight = [mesh.find_path(way.position, way.goal)]
                    if straight[0]:
                        best = truth.shortest_string(point(way.position), truth.corridor(polys, straight[0]), point(way.goal))[0]
                        got = sum((distance(point(p), point(r)) for p, r in zip(line, line[1:])), Roots())
                        t.add("replan_local, against a whole replan", max(0.0, float(got - best) / float(best)) if best.terms else 0, None, says=says)


@sweep(2)
def floors(rng, rules, t):
    """Two rows of rooms, one above the other and joined at one end, so that two polygons hold every point: whatever way a corridor is
    mended, it is a chain of neighbours."""
    for _ in range(400):
        mesh, n = model.NavMesh(rules), rng.randint(3, 6)
        for k in range(2 * n + 1):
            i, beside = (n if k == 2 * n else k % n), [n - 1, 2 * n - 1] if k == 2 * n else [j for j in (k - 1, k + 1) if j >= 0 and j // n == k // n]
            mesh.add_poly(model.NavPoly(k, [(float(i), 0.0), (i + 1.0, 0.0), (i + 1.0, 1.0), (float(i), 1.0)], beside + [2 * n] * (k % n == n - 1), rng.choice((1.0, 1.0, 3.0)), k // n % 2))
        polys = [*range(rng.randrange(n), n), 2 * n, *range(2 * n - 1, n + rng.randrange(n) - 1, -1)][::rng.choice((1, -1))]
        way = smooth.PathCorridor(polys, *(tuple(map(M.f32, flat.centroid(mesh.polys[i].vertices))) for i in (polys[0], polys[-1])), rng.choice((0, 0, 1)))
        way.replan_local(mesh, rng.randint(1, len(polys)))
        rest = way.polys[way.current:]
        broken = [(i, j) for i, j in zip(rest, rest[1:]) if j not in mesh.polys[i].neighbors]
        t.add("replan_local under another floor", wrong=f"{polys} became {rest}: {broken}" if broken else "", says=f"{n} rooms")


@sweep(4)
def pushed_off(rng, rules, t):
    """An agent pushed into a polygon beside its corridor, some way ahead, that is to rejoin it at the next polygon but one."""
    for _ in range(500):
        mesh = priced(rng, plan(rng, rules, FRAMES[0]), "unit")
        way = smooth.PathCorridor.find(mesh, spot(rng, mesh, 0), spot(rng, mesh, 0))
        if not way or len(way.polys) < 4:
            continue
        beside = [j for i in way.polys[2:] for j in mesh.polys[i].neighbors if j not in way.polys]
        if not beside:
            continue
        old, polys = list(way.polys), exact_polys(mesh)
        way.move_position(mesh, tuple(map(M.f32, flat.centroid(mesh.polys[rng.choice(beside)].vertices))))
        way.replan_local(mesh, way.current + 1)
        rest, says = way.polys[way.current:], f"{old} {way.polys} {shown(mesh, way.position, way.goal)}"
        t.add("pushed off, no polygon twice", wrong=f"{way.polys}" if len(set(way.polys)) < len(way.polys) else "", says=says)
        judge_line(t, "pushed off, smooth_path", says, way.smooth_path(mesh), way.position, truth.corridor(polys, rest), way.goal)


@sweep(2)
def pushed_back(rng, rules, t):
    """An agent pushed off its way, that has a new one, and is then in a polygon behind it: from there too the corridor is a chain."""
    for _ in range(400):
        mesh = priced(rng, plan(rng, rules, FRAMES[0]), "unit")
        way = smooth.PathCorridor.find(mesh, spot(rng, mesh, 0), spot(rng, mesh, 0))
        if not way or len(way.polys) < 3:
            continue
        for among in (way.polys[1:-1], range(len(mesh.polys))):
            way.move_position(mesh, tuple(map(M.f32, flat.centroid(mesh.polys[rng.choice(among)].vertices))))
        old = list(way.polys)
        way.replan_local(mesh, way.current + rng.randint(1, 3))
        if way.current:
            way.move_position(mesh, tuple(map(M.f32, flat.centroid(mesh.polys[rng.choice(way.polys[:way.current])].vertices))))
        rest = way.polys[way.current:]
        gaps = [(i, j) for i, j in zip(rest, rest[1:]) if j not in mesh.polys[i].neighbors]
        t.add("pushed back", wrong=f"{old} became {way.polys}, from {way.current} on with {gaps}" if gaps else "", says=shown(mesh, way.position))


@sweep(3)
def turned_round(rng, rules, t):
    """An agent on its way finds the polygon ahead shut, and is to rejoin its way behind that: the new one often leads back first."""
    for _ in range(150):
        mesh = priced(rng, plan(rng, rules, FRAMES[0]), "unit")
        for _ in range(6):
            way = smooth.PathCorridor.find(mesh, spot(rng, mesh, 0), spot(rng, mesh, 0))
            if not way or len(way.polys) < 4:
                continue
            old, k = list(way.polys), rng.randrange(1, len(way.polys) - 2)
            way.move_position(mesh, tuple(map(M.f32, flat.centroid(mesh.polys[old[k]].vertices))))
            mesh.set_poly_cost(old[k + 1], INF)
            if way.replan_local(mesh, k + 2):
                gaps = [(i, j) for i, j in zip(way.polys, way.polys[1:]) if j not in mesh.polys[i].neighbors]
                says = f"{old} at {k} became {way.polys} at {way.current} {shown(mesh, way.position, way.goal)}"
                t.add("turned round, no polygon twice", wrong=f"{way.polys}" if gaps or len(set(way.polys)) < len(way.polys) else "", says=says)
            mesh.set_poly_cost(old[k + 1], 1.0)


@sweep(4)
def detours(rng, rules, t):
    """How much longer the string of `find_path`'s corridor is than the shortest way over the mesh: it goes by the middles of
    polygons, so there is no bound."""
    for _ in range(90):
        mesh = priced(rng, rng.choice((plan, baked))(rng, rules, FRAMES[0]), "unit")
        polys, a, b = exact_polys(mesh), spot(rng, mesh, 0), spot(rng, mesh, 0)
        path = mesh.find_path(a, b)
        if path is None or len(polys) > 9:
            continue
        best, stack = None, [[i] for i in truth.holding(polys, point(a))]
        while stack:
            way = stack.pop()
            if plane.contains(polys[way[-1]].verts, point(b)):
                long = truth.shortest_string(point(a), truth.corridor(polys, way), point(b))[0]
                best = long if best is None or long < best else best
            stack += [[*way, j] for j in polys[way[-1]].neighbors if j not in way]
        got = truth.shortest_string(point(a), truth.corridor(polys, path), point(b))[0]
        if best is not None and best.terms:
            t.add("the string of a corridor, against the shortest", max(0.0, float(got - best) / float(best)), None, says=shown(mesh, a, b, path))


@sweep(2)
def simplified(rng, rules, t):
    """`funnel_smooth` against its sentence: a waypoint goes when the way turns by less than a sine of 0.26 there."""
    for _ in range(300):
        size = rng.choice((1, 1, 1e-4, 1e5))
        points = [(0.0, 0.0)]
        for _ in range(rng.randint(0, 9)):
            a, far = rng.choice((rng.uniform(-.4, .4), rng.random() * math.tau)), rng.choice((1, 5, 0)) * size
            points.append((M.f32(points[-1][0] + far * math.cos(a)), M.f32(points[-1][1] + far * math.sin(a))))
        want, last = points[:1], points[0]
        for mid, after in zip(points[1:], points[2:]):
            (px, py), (mx, my), (ax, ay) = point(last), point(mid), point(after)
            u, v = (mx - px, my - py), (ax - mx, ay - my)
            sizes = (u[0] ** 2 + u[1] ** 2) * (v[0] ** 2 + v[1] ** 2)
            if sizes and ((u[0] * v[1] - u[1] * v[0]) ** 2 > F(26, 100) ** 2 * sizes or u[0] * v[0] + u[1] * v[1] < 0):
                want.append(mid)
                last = mid
        want += points[-1:] if len(points) > 1 else []
        got = smooth.funnel_smooth(points, rules)
        t.add("funnel_smooth", wrong="" if got == want else f"{got}, not {want}", says=f"{points}")


# E1 changes what a centroid is, so the searches judge it by the costs it gives.
for rule, names in {
    "f64": "spots mesh_paths", "exact_signs": "outlines spots scales", "own_origin": "middles near_ties", "area_centroid": "mesh_paths",
    "zero_tests": "outlines spots chances sleeves simplified", "whole_outline": "odd_inputs tangled", "no_spikes": "patches heaps",
    "once_round": "tangled heaps",
    "every_border": "mesh_paths carved", "cost_checked": "mesh_paths odd_inputs", "costs_apart": "mesh_paths odd_inputs", "walk_to_links": "mesh_paths",
    "nearest_end": "mesh_paths far_beside", "exact_places": "far_square as_near obstacles", "partial_charged": "mesh_paths", "overlap_blocks": "carved", "finite_only": "spots odd_inputs",
    "chances_held": "odd_inputs",
    "on_the_mesh": "spots chances", "noise_room": "chances", "near_walls": "beside_walls along_walls", "folds_empty": "folded_flat", "whole_border": "strung", "exact_border": "strung", "far_border": "eroded",
    "once": "strung sleeves corridors", "loops_cut": "corridors pushed_off", "goal_kept": "corridors", "tail_met": "floors", "behind_led": "pushed_back",
    "ends_in_line": "aligned", "line_by_hair": "at_an_angle in_a_door", "last_leg": "aligned sleeves", "behind_once": "turned_round",
}.items():
    needs(rule, names)
