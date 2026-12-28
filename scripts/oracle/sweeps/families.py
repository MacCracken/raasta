"""The sweeps of the mesh families: `mesh3d`, `tiled` and `multilayer`."""
import math
from fractions import Fraction as F
from itertools import product

import mpfr_ref as M
from model import mesh3d as solid, plane as flat
from model.mesh import NavMesh, NavPoly
from model.multilayer import MultiLayerNavMesh
from model.rules import EPSILON
from model.tiled import TiledNavMesh
from truth import mesh as truth, plane, space
from truth.exact import Wrong, distance, point, q

from . import HAIR, INF, NAN, needs, sweep
from .mesh import COSTS, at_zero, baked, beside, exact_polys, on_a_side, plan, priced, radical, shown, spot, ulp

PLACES = ((0, 1), (0, 1), (0, 1), (100, 1), (1e4, 1), (1e6, 1), (0, 1e-2), (0, 1e-5), (0, 1e4))
SIZES = (1.0, 10.0, 10.0, 0.1, 3.3, 10.1, 64.0, 1e-3, 1e4)


# ── ground in space ─────────────────────────────────────────────────────────────────────────────────────────────────

def lifted(rng, rules, frame=None):
    """A mesh in space: a plan of rooms or a baked outline on one slope, hills of triangles, a street of ramps with ridges and valleys, or
    two storeys with a stair between them; now and then standing on its side."""
    far, size = frame or rng.choice(PLACES)
    kind = rng.choice(("slope", "slope", "hills", "hills", "street", "street", "storeys"))
    if kind == "slope":
        ground = rng.choice((plan, baked))(rng, rules, (far, size))
        a, b = (rng.choice((0, 0, 1, -1, rng.uniform(-2, 2), rng.uniform(-30, 30))) for _ in range(2))
        o = ground.polys[0].vertices[0]
        polys = [([(x, o[0] + a * (x - o[0]) + b * (z - o[1]), z) for x, z in p.vertices], p.neighbors) for p in ground.polys]
    elif kind == "hills":
        w, h = rng.randint(1, 4), rng.randint(1, 3)
        spots = {(i, k): (far + size * (i + rng.choice((0, 0, rng.uniform(-.3, .3)))), far + size * rng.choice((0, .5, rng.uniform(-1, 1))),
                          size * (k + rng.choice((0, 0, rng.uniform(-.3, .3))))) for i in range(w + 1) for k in range(h + 1)}
        rings = []
        for i, k in product(range(w), range(h)):
            a, b, c, d = (i, k), (i, k + 1), (i + 1, k + 1), (i + 1, k)
            rings += rng.choice(([(a, b, c), (a, c, d)], [(a, b, d), (b, c, d)]))
        rings = [r for r in rings if rng.random() < .93] or rings
        polys = [([spots[c] for c in r], [j for j, s in enumerate(rings) if len({*r} & {*s}) == 2]) for r in rings]
    elif kind == "street":
        n, wide = rng.randint(2, 6), rng.choice((1, 2))
        ups = [rng.choice((0, 1, -1, rng.uniform(-2, 2))) for _ in range(n + 1)]
        polys = [([(far + size * x, far + size * ups[x], size * z), (far + size * x, far + size * ups[x], size * (z + 1)),
                   (far + size * (x + 1), far + size * ups[x + 1], size * (z + 1)), (far + size * (x + 1), far + size * ups[x + 1], size * z)],
                  [j for d, on in ((-wide, x > 0), (wide, x < n - 1), (-1, z > 0), (1, z < wide - 1)) if on and 0 <= (j := x * wide + z + d) < n * wide])
                 for x in range(n) for z in range(wide)]
    else:
        ground = plan(rng, rules, (far, size))
        n, up, tilt = len(ground.polys), size * rng.choice((.3, 2, 3)), rng.choice((0, 0, .5))
        x0 = ground.polys[0].vertices[0][0]
        polys = [([(x, far + up * s + tilt * (x - x0), z) for x, z in p.vertices], [j + s * n for j in p.neighbors]) for s in (0, 1) for p in ground.polys]
        i = rng.randrange(n)
        polys[i][1].append(i + n)
        polys[i + n][1].append(i)
        rng.shuffle(order := list(range(2 * n)))
        polys = [(polys[k][0], [order.index(j) for j in polys[k][1]]) for k in order]
    side = rng.random() < .15
    mesh = solid.NavMesh3D(rules)
    for k, (ring, beside) in enumerate(polys):
        ring = [tuple(M.f32(c) for c in ((v[1], v[0], v[2]) if side else v)) for v in ring]
        mesh.add_poly(NavPoly(k, ring[::-1] if rng.random() < .1 else ring, beside))
    return mesh


def stand(rng, mesh, off=.1):
    """A point of a mesh in space: on a corner, the middle of a side or anywhere in a polygon, and then often at some height over it."""
    v = rng.choice(mesh.polys).vertices
    size = max(max(c) - min(c) for c in zip(*v)) or 1.0
    k, way = rng.randrange(len(v)), rng.random()
    if way < .2:
        p = v[k]
    elif way < .35:
        p = tuple((a + b) / 2 for a, b in zip(v[k], v[k - 1]))
    elif way < .5:                                              # over a side, but for rounding
        w = rng.random()
        p = tuple(a + w * (b - a) for a, b in zip(v[k], v[k - 1]))
    else:
        weights = [rng.random() for _ in v]
        p = tuple(sum(w * c[m] for w, c in zip(weights, v)) / sum(weights) for m in range(3))
    up = rng.choice((0, 0, 0, 0, ulp(p[1] or size), -ulp(p[1] or size), size * .1, size, size * rng.uniform(-3, 3)))
    if rng.random() < off:
        p = tuple(c + size * rng.uniform(-2, 2) for c in p)
    return M.f32(p[0]), M.f32(p[1] + up), M.f32(p[2])


def corners(mesh):
    return [[point(v) for v in p.vertices] for p in mesh.polys]


def thin(poly):
    """How much larger the products of a polygon's area are than the area: what rounding in f64 is multiplied by."""
    n, made = space.normal(poly), [F(0)] * 3
    for a, b in zip(poly[1:], poly[2:]):
        u, w = space.minus(a, poly[0]), space.minus(b, poly[0])
        for k, i, j in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
            made[k] += abs(u[i] * w[j]) + abs(u[j] * w[i])
    return math.sqrt(sum(map(float, made)) ** 2 / float(space.dot(n, n))) if any(n) else INF


def wide(poly, *more):
    return float(max(abs(a - b) for v in (*poly, *more) for a, b in zip(v, poly[0])))


@sweep(8)
def in_space(rng, rules, t):
    """The normal and centroid of a polygon in space, what has a point on it, the heights of the ground, and the nearest of them."""
    for _ in range(40):
        mesh = lifted(rng, rules)
        polys, says = corners(mesh), shown(mesh)
        for k, poly in enumerate(polys):
            v, n = mesh.polys[k].vertices, space.normal(poly)
            loose = thin(poly) * HAIR
            got, size = solid.normal(v, rules), math.sqrt(float(space.dot(n, n)))
            t.close("normal", max(abs(g - float(c) / size) for g, c in zip(got, n)), loose, f"{got}", f"{v}")
            got, want = solid.centroid(v, rules), space.centroid(poly)
            off = max(abs(float(q(g) - c)) for g, c in zip(got, want))
            t.close("centroid in space", off, wide(poly) * loose + max(map(abs, map(float, want))) * HAIR, f"{got}, not {tuple(map(float, want))}", f"{v}")
        for _ in range(5):
            foot_on_side(rng, rules, t)
            noise_holds(rng, rules, t)
            ring, w = rng.choice(slivers(rng)), rng.uniform(-2, 3)
            has_foot(rules, t, ring, tuple(M.f32(a + w * (b - a)) for a, b in zip(ring[0], ring[1])))
            rounded(rng, rules, slivers(rng) if rng.random() < .7 else [p.vertices for p in mesh.polys], t)
        for _ in range(10):
            p = stand(rng, mesh, .3)
            e = point(p)
            for k in range(len(polys)):
                has_foot(rules, t, mesh.polys[k].vertices, p)
            t.judge("find_poly_at in space", f"{p} {says}", judge_nearest, polys, e, mesh.find_poly_at(p))
            found = space.heights(polys, e[0], e[2])
            noise = {i: slack(polys[i], e) for i, _ in found}
            got = mesh.sample_height(p[0], p[2])
            fine = got is None if not found else got is not None and abs(q(got) - found[0][1]) <= ulp(float(found[0][1])) * .5 + noise[found[0][0]]
            t.add("sample_height", wrong="" if fine and (got is None or got == M.f32(got)) else f"{got}, not {[float(h) for _, h in found[:1]]}",
                  says=f"{p} {says}")
            got = mesh.snap_to_surface(p)
            least = min((abs(h - e[1]) for _, h in found), default=0)
            fine = got is None if not found else got is not None and (got[0], got[2]) == (p[0], p[2]) and any(
                abs(q(got[1]) - h) <= ulp(float(h)) * .5 + noise[i] and abs(h - e[1]) <= least + 2 * max(noise.values()) for i, h in found)
            t.add("snap_to_surface", wrong="" if fine else f"{got}, not one of {[float(h) for _, h in found]}", says=f"{p} {says}")
            if got is not None:                                 # an agent put on the ground is on the mesh
                t.add("find_poly_at, on the ground", wrong="" if mesh.find_poly_at(got) is not None else "none", says=f"{got} {says}")


def has_foot(rules, t, ring, p):
    poly, e = [point(v) for v in ring], point(p)
    got, want = solid.foot(ring, p, rules), space.holds(poly, e)
    bad = got != want and (want or beyond(poly, e) > wide(poly, e) * HAIR)
    t.add("contains_point_projected", wrong=f"{got}, not {want}" if bad else "", says=f"{p} {ring}")


def noise_holds(rng, rules, t):
    """What f64 makes of a point beside a side is as near to the exact value as it says, on corners of any scale."""
    scale = rng.choice((1, 1, 1e3, 1e6))
    ring = [tuple(M.f32(rng.uniform(-9, 9) * rng.choice((1, 1, scale))) for _ in range(3)) for _ in range(rng.choice((3, 3, 5)))]
    if rng.random() < .5:                                       # a needle
        w = rng.uniform(-.5, 1.5)
        ring = [ring[0], ring[1], tuple(M.f32(a + w * (b - a)) for a, b in zip(*ring[:2]))]
    p = tuple(M.f32(c + rng.choice((0, scale)) * rng.uniform(-9, 9)) for c in rng.choice(ring))
    if rng.random() < .5:                                       # close to the line of the side
        w = rng.uniform(-3, 3)
        p = tuple(M.f32(a + w * (b - a)) for a, b in zip(*ring[:2]))
    n, sizes = solid.newell(ring, rules)
    a, b, e, exact = point(ring[0]), point(ring[1]), point(p), space.normal([point(v) for v in ring])
    s, noise = solid.beside(ring[0], ring[1], p, n, sizes)
    off = abs(q(s) - space.dot(space.cross(space.minus(b, a), space.minus(e, a)), exact))
    t.add("beside a side, to the noise it states", wrong="" if off <= q(noise) else f"{float(off):.3g} off, over {noise:.3g}", says=f"{p} {ring}")


def foot_on_side(rng, rules, t):
    """A foot exactly on a slanted side: the point is a corner or a point of the side, and once the normal away from it, in whole numbers."""
    a, u, w = ([rng.randint(-2000, 2000) for _ in range(3)] for _ in range(3))
    n, j, s = space.cross(u, w), rng.randint(0, 4), rng.choice((1, -1))
    ring = [tuple(map(float, v)) for v in (a, [x + 4 * y for x, y in zip(a, u)], [x + 4 * y for x, y in zip(a, w)])]
    p = tuple(float(x + j * y + s * z) for x, y, z in zip(a, u, n))
    if any(n):
        t.add("a foot on a side", wrong="" if solid.foot(ring, p, rules) else "lost", says=f"{p} {ring}")


def slivers(rng):
    """Two needles on either side of one line. Far from the origin hardly an f32 point lies in them."""
    far = rng.choice((1, 1e4, 1e6))
    spots = [tuple(M.f32(s * far + rng.uniform(-9, 9)) for s in (1, -1, 1)) for _ in range(2)]
    tips = [tuple(M.f32((x + y) / 2 + rng.uniform(-2, 2) * far * 2.0 ** -23) for x, y in zip(*spots)) for _ in range(2)]
    return [[spots[0], spots[1], tips[0]], [spots[1], spots[0], tips[1]]]


def rounded(rng, rules, rings, t):
    """The f32 point for one of a polygon: of the 27 about it the nearest that the polygon has, or else that another has."""
    ring = rng.choice(rings)
    w = [rng.random() ** 2 for _ in ring]
    p = tuple(sum(a * b for a, b in zip(w, c)) / sum(w) for c in zip(*ring))
    got, r = solid.placed(p, ring, rules, rings), tuple(map(M.f32, p))

    def has(some, c):
        return any(len(v) > 2 and (space.over(v, point(c)) or space.holds(v, point(c))) for v in ([point(x) for x in s] for s in some))

    def gap(c):
        return sum((q(a) - q(b)) ** 2 for a, b in zip(c, p))
    about = sorted(steps_about(r, [ring]), key=gap)
    want = next((c for some in ([ring], rings) for c in ([r] if some == [ring] and has(some, r) else about) if has(some, c)), r)
    fine = got == want or abs(float(gap(got) - gap(want))) <= float(gap(want)) * 1e-9 and has(rings, got) or any(
        beyond([point(v) for v in s], point(got)) <= wide(s, got) * HAIR for s in rings)
    t.add("the f32 point for one of the ground", wrong="" if fine else f"{got}, not {want}", says=f"{p} {ring} {rings}")


def steps_about(p, polys):
    """An f32 point and the 26 a step from it."""
    return product(*beside(p, polys))


def slack(poly, p):
    """What f64 may miss of the height of a slope: more where it is steep."""
    n = space.normal(poly)
    steep = 1 + float(max(abs(n[0]), abs(n[2])) / abs(n[1]))
    return (wide(poly, p) * steep * thin(poly) + abs(float(poly[0][1]))) * HAIR


def beyond(poly, p):
    """How far the foot of p is from the nearest side, along the plane."""
    if not any(space.normal(poly)):
        return INF
    s, ring, out = space.foot(poly, p), [space.foot(poly, v) for v in poly], INF
    for a, b in zip(ring, [*ring[1:], *ring[:1]]):
        u, w = space.minus(b, a), space.minus(s, a)
        k = min(max(F(space.dot(u, w)) / space.dot(u, u), F(0)), F(1)) if any(u) else F(0)
        d = tuple(x - k * y for x, y in zip(w, u))
        out = min(out, math.sqrt(float(space.dot(d, d))))
    return out


def judge_nearest(polys, p, got):
    """Of the polygons that p is over or has its foot on, one that is nearest, to the last places of f64."""
    found = space.standing_on(polys, p)
    if got is None or got not in found:
        if got is not None and beyond(polys[got], p) <= wide(polys[got], p) * HAIR:
            return 0
        if got is None and not found:
            return 0
        raise Wrong(f"{got}, where {found} are under it or at its foot")
    least = min(found.values())
    off = float(found[got] - least)
    if off > (wide(polys[got], p) * thin(polys[got]) + abs(float(max(p, key=abs)))) * HAIR:
        raise Wrong(f"{got} is {off:.3g} farther than the nearest of {found}")
    return 0


def judge_path(path, polys, start, goal):
    """`judge_in_space`, for the points asked or for ones that are next to them to the last places of f64: a point a hair outside a polygon
    may count as on its side. The move is along the plane, to the side, and is held to the same bound as in `has_foot`."""
    def beside(p):
        out = [p]
        for v in (r.verts for r in polys):
            if any(space.normal(v)) and not space.holds(v, p) and beyond(v, p) <= wide(v, p) * HAIR:
                out.append(tuple(a + b - c for a, b, c in zip(p, space.nearest(v, p), space.foot(v, p))))
        return out
    first = None
    for a, b in product(beside(start), beside(goal)):
        try:
            return truth.judge_in_space(path, polys, a, b)
        except Wrong as e:
            first = first or e
    raise first


@sweep(8)
def space_paths(rng, rules, t):
    """Paths over ground in space, from and to its corners, its creases, its inside and the air over it."""
    for _ in range(40):
        mesh = lifted(rng, rules)
        costs = COSTS[rng.choice(list(COSTS))]
        for p in mesh.polys:
            p.cost = M.f32(rng.choice(costs))
            rng.shuffle(p.neighbors)
        mesh.min_cost = min(p.cost for p in mesh.polys)
        polys = [truth.Poly(v, p.neighbors, p.cost) for v, p in zip(corners(mesh), mesh.polys)]
        for _ in range(5):
            a, b = stand(rng, mesh), stand(rng, mesh)
            if rng.random() < .3:
                a = mesh.snap_to_surface(a) or a
            t.judge("find_path in space", shown(mesh, a, b), judge_path, mesh.find_path(a, b), polys, point(a), point(b))


@sweep(4)
def space_middles(rng, rules, t):
    """The distance of two centroids in space, which a search adds up: as good far from the origin as near it. And two ways round whose
    costs are all but equal."""
    for _ in range(40):
        mesh = lifted(rng, rules)
        for p, r in zip(mesh.polys, mesh.polys[1:]):
            one, two = ([point(v) for v in s.vertices] for s in (p, r))
            got = solid.between(solid.middle(p.vertices, rules), solid.middle(r.vertices, rules), rules.e)
            want = float(distance(space.centroid(one), space.centroid(two)))
            off = abs(got - want) / max(want, wide(one, *two))
            t.close("distance of two centroids in space", off, max(thin(one), thin(two)) * HAIR, f"{got}", f"{p.vertices} {r.vertices}")
    for _ in range(25):
        far, step = rng.choice(((0, 2.0 ** -8), (1e4, 2.0 ** -10), (1e6, .0625), (8e6, .5)))

        def tri(x, y, z):
            return [tuple(M.f32(s * far + 8 * step * (c + d + rng.randint(-4, 4) / 8)) for s, c, d in zip((1, -1, 1), (x, y, z), e))
                    for e in ((-1, 0, -1), (0, 0, 1), (1, 0, -1))]
        first, last = tri(0, 0, 0), tri(8, 0, 0)

        def cost(v):
            m = [solid.middle(s) for s in (first, v, last)]
            return solid.between(m[0], m[1], float) + solid.between(m[1], m[2], float)
        ways = sorted((cost(v), s, v) for s in (4, -4) for v in (tri(4, 0, s) for _ in range(400)))
        _, over, under = min((r[0] - p[0], p[2], r[2]) for p, r in zip(ways, ways[1:]) if p[1] != r[1] and p[0] != r[0])
        mesh = solid.NavMesh3D(rules)
        for k, (v, beside) in enumerate(((first, (1, 2)), (over, (0, 3)), (under, (0, 3)), (last, (1, 2)))):
            mesh.add_poly(NavPoly(k, v, beside))
        a, b = (tuple(M.f32(sum(c) / 3) for c in zip(*v)) for v in (first, last))
        a, b = mesh.snap_to_surface(a) or a, mesh.snap_to_surface(b) or b
        polys = [truth.Poly(v, p.neighbors, p.cost) for v, p in zip(corners(mesh), mesh.polys)]
        t.judge("find_path in space, near ties", shown(mesh, a, b), judge_path, mesh.find_path(a, b), polys, point(a), point(b))


@sweep(4)
def space_chances(rng, rules, t):
    """A random point of the ground in space is on it, no farther off than an f32 must be, and as many as its share of the area lie on
    either side of a cut, but for those that rounding takes across."""
    for _ in range(12):
        mesh = lifted(rng, rules)
        polys, says = corners(mesh), shown(mesh)
        for _ in range(30):
            r = [rng.choice((0.0, 1 - 2.0 ** -24, .5, M.f32(rng.random() * (1 - 2 ** -24)))) for _ in range(3)]
            got = mesh.random_point(*r)
            def on(c):
                return any(space.over(v, point(c)) or space.holds(v, point(c)) for v in polys)
            fine = got is not None and (on(got) or not any(map(on, steps_about(got, polys))))       # or else a needle's tip
            if fine:
                away = min(math.sqrt(float(space.dot(d, d))) for v in polys for d in [space.minus(point(got), space.nearest(v, point(got)))])
                fine = away <= 3 * max(map(ulp, (*got, *(c for p in mesh.polys for v in p.vertices for c in v))))
            t.add("random_point in space, on the mesh", wrong="" if fine else f"{got} for {r}", says=says)
        rise, axis = rng.choice((0.0, .5, -1.0, 2.0)), rng.randrange(2)
        ring = [(x, M.f32(rise * (x, z)[axis]), z) for x, z in at_zero(rng)]
        ramp = solid.NavMesh3D(rules)
        ramp.add_poly(NavPoly(0, ring))
        for r in on_a_side(rng, 64):
            got = ramp.random_point(*r)
            fine = space.over([point(v) for v in ring], point(got)) or space.holds([point(v) for v in ring], point(got))
            t.add("random_point in space, on a side at zero", wrong="" if fine else f"{got} for {r}", says=f"{ring}")
        n = 2048
        points = [mesh.random_point(M.f32((k + .5) / n), radical(k, 2), radical(k, 3)) for k in range(n)]
        sizes = [math.sqrt(float(space.dot(m, m))) for m in map(space.normal, polys)]
        for axis, part in product(range(3), (2, 4, 6)):
            lo, hi = (f(p[axis] for v in polys for p in v) for f in (min, max))
            cut = lo + (hi - lo) * F(part, 8)
            got = sum((p[axis] < cut) + (p[axis] <= cut) for p in points if p) / (2 * n)

            def below(c):
                return sum(cut_off(v, axis, c) for v in polys) / sum(sizes)
            share, step = below(cut), q(ulp(float(cut)))
            level = lo == hi or any(len({p[axis] for p in v}) == 1 for v in polys)      # a cut along a polygon parts nothing
            fine = level or abs(got - share) < .03 or below(cut - step) - .03 < got < below(cut + step) + .03
            t.add("random_point in space, evenly spread", wrong="" if fine else f"{got:.3f} below {float(cut)}, not {share:.3f}", says=says)


def there_and_back(rng):
    """A ring that has no area, from any corner on: one that runs to its last corner and back the same way, or a thin polygon so far out that
    f32 has only one side of it. The second may come out with an area."""
    far, n = rng.choice((0, 0, 1e4, 1e6)), rng.randint(1, 4)
    a, b = ([s * far + rng.uniform(-9, 9) for s in (1, -1, 1)] for _ in range(2))
    if rng.random() < .5:
        way = [[s * far + rng.uniform(-9, 9) for s in (1, -1, 1)] for _ in range(n)]
        ring = [a, *way, b, *way[::-1]]
    else:
        parts, off = sorted(rng.random() for _ in range(n)), [rng.uniform(-1, 1) * far * 2.0 ** -26 for _ in range(3)]
        way = [[x + part * (y - x) for x, y in zip(a, b)] for part in parts]
        ring = [a, *([x + o for x, o in zip(p, off)] for p in way), b, *([x - o for x, o in zip(p, off)] for p in way[::-1])]
    k = rng.randrange(len(ring))
    return [tuple(map(M.f32, p)) for p in ring[k:] + ring[:k]]


@sweep(4)
def folded(rng, rules, t):
    """A polygon without area has no direction, has nothing on it, however near, and gets no random point: there is none, or it is on the other
    ground there is."""
    for _ in range(250):
        ring = there_and_back(rng)
        if any(space.normal([point(v) for v in ring])):
            continue
        mesh = solid.NavMesh3D(rules)
        mesh.add_poly(NavPoly(0, ring))
        t.add("the normal of no area", wrong="" if solid.normal(ring, rules) == (0.0, 0.0, 0.0) else f"{solid.normal(ring, rules)}", says=f"{ring}")
        got, want = solid.centroid(ring, rules), space.centroid([point(v) for v in ring])
        off = max(abs(float(q(g) - c)) for g, c in zip(got, want))
        t.close("the middle of no area", off, max(abs(c) for v in ring for c in v) * HAIR, f"{got}, not {tuple(map(float, want))}", f"{ring}")
        r = [M.f32(rng.random()) for _ in range(3)]
        t.add("random_point on no area", wrong="" if mesh.random_point(*r) is None else f"{mesh.random_point(*r)} for {r}", says=f"{ring}")
        for p in (stand(rng, mesh), tuple(M.f32(c + rng.uniform(-90, 90)) for c in ring[0])):
            t.add("find_poly_at on no area", wrong="" if mesh.find_poly_at(p) is None else "found", says=f"{p} {ring}")
        x, y, z = (M.f32(c) for c in ring[0])
        mesh.add_poly(NavPoly(1, [(x, y, z), (x, y, M.f32(z + 8)), (M.f32(x + 8), y, M.f32(z + 8)), (M.f32(x + 8), y, z)]))
        for _ in range(4):
            got = mesh.random_point(*(M.f32(rng.random()) for _ in range(3)))
            t.add("random_point beside no area", wrong="" if got and mesh.find_poly_at(got) == 1 else f"{got}", says=f"{mesh.polys[1].vertices} {ring}")


def cut_off(verts, axis, cut):
    """Twice the area of the part of a polygon in space with a coordinate below a value."""
    out = []
    for a, b in zip(verts, [*verts[1:], *verts[:1]]):
        if a[axis] <= cut:
            out.append(a)
        if (a[axis] < cut < b[axis]) or (b[axis] < cut < a[axis]):
            w = (cut - a[axis]) / (b[axis] - a[axis])
            out.append(tuple(u + w * (v - u) for u, v in zip(a, b)))
    n = space.normal(out) if len(out) > 2 else (0, 0, 0)
    return math.sqrt(float(space.dot(n, n)))


# ── tiles ───────────────────────────────────────────────────────────────────────────────────────────────────────────

def tile_mesh(rng, rules, size, loose=True):
    """Rooms in one tile, whose outer sides are on its border, or near it: a little short of it or over it, at a twentieth of the tile, or
    farther. The rooms along a border are now and then very thin."""
    w, h = rng.randint(1, 3), rng.randint(1, 3)

    def lines(n):
        inner = sorted(rng.choice((k / n, rng.uniform(.1, .9), rng.choice((.02, .03, .97, .96)))) for k in range(1, n))
        ends = [rng.choice((0, 0, 0, .02, -.03, .05, .0500001, -.05, .06)) if loose else 0 for _ in range(2)]
        return [M.f32(size * c) for c in sorted({ends[0], *inner, 1 - ends[1]})]
    xs, ys = lines(w), lines(h)
    cells = [c for c in product(range(len(xs) - 1), range(len(ys) - 1)) if rng.random() < .85] or [(0, 0)]
    rng.shuffle(cells)
    mesh = NavMesh(rules)
    for k, (x, y) in enumerate(cells):
        beside = [cells.index(d) for d in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)) if d in cells]
        ring = [(xs[x], ys[y]), (xs[x + 1], ys[y]), (xs[x + 1], ys[y + 1]), (xs[x], ys[y + 1])]
        if rng.random() < .15:                                  # a corner cut off
            ring[2:3] = [(xs[x + 1], M.f32((ys[y] + ys[y + 1]) / 2)), (M.f32((xs[x] + xs[x + 1]) / 2), ys[y + 1])]
            beside = [j for j in beside if cells[j] not in ((x + 1, y), (x, y + 1))] if rng.random() < .5 else beside
        mesh.add_poly(NavPoly(k, ring[::-1] if rng.random() < .1 else ring, [j for j in beside if rng.random() < .93]))
    return priced(rng, mesh, rng.choice(("unit", "unit", "mixed", "walls", "tiny")))


def world(rng, rules, size=None, loose=True):
    """A world of tiles that were loaded, taken out, baked afresh and joined in some order."""
    size = M.f32(size or rng.choice(SIZES))
    x0, y0 = (rng.choice((0, 0, -1, rng.randint(-9, 9), rng.randint(-10 ** 5, 10 ** 5), rng.randint(-10 ** 7, 10 ** 7))) for _ in range(2))
    places = [(x0 + x, y0 + y) for x, y in product(range(rng.randint(1, 3)), range(rng.randint(1, 3))) if rng.random() < .9] or [(x0, y0)]
    tiles = TiledNavMesh(size, rules)
    rng.shuffle(places)
    for p in places:
        tiles.load_tile(p, tile_mesh(rng, rules, size, loose))
        if rng.random() < .5:
            tiles.rebuild_tile_connections(p)
    tiles.rebuild_connections()
    for _ in range(rng.choice((0, 0, 3))):
        p = rng.choice(places)
        act = rng.random()
        if act < .3:
            tiles.unload_tile(p)
        elif act < .8:
            tiles.load_tile(p, tile_mesh(rng, rules, size, loose))
            tiles.rebuild_tile_connections(p)
        else:
            tiles.rebake_tile(p, [(0.0, 0.0), (size, 0.0), (size, M.f32(size / 2)), (M.f32(size / 2), size), (0.0, size)])
    return tiles


def exact_tiles(tiles):
    return {k: exact_polys(m) for k, m in tiles.tiles.items()}


def told(tiles, *more):
    return f"{more} size {tiles.size} " + " | ".join(f"{k} {shown(m)}" for k, m in sorted(tiles.tiles.items()))


def somewhere(rng, tiles):
    """A position in the world: a point of some tile's ground, often on a border between tiles or an f32 beside one."""
    tile = rng.choice(sorted(tiles.tiles))
    p = spot(rng, tiles.tiles[tile], .05)
    p = [k * tiles.size + c for k, c in zip(tile, p)]
    for m in (0, 1):
        if rng.random() < .3:
            p[m] = M.f32((tile[m] + rng.randint(0, 1)) * tiles.size)
            if rng.random() < .4:
                p[m] = flat.next32(p[m], rng.random() < .5)
    return tuple(map(M.f32, p))


@sweep(8)
def tile_places(rng, rules, t):
    """The tile of a position, on its borders, a step of f32 beside them, and out to where tiles are smaller than such a step."""
    for _ in range(700):
        size = M.f32(rng.choice((*SIZES, rng.uniform(.01, 100), 10.0 ** rng.uniform(-6, 6))))
        tiles = TiledNavMesh(size, rules)
        k = [rng.choice((0, -1, 1, rng.randint(-99, 99), rng.randint(-2 ** 22, 2 ** 22), rng.randint(-2 ** 31, 2 ** 31 - 1))) for _ in range(2)]
        p = tuple(M.f32(size * rng.choice((c, c, c + rng.random()))) for c in k)
        p = tuple(rng.choice((c, flat.next32(c, True), flat.next32(c, False))) for c in p)
        if rng.random() < .1:                                   # one part in 2⁵⁵ short of tile k, which a quotient in f64 cannot tell
            s = rng.randrange(2 ** 23 + 1, 2 ** 24, 2)
            size, x = s * 2.0 ** -20, float((pow(s, -1, 2 ** 31) * s - 1) // 2 ** 31) * 2.0 ** 11
            tiles, p = TiledNavMesh(size, rules), (x, -x)
        got, want = tiles.world_to_tile(p), tuple(math.floor(q(c) / q(size)) for c in p)
        if all(-2 ** 31 <= c < 2 ** 31 for c in want):
            t.add("world_to_tile", wrong="" if got == want else f"{got}, not {want}", says=f"{p} size {size}")
            here = tiles.local(p, got)
            inside = all(0 <= x < size for x in here)
            exact = truth.in_tile(point(p), got, size)
            off = max(abs(q(a) - b) for a, b in zip(here, exact)) / q(size)
            t.add("a position in its tile", wrong="" if inside and off <= F(1, 2 ** 52) else f"{here} is {float(off):.3g} of a tile off", says=f"{p} size {size}")
        k = tuple(k)
        want = tuple(nearest32(c * q(size)) for c in k)
        t.add("origin", wrong="" if tiles.origin(k) == want else f"{tiles.origin(k)}, not {want}", says=f"{k} size {size}")
        s, off = rng.randrange(2 ** 23 + 1, 2 ** 24, 2), rng.choice((1, -1))    # one part in 2⁵⁵ beside the middle of two f32s, which a product in f64 is on
        j = (2 ** 30 + off) * pow(s, -1, 2 ** 31) % 2 ** 31
        s, j = s * 2.0 ** rng.randint(-24, -18), (j, -j)
        got, want = TiledNavMesh(s, rules).origin(j), tuple(nearest32(c * q(s)) for c in j)
        t.add("origin, all but between two f32s", wrong="" if got == want else f"{got}, not {want}", says=f"{j} size {s}")
        m = tuple(c + rng.choice((-1, 0, 1, rng.randint(-4, 4))) for c in k)     # thin ground on both sides of a border, or tiles away from it
        one, two = ([(M.f32(size * a), M.f32(size * b)) for a, b in ((x, y), (x + w, y), (x + w, y + w), (x, y + w))]
                    for x, y, w in ((*(rng.choice((0, 1e-12, 1 - 1e-6, .3)) for _ in "xy"), rng.choice((1e-6, .4))) for _ in "ab"))
        got = tiles._apart((k, flat.middle(one, rules)), (m, flat.middle(two, rules)))
        a, b = (tuple(c + s * q(size) for c, s in zip(plane.centroid([point(v) for v in r]), at)) for r, at in ((one, k), (two, m)))
        want = float(distance(a, b))
        t.close("distance of two centroids over a border", abs(got - want), max(want, *(r[1][0] - r[0][0] for r in (one, two))) * HAIR, f"{got}, not {want}",
                f"{one} in {k}, {two} in {m}, size {size}")


def nearest32(x):
    """The f32 nearest an exact number, by comparing it with its neighbours."""
    near = M.f32(float(x))
    return min((near, flat.next32(near, True), flat.next32(near, False)), key=lambda c: (abs(q(c) - x), M.bits32(c) & 1))


@sweep(16)
def tile_paths(rng, rules, t):
    """Which polygons are joined across borders, and which not yet, and paths over worlds of tiles that come and go."""
    for _ in range(16):
        tiles = world(rng, rules)
        if not tiles.tiles:
            continue
        exact, says = exact_tiles(tiles), told(tiles)
        joins = list(truth.tile_borders(exact, tiles.size))
        got = [(a, b) for a, b, _ in tiles.joins]
        t.add("joined across borders", wrong="" if sorted(got) == sorted(joins) else f"{sorted(set(got) ^ set(joins))} joined or not", says=says)
        old = list(tiles.joins)
        tiles.rebuild_connections()
        order = sorted(joins, key=lambda j: (j[0][0], j[1][0][1] - j[0][0][1], j[0][1], j[1][1]))     # a tile's right border before its top one
        t.add("joined in order", wrong="" if old == tiles.joins and [j[:2] for j in old] == order else "another order than all built at once", says=says)
        for a, b, cost in tiles.joins:
            far = distance(*(tuple(c + k * q(tiles.size) for c, k in zip(plane.centroid(exact[s][i].verts), s)) for s, i in (a, b)))
            t.close("the cost of a join", abs(q(cost) - q(float(far))) - q(ulp(float(far))) / 2, max(float(far), tiles.size) * HAIR, f"{cost}, not {float(far)}", f"{a} {b} {says}")
        for _ in range(5):
            a, b = somewhere(rng, tiles), somewhere(rng, tiles)
            path, line = tiles.find_polygons(a, b), tiles.find_path(a, b)
            t.judge("find_path over tiles", f"{a} {b} {says}", truth.judge_tiled, path, exact, tiles.size, point(a), point(b), joins)
            if path:
                want = [tuple(c + k * q(tiles.size) for c, k in zip(plane.centroid(exact[s][i].verts), s)) for s, i in path]
                off = max(abs(q(g) - w) - q(ulp(float(w))) / 2 for p, r in zip(line, want) for g, w in zip(p, r))
                t.close("waypoints of a path over tiles", off if len(line) == len(path) else INF, (max(abs(c) for w in want for c in w) + q(tiles.size)) * q(HAIR), f"{line}",
                        f"{path} {says}")
        last = max(tiles.tiles)                                 # as in a document whose joins lead to a tile that is not there, and then comes
        tiles.load_tile(last, tiles.tiles.pop(last))
        t.add("a tile that comes is joined to nothing", wrong="" if [j[:2] for j in tiles.joins] == [j for j in order if last not in (j[0][0], j[1][0])] else
              f"joined to {last}", says=says)


@sweep(4)
def tile_ties(rng, rules, t):
    """Two ways round through the tile between, far from the origin, whose costs are all but equal."""
    for _ in range(20):
        size = M.f32(rng.choice((8.0, 10.1, 3.3)))
        k = (rng.choice((0, 10 ** 3, 10 ** 5, 10 ** 6)), -rng.choice((0, 10 ** 3, 10 ** 5, 10 ** 6)))

        def quad(x, y, wide=True):
            """Its sides on the tile's borders are straight; the others are anywhere."""
            lo, hi = (0.0, size) if wide else (M.f32(size * x), M.f32(size * (x + .5)))
            a, b, c, d = (M.f32(size * (y + s + rng.randint(-99, 99) / 2000)) for s in (0, 0, .2, .2))
            return [(lo, a), (hi, b), (hi, c), (lo, d)]
        one, two = ([(e, 0.0), (e + size / 2, 0.0), (e + size / 2, size), (e, size)] for e in (size / 2, 0.0))
        one, two = ([tuple(map(M.f32, v)) for v in s] for s in (one, two))
        ends = [((k[0], k[1]), flat.middle(one)), ((k[0] + 2, k[1]), flat.middle(two))]
        world_ = TiledNavMesh(size, rules)

        def cost(v):
            m = ((k[0] + 1, k[1]), flat.middle(v))
            return TiledNavMesh(size)._apart(ends[0], m) + TiledNavMesh(size)._apart(m, ends[1])
        ways = sorted((cost(v), s, v) for s in (.1, .7) for v in (quad(0, s) for _ in range(300)))
        _, over, under = min((r[0] - p[0], p[2], r[2]) for p, r in zip(ways, ways[1:]) if p[1] != r[1] and p[0] != r[0])
        for x, rings in enumerate(([one], [over, under], [two])):
            mesh = NavMesh(rules)
            for i, v in enumerate(rings):
                mesh.add_poly(NavPoly(i, v))
            world_.load_tile((k[0] + x, k[1]), mesh)
        world_.rebuild_connections()
        a, b = (tuple(M.f32(c * size + d) for c, d in zip(tile, (size * s, size / 2))) for tile, s in ((ends[0][0], .75), (ends[1][0], .25)))
        exact = exact_tiles(world_)
        t.judge("find_path over tiles, near ties", told(world_, a, b), truth.judge_tiled, world_.find_polygons(a, b), exact, size, point(a), point(b))


@sweep(4)
def tile_detours(rng, rules, t):
    """How much longer than the cheapest a path is because the tile, or the layer, that has both points is searched by itself first."""
    for _ in range(40):
        tiles = world(rng, rules, 10.0, False)
        for _ in range(6):
            a, b = (somewhere(rng, tiles) for _ in range(2)) if tiles.tiles else ((0., 0.),) * 2
            own = tiles.world_to_tile(a)
            b = tuple(M.f32(k * tiles.size + c) for k, c in zip(own, spot(rng, tiles.tiles[own], 0))) if own in tiles.tiles else b
            path = tiles.find_polygons(a, b)
            if path and len(path) > 1 and len({k for k, _ in path}) == 1:
                g = truth.tiled_graph(exact_tiles(tiles), tiles.size)
                best, got = g.costs_from(path[0])[path[-1]], g.cost_of(path)
                t.add("a path in one tile, against the cheapest", max(0.0, float(got - best) / float(best)) if best.terms else 0, None, says=told(tiles, a, b))


# ── layers ──────────────────────────────────────────────────────────────────────────────────────────────────────────

def storeys(rng, rules):
    """Plans of rooms over each other, and connections between them: dear, cheap or free, one way or both, some to nowhere."""
    layers = MultiLayerNavMesh(rules)
    names = rng.sample(range(9), rng.randint(1, 4))
    frame = rng.choice(PLACES)
    for k in names:
        layers.add_layer(k, priced(rng, rng.choice((plan, plan, baked))(rng, rules, frame)))
        for p in layers.layers[k].polys:
            p.neighbors = [j for j in p.neighbors if rng.random() < .85]
            if rng.random() < .03:                              # free ground
                p.cost = layers.layers[k].min_cost = -1.0
    for _ in range(rng.choice((0, 1, 2, 3, 6, 12))):
        a, b = ((k, rng.randrange(len(layers.layers[k].polys) + (rng.random() < .1))) for k in (rng.choice(names) for _ in range(2)))
        cost = M.f32(frame[1] * rng.choice((0, 0, .01, 1, 1, 5, rng.random(), -1)))
        layers.add_connection(a, b, rng.choice((cost, cost, cost, cost, INF)), rng.random() < .5)
    return layers


@sweep(12)
def layer_paths(rng, rules, t):
    """Paths over layers, within one and from one to another."""
    for _ in range(40):
        layers = storeys(rng, rules)
        exact = {k: exact_polys(m) for k, m in layers.layers.items()}
        says = f"{layers.connections} " + " | ".join(f"{k} {shown(m)}" for k, m in layers.layers.items())
        for _ in range(6):
            k, m = (rng.choice(list(layers.layers)) for _ in range(2))
            a, b = spot(rng, layers.layers[k]), spot(rng, layers.layers[m])
            t.judge("find_path over layers", f"{k} {a} {m} {b} {says}", truth.judge_layered, layers.find_path(k, a, m, b), exact, layers.connections, k, point(a), m, point(b))


# ── what is laid by hand ────────────────────────────────────────────────────────────────────────────────────────────

@sweep(1)
def odd_families(rng, rules, t):
    """What has no answer, what is refused, and the examples of 1.1.0's audit."""
    def says(label, got, want):
        t.add("odd inputs of the families", wrong="" if got == want else f"{label}: {got}, not {want}", says=label)

    def slab(x0, z0, x1, z1, y, beside=(), cost=1.0, k=0, slope=0.0):
        return NavPoly(k, [(x, y + slope * (x - x0), z) for x, z in ((x0, z0), (x0, z1), (x1, z1), (x1, z0))], beside, cost)

    def solid_of(*polys):
        mesh = solid.NavMesh3D(rules)
        for p in polys:
            mesh.add_poly(p)
        return mesh
    empty, here = solid.NavMesh3D(rules), (1.0, 0.0, 1.0)
    says("nowhere in space", [empty.find_poly_at(here), empty.find_path(here, here), empty.sample_height(0.0, 0.0), empty.snap_to_surface(here),
                              empty.random_point(.5, .5, .5)], [None] * 5)
    floor = solid_of(slab(0.0, 0.0, 10.0, 10.0, 0.0))
    for p in ((NAN, 0.0, 1.0), (1.0, NAN, 1.0), (1.0, INF, 1.0), (1.0, 0.0, -INF)):
        says(f"not a point: {p}", [floor.find_poly_at(p), floor.snap_to_surface(p), floor.find_path(p, here)], [None] * 3)
    says("no height at no place", [floor.sample_height(NAN, 1.0), floor.sample_height(1.0, INF)], [None] * 2)
    half = solid_of(NavPoly(0, [(-1.0, 0.0, -1.0), (3.0, 0.0, 3.0), (3.0, 0.0, -1.0)]))
    says("a hair off a side", [half.sample_height(M.f32(a), M.f32(b)) for a, b in ((1e-30, 2e-30), (1e-30, 1e-30), (2e-30, 1e-30))], [None, 0.0, 0.0])
    line = [(0.0, 0.0, 0.0), (1.0, 1.0, 1.0), (2.0, 2.0, 2.0)]
    says("no area", [solid.normal(line, rules), solid_of(NavPoly(0, line)).find_poly_at(line[1]), solid_of(NavPoly(0, line)).random_point(.5, .5, .5)],
         [(0.0, 0.0, 0.0), None, None])
    says("the middle of no area", solid.centroid([*line, (2.0, 2.0, 5.0)][:3], rules), (1.0, 1.0, 1.0))
    says("a corner far beyond", solid.normal([(0.0, 0.0, 0.0), (INF, 1.0, 1.0), (1.0, 2.0, 3.0)], rules), (0.0, 0.0, 0.0))
    says("two corners", solid.normal(line[:2], rules), (0.0, 1.0, 0.0))
    says("no corners", solid.centroid([], rules), (0.0, 0.0, 0.0))
    third = [(M.f32(a / 3), M.f32(b / 3), M.f32(c / 3)) for a, b, c in ((1, 5, 2), (2, 10, 4), (4, 20, 8))]
    says("no area, by thirds", [solid.normal(third, rules), solid.foot(third, third[1], rules)], [(0.0, 0.0, 0.0), False])
    far = [(0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (INF, 0.0, 1.0)]
    needle = [(5.724587917327881, 5.724587917327881, 0.6033843159675598), (7.641849994659424, 7.845730781555176, 0.39950358867645264),
              (7.760960578918457, 7.977507591247559, 0.3868374824523926)]
    says("far along a needle", [solid.foot(needle, p, rules) for p in ((0.2679264545440674, -0.3123320937156677, 1.183642864227295), needle[0], needle[1], needle[2])],
         [False, True, True, True])
    bent = [(0.0, 3.0, 3.0481178760528564), (3.0, 4.5, 3.0481178760528564), (3.0, 4.5, 2.0), (1.7165616750717163, 3.858280897140503, 2.0), (0.0, 3.0, 2.0)]
    says("on one half of a side", solid.foot(bent, (1.4502311944961548, 3.7251155376434326, 2.0), rules), True)
    says("a corner at infinity", [solid.normal(far, rules), solid.foot(far, (.5, 0.0, 1.0), rules), solid_of(NavPoly(0, far)).find_poly_at((.5, 0.0, 1.0))],
         [(0.0, 0.0, 0.0), False, None])
    ramp = solid_of(NavPoly(0, [(0.0, 0.0, 0.0), (0.0, 0.0, 10.0), (10.0, 10.0, 10.0), (10.0, 10.0, 0.0)]))
    says("M10: over a ramp", [solid.foot(ramp.polys[0].vertices, p, rules) for p in ((8.0, 11.0, 5.0), (9.5, 10.5, 5.0), (10.0, 10.5, 5.0))], [True, True, False])
    says("beside a ramp", ramp.find_poly_at((-3.0, -1.0, 5.0)), None)
    wall = solid_of(NavPoly(0, [(0.0, 0.0, 0.0), (0.0, 5.0, 0.0), (0.0, 5.0, 5.0), (0.0, 0.0, 5.0)]))
    says("a wall", [wall.find_poly_at((1.0, 2.0, 2.0)), wall.sample_height(0.0, 2.0), wall.snap_to_surface((0.0, 9.0, 2.0)), wall.find_poly_at((0.0, 9.0, 2.0))],
         [0, None, None, None])
    tower = solid_of(slab(0.0, 0.0, 10.0, 10.0, 5.0), slab(0.0, 0.0, 10.0, 10.0, 0.0, k=1), slab(0.0, 0.0, 10.0, 10.0, 0.0, k=2))
    says("floors", [tower.find_poly_at((5.0, y, 5.0)) for y in (0.0, 4.8, 2.5, -9.0)] + [tower.snap_to_surface((5.0, 2.5, 5.0))], [1, 0, 0, 1, (5.0, 5.0, 5.0)])
    roof = solid_of(slab(0.0, 0.0, 4.0, 4.0, 0.0, [1], slope=1.0), slab(4.0, 0.0, 8.0, 4.0, 4.0, [0], slope=-1.0, k=1), slab(0.0, 0.0, 8.0, 4.0, 0.0, k=2))
    says("over a ridge", [roof.find_poly_at((4.0, y, 2.0)) for y in (4.0, M.f32(4.0000005), 5.0, 90.0)], [0] * 4)
    twice = solid_of(NavPoly(0, [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 4.0), (4.0, 4.0, 4.0), (4.0, 4.0, 4.0), (4.0, 4.0, 0.0)]))
    says("corners given twice", [twice.find_poly_at(p) for p in ((4.0, 9.0, 2.0), (2.0, 2.0, 2.0))] + [twice.sample_height(3.0, 1.0)], [0, 0, 3.0])
    says("from a ridge", roof.find_path((4.0, 4.5, 2.0), (7.0, 1.0, 2.0)), [1])
    says("ids that are no index, in space", solid_of(slab(0.0, 0.0, 2.0, 2.0, 0.0, [11], k=10), slab(2.0, 0.0, 4.0, 2.0, 0.0, [10], k=11)).find_path(
        here, (3.0, 0.0, 1.0)), None)
    says("beside an id that is no index, in space", solid_of(slab(0.0, 0.0, 2.0, 2.0, 0.0, [1], k=5), slab(2.0, 0.0, 4.0, 2.0, 0.0, [2], k=1), slab(
        4.0, 0.0, 6.0, 2.0, 0.0, k=2)).find_path((2.0, 0.0, 1.0), (5.0, 0.0, 1.0)), [1, 2])
    for wide_, up in ((1e6, 0.0), (1.0, 1e6)):                  # level to the last place of the largest number: of the ground, or of the point
        step = solid_of(slab(0.0, 0.0, 1.0, 1.0, 0.0), slab(1.0, 0.0, 1.0 + wide_, 1.0, .2, k=1))
        says("as near but for rounding", step._ends((1.0, up, .5)), space.level_with(corners(step), point((1.0, up, .5))))
    for name, ring in (("no corners", []), ("a corner that is nowhere", [(2.0, 0.0, 0.0), (2.0, NAN, 2.0), (4.0, 0.0, 2.0)]), ("a corner without end", [(2.0, 0.0, 0.0), (2.0, 0.0, 2.0), (INF, 0.0, 2.0)])):
        torn = solid_of(slab(0.0, 0.0, 2.0, 2.0, 0.0, [1]), NavPoly(1, ring, [0, 2]), slab(4.0, 0.0, 6.0, 2.0, 0.0, [1], k=2))
        says(f"no way in space by a polygon with {name}", torn.find_path(here, (5.0, 0.0, 1.0)), None)
        says(f"nothing on a polygon with {name}", [torn.find_poly_at((2.5, 0.0, 1.0)), torn.sample_height(2.5, 1.0), torn.snap_to_surface((2.5, 0.0, 1.0))], [None] * 3)
        says(f"random points in space beside a polygon with {name}", [torn.random_point(r, .5, .5) for r in (0.0, .5, .75, 1.0)], [(1.0, 0.0, 1.0)] * 2 + [(5.0, 0.0, 1.0)] * 2)
    square = solid_of(slab(2.0, 0.0, 3.0, 1.0, 5.0))
    says("numbers for a random point in space that are none", [square.random_point(*r) for r in ((NAN, .5, .25), (5.0, .5, .25), (-1.0, .5, .25), (.5, .5, 5.0), (.5, .5, -5.0), (.5, 7.0, .25), (.5, NAN, .25))],
         [square.random_point(*r) for r in ((0.0, .5, .25), (1.0, .5, .25), (0.0, .5, .25), (.5, .5, 1.0), (.5, .5, 0.0), (.5, 1.0, .25), (.5, 0.0, .25))])
    says("closed ground in space", solid_of(slab(0.0, 0.0, 2.0, 2.0, 0.0, [1]), slab(2.0, 0.0, 4.0, 2.0, 0.0, [0], NAN, 1)).find_path(here, (3.0, 0.0, 1.0)), None)

    def tile_of(*rooms):
        mesh = NavMesh(rules)
        for k, (x0, y0, x1, y1, beside, cost) in enumerate(rooms):
            mesh.add_poly(NavPoly(k, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], beside, cost))
        return mesh
    full = (0.0, 0.0, 10.0, 10.0, (), 1.0)
    one = TiledNavMesh(10.0, rules)
    says("no tile", [one.find_path((1.0, 1.0), (2.0, 2.0)), one.unload_tile((0, 0))], [None, False])
    one.load_tile((0, 0), tile_of(full))
    says("M15: on the border of the only tile", one.find_path((10.0, 5.0), (1.0, 10.0)), [(5.0, 5.0)])
    says("not a position", [one.world_to_tile((NAN, 0.0)), one.world_to_tile((0.0, INF)), one.find_path((NAN, 0.0), (1.0, 1.0))], [None] * 3)
    says("a hair left of the first tile", one.find_path((-1e-30, 5.0), (1.0, 1.0)), None)
    one.load_tile((-1, 0), tile_of(full))
    one.rebuild_connections()
    says("a hair left of the border", one.find_polygons((M.f32(-1e-30), 5.0), (1.0, 1.0)), [((-1, 0), 0), ((0, 0), 0)])
    says("a hair right of the border", one.find_polygons((1e-45, 5.0), (-1.0, 5.0)), [((0, 0), 0), ((-1, 0), 0)])
    one.load_tile((-1, 0), tile_of(full))
    says("a new tile is not joined yet", [one.joins, one.find_path((-5.0, 5.0), (1.0, 1.0))], [[], None])
    long = TiledNavMesh(10.0, rules)
    long.load_tile((0, 0), tile_of((-4.0, -4.0, 14.0, 14.0, (), 1.0)))
    says("ground far over its tile's border", [long.find_polygons(p, (5.0, 5.0)) for p in ((-3.0, -3.0), (13.0, 5.0), (-5.0, 5.0))], [[((0, 0), 0)]] * 2 + [None])
    two = TiledNavMesh(10.0, rules)
    two.load_tile((0, 0), tile_of(full))
    two.load_tile((1, 0), tile_of(full))
    two.rebuild_connections()
    held = [list(two.joins), dict(two.tiles)]
    says("an outline that is refused leaves its tile", [two.rebake_tile((0, 0), [(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 10.0)]), two.joins, two.tiles], [False, *held])
    for _ in range(3):
        two.rebuild_tile_connections((1, 0))
    says("joined afresh, and once", [j[:2] for j in two.joins], [(((0, 0), 0), ((1, 0), 0))])
    tip = NavMesh(rules)
    tip.add_poly(NavPoly(0, [(10.0, 5.0), (0.0, 9.0), (0.0, 6.0)]))
    two.load_tile((0, 0), tip)
    two.unload_tile((1, 0))
    says("a tip on the border", two.find_polygons((10.0, 5.0), (1.0, 7.0)), [((0, 0), 0)])
    two.load_tile((0, 0), tile_of((0.0, 0.0, 5.0, 10.0, [1], 2.0), (5.0, 0.0, 10.0, 10.0, [0], 1.0)))
    says("two that hold both points", two.find_polygons((5.0, 1.0), (5.0, 9.0)), [((0, 0), 1)])
    two.load_tile((0, 0), tile_of((0.0, 0.0, 10.0, 1.0, [1], 1.0), (0.0, 1.0, 10.0, 2.0, [0], 1e-6)))
    says("one that holds both points", two.find_polygons((0.0, 1.0), (5.0, .5)), [((0, 0), 0)])
    two.load_tile((0, 0), tile_of((0.0, 0.0, 4.0, 5.0, [2], INF), (0.0, 5.0, 4.0, 10.0, [2], INF), (4.0, 0.0, 10.0, 10.0, [], 1.0)))
    says("out of closed ground, from a border of it", two.find_polygons((2.0, 5.0), (9.0, 5.0))[1:], [((0, 0), 2)])
    row = [(0.0, 0.0, 2.0, 10.0, [1], 1.0), (2.0, 0.0, 4.0, 10.0, [2], 1.0), (4.0, 0.0, 10.0, 10.0, [], 1.0)]
    two.load_tile((0, 0), tile_of(*row))
    two.load_tile((1, 0), tile_of(full))
    two.rebuild_connections()
    way = two.find_polygons((1.0, 5.0), (15.0, 5.0))
    two.tiles[0, 0].polys[1].id = 7
    says("by an id that is no index", [way, two.find_polygons((1.0, 5.0), (15.0, 5.0))], [[((0, 0), 0), ((0, 0), 1), ((0, 0), 2), ((1, 0), 0)], None])
    named = TiledNavMesh(10.0, rules)
    for x, k in ((0, 4), (1, 0), (2, 0)):
        named.load_tile((x, 0), tile_of(full))
        named.tiles[x, 0].polys[0].id = k
    named.rebuild_connections()
    says("ids that are no index, in tiles", [named.find_polygons((x, 5.0), (25.0, 5.0)) for x in (5.0, 15.0)], [None, [((1, 0), 0), ((2, 0), 0)]])
    halves = [(0.0, 0.0, 5.0, 10.0, (), 1.0), (5.0, 0.0, 10.0, 10.0, (), 1.0)]
    alias = TiledNavMesh(10.0, rules)
    alias.load_tile((0, 0), tile_of(*halves))
    alias.load_tile((1, 0), tile_of(full))
    alias.tiles[0, 0].polys[1].id = 0                           # the one at the border says that it is the other
    alias.rebuild_connections()
    says("by the id of another", [alias.joins, alias.find_polygons((1.0, 5.0), (15.0, 5.0))], [[], None])
    for name, ring in (("no corners", []), ("a corner that is nowhere", [(5.0, 0.0), (10.0, 0.0), (10.0, 10.0), (NAN, 10.0)]), ("a corner without end", [(5.0, INF), (10.0, 0.0), (10.0, 10.0)])):
        torn = TiledNavMesh(10.0, rules)
        torn.load_tile((0, 0), tile_of((0.0, 0.0, 5.0, 10.0, (1,), 1.0)))
        torn.tiles[0, 0].add_poly(NavPoly(1, ring, [0]))
        torn.load_tile((1, 0), tile_of(full))
        torn.rebuild_connections()
        says(f"nothing joined to a polygon with {name}", torn.joins, [])
        torn.tiles[0, 0].add_poly(NavPoly(2, [(0.0, 20.0), (5.0, 20.0), (5.0, 25.0)], [1]))
        torn.tiles[0, 0].polys[1].neighbors = [0, 2]
        says(f"no way in a tile by a polygon with {name}", torn.find_polygons((1.0, 5.0), (4.9, 21.0)), None)
    top = TiledNavMesh(10.0, rules)
    for k in ((2 ** 31 - 1, 0), (-2 ** 31, 0)):
        top.load_tile(k, tile_of(full))
        top.rebuild_tile_connections(k)
    top.rebuild_connections()
    says("the last tiles", [top.joins, top.world_to_tile((M.f32(3e38), M.f32(-3e38)))], [[], (2 ** 31 - 1, -2 ** 31)])

    def room(x, cost=1.0):
        mesh = NavMesh(rules)
        for k in (0, 1):
            mesh.add_poly(NavPoly(k, [(x + 5 * k, 0.0), (x + 5 * k + 5, 0.0), (x + 5 * k + 5, 5.0), (x + 5 * k, 5.0)], [1 - k], cost if k else 1.0))
        return mesh
    house = MultiLayerNavMesh(rules)
    says("no layer", [house.find_path(0, (1.0, 1.0), 0, (2.0, 2.0)), house.remove_layer(3)], [None, False])
    house.add_layer(0, room(0.0))
    house.add_layer(7, room(0.0, INF))
    says("a stair of NaN cost", house.add_connection((0, 1), (7, 0), NAN, True), False)
    says("no stair", house.find_path(0, (1.0, 1.0), 7, (1.0, 1.0)), None)
    house.add_connection((0, 1), (7, 1), 1.0, True)
    says("a stair into closed ground", house.find_path(0, (1.0, 1.0), 7, (1.0, 1.0)), None)
    says("a stair out of closed ground", house.find_path(7, (9.0, 1.0), 0, (1.0, 1.0)), [(7, 1), (0, 1), (0, 0)])
    house.add_connection((0, 1), (7, 0), -5.0, False)
    says("a stair of negative cost is free", house.find_path(0, (1.0, 1.0), 7, (1.0, 1.0)), [(0, 0), (0, 1), (7, 0)])
    for at, stairs in ((1, ((0, 2), (7, 0))), (0, ((0, 0), (7, 1)))):
        flats = MultiLayerNavMesh(rules)
        flats.add_layer(0, tile_of(*row))
        flats.add_layer(7, tile_of(*row))
        flats.add_connection(*stairs, 1.0, False)
        way = flats.find_path(0, (1.0, 5.0), 7, (9.0, 5.0))
        flats.layers[0 if at else 7].polys[1].id = 9
        says(f"by an id that is no index, in layers, {at}", [way and len(way), flats.find_path(0, (1.0, 5.0), 7, (9.0, 5.0))], [6 if at else 3, None])
    flats = MultiLayerNavMesh(rules)
    for k, cost in ((0, 1.0), (7, M.f32(.01))):
        flats.add_layer(k, tile_of(*(r[:5] + (cost,) for r in row)))
    flats.add_connection((0, 0), (7, 0), .5, False)
    flats.add_connection((0, 2), (7, 2), M.f32(.4), False)
    says("by the cheap layer", flats.find_path(0, (1.0, 5.0), 7, (9.0, 5.0)), [(0, 0), (7, 0), (7, 1), (7, 2)])
    flats.add_layer(0, tile_of((0.0, 0.0, 4.0, 5.0, [2], INF), (0.0, 5.0, 4.0, 10.0, [2], INF), (4.0, 0.0, 10.0, 10.0, [], 1.0)))
    says("out of closed ground, from a border of it, in layers", flats.find_path(0, (2.0, 5.0), 7, (9.0, 5.0)), [(0, 0), (7, 0), (7, 1), (7, 2)])
    for name, ring in (("no corners", []), ("a corner that is nowhere", [(0.0, 0.0), (NAN, 0.0), (5.0, 5.0)]), ("a corner without end", [(0.0, 0.0), (INF, 0.0), (5.0, 5.0)])):
        torn = MultiLayerNavMesh(rules)
        for k in (0, 1, 2):
            torn.add_layer(k, room(0.0))
        torn.layers[1].polys[0].vertices = ring
        torn.add_connection((0, 0), (1, 0), 1.0, True)          # up to it, and on from it
        torn.add_connection((1, 0), (2, 0), 1.0, True)
        says(f"no way in layers by a polygon with {name}", torn.find_path(0, (1.0, 1.0), 2, (1.0, 1.0)), None)
        torn.add_connection((1, 1), (2, 1), 1.0, False)
        torn.add_connection((0, 1), (1, 1), 1.0, False)
        says(f"... but beside it", torn.find_path(0, (9.0, 1.0), 2, (9.0, 1.0)), [(0, 1), (1, 1), (2, 1)])
    again = MultiLayerNavMesh(rules)
    again.add_layer(0, room(0.0))
    again.add_layer(1, room(0.0))
    again.add_connection((0, 1), (1, 1), 1.0, False)
    again.add_layer(1, room(20.0))
    says("a new layer in the place of one keeps its stairs", again.find_path(0, (9.0, 1.0), 1, (29.0, 1.0)), [(0, 1), (1, 1)])
    house.layers[7].polys[0].id = 9
    says("ids that are no index, in layers", [house.find_path(0, (1.0, 1.0), 7, (1.0, 1.0)), house.find_path(7, (1.0, 1.0), 0, (1.0, 1.0))], [None, None])
    says("a layer takes its stairs with it", [house.remove_layer(7), house.connections], [True, []])


for rule, names in {
    "f64": "in_space tile_paths layer_paths", "whole_cells": "tile_places", "exact_signs": "odd_families", "own_origin": "space_middles in_space",
    "area_centroid": "space_paths", "zero_tests": "in_space space_chances layer_paths", "every_border": "space_paths", "cost_checked": "odd_families",
    "finite_only": "odd_families", "chances_held": "odd_families", "on_the_mesh": "space_chances", "noise_room": "space_chances", "exact_border": "tile_paths",
    "foot_on_plane": "in_space", "stands_over": "in_space odd_families", "folds_empty": "folded", "tile_frames": "tile_places tile_paths tile_ties",
    "tile_borders": "tile_paths odd_families", "joined_in_place": "odd_families", "joins_in_order": "tile_paths", "closed_landing": "layer_paths odd_families",
    "joined_when_asked": "tile_paths",
}.items():
    needs(rule, names)
