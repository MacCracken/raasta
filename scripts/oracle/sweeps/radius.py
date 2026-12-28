"""The sweeps of an agent's radius (choice E3): `erode_navmesh`, `funnel_portals` and `smooth_path`."""
import math
from fractions import Fraction as F
from itertools import product

import mpfr_ref as M
from model.bake import navmesh_from_colliders
from model.erode import Ground, _settled as settled, erode_navmesh
from model.mesh import NavMesh, NavPoly
from model.plane import NEAR
from model.pull import funnel_portals, smooth_path
from model.rules import EPSILON, PORT
from model.smooth import PathCorridor, extract_portals, funnel
from truth import mesh as truth, plane
from truth.exact import Wrong, point, q

from . import INF, NAN, needs, sweep
from .mesh import any_mesh, baked, beside_a_wall, board, judge, plan, priced, roaming, shown, sleeve, spot

RADII = (.05, .1, .2, .25, .4, .5, .5, .75, 1.0, 1.5)
ARC = F(1.0196)                                                 # 1/cos 11.25°: how far out a line round a circle has its corners


def spread(mesh):
    """How far a vertex may stand from where it belongs: two roundings of the largest coordinate to f32, and what `loose` moved it."""
    return q(2 * EPSILON * max((abs(c) for p in mesh.polys for v in p.vertices for c in v), default=0.0) + getattr(mesh, "loose", 0.0))


def rings(mesh):
    """The polygons of a mesh where they belong, exactly and counter-clockwise."""
    return [plane.ccw(p) for p in getattr(mesh, "ideal", None) or [[point(v) for v in p.vertices] for p in mesh.polys]]


def whole(*some, more=()):
    """Lists of polygons in whole numbers: every coordinate times the same number. And that number, which makes `more` whole too."""
    power = math.lcm(*{F(c).denominator for polys in some for p in polys for v in p for c in v}, *{F(c).denominator for c in more})
    return *([[(int(x * power), int(y * power)) for x, y in p] for p in polys] for polys in some), power


def unit(mesh):
    """About the size of a room."""
    p = mesh.polys[0].vertices
    return min(max(c) - min(c) for c in zip(*p)) or 1.0


def shut_some(rng, mesh):
    """Some of the doors shut, or listed on one side only."""
    for p in mesh.polys:
        for j in list(p.neighbors):
            if rng.random() < .08:
                p.neighbors.remove(j)
                if rng.random() < .6 and p.id in mesh.polys[j].neighbors:
                    mesh.polys[j].neighbors.remove(p.id)
    return mesh


def hall(rng, rules, pillars=(0, 1, 2)):
    """A wide hall of many small rooms, with a pillar or two: a wall takes ground from rooms that do not touch it."""
    w, h, rooms = rng.randint(4, 7), rng.randint(4, 7), {}
    shut = {(rng.randrange(w), rng.randrange(h)) for _ in range(rng.choice(pillars))}
    around = rng.random() < .3
    for c in product(range(w), range(h)):
        if c not in shut:
            rooms[c] = len(rooms)
    xs, ys = ([0.0, *(M.f32(k + rng.uniform(-.3, .3)) for k in range(1, n)), float(n)] for n in (w, h))
    mesh = NavMesh(rules)
    for (x, y), k in rooms.items():
        ring = [(xs[x], ys[y]), (xs[x + 1], ys[y]), (xs[x + 1], ys[y + 1]), (xs[x], ys[y + 1])]
        if rng.random() < .3:                                   # a vertex in the middle of a side, which is none of the erosion's business
            ring.insert(1, (M.f32((xs[x] + xs[x + 1]) / 2), ys[y]))
        beside = [rooms[c] for c in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)) if c in rooms]
        mesh.add_poly(NavPoly(k, ring[::-1] if around else ring, beside))
    return mesh


def street(rng, rules, long=False):
    """Two or three rows of rooms, a few or many of them, with other corners on either side of the line between them and half of the
    doors in it shut: both sides of a shut door end at one corner, which is a vertex of only one of them. Some corners nearly meet, and
    leave a stub of a wall or a crack."""
    rows, y, end = [], 0.0, 10.0 if long else 4.0
    for _ in range(rng.randint(2, 3)):
        some = [M.f32(rng.uniform(.5, end - .5)) for _ in range(rng.randint(3, 8) if long else rng.randint(1, 2))]
        xs, top = [0.0], y + rng.choice((1.0, 1.0, .5))
        if rows and rng.random() < .4:
            some[0] = rows[-1][0][1] + rng.choice((-1, 1)) * rng.choice((2.0 ** -8, 2.0 ** -10, 2.0 ** -12))
        for x in sorted(some):
            xs += [x] if x - xs[-1] > .1 and x < end - .1 else []
        rows.append([(a, b, y, top) for a, b in zip(xs, [*xs[1:], end])])
        y = top
    mesh, some = NavMesh(rules), sum(rows, [])
    doors = {(i, j) for i in range(len(some)) for j in range(i) if (
        some[i][2] == some[j][2] and i == j + 1 or some[i][2] == some[j][3]
        and max(some[i][0], some[j][0]) < min(some[i][1], some[j][1]) and rng.random() < .5)}
    for k, (a, b, y, top) in enumerate(some):
        beside = [j for j in range(len(some)) if (max(j, k), min(j, k)) in doors]
        mesh.add_poly(NavPoly(k, [(a, y), (b, y), (b, top), (a, top)], beside))
    return mesh


def crack(rng, rules):
    """Two rooms that meet over less than their corners may be apart; and a radius that fits through."""
    wide, mesh = 2.0 ** -rng.randint(14, 17), NavMesh(rules)
    for k, (x, y) in enumerate(((0.0, 0.0), (1.0, 1.0 - wide))):
        mesh.add_poly(NavPoly(k, [(x, y), (x + 1.0, y), (x + 1.0, y + 1.0), (x, y + 1.0)], [1 - k]))
    return mesh, M.f32(wide * rng.uniform(.05, .4))


def moved(rng, mesh):
    """The same mesh where f32 is coarse. All that lies on one line still does."""
    dx, dy = (rng.choice((-1, 1)) * 2.0 ** rng.randint(17, 20) for _ in range(2))
    for p in mesh.polys:
        p.vertices = [(M.f32(x + dx), M.f32(y + dy)) for x, y in p.vertices]
    return mesh


def turned(rng, mesh):
    """The same mesh at an angle, its vertices rounded: a corner is no longer exactly on the wall it stands on. `ideal` is where the
    polygons belong."""
    if float(spread(mesh)) > 1e-3 * unit(mesh):
        return mesh
    a, b, c = rng.choice(((3, 4, 5), (5, 12, 13), (8, 15, 17), (20, 21, 29), (-7, 24, 25)))
    mesh.ideal = [[(F(a, c) * F(x) - F(b, c) * F(y), F(b, c) * F(x) + F(a, c) * F(y)) for x, y in p.vertices] for p in mesh.polys]
    for p, ring in zip(mesh.polys, mesh.ideal):
        p.vertices = [tuple(M.f32(float(v)) for v in at) for at in ring]
    return mesh


def loose(rng, mesh):
    """The same mesh as a careless tool writes it: every polygon has its own copy of a corner, a hair beside where it belongs. Borders
    may be 10⁻⁴ apart, so a mesh has to be much larger than that."""
    far = rng.choice((1e-6, 2e-5))
    if 10 * float(spread(mesh)) > far or any(0 < math.dist(a, b) < .1 for p in mesh.polys for a, b in plane.edges(p.vertices)):
        return mesh
    ideal = rings(mesh)
    for p, ring in zip(mesh.polys, ideal):
        moved = [tuple(M.f32(c + rng.uniform(-far, far)) for c in v) for v in p.vertices]
        if plane.is_convex([point(v) for v in moved]):
            p.vertices = moved
    mesh.ideal, mesh.loose = ideal, 3 * far                     # a corner that joins others stands where one of them does
    return mesh


def joined(mesh):
    return lambda j, k: j in mesh.polys[k].neighbors or k in mesh.polys[j].neighbors


# ── erosion ─────────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(16)
def eroded(rng, rules, t):
    """What is left of a mesh keeps the radius from every wall, whichever polygon has it; no ground is given away but the narrow strip
    between an arc and its corners; and the pieces are joined where the ground is."""
    for k in range(14):
        mesh = any_mesh(rng, rules) if k > 1 else street(rng, rules) if k else hall(rng, rules)
        if k and len(mesh.polys) > 14:
            continue
        if rng.random() < .4 and k != 1:
            shut_some(rng, mesh)
        radius = M.f32(unit(mesh) * rng.choice(RADII)) if k > 1 else M.f32(rng.uniform(.1, .7) if k else rng.uniform(.6, 2))
        if k == 13:
            mesh, radius = crack(rng, rules)
        elif not k and rng.random() < .5:
            moved(rng, mesh)
            if rng.random() < .5:                               # f32 is as coarse there as the agent is wide
                radius = M.f32(float(spread(mesh)) * rng.uniform(1.55, 1.95))
        elif k == 1 or rng.random() < .3:
            turned(rng, mesh)
        if k < 13 and rng.random() < (.5 if k < 2 else .25):
            loose(rng, mesh)
        small = erode_navmesh(mesh, radius, rules)
        old, new, power = whole(rings(mesh), rings(small))
        near, r = spread(mesh) * power, q(radius) * power
        says = f"r {radius} {shown(mesh)} gives {shown(small)}"
        t.judge("clearance", says, judge, plane.judge_erosion, old, new, r, near, joined(mesh))
        points = [tuple(int(c * power) for c in point(spot(rng, mesh, 0))) for _ in range(40)]
        for x, y in [rng.choice(rng.choice(old)) for _ in range(80)]:       # just outside the arcs
            far, turn = float(r) * rng.uniform(1, 1.05), rng.random() * math.tau
            points.append((x + int(far * math.cos(turn)), y + int(far * math.sin(turn))))
        open_ = joined(mesh)
        doors = [ab for j in range(len(old)) for i in range(j) if open_(i, j) and (ab := truth.border(old[i], old[j]))]
        points += [tuple((u + v) // 2 for u, v in zip(*ab)) for ab in rng.sample(doors, min(len(doors), 30))]
        lost = plane.lost_ground(old, new, r, points, 2 * near, joined(mesh))
        worst = max(lost, default=0)
        t.add("no more ground lost than arcs take", max(0, worst), None,
              wrong="" if worst <= (ARC + 4 * near / r) ** 2 - 1 else f"{len(lost)} points, one {float(worst):.3g} further than need be", says=says)
        t.judge("pieces are joined where they meet", says, judge, judge_joints, mesh, small, old, new, near, r)


def around(poly):
    """Whether a polygon of a mesh is wound counter-clockwise."""
    return plane.area2([point(v) for v in poly.vertices]) > 0


def pieces_of(old, new):
    """The polygon that each piece is left of."""
    return [min(range(len(old)), key=lambda i, p=plane.centroid(piece): plane.point_gap2(p, old[i])) for piece in new]


def judge_joints(mesh, small, old, new, near, radius, wide=0):
    """Pieces list each other when they meet and their polygons are the same or listed so, or when nothing but slivers lies between that are
    gone. Each of two polygons may have lost ground on its side that was too thin to keep. The shapes are given in whole numbers. `wide` is how
    wide slivers are together."""
    of, far = pieces_of(old, new), 3 * near + wide
    border = plane.walls(old, joined(mesh))

    def parted(k, j, at):
        return any(plane.cross(*(nearest(new[n], at) for n in (k, j)), *w) for w in border)
    for i, p in enumerate(mesh.polys):                          # what no wall comes near is as it was
        if len(mesh.polys) > 14 and plane.least_gap2(old[i], border) > (radius + near) ** 2 * F(1.001):
            left = [small.polys[k].vertices for k, j in enumerate(of) if j == i]
            if left != [p.vertices] and not (hasattr(mesh, "loose") and len(left) == 1 and len(left[0]) <= len(p.vertices)):
                raise Wrong(f"polygon {i} is changed, and no wall is near")
    for k, p in enumerate(small.polys):
        if p.vertices != mesh.polys[of[k]].vertices and not plane.is_convex([point(v) for v in p.vertices][::1 if around(p) else -1]):
            raise Wrong(f"piece {k} is not convex")
        if around(p) != around(mesh.polys[of[k]]):
            raise Wrong(f"piece {k} is wound the other way than polygon {of[k]}")
        if (p.cost, p.layer) != (mesh.polys[of[k]].cost, mesh.polys[of[k]].layer):
            raise Wrong(f"piece {k} has another cost or layer than polygon {of[k]}")
        if len(set(p.neighbors)) < len(p.neighbors) or k in p.neighbors:
            raise Wrong(f"piece {k} lists one twice, or itself")
        for j in range(len(new)):
            if j == k:
                continue
            listed, open_ = j in p.neighbors, of[j] == of[k] or of[j] in mesh.polys[of[k]].neighbors
            lines, most = meet(new[k], new[j], near), 2 * near if open_ else far
            long = lines[0][0] if lines else 0
            if not open_ and (listed or lines):                 # is there a way over slivers?
                others = [(of[n], r) for n, r in enumerate(new) if n not in (j, k)]
                long, at = max((across(mesh, old, of[k], of[j], line, near, others) for _, line in lines), key=lambda a: a[0], default=(0, None))
                some = meet(new[k], new[j], far) if listed and not at else []
                at = at or next((at for _, line in some if (at := across(mesh, old, of[k], of[j], line, far)[1])), None)
                open_ = bool(at)
                if listed and open_ and parted(k, j, at):
                    raise Wrong(f"piece {k} lists {j}, which is behind a wall")
            elif listed and of[j] != of[k] and plane.polygon_gap2(new[k], new[j]) > most ** 2:
                most = 2 * most if any(not parted(k, j, middle(line)) for _, line in meet(new[k], new[j], 2 * most)) else 0
            if listed and not (open_ and plane.polygon_gap2(new[k], new[j]) <= most ** 2):
                raise Wrong(f"piece {k} lists {j}, which it does not touch")
            if not listed and open_ and long > 3 * near:
                raise Wrong(f"piece {k} does not list {j}, though they meet over {float(long):.3g}")


def across(mesh, old, i, j, line, near, others=None):
    """How long the longest part of a line is at which one gets from polygon i to polygon j by polygons within `near` of it, each of which lists
    the next one, and its middle. One that is closed is passed by nobody, and one on a layer of its own not by everybody. With `others`, pieces
    with the polygons that they are left of, one gets there for sure: none of these is a sliver that is gone, and two polygons one after the
    other have a side in common there, and are not only near each other."""
    (u, v), longest = line, (0, None)
    full = plane.gap2(u, v)
    fine = [k for k, p in enumerate(mesh.polys) if (k in (i, j) or p.cost != INF and p.layer in (mesh.polys[i].layer, mesh.polys[j].layer))
            and plane.polygon_gap2(line, old[k]) <= near * near]
    doors = {(k, r): others is None or plane.border(old[k], old[r]) for k in fine for r in fine if r in mesh.polys[k].neighbors and r != k}
    cuts = [F((e[0] - u[0]) * (v[0] - u[0]) + (e[1] - u[1]) * (v[1] - u[1])) / full for k in fine for e in old[k]]
    cuts = sorted({F(0), F(1), *(c for c in cuts if 0 < c < 1)})
    for s, t in zip(cuts, cuts[1:]):
        at = tuple(c + (s + t) / 2 * (e - c) for c, e in zip(u, v))
        left = {k for k, p in others or () if k not in (i, j) and plane.point_gap2(at, p) <= near * near}
        here = [k for k in fine if k not in left and plane.point_gap2(at, old[k]) <= near * near]
        seen = [i] if i in here else []
        for k in seen:
            seen += [r for r in here if (ab := doors.get((k, r))) and r not in seen
                     and (ab is True or plane.gap2(at, plane.nearest_on_segment(at, *ab)) <= near * near)]
        if j in seen and (t - s) * q(math.sqrt(full)) > longest[0]:
            longest = (t - s) * q(math.sqrt(full)), at
    return longest


def middle(line):
    return tuple(F(a + b) / 2 for a, b in zip(*line))


def nearest(poly, p):
    """The point of a polygon's border that is nearest to p."""
    return min((plane.nearest_on_segment(p, a, b) for a, b in plane.edges(poly)), key=lambda c: plane.gap2(p, c))


def meet(p, r, near):
    """The lines along which two convex polygons lie along each other, within `near`, each with its length, the longest first."""
    out = []
    for a, b in plane.edges(p):
        for c, d in plane.edges(r):
            if (b[0] - a[0]) * (d[0] - c[0]) + (b[1] - a[1]) * (d[1] - c[1]) >= 0:
                continue
            (u, v), ends = ((a, b), (c, d)) if plane.gap2(a, b) >= plane.gap2(c, d) else ((c, d), (a, b))
            full = plane.gap2(u, v)
            if any(plane.orient(u, v, e) ** 2 > near * near * full for e in ends):
                continue
            lo, hi = sorted(((e[0] - u[0]) * (v[0] - u[0]) + (e[1] - u[1]) * (v[1] - u[1])) for e in ends)
            lo, hi = max(lo, 0), min(hi, full)
            if hi > lo:
                out.append((F(hi - lo) / q(math.sqrt(full)), [tuple(c + F(s) / full * (e - c) for c, e in zip(u, v)) for s in (lo, hi)]))
    return sorted(out, reverse=True)


# ── floors that slivers of ground part ──────────────────────────────────────────────────────────────────────────────

def cells(rng):
    """The outline of a floor of whole cells in one part, which has no hole and touches itself nowhere."""
    while True:
        w, h = rng.randint(2, 5), rng.randint(2, 4)
        floor = {(rng.randrange(w), rng.randrange(h))}
        for _ in range(rng.randint(3, w * h)):
            x, y = rng.choice(sorted(floor))
            x, y = rng.choice(((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)))
            if 0 <= x < w and 0 <= y < h:
                floor.add((x, y))
        sides = [side for x, y in sorted(floor) for side, c in ((((x, y), (x + 1, y)), (x, y - 1)), (((x + 1, y), (x + 1, y + 1)), (x + 1, y)),
                 (((x + 1, y + 1), (x, y + 1)), (x, y + 1)), (((x, y + 1), (x, y)), (x - 1, y))) if c not in floor]
        after, ring = dict(sides), [sides[0][0]]
        if len(after) < len(sides):                             # two parts meet at a corner
            continue
        while after[ring[-1]] != ring[0]:
            ring.append(after[ring[-1]])
        if len(ring) == len(sides):
            return [p for k, p in enumerate(ring) if plane.orient(ring[k - 1], p, ring[(k + 1) % len(ring)]) or rng.random() < .3]


def thin(ring):
    """The width of a convex polygon, squared."""
    return min(max(plane.orient(a, b, p) for p in ring) ** 2 / F(plane.gap2(a, b)) for a, b in plane.edges(ring) if a != b)


def turned_floor(rng, rules):
    """A floor of cells at some angle as an outline is baked: three of its corners that belong on one line are hardly ever on it, and what lies
    between is a polygon of its own. And the size of a cell."""
    size, far = rng.choice((1.0, 2.0, 10.0)), rng.choice(((0, 0), (0, 0), (10, 20), (300, -200), (4000, 1000)))
    turn = rng.random() * math.tau
    c, s = size * math.cos(turn), size * math.sin(turn)
    return NavMesh.bake([(M.f32(c * x - s * y + far[0]), M.f32(s * x + c * y + far[1])) for x, y in cells(rng)], rules), size


def doubled(rng, rules):
    """A floor of cells with an inner corner at (0, 0) that is there twice, but for what f64 leaves of a sum that ought to be 0. And the size
    of a cell."""
    while True:
        ring, size = cells(rng), rng.choice((1.0, 2.0, 10.0))
        inner = [k for k, p in enumerate(ring) if plane.orient(ring[k - 1], p, ring[(k + 1) % len(ring)]) < 0]
        if inner:
            k = rng.choice(inner)
            points = [(size * (x - ring[k][0]), size * (y - ring[k][1])) for x, y in ring]
            hair = 2.0 ** -rng.randint(48, 60)
            points.insert(k + rng.randint(0, 1), rng.choice(((hair, 0.0), (-hair, 0.0), (0.0, hair), (0.0, -hair), (hair, -hair))))
            if plane.is_simple([point(p) for p in points]):
                return NavMesh.bake(points, rules), size


def stepped(rng, rules):
    """An L of cells, or any floor of them, most of whose corners are there twice, a few steps of f32 apart. And the size of a cell. A wall between
    two such corners can lie as near to a neighbour's side as two borders may be apart, and is none then: that is what is `loose`."""
    while True:
        ring = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2), (1, 2), (1, 1), (0, 1)] if rng.random() < .7 else cells(rng)
        size, far, out = rng.choice((1.0, 2.0, 10.0)), rng.choice(((10, 20), (300, -200), (1500, -700), (4000, 1000))), []
        for p in ring:
            out.append(tuple(M.f32(size * c + o) for c, o in zip(p, far)))
            if rng.random() < .8:
                out.append(tuple(M.f32(c * (1.0 + rng.randint(-3, 3) * EPSILON)) for c in out[-1]))
        out = [p for k, p in enumerate(out) if p != out[k - 1]]
        if plane.is_simple([point(p) for p in out]):
            return stubs(NavMesh.bake(out, rules)), size


def round_a_point(rng, rules):
    """Three rooms round a point in the middle of a floor: the one has that corner twice, a step or two of f32 apart, and of the other two each has
    another one of the two. The side between them is no wall. And the size of a room."""
    size, far, turn = rng.choice((1.0, 2.0, 10.0)), rng.choice(((0, 0), (10, 20), (300, -200), (4000, 1000))), rng.choice((0.0, rng.random() * math.tau))
    c, s, step = size * math.cos(turn), size * math.sin(turn), rng.choice((.5, 1.0)) * EPSILON * (max(map(abs, far)) / size + 1.0)
    rooms, mesh = [[(-1, -1), (0, -1), (0, -step), (0, 0), (0, 1), (-1, 1)], [(0, -1), (1, -1), (1, 0), (0, -step)], [(0, 0), (1, 0), (1, 1), (0, 1)]], NavMesh(rules)
    rng.shuffle(rooms)
    for i, ring in enumerate(rooms):
        mesh.add_poly(NavPoly(i, [(M.f32(far[0] + c * x - s * y), M.f32(far[1] + s * x + c * y)) for x, y in ring], [j for j in range(3) if j != i]))
    c, s = F(c), F(s)
    mesh.ideal = [[*dict.fromkeys((far[0] + c * x - s * y, far[1] + s * x + c * y) for x, y in ((x, y if abs(y) > .5 else 0) for x, y in ring))] for ring in rooms]
    mesh.loose = 3 * step * size
    return mesh, size


def four_tips(rng, rules):
    """Four rooms round a point in the middle of a floor, where two lines cross at a few degrees: two are needles with their tips there, which cross by
    some steps of f32, and each of the others has that corner where one of the two has it. No wall stands there. And the size of a room."""
    size, far, turn = rng.choice((1.0, 2.0)), rng.choice(((300, -200), (-812, 407), (4000, 1000))), rng.random() * math.tau
    c, s, step = size * math.cos(turn), size * math.sin(turn), rng.uniform(3.0, 6.0) * 2.0 ** -24 * max(map(abs, far)) / size
    u, v = rng.uniform(.02, .05), rng.uniform(.02, .05)
    rooms = [[(0, -step), (u, 1), (-v, 1)], [(0, -step), (v, -1), (1, -1), (1, 1), (u, 1)], [(0, step), (-u, -1), (v, -1)], [(0, step), (-v, 1), (-1, 1), (-1, -1), (-u, -1)]]
    mesh = NavMesh(rules)
    for i, ring in enumerate(rooms):
        mesh.add_poly(NavPoly(i, [(M.f32(far[0] + c * x - s * y), M.f32(far[1] + s * x + c * y)) for x, y in ring], [j for j in range(4) if j != i]))
    c, s = F(c), F(s)
    mesh.ideal = [[(far[0] + c * F(x) - s * F(y), far[1] + s * F(x) + c * F(y)) for x, y in ((x, y if abs(y) > .5 else 0) for x, y in ring)] for ring in rooms]
    mesh.loose = 6 * step * size
    return mesh, size


def stubs(mesh):
    mesh.loose = float(spread(mesh))
    return mesh


THIN = [(3.0, [(1500.0, -700.0), (1500.00048828125, -700.0001831054688), (1510.0, -700.0), (1509.99951171875, -699.999755859375), (1520.0, -700.0), (1520.0, -690.0),
               (1520.0, -680.0), (1510.0, -680.0), (1510.0, -690.0), (1510.0003662109375, -690.0000610351562), (1500.0, -690.0)]),
        (.4, [(300.0, -200.0), (301.0, -200.0), (300.9998474121094, -199.99993896484375), (302.0, -200.0), (302.0, -199.0), (301.9999084472656, -199.0000457763672),
              (302.0, -198.0), (301.0, -198.0), (301.0, -199.0), (301.0000915527344, -199.0000457763672), (300.0, -199.0), (300.0001220703125, -199.00003051757812)]),
        (.3, [(1500.0, -700.0), (1499.9993896484375, -700.000244140625), (1501.0, -700.0), (1500.9993896484375, -699.999755859375), (1502.0, -700.0),
              (1501.99951171875, -699.9996948242188), (1502.0, -699.0), (1502.0001220703125, -698.9998168945312), (1502.0, -698.0), (1502.0, -698.0003051757812),
              (1501.0, -698.0), (1501.0, -698.0001831054688), (1501.0, -699.0), (1501.000244140625, -699.0000610351562), (1500.0, -699.0)])]


def triangles(rng, ring, spots=()):
    """A simple polygon, counter-clockwise, cut into triangles at random. One that has some of `spots` inside is cut in three there."""
    while True:
        left, out = list(ring), []
        while len(left) > 3:
            ears = [(k, ear) for k in range(len(left)) if plane.orient(*(ear := [left[k - 1], left[k], left[(k + 1) % len(left)]])) > 0
                    and not any(p not in ear and all(plane.orient(a, b, p) >= 0 for a, b in plane.edges(ear)) for p in left)]
            if not ears:
                break
            k, ear = rng.choice(ears)
            out.append(ear)
            del left[k]
        if len(left) == 3 and plane.orient(*left) > 0:
            break
    out.append(left)
    for p in spots:
        for k, some in enumerate(out):
            if all(plane.orient(a, b, p) > 0 for a, b in plane.edges(some)):
                out[k:k + 1] = [[a, b, p] for a, b in plane.edges(some)]
                break
    return out


def strip(rng, rules, whole_ones=False):
    """Rooms on two sides of a strip of slivers, side by side and one behind the other, a few steps of f32 wide each: rectangles, or triangles
    too. Some rooms have corners in the middle of a side, all of those that the slivers have there or some. Some doors are shut, but for those of
    triangles with such corners, which are neither a wall nor a gap; some slivers are closed, and some on a layer of their own. And how wide the
    strip is, and the size of a room."""
    x, size = rng.choice(((3.0, 1.0), (100.0, 1.0), (1000.0, 2.0), (1e5, 16.0)))
    step, high, at, some = EPSILON * 2.0 ** math.floor(math.log2(x)), rng.randint(2, 6) * size, [x], []
    for _ in range(rng.choice((1, 1, 2, 3, 4))):
        at.append(at[-1] + step * rng.randint(1, 6))
    levels, last = sorted(M.f32(rng.uniform(.02, .98) * high) for _ in range(4)), len(at)
    marks, share, shut = [[y for y in levels if rng.random() < .4] for _ in at], rng.choice((.3, 1)), rng.random() < .3

    def corners(k, a, u, v, room):
        return [(a, y) for y in marks[k] if (room or not shut) and u < y < v and rng.random() < share]
    for k, (a, b) in enumerate(zip([x - 4 * size, *at], [*at, M.f32(at[-1] + 4 * size)])):
        room = k in (0, last)
        ys = sorted({0.0, high, *rng.sample(levels, rng.choice((0, 0, 1, 2)))})
        for u, v in zip(ys, ys[1:]):
            ring = [(a, u), (b, u), *(corners(k, b, u, v, room) if k < last else ()), (b, v), (a, v), *(corners(k - 1, a, u, v, room)[::-1] if k else ())]
            inner = [(a + step * rng.randint(1, 5), M.f32(rng.uniform(u, v))) for _ in range(0 if shut else rng.choice((0, 0, 1, 3)))]
            some += [(k, p) for p in (triangles(rng, ring, inner) if not room and not whole_ones and rng.random() < .5 else [ring])]
    mesh, swap, rooms = NavMesh(rules), rng.random() < .5, rng.choice(((0, 0), (0, 0), (0, 1)))
    exact = [[point(p) for p in ring] for _, ring in some]
    for i, (k, ring) in enumerate(some):
        p = NavPoly(i, [(-y, x) for x, y in ring] if swap else ring, [j for j, other in enumerate(exact) if j != i and plane.border(exact[i], other)])
        p.layer = rooms[k > 0] if k in (0, last) else rng.choice((*rooms, *rooms, *rooms, 2))
        p.cost = INF if 0 < k < last and rng.random() < .1 else 1.0
        mesh.add_poly(p)
    return shut_some(rng, mesh) if shut else mesh, at[-1] - x, size


@sweep(16)
def slivers(rng, rules, t):
    """What is one floor for an agent stays one, though polygons between its parts are too thin to keep; and what is shut stays shut."""
    for _ in range(300):
        mesh, size = turned_floor(rng, rules)
        near = spread(mesh)
        if mesh.polys and any(thin(ring) <= (3 * near) ** 2 for ring in rings(mesh)):
            judge_floor(rng, t, "a floor of cells", mesh, M.f32(size * rng.choice((.05, .1, .2, .3, .4))), rules)
    for _ in range(3):
        mesh, size = doubled(rng, rules)
        judge_floor(rng, t, "a corner twice", mesh, M.f32(size * rng.choice((.1, .2, .3, .4))), rules)
    for _ in range(6):
        mesh, size = stepped(rng, rules)
        judge_floor(rng, t, "a corner twice, steps apart", mesh, M.f32(size * rng.choice((.1, .2, .3, .4))), rules)
    for _ in range(6):
        mesh, size = round_a_point(rng, rules)
        judge_floor(rng, t, "a room with a corner twice in open ground", mesh, M.f32(size * rng.choice((.1, .2, .3, .4))), rules)
        mesh, size = four_tips(rng, rules)
        judge_floor(rng, t, "tips that cross in open ground", mesh, M.f32(size * rng.choice((.1, .2, .3, .4))), rules)
    for radius, ring in THIN:                                   # both sides of a border lose ground that is too thin to keep
        judge_floor(rng, t, "thin on both sides", stubs(NavMesh.bake(ring, rules)), M.f32(radius), rules)
    for k in range(10):
        mesh, wide, size = strip(rng, rules, k > 7)
        if k < 8:
            judge_floor(rng, t, "a strip of slivers", mesh, M.f32(size * rng.choice((.1, .2, .3, .5))), rules, q(wide))
        else:                                                   # an agent hardly wider than f32 is coarse, for whom two sides of a door are one
            radius = M.f32(float(spread(mesh)) * rng.uniform(1.1, 6))
            judge_floor(rng, t, "a strip for the smallest", mesh, radius, rules, q(wide) + 2 * q(radius))


def rooms_in_a_row(rng, rules):
    """Rooms in a row, each with a door to the next that is as high as what the two have in common; and in each door up to three slivers, some of
    two triangles, each about as wide as what is too thin to keep, and together no wider than three times that. The rooms as they were
    before, without the slivers; how wide those of a door are at most; and the size of a room."""
    x, size = rng.choice(((3.0, 1.0), (100.0, 1.0), (1000.0, 2.0), (4000.0, 2.0), (1e5, 16.0)))
    base, n = rng.choice((0.0, 0.0, x / 2)), rng.randint(2, 4)
    spans, same = [(0, 16)], rng.random() < .3
    while len(spans) < n:
        lo, hi = spans[0] if same else sorted(rng.sample(range(-8, 28), 2))
        if hi - lo >= 8 and min(hi, spans[-1][1]) - max(lo, spans[-1][0]) >= 6:
            spans.append((lo, hi))
    spans = [tuple(M.f32(base + size * c / 4) for c in ab) for ab in spans]
    some, ideal, left, wide = [], [], x, 0.0

    def box(a, b, lo, hi):
        return [(a, lo), (b, lo), (b, hi), (a, hi)]
    for k, (lo, hi) in enumerate(spans):
        start, x = x, x + size * rng.randint(4, 12) / 2
        ideal.append(box(start, x, lo, hi))
        some.append(box(left, x, lo, hi))
        left = x
        for _ in range(rng.choice((0, 1, 1, 2, 3)) if k + 1 < n else 0):
            after = left + EPSILON * 2.0 ** math.floor(math.log2(x)) * rng.randint(1, 7)
            if after - x > 12 * EPSILON * x:
                break
            ring = box(left, after, max(lo, spans[k + 1][0]), min(hi, spans[k + 1][1]))
            some += [ring[:3], [ring[2], ring[3], ring[0]]] if rng.random() < .3 else [ring]
            left = after
        wide = max(wide, left - x)
    mesh, swap = NavMesh(rules), rng.random() < .5
    if swap:
        some, ideal = ([[(-v, u) for u, v in ring] for ring in rings_] for rings_ in (some, ideal))
    rng.shuffle(some)
    exact = [[point(p) for p in ring] for ring in some]
    for i, ring in enumerate(some):
        k = rng.randrange(len(ring))
        mesh.add_poly(NavPoly(i, ring[k:] + ring[:k], [j for j, r in enumerate(exact) if j != i and plane.border(exact[i], r)]))
    return mesh, [[point(p) for p in ring] for ring in ideal], q(wide), size


def past_a_tower(rules):
    """A tower and a low room beside it, a sliver of four steps between them, and a hall below the three."""
    x, u, mesh = 1500.0, 1500.0 + 2.0 ** -11, NavMesh(rules)
    for k, (ring, beside) in enumerate((([(1480., 700.), (x, 700.), (x, 740.), (1480., 740.)], [1, 3]), ([(x, 700.), (u, 700.), (u, 704.), (x, 704.)], [0, 2, 3]),
                                        ([(u, 700.), (1520., 700.), (1520., 704.), (u, 704.)], [1, 3]),
                                        ([(1480., 680.), (1520., 680.), (1520., 700.), (u, 700.), (x, 700.), (1480., 700.)], [0, 1, 2]))):
        mesh.add_poly(NavPoly(k, ring, beside))
    return mesh, [[point(p) for p in ring] for ring in ([(1480., 700.), (x, 700.), (x, 740.), (1480., 740.)], [(x, 700.), (1520., 700.), (1520., 704.), (x, 704.)])], q(u - x)


def beside_a_road(rng, rules):
    """Rooms near the origin on the two sides of a sliver, each open to it alone, and a radius. For them the sliver is wide, and it is too thin to
    keep as the mesh reaches far out: the sliver itself does, with a room at its far end, or else two rooms stand there whose corners miss
    each other by a step or two. The first room on either side, which are open to each other over the sliver, without it; and how wide it is. The
    radius is four hairs at least: what a wall leaves of a room can be joined to what lies behind the sliver over a strip that is kept, by up
    to a hair and a half, and is then farther from it than a portal may be."""
    far, y, mesh = rng.choice((1000.0, 4000.0, 20000.0, 1e5)), rng.choice((10.0, 100.0)), NavMesh(rules)
    step, own = EPSILON * 2.0 ** math.floor(math.log2(far)), rng.random() < .4
    up, end = M.f32(y + EPSILON * far * rng.uniform(.3, .95) * (2 if own else 4)), 60.0 if own else far
    while True:
        below, above = ([(at[k], at[k + 1]) for k in range(len(at) - 1)] for at in (sorted(rng.sample(range(0, 60, 3), rng.randint(2, 5))) for _ in "ab"))
        rng.shuffle(below)
        (a, b), (c, d) = below[0], above[0]
        if min(b, d) - max(a, c) >= 2:
            break
    low, high = y - rng.randint(4, 9), y + rng.randint(4, 9)
    rooms = [([(a, low), (b, low), (b, y), (a, y)], [len(below)]) for a, b in below]
    rooms.append(([(0., y), (end, y), (end, up), (0., up)], [k for k in range(len(below) + len(above) + (not own) + 1) if k != len(below)]))
    rooms += [([(c, up), (d, up), (d, high), (c, high)], [len(below)]) for c, d in above]
    if own:
        off, n = step * rng.randint(1, 2), len(rooms)
        rooms += [([(far - 20, y), (far, y), (far, y + 20), (far - 20, y + 20)], [n + 1]), ([(far + off, y), (far + 20, y), (far + 20, y + 20), (far, y + 20 + off)], [n])]
    else:
        rooms.append(([(far - 30, up), (far, up), (far, y + 20), (far - 30, y + 20)], [len(below)]))
    ideal = [rooms[0][0], [(c, y), (d, y), (d, high), (c, high)]]
    if rng.random() < .5:
        rooms, ideal = [([(-v, u) for u, v in ring], beside) for ring, beside in rooms], [[(-v, u) for u, v in ring] for ring in ideal]
    for i, (ring, beside) in enumerate(rooms):
        k = rng.randrange(len(ring))
        mesh.add_poly(NavPoly(i, [tuple(M.f32(c) for c in p) for p in ring[k:] + ring[:k]], beside))
    return mesh, [[point(p) for p in ring] for ring in ideal], q(up) - q(y), M.f32(max(rng.choice((.1, .2, .3, .5)), 16 * EPSILON * far))


def tight_door(rng, rules):
    """Two rooms far out with some slivers between them, that have a door in common which is wider than the agent by one and a half to four times
    what is too thin to keep. And the radius, and a point in each."""
    x, size = rng.choice(((1000.0, 1.0), (4000.0, 1.0), (4000.0, 4.0), (1e5, 16.0)))
    hair, step, radius = 4 * EPSILON * x, EPSILON * 2.0 ** math.floor(math.log2(x)), M.f32(size * rng.choice((.05, .1, .2, .3)))
    top = M.f32(size * 2 + 2 * radius + hair * rng.uniform(1.5, 4))
    parts, left = [[(x - 3 * size, 0.0), (x, 0.0), (x, top), (x - 3 * size, top)]], x
    for _ in range(rng.choice((1, 2, 2, 3))):
        after = left + step * rng.randint(3, 7)
        parts.append([(left, size * 2), (after, size * 2), (after, top), (left, top)])
        left = after
    parts.append([(left, size * 2), (x + 3 * size, size * 2), (x + 3 * size, size * 4), (left, size * 4)])
    mesh = NavMesh(rules)
    for i, ring in enumerate(parts):
        mesh.add_poly(NavPoly(i, [tuple(M.f32(c) for c in p) for p in ring], [j for j in (i - 1, i + 1) if 0 <= j < len(parts)]))
    return mesh, radius, (M.f32(x - 1.5 * size), M.f32(size * rng.uniform(.5, 1.5))), (M.f32(x + 1.5 * size), M.f32(size * rng.uniform(2.5, 3.5)))


@sweep(8)
def past_slivers(rng, rules, t):
    """A string for a point over what erosion leaves of a floor that slivers cut is as long as the shortest way over the floor before it was cut,
    and keeps the radius as that does. And there is one through every door that is longer than the pieces on its two sides are apart."""
    mesh, ideal, wide = past_a_tower(rules)
    judge_way(t, "beside a tower", mesh, ideal, wide, M.f32(.3), (1499.0, 701.0), (1501.5, 701.0), rules)
    for _ in range(30):
        mesh, ideal, wide, size = rooms_in_a_row(rng, rules)
        radius = M.f32(size * rng.choice((.1, .2, .25, .3)))
        ends = [[tuple(M.f32(float(u + F(rng.random()) * (v - u))) for u, v in zip(room[0], room[2])) for _ in range(3)] for room in (ideal[0], ideal[-1])]
        for a, b in zip(*ends):
            judge_way(t, "rooms in a row", mesh, ideal, wide, radius, *rng.choice(((a, b), (b, a))), rules)
    for _ in range(12):
        mesh, ideal, wide, radius = beside_a_road(rng, rules)
        a, b = (tuple(M.f32(float(u + F(rng.random()) * (v - u))) for u, v in zip(room[0], room[2])) for room in ideal)
        judge_way(t, "beside a road", mesh, ideal, wide, radius, *rng.choice(((a, b), (b, a))), rules)
    for _ in range(12):
        mesh, radius, a, b = tight_door(rng, rules)
        small = erode_navmesh(mesh, radius, rules)
        t.judge("a tight door", f"r {radius} from {a} to {b} over {shown(mesh)}", judge, judge_portals, small, *whole(rings(small)), small.find_path(a, b), a, b)


def judge_way(t, label, mesh, ideal, wide, radius, a, b, rules):
    """One string through rooms in a row, which are `ideal` without the slivers between them, `wide` together. The exact shortest way is told by the
    floor alone. In a floor without corners the string is as long as that. Beside a corner lie several pieces, and the search, which goes by their
    middles, can choose others than those that the shortest way runs through: without any slivers too, where that made a string longer by up to
    a 38th in some 2,000, and a straight one by a 150th. Hence a 16th."""
    ends, near, r = (point(a), point(b)), spread(mesh) + wide, q(radius)
    border = plane.walls(ideal)
    if any(plane.least_gap2([p], border) < (r * ARC + 4 * near) ** 2 for p in ends):
        return
    if not plane.contains(ideal[0], ends[0]):
        ideal = ideal[::-1]
    small = erode_navmesh(mesh, radius, rules)
    if small.find_poly_at(a) is None or small.find_poly_at(b) is None:                  # on a sliver that is gone
        return
    way, says = PathCorridor.find(small, a, b), f"r {radius} from {a} to {b} over {shown(mesh)}"
    line = [point(p) for p in way.smooth_path(small)] if way else []
    straight, convex = plane.least_gap2(ends, border) >= (r * ARC + 4 * near) ** 2, len({tuple(sorted(c[k] for c in p)) for p in ideal for k in (0, 1)}) == len(ideal) + 1
    try:
        best = math.sqrt(plane.gap2(*ends)) if straight or convex else float(
            truth.string_among(ends[0], [truth.portal(p, s) for p, s in zip(ideal, ideal[1:])], ends[1], r, ideal, border)[0])
    except ArithmeticError:
        return

    def longer():
        if not line:
            raise Wrong("no path")
        if any(plane.least_gap2([*leg], border) < max(r - 3 * near, 0) ** 2 for leg in zip(line, line[1:])):
            raise Wrong(f"{line} comes too near to a wall")
        got = sum(math.sqrt(plane.gap2(u, v)) for u, v in zip(line, line[1:]))
        return max(got - best - 4 * float(near) - 1e-9 * best, 0.0) / best
    kind, limit = ("no corner", 0) if convex else ("straight" if straight else "round a corner", F(1, 16))
    t.judge(f"{label}: {kind}", says, longer, limit=limit)


# ── floors whose polygons have each their own corners ───────────────────────────────────────────────────────────────

def merged(rng, parts, share):
    """Convex parts, some of which are joined to one that they have a side in common with, where the two are convex together."""
    for _ in range(len(parts)):
        i = rng.randrange(len(parts))
        for j, r in enumerate(parts) if rng.random() < share else ():
            p, m = parts[i], len(r)
            for a, b in product(range(len(p)), range(m)) if j != i else ():
                if p[a] == r[(b + 1) % m] and p[(a + 1) % len(p)] == r[b]:
                    both = p[a + 1:] + p[:a + 1] + [r[(b + 2 + k) % m] for k in range(m - 2)]
                    break
            else:
                continue
            if plane.is_convex(both) and plane.is_simple(both):
                parts[i] = both
                del parts[j]
                break
    return parts


def patchwork(rng):
    """A floor of cells at one of a few angles, in convex parts, with needles among them: points beside an inner corner, or beside the line on
    which a wall or the way from one corner to another goes on, are corners too. Some corners lie in the middle of a neighbour's side. All in
    whole numbers of a step. And the size of a cell."""
    ring = [(0, 0), (2, 0), (2, 1), (1, 1), (1, 2), (0, 2)] if rng.random() < .5 else cells(rng)
    (a, b), size = rng.choice(((1, 0), (1, 0), (0, 1), (1, 1), (2, 1), (-1, 2), (3, -1))), 2 ** rng.randint(12, 18)
    ring = [(size * (a * x - b * y), size * (b * x + a * y)) for x, y in ring]
    sides = plane.edges(ring)
    inner = [k for k, (u, v) in enumerate(sides) if plane.orient(ring[k - 1], u, v) < 0] or [0]

    def beside(p, far):
        return tuple(int(c) + rng.randint(-far, far) for c in p)
    spots = [beside(ring[rng.choice(inner)], rng.choice((1, 3, 6, 40))) for _ in range(rng.randint(0, 2))]
    for _ in range(rng.randint(0, 3)):
        k, w = rng.choice(inner), F(rng.randint(1, 15), 8)
        u, v = rng.choice((sides[k - 1], sides[k][::-1], (rng.choice(ring), rng.choice(ring))))
        spots.append(beside((c + w * (e - c) for c, e in zip(u, v)), rng.choice((0, 1, 3, 6))))
    ring = [p for u, v in sides for p in (u, *(tuple(c + (e - c) * w // 8 for c, e in zip(u, v)) for w in rng.sample(range(1, 8), rng.choice((0, 0, 1)))))]
    parts, drop = merged(rng, triangles(rng, ring, dict.fromkeys(spots)), rng.choice((0, .5, 1))), rng.choice((0, .5, 1))
    return [[v for k, v in enumerate(p) if plane.orient(p[k - 1], v, p[(k + 1) % len(p)]) or rng.random() >= drop] for p in parts], size * math.hypot(a, b)


def nudged(rng, mesh, step, most):
    """The same mesh where every polygon has its own copy of a corner, up to `most` steps beside where it belongs on either axis. None when a
    polygon is so thin that it hardly stays convex."""
    mesh.ideal, mesh.loose = [[point(v) for v in p.vertices] for p in mesh.polys], 3 * most * step
    for p in mesh.polys:
        for _ in range(30):
            ring = [tuple(M.f32(c + step * rng.randint(-most, most)) for c in v) for v in p.vertices]
            if len({*ring}) == len(ring) and plane.is_convex([point(v) for v in ring]):
                p.vertices = ring
                break
        else:
            return None
    return mesh


def nudged_floor(rng, rules):
    """A patchwork somewhere, its polygons' corners up to three steps off: no further than borders may be apart, and with no side about as long as
    that, which could be taken for a border or not. And the size of a cell. A corner can become one with another that is as near: that is
    `loose` too."""
    while True:
        (parts, size), most, step = patchwork(rng), rng.randint(1, 3), 2.0 ** rng.randint(-23, -12)
        dx = rng.choice((0, 0, rng.randint(0, 2 ** 23)))
        dy = rng.choice((0, rng.randint(-dx, dx)))
        parts = [[(x + dx, y + dy) for x, y in p] for p in parts]
        far = sorted(max(map(abs, v)) for p in parts for v in p)
        near, slack = (max(NEAR / step, 2 * EPSILON * c) for c in (far[0], far[-1]))
        if len(parts) > 30 or far[-1] > 2 ** 24 - 8 or 3 * most > near or any(slack / 3 < math.dist(*ab) < 3 * slack for p in parts for ab in plane.edges(p)):
            continue
        rng.shuffle(parts)
        mesh = NavMesh(rules)
        for i, p in enumerate(parts):
            k, beside = rng.randrange(len(p)), [j for j, r in enumerate(parts) if j != i and plane.border(p, r)]
            mesh.add_poly(NavPoly(i, [(x * step, y * step) for x, y in p[k:] + p[:k]], beside))
        if nudged(rng, mesh, step, most):
            mesh.loose += slack * step
            return mesh, size * step


def side_by_side(rng, rules):
    """Two rooms and two to four slivers between them, a few steps to a hundred wide, each polygon's corners a step off: so the side that two slivers
    have in common is hardly ever on one line, and their outer sides are as near to each other as two borders may be apart. A sliver can be
    two triangles, when it is wide enough to tell them apart. And how wide the slivers are together, and the size of a room."""
    while True:
        x, size = rng.choice(((3.0, 1.0), (12.0, 1.0), (100.0, 1.0), (1000.0, 2.0), (1e5, 16.0)))
        step, high, at, parts = EPSILON * 2.0 ** math.floor(math.log2(x)), rng.randint(2, 6) * size, [x], []
        for _ in range(rng.choice((2, 2, 3, 4))):
            at.append(at[-1] + step * rng.choice((3, 4, 5, 10, 40, 100)))
        for k, (a, b) in enumerate(zip([x - 2 * size, *at], [*at, at[-1] + 2 * size])):
            ring = [(a, 0.0), (b, 0.0), (b, high), (a, high)]
            parts += [ring[:3], [ring[2], ring[3], ring[0]]] if 0 < k < len(at) and b - a > 5 * step and rng.random() < .5 else [ring]
        mesh, swap, exact = NavMesh(rules), rng.random() < .5, [[point(p) for p in ring] for ring in parts]
        for i, ring in enumerate(parts):
            k, ring = rng.randrange(len(ring)), [(-y, x) for x, y in ring] if swap else ring
            mesh.add_poly(NavPoly(i, ring[k:] + ring[:k], [j for j, r in enumerate(exact) if j != i and plane.border(exact[i], r)]))
        if nudged(rng, mesh, step, 1):
            return mesh, at[-1] - x, size


def lost_corners(rules):
    """Two rooms round a corner, whose polygons have it a step beside each other: with a needle there whose corner the others cannot be moved to,
    and with a corner in the middle of the hall's side, past which the next polygon's side reaches."""
    s, u = 2.0 ** -22, 2.0 ** -19
    for ideal, own in (([[(0., 2.), (2., 2. + s), (2., 4.), (0., 4.)], [(0., 2.), (4., 2.), (2., 2. + s)], [(0., 0.), (4., 0.), (4., 2.), (0., 2.)]], {(0, 1): (2. + s, 2.)}),
                       ([[(16., 26.), (12., 26.), (12., 22.)], [(8., 18.), (16., 18.), (16., 22.), (12., 22.), (8., 22.)], [(12., 22.), (16., 22.), (16., 26.)]],
                        {(0, 2): (12., 22. - u), (1, 3): (12. + u, 22.)})):
        mesh, exact = NavMesh(rules), [[point(p) for p in ring] for ring in ideal]
        for i, ring in enumerate(ideal):
            mesh.add_poly(NavPoly(i, [own.get((i, k), p) for k, p in enumerate(ring)], [j for j, r in enumerate(exact) if j != i and plane.border(exact[i], r)]))
        mesh.ideal, mesh.loose = exact, 3 * u
        yield mesh


@sweep(16)
def own_corners(rng, rules, t):
    """A floor whose polygons have each their own copy of a corner, a few steps of f32 from where it belongs, keeps the radius from every corner
    of its outline, whatever needles lie there. And slivers side by side part nobody: the border of two is where they lie side by side."""
    for mesh in lost_corners(rules):
        judge_clear(t, "a corner a step apart", mesh, M.f32(.4), rules)
    for _ in range(60):
        mesh, size = nudged_floor(rng, rules)
        radius = M.f32(size * rng.choice((.05, .1, .2, .3, .4)))
        if radius > 20 * spread(mesh):
            judge_clear(t, "corners a few steps apart", mesh, radius, rules)
    for _ in range(12):
        mesh, wide, size = side_by_side(rng, rules)
        t.judge("slivers side by side: borders", shown(mesh), judge, judge_borders, mesh, spread(mesh) + q(wide), rules)
        judge_floor(rng, t, "slivers side by side", mesh, M.f32(size * rng.choice((.1, .2, .3, .5))), rules, q(wide), joints=False)


def judge_clear(t, label, mesh, radius, rules):
    """What erosion leaves of a mesh keeps the radius, but for what is thinner than the mesh is loose: nobody can stand there."""
    small = erode_navmesh(mesh, radius, rules)
    old, new, power = whole(rings(mesh), rings(small), more=[spread(mesh), q(radius)])
    near, r = int(spread(mesh) * power), int(q(radius) * power)
    t.judge(label, f"r {radius} {shown(mesh)} gives {shown(small)}", judge, plane.judge_erosion, old, [p for p in new if thin(p) > near * near], r, near, joined(mesh))


def judge_borders(mesh, near, rules):
    """The portal between each two polygons has its left end on the left, within `near` of where it belongs."""
    polys = rings(mesh)
    for i, p in enumerate(mesh.polys):
        for j in p.neighbors:
            a, b = (tuple(M.f32(float(c)) for c in plane.centroid(polys[k])) for k in (i, j))
            got, want = extract_portals(mesh, [i, j], a, b), truth.portal(polys[i], polys[j])
            if not got or any(plane.gap2(point(u), v) > near * near for u, v in zip(got[1], want)):
                raise Wrong(f"the portal from {i} to {j} is {got and got[1]}, not {[tuple(map(float, v)) for v in want]}")


def ajar(rng, rules):
    """Rooms in a row, each open to the next one, some with a door between them: their corners lie in the middle of each other's sides, or opposite
    each other. Every polygon is moved along the row, so that two of them leave a gap of up to eight tenths of what two borders may be apart, or
    lie over each other as far; and its corners are off a little besides. Or two rooms with slivers between them that are three to eight times
    as wide as every corner is off, some of them two triangles. And how wide the slivers are together, and the size of a room."""
    thin_ones, size = rng.random() < .4, rng.choice((1, 1, 4))
    dx, dy = rng.choice(((0, 0), (0, 0), (3, -2), (60, 100), *([] if thin_ones else [(1000, -700)])))
    (a, b, c), far = rng.choice(((1, 0, 1), (1, 0, 1), (0, 1, 1), (3, 4, 5), (-5, 12, 13))), 8 * size + max(abs(dx), abs(dy))
    slack, parts, x, wide = max(NEAR, 2 * EPSILON * far), [], F(0), F(0)
    off = max(slack * rng.choice((.05, .1, .2)), EPSILON * far) if thin_ones else slack * rng.choice((.02, .1, .4))

    def add(w, lo, hi, cut=False):
        nonlocal x
        ring = [(x, lo), (x + w, lo), (x + w, hi), (x, hi)]
        parts.extend([ring[:3], [ring[2], ring[3], ring[0]]] if cut else [ring])
        x += w
    if thin_ones:
        add(F(1), F(0), F(1))
        for _ in range(rng.choice((1, 1, 2, 3))):
            w = F(off * rng.uniform(3, 8)) / size
            wide += w * size
            add(w, F(0), F(1), rng.random() < .5)
        add(F(1), F(0), F(1))
    grid = rng.choice((8, 80, 80))                              # where corners lie opposite each other often, or hardly ever
    for k in range(0 if thin_ones else rng.randint(2, 4)):
        if k and rng.random() < .4:
            low = F(rng.choice((2, 3)), 8) + F(rng.randint(-2, 2), 79)
            add(F(1, rng.choice((4, 20, 100))), low, 1 - low)
        add(F(rng.randint(4, 12), 8), F(rng.randint(0, grid // 4), grid), 1 - F(rng.randint(0, grid // 4), grid))

    def at(u, v):
        return size * (F(a, c) * u - F(b, c) * v) + dx, size * (F(b, c) * u + F(a, c) * v) + dy
    mesh, beside = NavMesh(rules), [[j for j, r in enumerate(parts) if j != i and plane.border(p, r)] for i, p in enumerate(parts)]
    mesh.ideal, mesh.loose = [], 3.3 * off                      # a corner that joins others stands where one of them does
    for i, ring in enumerate(parts):
        along, k = 0.0 if thin_ones else rng.uniform(-off, off), rng.randrange(len(ring))
        ring = [at(*v) for v in ring[k:] + ring[:k]]
        loose = off / 1.5 if thin_ones else off / 20
        mesh.ideal.append(ring)
        mesh.add_poly(NavPoly(i, [tuple(M.f32(float(p) + along * t / c + rng.uniform(-loose, loose)) for p, t in zip(v, (a, b))) for v in ring], beside[i]))
    return mesh, wide, size


def doorways(rng, rules):
    """Rooms in a row with a door between each two, as an outline at some angle is baked: needles run through the doors and along the walls. Then
    every polygon has its own corners, each off by up to one step of f32 at the largest coordinate, so that a needle can cross itself at its
    tip. And for each door the ends of a straight step through its middle, and how wide the narrowest is."""
    while True:
        size, turn, far = rng.choice((1, 1, 1, 10)), rng.random() * math.tau, rng.choice((0, 1, 20, 300))
        a, b, dx, dy = size * math.cos(turn), size * math.sin(turn), rng.uniform(-far, far), rng.uniform(-far, far)
        x, above, below, steps, wide = 0.0, [], [], [], 1.0

        def at(u, v):
            return M.f32(a * u - b * v + dx), M.f32(b * u + a * v + dy)
        for k in range(rng.randint(3, 5)):
            if k:
                (door, w), y = rng.choice(((.002, .0003), (.002, .0005), (.005, .0003), (.005, .0005), (.02, .0003), (.4, .1))), rng.choice((0.0, rng.uniform(-.3, .3)))
                for u in (x, x + w):
                    below.append(at(u, y - door / 2))
                    above.append(at(u, y + door / 2))
                steps.append((at(x - .3, y), at(x + w + .3, y)))
                x, wide = x + w, min(wide, door)
            low, high, w = -rng.uniform(.6, 2), rng.uniform(.6, 2), rng.choice((1, 2, rng.uniform(.7, 3)))
            below += [at(x, low), at(x + w, low)]
            above += [at(x, high), at(x + w, high)]
            x += w
        mesh = NavMesh.bake(below + above[::-1], rules)
        if mesh.polys:
            break
    mesh.ideal = rings(mesh)
    step = 2.0 ** (math.floor(math.log2(max(abs(c) for p in mesh.polys for v in p.vertices for c in v))) - 23)
    for p in mesh.polys:
        p.vertices = [tuple(M.f32(c + step * rng.randint(-1, 1)) for c in v) for v in p.vertices]
    mesh.loose = 3 * step
    return mesh, steps, size * wide


@sweep(16)
def not_quite(rng, rules, t):
    """Polygons that list each other are one floor where they do not quite meet, and where the tip of one crosses itself by a step."""
    for _ in range(12):
        mesh, wide, size = ajar(rng, rules)
        judge_floor(rng, t, "a gap between two", mesh, M.f32(size * rng.choice((.05, .1, .2))), rules, wide, joints=False, standing=True)
    for _ in range(16):
        mesh, steps, wide = doorways(rng, rules)
        judge_doors(t, "through a door with needles in it", mesh, M.f32(wide * rng.choice((.1, .25, .3, .4, .43))), steps, rules)


def judge_doors(t, label, mesh, radius, steps, rules):
    """Every door that is wide enough can be gone through over what erosion leaves of a mesh."""
    small, near = erode_navmesh(mesh, radius, rules), spread(mesh)
    old, new, power = whole(rings(mesh), rings(small), more=[near, q(radius), *(q(c) for ab in steps for p in ab for c in p)])
    border, near, room = plane.walls(old, joined(mesh)), int(near * power), (int(q(radius) * power) * 51 // 50 + 4 * int(near * power)) ** 2
    for ab in steps:
        spots = [tuple(int(q(c) * power) for c in p) for p in ab]
        if plane.least_gap2(spots, border) >= room:
            t.judge(label, f"r {radius} {shown(mesh)} gives {shown(small)}", judge, judge_steps, mesh, old, spots, border, room, small, new, 2 * near)


@sweep(8)
def smallest(rng, rules, t):
    """A mesh that is hardly larger than borders may be apart, 10⁻⁴, and whose corners all meet: it is eroded as any other, but for a gap as
    narrow as that between two that are joined."""
    for _ in range(18):
        mesh, size = wedges(rng, rules)
        polys = rings(mesh)
        pairs = [(polys[p.id], polys[j]) for p in mesh.polys for j in p.neighbors]
        if any(cracked(p, r) or not {*plane.border(p, r)} <= {*p} & {*r} for p, r in pairs):
            continue
        judge_floor(rng, t, "small, and all corners meet", mesh, M.f32(size * rng.choice((.01, .02, .05, .1))), rules)


def cracked(p, r):
    """Whether two convex polygons lie along each other for longer than 10⁻⁴ and nearer than that, but not on one line."""
    for (a, b), (c, d) in product(plane.edges(p), plane.edges(r)):
        (u, v), ends = ((a, b), (c, d)) if plane.gap2(a, b) >= plane.gap2(c, d) else ((c, d), (a, b))
        full, off = plane.gap2(u, v), [abs(plane.orient(u, v, e)) for e in ends]
        lo, hi = sorted((e[0] - u[0]) * (v[0] - u[0]) + (e[1] - u[1]) * (v[1] - u[1]) for e in ends)
        against = (b[0] - a[0]) * (d[0] - c[0]) + (b[1] - a[1]) * (d[1] - c[1]) < 0
        if against and 0 < max(off) and max(off) ** 2 <= q(NEAR) ** 2 * full and max(min(hi, full) - max(lo, 0), 0) ** 2 > q(NEAR) ** 2 * full:
            return True
    return False


def wedges(rng, rules):
    """Triangles round a point and beyond their sides, in whole numbers of some small unit: some are needles, and corners of two can be near
    each other. And how far they reach."""
    far, mesh = rng.choice((3, 6, 10)), NavMesh(rules)
    ring = sorted({(rng.randint(-far, far), rng.randint(-far, far)) for _ in range(rng.randint(3, 6))} - {(0, 0)}, key=lambda p: math.atan2(p[1], p[0]))
    parts = [[(0, 0), a, b] for a, b in zip(ring, ring[1:] + ring[:1]) if plane.orient((0, 0), a, b) > 0] or [[(0, 0), (far, 0), (0, far)]]
    for _, a, b in list(parts):
        c = tuple(u + v + rng.randint(-1, 1) for u, v in zip(a, b))
        if plane.orient(b, a, c) > 0 and all(plane.apart([b, a, c], p) for p in parts):
            parts.append([b, a, c])
    far = max(abs(c) for p in parts for v in p for c in v)
    size = 2.0 ** -round(math.log2(far / rng.choice((1e-4, 2e-4, 2e-4, 3e-4))))
    for k, p in enumerate(parts):
        mesh.add_poly(NavPoly(k, [(x * size, y * size) for x, y in p], [j for j, r in enumerate(parts) if j != k and plane.border(p, r)]))
    return mesh, size * far


def judge_floor(rng, t, label, mesh, radius, rules, wide=0, joints=True, standing=False):
    """What erosion leaves of a mesh is as good a floor as it was. `wide` is how wide slivers are together. Without `joints` it is not asked for
    each two pieces whether they are joined. With `standing` a piece that is thinner than the mesh is loose need not keep the radius: nobody can
    stand there."""
    small, near = erode_navmesh(mesh, radius, rules), spread(mesh)
    old, new, power = whole(rings(mesh), rings(small), more=[near, q(radius), wide])
    says = f"r {radius} {shown(mesh)} gives {shown(small)}"
    border, r, near, wide = plane.walls(old, joined(mesh)), *(int(q(c) * power) for c in (radius, near, wide))
    held = [p for p in new if thin(p) > near * near] if standing else new
    t.judge(f"{label}: clearance", says, judge, plane.judge_erosion, old, held, r, near, joined(mesh))
    if joints:
        t.judge(f"{label}: joints", says, judge, judge_joints, mesh, small, old, new, near, r, wide)
    room = (r * 51 // 50 + 4 * near) ** 2
    some = [spot(rng, mesh, 0) for _ in range(30)]
    some = [(p, at) for p in some for at in [tuple(int(c * power) for c in point(p))] if plane.least_gap2([at], border) >= room][:12]
    t.judge(f"{label}: one floor", says, judge, judge_steps, mesh, old, [at for _, at in some], border, room, small, new, 2 * near + wide)
    off = near if not wide and not hasattr(mesh, "loose") else 2 * near + 5 * int(hair(old) * power)
    t.judge(f"{label}: strings", says, judge, judge_strings, some, border, room, small, new, max(r - off, 0), power if off > near else 0)
    t.judge(f"{label}: what is shut", says, judge, judge_shut, mesh, small, pieces_of(old, new))


def reached(mesh, some, layers=None):
    """The polygons that one gets to from some of a mesh, those among them that one can enter."""
    fine = {p.id for p in mesh.polys if p.cost != INF and (layers is None or p.layer in layers)}
    seen = [k for k in some if k in fine]
    for k in seen:
        seen += [j for j in dict.fromkeys(mesh.polys[k].neighbors) if j in fine and j not in seen]
    return set(seen)


def judge_steps(mesh, old, spots, border, room, small, new, near):
    """From one point to another there is a way over the pieces when a straight step leads there over ground that is open to everybody who may
    stand at its ends."""
    on = [[k for k, p in enumerate(new) if plane.point_gap2(at, p) <= near * near] for at in spots]
    for i, some in enumerate(on):
        if not some:
            raise Wrong(f"point {i} is on nothing")
        seen = reached(small, some)
        for j, others in enumerate(on):
            if j == i or seen & set(others) or plane.least_gap2([spots[i], spots[j]], border) < room:
                continue
            over = [k for k, p in enumerate(old) if plane.runs_inside(p, spots[i], spots[j])]
            ends = [{mesh.polys[k].layer for k in over if plane.contains(old[k], spots[e])} for e in (i, j)]
            between = {mesh.polys[k].layer for k in over if not any(plane.contains(old[k], spots[e]) for e in (i, j))}
            listed = all(r in mesh.polys[k].neighbors for k in over for r in over if r != k and plane.border(old[k], old[r]))
            if listed and all(mesh.polys[k].cost != INF for k in over) and (not between or len(between) == 1 and between <= ends[0] | ends[1]):
                raise Wrong(f"no way from {spots[i]} to {spots[j]}, which is one step")


def judge_strings(some, border, room, small, new, least, power):
    """A path over what is left leads where a straight step does, and a string along it that is nowhere nearer to a wall than `least`. With a
    `power`, by which the shapes are in whole numbers, some of the ground can be closed, and pieces can be farther apart than borders may be:
    then only a path that there is needs a string, as `judge_portals` has it."""
    for (a, u), (b, v) in product(some, some):
        if small.find_poly_at(a) is None or small.find_poly_at(b) is None or plane.least_gap2([u, v], border) < room:
            continue
        path = small.find_path(a, b)
        if not path and power:
            continue
        if not path or not extract_portals(small, path, a, b):
            if not power:
                raise Wrong(f"no {'string along ' + str(path) if path else 'path'} from {a} to {b}")
            judge_portals(small, new, power, path, a, b)
        elif power:
            line = [tuple(int(q(c) * power) for c in p) for p in PathCorridor(path, a, b).smooth_path(small)]
            if any(plane.least_gap2([*leg], border) < least * least for leg in zip(line, line[1:])):
                raise Wrong(f"the string from {a} to {b} comes too near to a wall")


def hair(polys):
    """What erosion does not keep, whatever the mesh: 2⁻²¹ of its largest coordinate, or 10⁻⁴ where corners do not meet."""
    return max(q(NEAR), q(4 * EPSILON) * max(abs(F(c)) for p in polys for v in p for c in v))


def judge_portals(small, new, power, path, a, b):
    """A path over pieces, which `new` has in whole numbers, `power` times as large, has a string when each two that follow each other lie along each
    other over more than they are apart there, and are no farther apart than what erosion leaves with one sliver between them: three hairs."""
    most = 3 * max(q(NEAR) * power, q(4 * EPSILON) * max(abs(c) for p in new for v in p for c in v))
    if path and not extract_portals(small, path, a, b) and all(face(new[i], new[j], most) for i, j in zip(path, path[1:])):
        raise Wrong(f"no string along {path} from {a} to {b}")


def face(p, r, most):
    """Whether two pieces lie along each other over more than they are apart there, and are no farther apart than `most`."""
    for u, v in plane.edges(p):
        for c, d in plane.edges(r):
            if (v[0] - u[0]) * (d[0] - c[0]) + (v[1] - u[1]) * (d[1] - c[1]) < 0:
                line, ends = ((u, v), (c, d)) if plane.gap2(u, v) >= plane.gap2(c, d) else ((c, d), (u, v))
                off = F(max(abs(plane.orient(*line, e)) for e in ends)) / q(math.sqrt(plane.gap2(*line)))
                if off <= most * F(.999) and any(long > off * F(1.001) for long, _ in meet([u, v], [c, d], off * F(1.001))):
                    return True
    return False


def judge_shut(mesh, small, of):
    """Who may enter some layers only, or all, gets from no piece to one of a polygon that was shut off from the first."""
    for layers in (None, {0}, {1}, {0, 1}, {0, 2}, {1, 2}):
        for k in range(len(of)):
            past = {of[j] for j in reached(small, [k], layers)} - reached(mesh, [of[k]], layers)
            if past:
                raise Wrong(f"piece {k} leads to polygons {sorted(past)}, on the layers {layers}")


# ── strings ─────────────────────────────────────────────────────────────────────────────────────────────────────────

TURN = F(math.tan(math.pi / 16) * 16 / math.pi)                 # how much longer than an arc its segments are
BIT = F(1, 2 ** 23)                                             # a clearance is returned as an f32: twice that in its square


def separate(start, portals, goal):
    """Whether no part of a sleeve overlaps another one, or touches it but at their portal."""
    ends = [(start, start), *portals, (goal, goal)]
    parts = [plane.ccw([*x, *(p for p in y if p not in x)] if x[0] != x[1] else [x[0], *y]) for x, y in zip(ends, ends[1:])]
    parts = [[*dict.fromkeys(p)] for p in parts]                # triangles, but for a start or a goal on a corner
    flat = [(k, p) for k, p in enumerate(parts) if len(p) > 2 and plane.area2(p)]
    if any(not plane.apart(p, r) for k, p in flat for j, r in flat if j < k):
        return False
    for p in {v for ab in ends for v in ab}:
        at = [k for k, ab in enumerate(ends) if p in ab]
        if at != list(range(at[0], at[-1] + 1)) or any(plane.contains(r, p) for k, r in flat if not at[0] - 1 <= k <= at[-1]):
            return False
    return True


def pieces(path, portals):
    """[(part, first, last)] of the legs of a path, cut where it crosses the portals: part k lies between the portals k − 1 and k."""
    path = path if len(path) > 1 else path * 2                  # it ends where it began
    out, here, leg = [], path[0], 0
    for k, (a, b) in enumerate(portals):
        while (at := truth.passing(here, path[leg + 1], a, b)) is None:
            out.append((k, here, path[leg + 1]))
            leg += 1
            here = path[leg]
        cut = tuple(u + at[0] * (v - u) for u, v in zip(here, path[leg + 1]))
        out.append((k, here, cut))
        here = cut
    return [*out, *((len(portals), u, v) for u, v in zip([here, *path[leg + 1:]], path[leg + 1:]))]


def in_sight(path, portals, least):
    """The square of the distance of a path from an end of a portal, or from a side between two, that is nearer than allowed, seen
    through the portals between; None when there is none. A sleeve can come back to its own other side, and then an end is near behind a
    wall."""
    for k, a, b in pieces(path, portals):
        for m, _, u, v in truth.sides(portals):
            some = [(p, plane.nearest_on_segment(p, u, v)) for p in (a, b)] + [(plane.nearest_on_segment(p, a, b), p) for p in (u, v)]
            for n, p in some:
                if plane.gap2(n, p) < least and truth.passes(n, p, portals[k:m + 1] if m >= k else portals[m + 1:k][::-1]):
                    return plane.gap2(n, p)
        for m, ends in enumerate(portals):
            for p in ends:
                n = plane.nearest_on_segment(p, a, b)
                if plane.gap2(p, n) < least and truth.passes(n, p, portals[k:m] if m >= k else portals[m + 1:k][::-1]):
                    return plane.gap2(p, n)
    return None


def judge_round(line, clear, radius, start, portals, goal, near, apart):
    """A string through portals alone: its clearance is as much as the narrowest place allows, it keeps it, and it is the shortest
    but for the corners of its arcs. Returns the excess, or None where the solver gives no answer to compare with."""
    path, best = [point(p) for p in line], truth.berth2(start, portals, goal, radius)
    if abs(q(clear) ** 2 - best) > BIT * best or not clear <= radius:
        raise Wrong(f"says it keeps {clear}, where {math.sqrt(best)} is the most")
    got = truth.judge_string(path, start, portals, goal)
    kept = in_sight(path, portals, max(q(clear) - near, 0) ** 2) if apart else None
    if kept is not None:
        raise Wrong(f"says it keeps {clear}, and keeps {math.sqrt(kept)}")
    if clear < radius:
        return None
    try:
        long, _, arcs = truth.rounded_string(start, portals, goal, radius)
    except (Wrong, ArithmeticError):
        return None
    over, arcs = float(got) - float(long), float(arcs)
    clean = apart and truth.clearance2(path, [p for ab in portals for p in ab]) >= max(q(radius) - near, 0) ** 2
    if clean and over < -1e-9 * float(long) - 4 * len(line) * float(near):
        raise Wrong(f"{float(got)} long, shorter than the shortest, {float(long)}")
    if over > float(TURN - 1) * arcs + 1e-9 * float(long) + 4 * len(line) * float(near):
        raise Wrong(f"{float(got)} long, {float(long)} is the shortest, {arcs} of it in arcs")
    return over / float(long)


def strait(rng, n, reach):
    """Portals of which both ends are others than those before, so that there is a wall on either side of each cell: upright ones from left to
    right, turned by a quarter some times and mirrored."""
    x, low, turn, gates = 0, 0, rng.randrange(4), []
    for k in range(n + 2):
        x, low = x + rng.randint(1, reach), low + rng.randint(-reach, reach)
        gates.append(((x, low + (rng.randint(1, reach) if 0 < k <= n else 0)), (x, low)))
    for _ in range(turn):
        gates = [tuple((-y, x) for x, y in ends) for ends in gates]
    return gates[0][0], gates[1:-1], gates[-1][0]


@sweep(16)
def rounded(rng, rules, t):
    """`funnel_portals` with a radius through hand-made sleeves, triangles in a row or cells with a wall on either side: wide enough, too
    narrow, or begun beside a corner."""
    for case in range(40):
        reach = rng.choice((3, 6, 12))
        a, portals, b = (strait if case % 3 == 0 else sleeve)(rng, rng.randint(1, 9), reach)
        if rng.random() < .1:
            a = rng.choice(portals[0])
        if rng.random() < .1:
            b = rng.choice(portals[-1])
        size, shift = rng.choice(((1, 0), (1, 0), (1, 0), (2.0 ** -20, 0), (1, 4096), (2.0 ** 12, 0)))
        radius = M.f32(size * rng.choice((.125, .25, .5, .5, .75, 1.0, 1.0, 1.5, 2.5)) * reach / 6)

        def put(p):
            return tuple(M.f32(c * size + shift) for c in p)
        a, b, portals = put(a), put(b), [(put(p), put(r)) for p, r in portals]
        exact = [(point(p), point(r)) for p, r in portals]
        line, clear = funnel_portals([(a, a), *portals, (b, b)], radius, rules)
        near = q(2 * EPSILON * max(abs(c) for p in (a, b, *(v for ab in portals for v in ab)) for c in p))
        says = f"r {radius} {a} {portals} {b} gives {line}, {clear}"
        try:
            over = judge_round(line, clear, radius, point(a), exact, point(b), near, separate(point(a), exact, point(b)))
            t.add("room enough" if clear == radius else "narrow", max(0.0, over or 0.0), None, says=says)
            t.add("compared with the solver" if over is not None else "not compared", says=says)
        except Wrong as why:
            t.add("room enough" if clear == radius else "narrow", wrong=str(why), says=says)
        if rng.random() < .2:                                   # on through a portal without width
            c, on, d = sleeve(rng, rng.randint(1, 4), reach)
            c, on, d = (tuple(M.f32(float(u) * size) for u in p) for p in (c, *(v for ab in on for v in ab), d)), None, None
            c = list(c)
            c = [tuple(M.f32(u + v - w) for u, v, w in zip(p, b, c[0])) for p in c]
            on = [(c[0], c[0]), *zip(c[1:-1:2], c[2:-1:2]), (c[-1], c[-1])]
            then, room = funnel_portals(on, radius, rules)
            got = funnel_portals([(a, a), *portals, (b, b), *on[1:]], radius, rules)
            t.add("through a point", wrong="" if got == (line[:-1] + then, min(clear, room)) else f"{got}, not {then} after it, {room}", says=says)
        t.add("no waypoint twice, a clearance in f32", wrong=f"{line}, {clear}" if any(
            p == r for p, r in zip(line, line[1:])) or M.f32(clear) != clear else "", says=says)


@sweep(16)
def straits(rng, rules, t):
    """The distance that `funnel_portals` tells, on many sleeves with a wall on either side: where one is narrow the string has to go round the
    end of a later portal before that of an earlier one, and start and goal can lie closer to a wall than to its ends."""
    for _ in range(190):
        reach = rng.choice((2, 4, 8))
        a, portals, b = strait(rng, rng.randint(1, 5), reach)
        portals = [tuple(tuple(map(float, p)) for p in ends) for ends in ((a, a), *portals, (b, b))]
        berthed(t, "a wall on either side", portals, rng.choice((.25, .5, .5, .75, 1.0, 1.5)) * reach / 2, rules)


def mingled(rng):
    """A sleeve of whole numbers whose ends go anywhere, one after the other, so that the end of a later portal can lie before that of an
    earlier one; its cells, all of them triangles, lie side by side."""
    while True:
        size, n = rng.choice((8, 10, 14)), rng.randint(3, 7)
        gates = [tuple((rng.randint(0, size), rng.randint(0, size)) for _ in "lr")]
        for _ in range(60 * n):
            left, right = gates[-1]
            p = rng.randint(0, size), rng.randint(0, size)
            if len(gates) < n and plane.orient(right, p, left) > 0:
                gates.append((p, right) if rng.random() < .5 else (left, p))
        for _ in range(12):
            a, b = ((rng.randint(-2, size + 2), rng.randint(-2, size + 2)) for _ in "ab")
            if len(gates) == n and plane.orient(*gates[0][::-1], a) > 0 and plane.orient(*gates[-1], b) > 0 and separate(a, gates, b):
                return a, gates, b


@sweep(16)
def alternating(rng, rules, t):
    """Many sleeves whose ends alternate freely, each for three radii: a string that goes round the end of a later portal first must not come
    too close to that of an earlier one. Most is asked of the strings alone, which is cheap: a wider agent keeps no less than a narrower
    one, and the way back is as long and as wide."""
    for _ in range(150):
        a, gates, b = mingled(rng)
        some = [tuple(tuple(map(float, p)) for p in ends) for ends in ((a, a), *gates, (b, b))]
        radii = sorted(rng.sample((.25, .5, 1.0, 1.5, 2.0, 3.0), 3))
        strings = [funnel_portals(some, r, rules) for r in radii]
        back = [funnel_portals([ends[::-1] for ends in some[::-1]], r, rules) for r in radii]
        steady(t, "ends that alternate", strings, radii, 1e-6, f"{some}")
        for (line, clear), (other, same), r in zip(strings, back, radii):
            fine = abs(clear - same) <= 1e-6 and abs(length(line) - length(other)) <= 1e-5 + float(TURN - 1) * r * bend(line)
            t.add("the way back through the portals", wrong="" if fine else f"{other}, {same}", says=f"r {r} {some} gives {line}, {clear}")
        berthed(t, "ends that alternate, by the truth", some, rng.choice(radii), rules)


def steady(t, label, strings, radii, near, says):
    """A wider agent is led no nearer to a wall than a narrower one: the narrower one's own string is there for it."""
    for (_, less), (line, clear), r in zip(strings, strings[1:], radii[1:]):
        t.add(f"{label}: no nearer to a wall than a narrower one", wrong="" if clear >= less - near else f"{clear} for {r}, where a narrower one keeps {less}",
              says=f"{says} gives {line}")


def berthed(t, label, portals, radius, rules):
    """The string through portals tells the distance that the narrowest place allows, and keeps it."""
    line, clear = funnel_portals(portals, radius, rules)
    path, exact = [point(p) for p in line], [(point(p), point(r)) for p, r in portals[1:-1]]
    most = truth.berth2(point(portals[0][0]), exact, point(portals[-1][0]), radius)
    near = q(2 * EPSILON * max(abs(c) for ends in portals for p in ends for c in p))

    def kept():
        if abs(q(clear) ** 2 - most) > BIT * most:
            raise Wrong(f"says it keeps {clear}, where {math.sqrt(most)} is the most")
        truth.judge_string(path, path[0], exact, path[-1])
        less = in_sight(path, exact, max(q(clear) - near, 0) ** 2)
        if less is not None:
            raise Wrong(f"says it keeps {clear}, and keeps {math.sqrt(less)}")
        return 0.0
    t.judge(label, f"r {radius} {portals} gives {line}, {clear}", kept)


@sweep(16)
def walled(rng, rules, t):
    """`PathCorridor.smooth_path` with a radius, on plans, on baked outlines with some doors shut, and over two boxes: the string stays in
    its corridor, the clearance it reports is the one it keeps from the real walls, and no wider path would have fitted, by what erosion
    leaves."""
    for k in range(10):
        mesh = hall(rng, rules, (1, 2, 4)) if not k else street(rng, rules, k > 1) if k < 4 else priced(
            rng, rng.choice((plan, plan, baked))(rng, rules), "unit")
        if not mesh.polys:
            continue
        if rng.random() < .3 and not 0 < k < 4:
            shut_some(rng, mesh)
        radius = M.f32(unit(mesh) * rng.choice(RADII)) if not 0 < k < 4 else M.f32(rng.uniform(.05, .6))
        if rng.random() < .3:
            turned(rng, mesh)
        if rng.random() < .25:
            loose(rng, mesh)
        small, less = erode_navmesh(mesh, radius, PORT), erode_navmesh(mesh, M.f32(radius * 1.001), PORT)
        for _ in range(3):
            a, b = (spot(rng, small if small.polys and rng.random() < .8 else mesh, 0) for _ in range(2))
            if 0 < k < 4 and rng.random() < .5:                 # along a row, or from door to door on the line below it
                y = rng.choice(mesh.polys).vertices[0][1]
                row = [p.vertices for p in mesh.polys if p.vertices[0][1] == y]
                a, b = ((M.f32(rng.uniform(p[0][0], p[1][0])), M.f32(y + up * rng.random() * (p[2][1] - y)))
                        for up in [rng.choice((0, 1, 1))] for p in (rng.choice(row), rng.choice(row)))
            elif rng.random() < .2:
                b = near_side(rng, mesh, radius)
            if way := PathCorridor.find(mesh, a, b):
                walk(mesh, way, radius, less, t)
    for k in range(6):
        mesh, way, radius = over_boxes(rng, rules, k % 2 == 1)
        walk(mesh, way, radius, erode_navmesh(mesh, M.f32(radius * 1.001), PORT), t)


def over_boxes(rng, rules, turn=False):
    """The ground round two boxes, of which the second is lower, as a baker cuts it: over both lie two slabs, and on them stands a room before a wall that
    hangs, and one behind it. The way from before the first box to behind the wall, which goes down over the second box through the border of the slabs, and
    a radius for which there is room."""
    w, mesh, some = rng.uniform, NavMesh(rules), [3.0]
    for low, high in ((.5, 5.0), (1.0, 5.0), (.5, 4.0), (.5, 3.0)):
        some.append(some[-1] + w(low, high))
    (one, pit, two, over, wall), end, low, low_slab, high_slab = some, some[-1] + 6.0, 2.0 - w(.1, .8), 2.0 + w(.1, .8), w(.1, .8)
    high_slab += low_slab
    for k, (x, y, u, v, beside) in enumerate((
            (0.0, 0.0, one, 2.0, [1]), (0.0, 2.0, end, low_slab, [0, 2, 3]), (0.0, low_slab, end, high_slab, [1, 5, 6]), (pit, low, end, 2.0, [1, 4, 7]), (pit, 0.0, two, low, [3]),
            (0.0, high_slab, wall, 8.0, [2]), (wall + .5, high_slab, end, 8.0, [2]), (over, 0.0, end, low, [3]))):
        mesh.add_poly(NavPoly(k, [(M.f32(i), M.f32(j)) for i, j in ((x, y), (u, y), (u, v), (x, v))], beside))
    if turn:
        turned(rng, mesh)
    ends = []
    for k, s, t in ((0, 1 / 3, .5), (6, .8, w(.25, .75))):
        (x, y), (u, v), _, (i, j) = mesh.polys[k].vertices
        ends.append((M.f32(x + s * (u - x) + t * (i - x)), M.f32(y + s * (v - y) + t * (j - y))))
    return mesh, PathCorridor([0, 1, 2, 6], *ends), M.f32(w(.25, .9))


def slashed(rng, rules):
    """A square cut by slanted lines into convex rooms, with corners of one in the middle of another's sides. Some are gone, and some doors
    shut. Its vertices are rounded: `ideal` is where they belong."""
    rooms, n = [[tuple(map(F, p)) for p in ((0, 0), (16, 0), (16, 16), (0, 16))]], rng.randint(4, 9)
    for _ in range(4 * n):
        k = max(range(len(rooms)), key=lambda i: plane.area2(rooms[i])) if rng.random() < .7 else rng.randrange(len(rooms))
        weights = [rng.randint(1, 4) for _ in rooms[k]]
        o = tuple(sum(w * c for w, c in zip(weights, cs)) / sum(weights) for cs in zip(*rooms[k]))
        to = rng.choice(((1, 0), (0, 1), *((rng.randint(1, 5), rng.randint(-5, 5)) for _ in range(3))))
        parts = [], []
        for u, v in plane.edges(rooms[k]):
            s, e = (to[0] * (p[1] - o[1]) - to[1] * (p[0] - o[0]) for p in (u, v))
            cut = [tuple(c + s / (s - e) * (d - c) for c, d in zip(u, v))] if s * e < 0 else []
            for part, way in zip(parts, (1, -1)):
                part += [u] * (s * way >= 0) + cut
        if len(rooms) < n and all(len(part) > 2 and plane.area2(part) >= 1 for part in parts):
            rooms[k:k + 1] = parts
    rooms = [ring for ring in rooms if rng.random() > .05] or rooms
    mesh, doors = NavMesh(rules), [[] for _ in rooms]
    for i, j in product(range(len(rooms)), repeat=2):
        door = plane.border(rooms[i], rooms[j]) if i < j else None
        if door and plane.gap2(*door) > F(1, 10 ** 6) and rng.random() < .75:
            doors[i].append(j)
            doors[j].append(i)
    for k, ring in enumerate(rooms):
        mesh.add_poly(NavPoly(k, [tuple(M.f32(float(c)) for c in p) for p in ring], doors[k]))
    mesh.ideal = rooms
    return mesh


def inside(rng, verts):
    """A point of a convex polygon, rounded."""
    weights = [rng.random() + .01 for _ in verts]
    return tuple(M.f32(sum(w * c for w, c in zip(weights, cs)) / sum(weights)) for cs in zip(*verts))


def in_a_row(rng, rules):
    """A mesh of thin triangles of whole numbers in a row."""
    a, gates, b = mingled(rng)
    ends, mesh = [(a, a), *gates, (b, b)], NavMesh(rules)
    for k, ((l, r), (i, j)) in enumerate(zip(ends, ends[1:])):
        ring = [*dict.fromkeys(tuple(map(float, p)) for p in (r, j, i, l))]
        mesh.add_poly(NavPoly(k, ring, [m for m in (k - 1, k + 1) if 0 <= m < len(ends) - 1]))
    return mesh


@sweep(8)
def wider(rng, rules, t):
    """One corridor asked for by ever wider agents, through rooms cut by slanted lines, thin triangles in a row, and rooms of whole numbers:
    none is led nearer to a wall than a narrower one, the way back is as wide, and one of the strings is judged."""
    for case in range(24):
        mesh = (in_a_row, slashed, board)[case % 3](rng, rules)
        ids = roaming(rng, mesh) if case % 3 else [*range(len(mesh.polys))]
        a, b = ((beside_a_wall if case % 3 == 2 else inside)(rng, mesh.polys[i].vertices) for i in (ids[0], ids[-1]))
        way, ground, near = PathCorridor(ids, a, b), Ground(mesh, rules), 4 * float(spread(mesh))
        radii = sorted({M.f32(rng.choice((.05, .1, .25, .5, .75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 6.0)) * rng.choice((1.0, 1.0, rng.uniform(.8, 1.2)))) for _ in range(12)})
        strings = [smooth_path(way, mesh, r, ground) for r in radii]
        says = f"{ids} {shown(mesh, a, b)}"
        steady(t, "one corridor", strings, radii, near + 1e-6, says)
        for k in rng.sample(range(len(radii)), 3):
            line, clear = strings[k]
            other, same = smooth_path(PathCorridor(ids[::-1], b, a), mesh, radii[k], ground)
            t.add("one corridor: the way back is as wide", wrong="" if abs(clear - same) <= near + 1e-6 else f"{other}, {same}",
                  says=f"r {radii[k]} {says} gives {line}, {clear}")
        t.judge("one corridor, by the walls", f"r {radii[k]} {says} gives {line}, {clear}", judge, judge_walled, line, clear, radii[k], mesh, way)


def left_at(line, rooms, near):
    """The first point at which a line leaves convex rooms, counter-clockwise ones, by more than `near`; None when it stays in them."""
    def part(a, b, room):
        lo, hi = 0.0, 1.0
        for (x, y), (u, v) in plane.edges(room):
            size = math.dist((x, y), (u, v))
            s, e = (((u - x) * (p[1] - y) - (v - y) * (p[0] - x)) / size + near if size else 0.0 for p in (a, b))
            if s < 0.0 and e < 0.0:
                return 1.0, 0.0
            lo, hi = max(lo, s / (s - e)) if s < 0.0 else lo, min(hi, s / (s - e)) if e < 0.0 else hi
        return lo, hi
    for a, b in zip(line, line[1:]):
        at = 0.0
        for lo, hi in sorted(part(a, b, room) for room in rooms):
            at = max(at, hi) if lo <= at + 1e-9 and lo <= hi else at
        if at < 1.0 - 1e-9:
            return tuple(c + at * (d - c) for c, d in zip(a, b))
    return None


def by_colliders(rng, rules):
    """A floor of square cells between boxes at any angle, as colliders are baked: its walls are steps. And the size of a room there."""
    w, h, boxes = rng.randint(5, 9), rng.randint(4, 7), []
    for _ in range(rng.randint(1, 3)):
        (x, y), a, (long, wide) = (rng.uniform(1, w - 1), rng.uniform(1, h - 1)), rng.random() * math.tau, (rng.uniform(1, 5), rng.uniform(.1, 1.2))
        c, s = math.cos(a), math.sin(a)
        boxes.append(("poly", [(M.f32(x + c * u - s * v), M.f32(y + s * u + c * v)) for u, v in ((0, 0), (long, 0), (long, wide), (0, wide))]))
    return navmesh_from_colliders([(0.0, 0.0), (float(w), 0.0), (float(w), float(h)), (0.0, float(h))], boxes, .5, rules=rules), 1.0


def round_a_corner(rng, mesh, size):
    """A point of a mesh beside a corner of a polygon, which on these floors is an end of a wall as often as not."""
    for _ in range(60):
        x, y = rng.choice(rng.choice(mesh.polys).vertices)
        p = M.f32(x + size * rng.uniform(-.8, .8)), M.f32(y + size * rng.uniform(-.8, .8))
        if mesh.find_poly_at(p) is not None:
            return p
    return spot(rng, mesh, 0)


def doors_on_a_line(rng, rules):
    """A hall and the rooms along its one side, each open to it and to nobody else: from one to the next it is half a turn round the end of a wall, by two
    gates on one line. At an angle, and each polygon has its own copy of a corner."""
    xs, mesh = [0.0], NavMesh(rules)
    for _ in range(rng.randint(2, 4)):
        xs.append(xs[-1] + rng.choice((1.0, 1.0, 2.0, 3.0)))
    deep = float(rng.randint(1, 3))
    mesh.add_poly(NavPoly(0, [(0.0, 0.0), (xs[-1], 0.0), (xs[-1], deep), (0.0, deep)], [*range(1, len(xs))]))
    for k, (a, b) in enumerate(zip(xs, xs[1:])):
        mesh.add_poly(NavPoly(k + 1, [(a, deep), (b, deep), (b, deep + rng.choice((1.0, 2.0))), (a, deep + 1.0)], [0]))
    return loose(rng, turned(rng, mesh)), 1.0


def worn_floor(rng, rules, kind):
    """A floor as a baker makes it, and the size of a room there: between colliders (0), or an outline of cells at any angle, eroded (1); or rooms with doors on
    one line (2)."""
    if kind == 0:
        return by_colliders(rng, rules)
    if kind == 2:
        return doors_on_a_line(rng, rules)
    mesh, size = turned_floor(rng, rules)
    return erode_navmesh(mesh, M.f32(size * rng.choice((.05, .1, .15, .2, .24))), PORT) if mesh.polys else mesh, size


@sweep(16)
def worn(rng, rules, t):
    """Floors as the bakers make them, nearly all of them eroded: outlines of cells at any angle, and floors between colliders. Round each of their
    corners there are many ends of walls close together. A way is asked for by ever wider agents: none is led nearer to a wall than a narrower
    one, and its string stays in the polygons of the way. So it is for rooms that a wall parts from a hall, and that no way through it enters; and from
    door to door round the end of a wall."""
    for case in range(16):
        mesh, size = worn_floor(rng, rules, 0 if case == 0 else 2 if case > 13 else 1)
        if not mesh.polys:
            continue
        ground, near = Ground(mesh, rules), 8 * float(spread(mesh)) + 2 * NEAR
        for _ in range(4):
            way = PathCorridor.find(mesh, round_a_corner(rng, mesh, size), round_a_corner(rng, mesh, size))
            if way:
                ever_wider(t, "a worn floor", way, mesh, [M.f32(size * r) for r in sorted(rng.sample((.05, .15, .3, .4, .5, .7, 1.0, 1.5, 2.5), 4))], ground, near)
    for _ in range(3):
        turn, far, wide = rng.random() * math.tau, rng.choice((12.0, 26.0)), rng.choice((8.0, 9.0, 10.0))
        mesh, way = behind_a_wall(turn, far, wide, rules)
        strings = ever_wider(t, "a room behind a wall", way, mesh, [.4, .6, 1.1, 1.5, 3.0], Ground(mesh, rules), 1e-4)
        t.add("half the hall is left", wrong=next((f"{clear}" for _, clear in strings[1:] if abs(clear - .5) > 1e-4), ""), says=f"{turn} {far} {wide}")
    for _ in range(24):
        (mesh, way), radii = two_doors(rng, rules), [.25, .3, .4, .45]
        strings = ever_wider(t, "from door to door round a wall's end", way, mesh, radii, Ground(mesh, rules), 1e-4)
        t.add("room enough from door to door", wrong=next((f"{clear} for {r}" for (_, clear), r in zip(strings, radii) if clear < r - 1e-4), ""), says=shown(mesh, way.position, way.goal))


def behind_a_wall(turn, far, wide, rules):
    """A room over the end of a hall that is 1 high, and one behind the hall. Over that is another, from which a last one goes back over the hall: a
    corner of it stands on the hall's wall. All of it at an angle; and the way from the first through the hall to the one behind it."""
    mesh, c, s = NavMesh(rules), math.cos(turn), math.sin(turn)

    def put(x, y):
        return M.f32(57.3 + c * x - s * y), M.f32(31.7 + s * x + c * y)
    some = ((2., 0., 6., 1., [1, 3]), (6., 0., far, 1., [0, 2]), (far - 1., 1., far + 2., 2., [1]), (2., 1., 4., 2., [0, 4]), (4., 1., wide, 2., [3]))
    for k, (x, y, u, v, beside) in enumerate(some):
        mesh.add_poly(NavPoly(k, [put(x, y), put(u, y), put(u, v), put(x, v)], beside))
    return mesh, PathCorridor([2, 1, 0], put(far + 1., 1.5), put(3., .5))


def two_doors(rng, rules):
    """Two rooms with a wall between them, and one over the end of that, into which a door on one line leads from either: the way from the first by a hall and a
    lobby into the other goes half a turn round the wall's end, and has a width of 1 all along. At any angle, and each polygon has its own copy of a corner."""
    mesh, turn, far = NavMesh(rules), rng.random() * math.tau, rng.choice((1e-6, 1e-5))
    ox, oy, c, s = rng.uniform(-60, 60), rng.uniform(-60, 60), math.cos(turn), math.sin(turn)

    def put(x, y):
        return M.f32(ox + c * x - s * y + rng.uniform(-far, far)), M.f32(oy + s * x + c * y + rng.uniform(-far, far))
    some = ((2., 0., 7., 3., [1]), (6., 3., 7., 4., [0, 2]), (4., 4., 7., 5., [1, 3]), (6., 5., 8., 7., [2, 4]), (7., 4., 10., 5., [3]))
    for k, (x, y, u, v, beside) in enumerate(some):
        mesh.add_poly(NavPoly(k, [put(x, y), put(u, y), put(u, v), put(x, v)], beside))
    ways = [0, 1, 2, 3, 4], put(4.5, 2.1), put(8.5, 4.5)
    return mesh, PathCorridor(*(ways if rng.random() < .5 else (ways[0][::-1], ways[2], ways[1])))


def ever_wider(t, label, way, mesh, radii, ground, near):
    """The strings of a way for some radii, each wider than the one before."""
    strings, says = [smooth_path(way, mesh, r, ground) for r in radii], f"{radii} {way.polys} {shown(mesh, way.position, way.goal)}"
    steady(t, label, strings, radii, near, says)
    rooms = [ground.rings[i] for i in way.polys]
    for (line, clear), r in zip(strings, radii):
        t.add(f"{label}: the string stays in its polygons", wrong="" if (at := left_at(line, rooms, near)) is None else f"leaves them at {at}", says=f"r {r} {says} gives {line}, {clear}")
    return strings


def near_side(rng, mesh, radius):
    """A point nearer than the radius to a side of a polygon, which is often a wall: there is less room at the very end."""
    p = rng.choice(mesh.polys).vertices
    k, s = rng.randrange(len(p)), rng.random()
    at, mid = [u + s * (v - u) for u, v in zip(p[k - 1], p[k])], [sum(c) / len(p) for c in zip(*p)]
    s = min(radius * rng.random() / (math.dist(at, mid) or 1.0), 1.0)
    return tuple(M.f32(u + s * (v - u)) for u, v in zip(at, mid))


def length(line):
    return sum(math.dist(a, b) for a, b in zip(line, line[1:]))


def bend(line):
    """All the angles a line turns by."""
    legs = [(v[0] - u[0], v[1] - u[1]) for u, v in zip(line, line[1:])]
    return sum(abs(math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1])) for u, v in zip(legs, legs[1:]))


def walk(mesh, way, radius, less, t):
    """One string by the walls. `less` is what a hair more than the radius leaves of the mesh."""
    line, clear = smooth_path(way, mesh, radius)
    says = f"r {radius} {way.polys} {shown(mesh, way.position, way.goal)} gives {line}, {clear}"
    label = "room enough" if clear == radius else "narrow"
    try:
        over = judge_walled(line, clear, radius, mesh, way)
        t.add(f"{label}, by the walls", max(0.0, over or 0.0), None, says=says)
        t.add("by the walls, compared with the solver" if over is not None else "by the walls, not compared", says=says)
    except Wrong as why:
        t.add(f"{label}, by the walls", wrong=str(why), says=says)
    back, same = smooth_path(PathCorridor(way.polys[::-1], way.goal, way.position), mesh, radius)
    off, near = abs(length(line) - length(back)), 4 * float(spread(mesh))       # but an arc can have its corners elsewhere
    fine = abs(clear - same) <= near + 1e-6 * radius and off <= len(line) * near + 1e-6 * length(line) + float(TURN - 1) * radius * bend(line)
    t.add("the way back is the same", wrong="" if fine else f"{back}, {same}", says=says)
    if fits(mesh, way, less, radius):
        t.add("a path that fits", wrong=f"only {clear} is kept" if clear < radius else "", says=says)
    elif clear < radius:
        more = min(max(clear * 1.004, radius / 64) + 4 * float(spread(mesh)), radius)
        wider = fits(mesh, way, erode_navmesh(mesh, M.f32(more * 1.001), PORT), more)
        t.add("no wider path fits", wrong=f"{more} would fit" if wider else "", says=says)


def judge_walled(line, clear, radius, mesh, way):
    """Returns the excess over the solver's string, or None where there is none to compare with."""
    old, power = whole(rings(mesh), more=[c for p in (*line, (radius,)) for c in p])
    path, r, near = [tuple(int(F(c) * power) for c in p) for p in line], int(F(radius) * power), spread(mesh) * power
    portals = [truth.portal(old[i], old[j]) for i, j in zip(way.polys, way.polys[1:])]
    if hasattr(mesh, "ideal"):                                  # a corner may be rounded to beside its portal
        spots = [[*(e for ends in portals for e in ends), *(plane.nearest_on_segment(p, *ends) for ends in portals)] for p in path]
        path = [next((e for e in some if plane.gap2(p, e) <= 4 * near * near), p) for p, some in zip(path, spots)]
    wide = []                                                   # a leg that touches a corner misses it once its ends are rounded
    for (x, y), (u, v) in portals:
        over = 2 * near / q(max(abs(u - x), abs(v - y)))
        wide.append(((x - over * (u - x), y - over * (v - y)), (u + over * (u - x), v + over * (v - y))))
    marked, rooms = [*path[:1], *(p for u, v in zip(path, path[1:]) for p in [*by_ends(u, v, portals, near), v])], [old[i] for i in way.polys]
    truth.judge_string(marked, path[0], wide, path[-1])          # through an end that two portals share it is cut right from one side only
    if (left := strays(marked, wide, rooms, near)) is not None and strays(marked[::-1], wide[::-1], rooms[::-1], near) is not None:
        raise Wrong(f"leaves polygon {way.polys[left]}")
    border = plane.walls(old, joined(mesh))
    path = path if len(path) > 1 else path * 2
    kept = min([r * r, *(plane.polygon_gap2(leg, w) for leg in zip(path, path[1:]) for w in border)])
    says = q(clear) * power
    if not max(says - near, 0) ** 2 <= kept <= (says + near) ** 2:
        raise Wrong(f"says it keeps {clear}, and keeps {math.sqrt(kept) / power}")
    if clear < radius:
        return None
    try:
        long, _, arcs = truth.string_among(path[0], portals, path[-1], r, [old[i] for i in way.polys], border)
    except (Wrong, ArithmeticError):
        return None
    got = sum(math.sqrt(plane.gap2(u, v)) for u, v in zip(path, path[1:]))
    over, slack = got - float(long), 1e-9 * float(long) + 4 * len(line) * float(near)
    if not -slack <= over <= float(TURN - 1) * float(arcs) + slack:
        raise Wrong(f"{got / power} long, {float(long) / power} is the shortest, {float(arcs) / power} of it in arcs")
    return over / float(long) if long else 0.0


def strays(path, portals, rooms, near):
    """The place of the first room that a path leaves, when it goes on into the next one as soon as it can; None when there is none. Along a
    portal it may go through that, back, and through again."""
    return next((k for k, *ends in pieces(path, portals) for p in ends
                 if min(plane.point_gap2(p, room) for room in rooms[max(k - 1, 0):k + 2]) > 9 * near * near), None)


def by_ends(u, v, portals, near):
    """The ends of portals that a leg from u to v goes through, but for rounding, in its order: two portals that share one are crossed there."""
    some = {e for ends in portals for e in ends if e not in (u, v) and plane.gap2(e, plane.nearest_on_segment(e, u, v)) <= 4 * near * near}
    return sorted(some, key=lambda e: plane.gap2(u, e))


def fits(mesh, way, small, radius):
    """Whether a path that keeps the radius leads through a corridor: what erosion leaves of its polygons joins its start and goal."""
    of = pieces_of(rings(mesh), rings(small))
    steps = [[k for k, i in enumerate(of) if i == j] for j in way.polys]
    start = [(0, k) for k in steps[0] if plane.contains([point(v) for v in small.polys[k].vertices], point(way.position))]
    seen = set(start)
    for n, k in start:
        for m in (n - 1, n, n + 1):
            for j in small.polys[k].neighbors:
                if 0 <= m < len(steps) and j in steps[m] and (m, j) not in seen:
                    seen.add((m, j))
                    start.append((m, j))
    border = plane.walls(rings(mesh), joined(mesh))            # an eroded vertex is rounded, and so are the ends
    least = (q(radius) + (spread(mesh) if hasattr(mesh, "ideal") else 0)) ** 2
    return all(plane.point_gap2(point(p), w) >= least for p in (way.position, way.goal) for w in border) and any(
        n == len(steps) - 1 and plane.contains([point(v) for v in small.polys[k].vertices], point(way.goal)) for n, k in seen)


@sweep(1)
def odd_radii(rng, rules, t):
    """Radii that are no radius, or wider than the world; agents that stand beside their corridor; corridors without a string."""
    def says(label, got, want):
        t.add("odd radii", wrong="" if got == want else f"{label}: {got}, not {want}", says=label)

    def told(mesh):
        return [(p.id, p.vertices, p.neighbors, p.cost, p.layer) for p in mesh.polys]

    def rooms(*some):
        mesh = NavMesh(rules)
        for k, (x, y, u, v, beside) in enumerate(some):
            mesh.add_poly(NavPoly(k, [(x, y), (u, y), (u, v), (x, v)], beside))
        return mesh
    for hair, a, b in product((0.0, 2.0 ** -17, -2.0 ** -17), (.5, 1.5), (.5, 1.5)):     # half a turn from gate to gate, or a hair more
        exact, mesh = (rooms((0., 0., 1., 1., [2]), (0., 1., 1. + d, 2., [2]), (1., 0., 2., 2., [0, 1])) for d in (0.0, hair))
        mesh.ideal, mesh.loose, a, b = rings(exact), 3 * abs(hair), (.5, a), (.5, b)
        for radius in (.125, .25, .5)[:2 if hair else 3] if a != b else ():
            way = PathCorridor.find(mesh, a, b)
            line, clear = smooth_path(way, mesh, radius)
            t.judge("round the end of a door", f"{radius} {a} {line} {clear}", judge, judge_walled, line, clear, radius, mesh, way)
            says(f"the room round the end of a door, {radius}", clear, radius)
    # The goal is half a turn behind the last gate, or the start before the first: on its line, as far off as the agent is wide.
    mesh, away = rooms((0., 0., 2., 1., [1]), (-1., -1., 2., 0., [0, 2]), (-1., 0., 0., 1., [1])), M.f32(-.2)
    for a, b, polys in (((.5, .75), (away, 0.0), [0, 1]), ((away, 0.0), (.5, .75), [1, 0])):
        way = PathCorridor(polys, a, b)
        line, clear = smooth_path(way, mesh, .25)
        t.judge("half a turn behind the gate", f"{a} {line} {clear}", judge, judge_walled, line, clear, .25, mesh, way)
        says("the room as far as the goal", clear, M.f32(.2))
    ring = [(3.651643783086911e-05, -2.6210924261249602e-05), (8.1355006841477e-05, -2.939871592388954e-05)]     # a string on the gate's own line
    mesh = NavMesh(rules)
    mesh.add_poly(NavPoly(0, [ring[0], (3.776037192437798e-05, -2.6299361707060598e-05), ring[1]], [1]))
    mesh.add_poly(NavPoly(1, [(5.8595767768565565e-05, 5.283046266413294e-05), (2.2411950340028852e-07, -2.363072599109728e-05), *ring], [0]))
    ends, radius = ((5.955768938292749e-05, -2.784903881547507e-05), (3.118921085842885e-05, -2.5832185201579705e-05)), 1.945038457051851e-05
    for turn in (1, -1):
        way = PathCorridor([0, 1][::turn], *ends[::turn])
        line, clear = smooth_path(way, mesh, radius)
        t.judge("a gate crossed before its end", f"{line} {clear}", judge, judge_walled, line, clear, radius, mesh, way)
        says("no whole turn round the gate's end", bend(line) < 5, True)
    # A leg that misses its last gate cuts through walls beside it, whose ends would hold the string on the wrong side.
    mesh, radius = rooms((1., .5, 2.625, 1.5, [1]), (2.625, .5, 8.25, 1.5, [0, 2, 4]), (6., 0., 6.625, .5, [1, 3]),
                         (6.625, 0., 7.75, .5, [2, 4]), (7.75, 0., 9.25, .5, [1, 3])), .5
    for a, b, polys in (((1.25, .875), (8.25, .25), [0, 1, 4]), ((8.25, .25), (1.25, .875), [4, 1, 0])):
        way = PathCorridor(polys, a, b)
        line, clear = smooth_path(way, mesh, radius)
        t.judge("the gates before the walls", f"{line} {clear}", judge, judge_walled, line, clear, radius, mesh, way)
        says("the room at the goal", clear, .25)
    for off, room in ((2.0 ** -16, .5), (2.0 ** -12, .5 - 2.0 ** -13)):                 # a floor that rises by a hair, and by more than one
        mesh = NavMesh(rules)
        mesh.add_poly(NavPoly(0, [(0., 0.), (2., 0.), (2., 1.), (0., 1.)], [1]))
        mesh.add_poly(NavPoly(1, [(2., min(off, 2.0 ** -16)), (4., off), (4., 1.), (2., 1.)], [0]))
        clear = smooth_path(PathCorridor([0, 1], (.5, .5), (3., .5)), mesh, .5)[1]
        says("room but for a hair", (clear == .5, abs(clear - room) < 1e-6), (room == .5, True))
    mesh, tip = NavMesh(rules), (10.0 + 2.0 ** -19, 2.0)        # a sliver whose point is near a corner in the middle of a room's side
    for k, ring in enumerate(([(8., 0.), (10., 0.), (10., 2.), (10., 4.), (8., 4.)], [(10., 0.), tip, (10., 4.)], [(10., 0.), (12., 0.), (12., 2.), tip],
                              [tip, (12., 2.), (12., 4.), (10., 4.)])):
        mesh.add_poly(NavPoly(k, ring, ([1], [0, 2, 3], [1, 3], [1, 2])[k]))
    for polys, y in (([0, 1, 2], 1.0), ([0, 1, 3], 3.0)):
        says("room over a sliver", smooth_path(PathCorridor(polys, (9., y), (11., y)), mesh, .5), ([(9., y), (11., y)], .5))
    mesh = rooms((999998., -2., 1000000., 2., [1]), (1000000., 0., 1000002., 2., [0]))
    for turn in (1, -1):                                                                # a goal a few f32 steps beside the corner it is behind
        way = PathCorridor([0, 1][::turn], *((999999.75, -1.), (1000000.1875, .0625))[::turn])
        line, clear = smooth_path(way, mesh, .5)
        t.judge("a goal close to its corner", f"{line} {clear}", judge, judge_walled, line, clear, .5, mesh, way)
        says("the room at a goal close to its corner", clear, .0625)
    mesh = NavMesh(rules)                                                               # a start a few f32 steps beside a corner
    mesh.add_poly(NavPoly(0, [(1000000., -.5), (1000002., -.5), (1000002., 4.), (1000000.5, 4.), (1000000., .1875)], []))
    for turn in (1, -1):
        way = PathCorridor([0], *((1000000.0625, 0.), (1000001.5, 1.4375))[::turn])
        line, clear = smooth_path(way, mesh, .5)
        t.judge("a start close to a corner", f"{line} {clear}", judge, judge_walled, line, clear, .5, mesh, way)
        says("the room at a start close to a corner", clear, .0625)
    for one, two, turn in product((0.0, 2.0 ** -17, -2.0 ** -17), (0.0, 2.0 ** -17, -2.0 ** -17), (1, -1)):     # both gates on one line
        mesh = rooms((0., 0., 1. + one, 1., [2]), (0., 1., 1. + two, 2., [2]), (1., 0., 2., 2., [0, 1]))
        way = PathCorridor([1, 2, 0][::turn], *((.625, 1.125), (.75, .125))[::turn])
        says("round a door's end between gates on one line", abs(smooth_path(way, mesh, .375)[1] - .125) < 1e-4, True)
    mesh, low = NavMesh(rules), (2.0, 2.0 - 2.0 ** -23)                                 # a wall that rounding lets into the room by a hair
    for k, ring in enumerate(([(0., 0.), (4., 0.), (4., 2.), (0., 2.)], [(0., 2.), low, (2., 3.), (0., 3.)], [low, (4., 2.), (4., 3.), (2., 3.)])):
        mesh.add_poly(NavPoly(k, ring, [0] if k else [1, 2]))
    mesh.ideal = rings(rooms((0., 0., 4., 2., [1, 2]), (0., 2., 2., 3., [0]), (2., 2., 4., 3., [0])))
    for ends in product((.5, 3.5), repeat=2):
        if ends[0] != ends[1]:
            way = PathCorridor([0], *((x, 2.) for x in ends))
            line, clear = smooth_path(way, mesh, .5)
            t.judge("under a wall that stands in by a hair", f"{line} {clear}", judge, judge_walled, line, clear, .5, mesh, way)
            says("the room under the wall", clear, .5)
    mesh = rooms((0., 0., 1., 1., [1, 2]), (1., 0., 2., 1., [0, 3]), (0., 1., 1., 2., [0, 3]), (1., 1., 2., 2., [1, 2]))
    for polys in ([0, 1, 3], [0, 2, 3]):                                                # straight over a corner that is no wall
        says("nothing bends at an open corner", smooth_path(PathCorridor(polys, (.5, .5), (1.5, 1.5)), mesh, .25), ([(.5, .5), (1.5, 1.5)], .25))
    # The narrowest place is between a gate's end and a wall that begins behind the open ground on its other side.
    mesh = rooms((0., -2., 2., 1., [1, 3]), (2., -2., 4., 1., [0, 3]), (0., 1., 1.875, 3., [3]), (1.875, 1., 3., 3., [0, 1, 2, 4]),
                 (3., 1., 4., 3., [3]))
    for a, b, polys in (((2.375, 2.0), (3.25, 0.0), [3, 1]), ((3.25, 0.0), (2.375, 2.0), [1, 3])):
        says("a wall behind the open side", smooth_path(PathCorridor(polys, a, b), mesh, .75)[1], .5625)
    # The string runs along a line that has a door and a wall on it, exactly or but for a hair.
    for hair, turn in product((0.0, 2.0 ** -17), (1, -1)):
        exact, mesh = (rooms((0., 0., 1.5, 1., [1]), (1.5, 0., 4., 1., [0, 2, 3]), (0., 1., 2.0625, 2., [1, 3, 5, 6]),
                             (2.0625, 1., 4., 2., [1, 2, 6]), (0., 2. - d, 1., 3., [5]), (1., 2. - d, 2., 3., [2, 4, 6]),
                             (2., 2. + d, 4., 3., [2, 3, 5])) for d in (0.0, hair))
        mesh.ideal, mesh.loose = rings(exact), 3 * hair
        way = PathCorridor([6, 2][::turn], *((3.0, 2.0), (0.5, 2.0))[::turn])
        line, clear = smooth_path(way, mesh, .3125)
        t.judge("along a door and a wall", f"{hair} {turn} {line} {clear}", judge, judge_walled, line, clear, .3125, mesh, way)
    # Nine rooms, those of the first row a hair short: the middle one gets their corners, and would be left with a dent.
    size, line = (0.0, 1.0, 2.0, 3.0), 1.0 - 2.0 ** -16
    mesh = rooms(*((size[k % 3], (0.0, 1.0, 2.0)[k // 3], size[k % 3 + 1], (line, 2.0, 3.0)[k // 3],
                    [j for j in range(9) if abs(j % 3 - k % 3) + abs(j // 3 - k // 3) == 1]) for k in range(9)))
    mesh.polys[4].vertices.insert(1, (1.5, 1.0))
    left = erode_navmesh(mesh, .5, rules).polys
    says("a dent of a hair", (len(left), [plane.is_convex([point(v) for v in p.vertices]) for p in left]), (9, [True] * 9))
    # A polygon with a corner that is not finite is not there: it takes no ground, holds nobody's corners and hides no border.
    for hair, bad, first in product((0.0, 2.0 ** -17), (INF, -INF, NAN), (True, False)):
        some = [(0., 0., 1., 1., [1]), (1. + hair, 0., 2., 1., [0])]
        alone, mesh = rooms(*some), NavMesh(rules)
        torn = [(.9, 1.1), (bad, 2.0), (2.1, 1.1)]
        for k, (ring, beside) in enumerate(([(torn, [1, 2])] if first else []) + [(p.vertices, [j + first for j in p.neighbors] + [2 * (not first)]) for p in alone.polys]
                                           + ([] if first else [(torn, [0, 1])])):
            mesh.add_poly(NavPoly(k, ring, beside))
        says(f"beside a polygon with a corner at {bad}", told(erode_navmesh(mesh, .25, rules)), told(erode_navmesh(alone, .25, rules)))
    empty = NavMesh(rules)
    empty.add_poly(NavPoly(0, [], [0]))
    says("polygons without corners", erode_navmesh(empty, .25, rules).polys, [])
    twice = rooms((0., 0., 1., 1., [0, 1, 1]), (1., 0., 2., 1., [0]))
    says("beside itself, and beside one twice", [p.neighbors for p in erode_navmesh(twice, .25, rules).polys], [[1, 1], [0]])
    fence = NavMesh(rules)                                      # walls that turn back on themselves, in what is no convex polygon
    for k, ring in enumerate(([(0., 0.), (4., 0.), (4., 4.), (2., 4.), (2., 2.), (2., 4.), (0., 4.)], [(1., 1.), (3., 2.), (1., 1.), (4., 3.)])):
        fence.add_poly(NavPoly(k, ring, []))
    left = erode_navmesh(fence, .25, rules).polys
    says("walls that fold back", all(math.isfinite(c) for p in left for v in p.vertices for c in v) and len(left) > 0, True)
    mesh = priced(rng, plan(rng, rules, (0, 1)), "mixed")
    a, b = (0.0, 0.0), (3.0, 1.0)
    portals = [(a, a), ((1.0, 2.0), (1.0, 0.5)), (b, b)]
    for radius in (0.0, -0.0, -1.0, -INF, NAN):
        says(f"erosion by {radius} changes nothing", told(erode_navmesh(mesh, radius, rules)), told(mesh))
        says(f"a string of radius {radius} is a point's", funnel_portals(portals, radius, rules), (funnel(portals, rules), 0.0))
    for radius in (1e6, M.f32(1e38), INF):
        says(f"erosion by {radius} leaves nothing", erode_navmesh(mesh, radius, rules).polys, [])
        line, clear = funnel_portals(portals, radius, rules)
        says(f"a string of radius {radius}", (line[0], line[-1], len(line) > 2, clear), (a, b, True, .75))
        says(f"nothing in the way of {radius}", funnel_portals([(a, a), (b, b)], radius, rules), ([a, b], radius))
    needle = NavMesh(rules)                                     # its walls take less from it than rounding does
    needle.add_poly(NavPoly(0, [(0.0, 0.0), (1.0, 0.0), (0.5, M.f32(1e-14))], []))
    says("a needle is not left", erode_navmesh(needle, .5, rules).polys, [])
    ring = [(-2.0 ** -20, -1.0), (1.0, -1.0), (1.0, 1.0), (0.0, 1.0), (2.0 ** -20, 0.5)]
    says("the first corner is looked at again", settled([(0.0, 0.0), *ring]), ring[:-1])
    says("no portals", (funnel_portals([], 1.0, rules), funnel_portals([(a, a)], 1.0, rules)), (([], 0.0), ([a], 1.0)))
    for bad in ((INF, 1.0), (NAN, 1.0), (1.0, -INF)):
        says(f"no string to, from or through {bad}", [funnel_portals(some, r, rules) for r in (0.0, 1.0) for some in ([(bad, bad)], [(bad, bad), (b, b)], [(a, a), (b, bad), (b, b)])]
             + [smooth_path(PathCorridor([0], *ends), mesh, r) for r in (0.0, 1.0) for ends in ((a, bad), (bad, b))], [([], 0.0)] * 10)
    says("a goal far smaller than the start", funnel_portals([((M.f32(1e20), 0.0),) * 2, ((M.f32(1e-20), 1.0),) * 2], 1.0, rules)[0], [(M.f32(1e20), 0.0), (M.f32(1e-20), 1.0)])
    # Round the end of the later portal first; an end nearer to a wall than to its ends; and an end behind which there seems to be more room.
    for label, some, radius in (("the later one first", ((6, -1), (7, 4), (7, -2), (8, 8), (8, 3), (9, 7)), 2.625), ("a goal beside a wall", ((5, -2), (13, 9), (13, 1), (17, 13), (17, 6), (18, 11)), 2.375),
                                ("a start beside a wall", ((18, 11), (17, 6), (17, 13), (13, 1), (13, 9), (5, -2)), 2.375), ("an end hidden by another", ((2, 4), (0, 5), (6, 5), (9, 6), (14, 6), (8, 8), (14, 8), (21, 15)), 4.0)):
        some = [tuple(map(float, p)) for p in (some[0], *some, some[-1])]
        berthed(t, label, [*zip(some[::2], some[1::2])], radius, rules)
    says("start and goal in one place", funnel_portals([(a, a), (a, a)], 1.0, rules), ([a], 1.0))
    says("no polygons left", smooth_path(PathCorridor([], a, b), mesh, .5), ([a], 0.0))
    for _ in range(400):
        mesh = priced(rng, rng.choice((plan, baked))(rng, rules), "unit")
        if not mesh.polys:                                      # every room is gone
            continue
        ids = [rng.randrange(-1, len(mesh.polys) + 1) for _ in range(rng.randint(1, 5))]
        way = PathCorridor.find(mesh, spot(rng, mesh, 0), spot(rng, mesh, 0)) if rng.random() < .7 else PathCorridor(ids, a, b)
        if not way:
            continue
        way.position = spot(rng, mesh, rng.choice((0, 1)))
        radius = rng.choice((M.f32(unit(mesh) * rng.choice(RADII)), 1e6, INF, M.f32(1e-30)))
        line, clear = smooth_path(way, mesh, radius)
        fine = line[0] == way.position and line[-1] == way.goal and all(M.f32(c) == c and math.isfinite(c) for p in line for c in p)
        fine = fine and all(p != r for p, r in zip(line, line[1:])) and 0.0 <= clear <= radius and math.isfinite(clear)
        if radius >= 1e6 and max(abs(c) for p in mesh.polys for v in p.vertices for c in v) < 1e5:      # both are wider than the world
            fine = fine and (line, clear) == smooth_path(way, mesh, 5e5)
        if fine and clear > 0:                                  # what it tells it keeps from every wall, also from those between it and its corridor
            old, power = whole(rings(mesh), more=[c for p in line for c in p])
            path = [tuple(int(F(c) * power) for c in p) for p in line]
            kept = min((plane.polygon_gap2(leg, w) for leg in zip(path, path[1:] or path) for w in plane.walls(old, joined(mesh))), default=INF)
            fine = max(q(clear) - spread(mesh), 0) ** 2 * power ** 2 <= kept
        t.add("an agent beside its corridor", wrong="" if fine else f"{line}, {clear}",
              says=f"r {radius} {way.polys} {shown(mesh, way.position, way.goal)}")


# ── ways that are hard to follow ────────────────────────────────────────────────────────────────────────────────────

# (what is hard, the portals with the start and the goal as `x y, x y; …`, radii). Each is asked in its mirror image and the way back too.
SLEEVES = [
    ("the end of an earlier gate behind that of a later one", "0 0, 0 0; 0 2, 7 4; 0 2, 10 5; 3 3, 10 5; 8 6, 8 6", (1.0, .5)),
    ("... past four gates about one corner", "-5.5 -3.5, -5.5 -3.5; .5 2, 0 -4.5; .5 2, 5 -4.5; .5 2, 6.5 3.5; .5 2, 9.5 5.5; 4.5 4, 9.5 5.5; 11 8.5, 11 8.5", (1.0,)),
    ("more than half a turn between two bends", "0 -1, 0 -1; -1 3, -1 4; -3 8, -1 4; 3 1, -1 4; 8 -4, 8 -4", (.01, .05, .125)),
    ("two circles that touch", "-3 4, -3 4; -1 4, -5 -2; 2 3, -5 -2; 2 3, 0 -3; 7 -2, 7 -2", (2.0, 3.0, 3.5)),
    ("nearly a whole turn about two corners", "-10 7, -10 7; 0 11, 0 -9; 0 11, 3 -10; 9 6, 3 -10; 16 -12, 3 -10; -3 -16, 3 -10; -3 -16, 7 -4; -3 -16, 9 1; -3 -16, -6 -10; "
     "-12 -6, -6 -10; -9 4, -9 4", (5.0, .5)),
    ("a gate that ends in one corner of a leg and runs through the other", "0 -6, 0 -6; 0 -3, 3 -2; 1 -2, 3 -2; 0 0, 3 -2; 0 0, -1 2; -3 4, -1 2; -1 4, -1 2; -1 4, 2 6; "
     "-1 4, -3 8; -1 3, -3 8; -1 2, -1 2", (4.0,)),
    ("... and eight about one corner", "1 0, 1 0; -2 -3, 1 3; -4 3, 1 3; -3 5, 1 3; -3 5, 0 5; -3 5, -4 7; -3 5, -6 5; -3 5, -6 2; -3 5, -5 1; -2 5, -5 1; 1 6, 1 6", (1.0,)),
    ("a corner before one of an earlier gate", "9 9, 9 9; 6 0, 7 4; 6 0, 7 6; 6 0, 3 5; 6 0, 3 3; 5 -1, 5 -1", (3.0,)),
    ("... on the other side of the corner", "8 2, 8 2; 8 1, 3 7; 8 1, 3 6; 6 1, 3 6; 0 3, 3 6; 1 10, 1 10", (3.0,)),
    ("a circle in another that it touches from within", "-2 5, -2 5; 0 4, 0 -8; 0 4, 6 -7; 0 4, 7 -7; 11 3, 7 -7; 7 -9, 7 -9", (13.152946472167969,)),
    ("a point opposite exactly behind another end", "12 0, 12 0; 4 8, 12 12; 4 8, 4 14; 3 2, 4 14; 2 5, 4 14; 2 9, 4 14; 2 9, 0 6; 1 7, 1 7", (2.0,)),
    ("the goal beside a corner, which is no wall", "12 12, 12 12; 10 0, 8 7; 10 0, 6 2; 10 0, 3 2; 10 0, 6 1; 5 1, 5 1", (2.0,)),
    ("steps as wide as nothing beside an agent far wider", "0 0, 0 0; 1.875 -1.625, -4.5 -1.625; 1.875 -1.875, -4.75 -1.875; 2.125 -2.125, -5 -2.125; 2.75 -2.5, -5.375 -2.5; "
     "-5.375 -2.875, -5.375 -2.875", (.375, 1.5, 2.5, 10.0)),
    ("... and on the other side", "0 0, 0 0; -11.75 3, -.5 3; -11.75 3.25, -.75 3.25; -11.5 3.5, -1.25 3.5; -11.5 3.75, -1.5 3.75; -6 4, -6 4", (2.5, 4.0, 10.0)),
]

# (what is hard, the rooms' corners, who is beside whom, the corridor, the start and the goal, radii). A corner is where it belongs, as a fraction; in
# the mesh it is rounded.
CORRIDORS = [
    ("round the end of a thin wall", "-20 0, 0 0, -4 8, -20 8; 0 0, 1 -1, 20 -1, 20 8, -4 8; -20 -10, 20 -10, 20 -1, -20 -1; -20 -1, 1 -1, 0 0, -20 0",
     [[1], [0, 2, 3], [1, 3], [1, 2]], [0, 1, 2], "-10 4, -10 -5", (.9, 1.0, 1.5, 2.0, 3.0)),
    ("a wide circle over a smaller one", "2 0, 6 0, 6 9, -2 9; 0 -7, 6 -7, 6 0, 0 0; -7 -7, 0 -7, 0 0, -7 0; -7 0, 1.5 0, -2 9, -7 9; 1.5 0, 2 0, -2 9",
     [[1, 4], [0, 2, 4], [1, 3], [2], [0, 1]], [0, 1, 2, 3], "2.5 3, -3.125 3.375", (2.0, 2.1, 2.4, 2.5, 2.7, 3.0, 4.0, 6.0)),
    ("the end of a later gate before that of an earlier one", "2 4, 9 6, 2 9; 9 6, 7 7, 2 9; 7 7, 10 6, 2 9; 10 6, 5 8, 2 9; 10 6, 3 12, 5 8",
     [[1], [0, 2], [1, 3], [2, 4], [3]], [0, 1, 2, 3, 4], "3.25 8, 8.75 6.75", (.25, .5, .75, 1.0, 1.25, 1.5, 2.0)),
    ("a gate on the line from a corner", "16 1604/225, 16 104/9, 328/45 104/9, 7756/1035 2180/207; 16 64/9, 16 1604/225, 7756/1035 2180/207, 368/45 64/9; 16 2624/525, 16 64/9, "
     "368/45 64/9, 25936/2835 1280/567; 48/5 0, 16 0, 16 2624/525, 25936/2835 1280/567; 8857/2420 16, 0 16, 0 33/5, 1268/847 31121/4235; 414/55 114/11, 32/5 16, 8857/2420 16, "
     "1268/847 31121/4235; 2141/275 499/55, 414/55 114/11, 0 33/5, 0 354/275; 0 0, 48/5 0, 2141/275 499/55, 0 354/275",
     [[1, 5], [0, 2, 5, 7], [1, 3], [2, 7], [5], [0, 1, 4, 6], [5, 7], [1, 3, 6]], [7, 6, 5, 0, 1, 2, 3], "3.09664273 3.32254100, 11.7158861 1.64719260", (.1, .25, .75, 1.0, 2.0, 4.0)),
    ("a corner in open ground beside the end of a wall", "233/18 16, 0 16, 0 6, 49/9 6; 16 6, 16 16, 233/18 16, 49/9 6; 0 0, 49/11 0, 82/11 6, 0 6; 779/66 0, 16 0, 16 6, 82/11 6, "
     "1367/198 485/99; 49/11 0, 779/66 0, 1367/198 485/99", [[1, 2], [0, 2, 3], [0, 1, 3], [1, 2, 4], [3]], [4, 3, 1, 0, 2], "7.78875113 .704366386, 4.23155260 2.80052519",
     (.1, .5, 1.0, 4.0, 6.0)),
    ("the back of a wall on which a corner lies", "16 48/5, 16 16, 120/11 16, 688/55 48/5; 120/11 16, 832/385 16, 187592/65065 142008/9295, 10736/1183 142008/9295, 54728/5005 79568/5005; "
     "187592/65065 142008/9295, 1706/385 5286/385, 10736/1183 142008/9295; 1706/385 5286/385, 3296/385 48/5, 688/55 48/5, 54728/5005 79568/5005; 832/385 16, 0 16, 0 48/5, "
     "3296/385 48/5; 0 0, 48/11 0, 592/55 48/5, 0 48/5; 16 1312/715, 16 48/5, 592/55 48/5, 34864/3575 28896/3575; 48/11 0, 8784/715 0, 6896/715 5664/715",
     [[1, 6], [0, 2, 3, 4], [1, 3], [1, 2, 5, 6], [1, 5], [3, 4, 7], [0, 3], [5]], [1, 2, 3, 6, 0], "6.93264914 15.8234806, 13.5421095 12.4106045", (.1, .5, 1.5, 3.0, 6.0)),
    ("an end that an arc has on either side", "80/7 16, 1968/455 16, 960/91 4448/455, 80/7 4688/455; 1968/455 16, 0 16, 0 25024/2275, 1632/175 25024/2275; 0 25024/2275, 0 224/65, "
     "960/91 4448/455, 1632/175 25024/2275; 16 848/65, 16 16, 80/7 16, 80/7 4688/455; 0 0, 10 0, 10 614/65, 0 224/65; 10 0, 16 0, 16 848/65, 10 614/65",
     [[1, 3, 5], [0], [4, 5], [0, 5], [2, 5], [0, 2, 3, 4]], [2, 4, 5, 3], "4.96708107 9.27978611, 13.1690102 14.9634285", (.5, 1.0, 2.0, 2.12310910, 3.0)),
    ("a circle that reaches through two doors", "8 0, 8 4, 0 4, 0 0; 0 4, 4 4, 4 12, 0 12; 16 4, 16 12, 4 12, 4 4; 16 0, 16 4, 8 4, 8 0", [[1, 2, 3], [0, 2], [0, 1, 3], [0, 2]],
     [3, 2, 0, 1], "12.4076061 1.47945273, 1.87859571 7.96946383", (1.0, 2.0, 6.0, 40.0)),
    ("the middle of a wall a hair from the end of another", "-96/25 -28/25, 24/25 7/25, 3/25 79/25; 3/25 79/25, 51/25 93/25, 6/5 33/5; -96/25 -28/25, 3/25 79/25, 6/5 33/5, 6/25 158/25; "
     "-96/25 -28/25, 6/25 158/25, -8/25 206/25, -152/25 164/25", [[2], [2], [0, 1, 3], [2]], [2], "-.184978083 2.93488026, -.199923515 4.54640532", (.75, .5)),
    ("the start beside steps that hide those behind them", "57.3 31.7, 71.1 31.7, 71.1 32.6, 57.3 32.6; 60.6 32.6, 71.1 32.6, 71.1 33.2, 60.6 33.2; 60.9 33.2, 71.1 33.2, 71.1 33.5, 60.9 33.5; "
     "60.6 33.5, 71.1 33.5, 71.1 33.8, 60.6 33.8; 60 33.8, 71.1 33.8, 71.1 34.1, 60 34.1; 59.7 34.1, 71.1 34.1, 71.1 34.4, 59.7 34.4; "
     "59.1 34.4, 71.1 34.4, 71.1 34.7, 59.1 34.7; 59.4 34.7, 71.1 34.7, 71.1 35.3, 59.4 35.3; 59.7 35.3, 71.1 35.3, 71.1 35.6, 59.7 35.6; "
     "60 35.6, 71.1 35.6, 71.1 36.5, 60 36.5; 59.7 36.5, 71.1 36.5, 71.1 36.8, 59.7 36.8; 59.1 36.8, 71.1 36.8, 71.1 37.1, 59.1 37.1; "
     "57.3 37.1, 71.1 37.1, 71.1 42.5, 57.3 42.5",
     [[j for j in (k - 1, k + 1) if 0 <= j < 13] for k in range(13)], [*range(13)], "61 32.27, 66.75 40.12", (.25, .5, 1.0, 2.5, 10.0)),
    ("the goal behind steps with their corners cut", "-2.92 -3.93, 2.38 -3.93, 2.38 -3.63, -2.77 -3.63, -2.92 -3.77; -2.62 -3.63, 2.38 -3.63, 2.38 -3.03, -2.47 -3.03, -2.62 -3.17; "
     "-2.32 -3.03, 2.38 -3.03, 2.38 -2.73, -2.17 -2.73, -2.32 -2.87; -2.02 -2.73, 2.38 -2.73, 2.38 -2.43, -1.87 -2.43, -2.02 -2.57; "
     "-1.72 -2.43, 2.38 -2.43, 2.38 -2.13, -1.57 -2.13, -1.72 -2.27; -1.42 -2.13, 2.38 -2.13, 2.38 -1.53, -1.27 -1.53, -1.42 -1.67; "
     "-1.12 -1.53, 2.38 -1.53, 2.38 -1.23, -0.97 -1.23, -1.12 -1.37; -0.82 -1.23, 2.38 -1.23, 2.38 -0.93, -0.67 -0.93, -0.82 -1.07; "
     "-0.52 -0.93, 2.38 -0.93, 2.38 -0.63, -0.37 -0.63, -0.52 -0.77; -0.22 -0.63, 2.38 -0.63, 2.38 -0.33, -0.07 -0.33, -0.22 -0.47; "
     "-0.12 -0.33, 2.38 -0.33, 2.38 0.47, -0.12 0.47",
     [[j for j in (k - 1, k + 1) if 0 <= j < 11] for k in range(11)], [*range(10, -1, -1)], "0 0, 1.67 -3.77", (.05, .1, .7, 1.4, 5.0)),
]


def scene(rooms, beside, rules):
    """The mesh of rooms whose corners are written down."""
    mesh = NavMesh(rules)
    mesh.ideal = [[tuple(map(F, p.split())) for p in ring.split(",")] for ring in rooms.split(";")]
    for k, ring in enumerate(mesh.ideal):
        mesh.add_poly(NavPoly(k, [tuple(M.f32(float(c)) for c in p) for p in ring], beside[k]))
    return mesh


def places(text):
    return [tuple(M.f32(float(c)) for c in p.split()) for p in text.split(",")]


def four_ways(gates):
    """A sleeve, its mirror image, and the way back through both."""
    for one in (gates, [tuple((-x, y) for x, y in ends[::-1]) for ends in gates]):
        yield from (one, [ends[::-1] for ends in one[::-1]])


@sweep(1)
def awkward(rng, rules, t):
    """Ways on which it is hard to tell which side of a corner a string is on, how far it has turned, or what is in sight."""
    for what, text, radii in SLEEVES:
        for some in four_ways([tuple(places(ends)) for ends in text.split(";")]):
            exact = [(point(p), point(r)) for p, r in some]
            a, *gates, b = exact
            for r in map(M.f32, radii):
                line, clear = funnel_portals(some, r, rules)
                near = q(2 * EPSILON * max(abs(c) for ends in some for p in ends for c in p))
                t.judge(what, f"r {r} {some} gives {line}, {clear}", judge, judge_round, line, clear, r, a[0], gates, b[0], near, separate(a[0], gates, b[0]))
                t.add("no needless turn", wrong="" if bend(line) < 9 else f"{line}", says=f"r {r} {some}")
    for what, rooms, beside, ids, ends, radii in CORRIDORS:
        mesh, (a, b), radii = scene(rooms, beside, rules), places(ends), [*map(M.f32, radii)]
        for way in (PathCorridor(ids, a, b), PathCorridor(ids[::-1], b, a)):
            strings = [smooth_path(way, mesh, r) for r in radii]
            steady(t, "hard ways", strings, radii, 4 * float(spread(mesh)) + 1e-6, f"{what} {way.polys}")
            for (line, clear), r in zip(strings, radii):
                t.judge(what, f"r {r} {way.polys} gives {line}, {clear}", judge, judge_walled, line, clear, r, mesh, way)


for rule, names in {"wall_parts": "eroded", "across_portals": "eroded", "round_corners": "rounded", "narrow_reported": "rounded",
                    "walls_known": "walled", "over_slivers": "past_slivers slivers own_corners"}.items():
    needs(rule, names)
