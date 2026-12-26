"""The sweeps of an agent's radius (choice E3): `erode_navmesh`, `funnel_portals` and `smooth_path`."""
import math
from fractions import Fraction as F
from itertools import product

import mpfr_ref as M
from model.erode import _settled as settled, erode_navmesh
from model.mesh import NavMesh, NavPoly
from model.pull import funnel_portals, smooth_path
from model.rules import EPSILON, PORT
from model.smooth import PathCorridor, funnel
from truth import mesh as truth, plane
from truth.exact import Wrong, point, q

from . import INF, NAN, needs, sweep
from .mesh import any_mesh, baked, judge, plan, priced, shown, sleeve, spot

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


def judge_joints(mesh, small, old, new, near, radius):
    """Pieces list each other when they meet and their polygons are the same or listed so. The shapes are given in whole numbers."""
    of = pieces_of(old, new)
    border = plane.walls(old, joined(mesh))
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
            open_ = of[j] == of[k] or of[j] in mesh.polys[of[k]].neighbors
            long = meet(new[k], new[j], near)
            if j in p.neighbors and not (open_ and plane.polygon_gap2(new[k], new[j]) <= (2 * near) ** 2):
                raise Wrong(f"piece {k} lists {j}, which it does not touch")
            if j not in p.neighbors and open_ and long > 3 * near:
                raise Wrong(f"piece {k} does not list {j}, though they meet over {float(long):.3g}")


def meet(p, r, near):
    """How long two convex polygons lie along each other, within `near`."""
    longest = 0
    for a, b in plane.edges(p):
        for c, d in plane.edges(r):
            if (b[0] - a[0]) * (d[0] - c[0]) + (b[1] - a[1]) * (d[1] - c[1]) >= 0:
                continue
            (u, v), ends = ((a, b), (c, d)) if plane.gap2(a, b) >= plane.gap2(c, d) else ((c, d), (a, b))
            full = plane.gap2(u, v)
            if any(plane.orient(u, v, e) ** 2 > near * near * full for e in ends):
                continue
            lo, hi = sorted(((e[0] - u[0]) * (v[0] - u[0]) + (e[1] - u[1]) * (v[1] - u[1])) for e in ends)
            longest = max(longest, F(min(hi, full) - max(lo, 0)) / q(math.sqrt(full)))
    return longest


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
    """`PathCorridor.smooth_path` with a radius, on plans and on baked outlines with some doors shut: the string stays in its corridor,
    the clearance it reports is the one it keeps from the real walls, and no wider path would have fitted, by what erosion leaves."""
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
    truth.judge_string(path, path[0], wide, path[-1])
    for k, *ends in pieces(path, wide):
        if any(plane.point_gap2(p, old[way.polys[k]]) > 9 * near * near for p in ends):
            raise Wrong(f"leaves polygon {way.polys[k]}")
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
        t.add("an agent beside its corridor", wrong="" if fine else f"{line}, {clear}",
              says=f"r {radius} {way.polys} {shown(mesh, way.position, way.goal)}")


for rule, names in {"wall_parts": "eroded", "across_portals": "eroded", "round_corners": "rounded", "narrow_reported": "rounded",
                    "walls_known": "walled"}.items():
    needs(rule, names)
