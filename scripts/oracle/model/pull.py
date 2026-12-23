"""The port's string pulling for an agent with a radius (choice E3).

The ends of the portals become circles, and the funnel compares the directions of tangents where it compared points. That gives a
first string, which is then pulled taut: corners it does not press on are left out, and those it goes into are put in, also the ends
of walls that lie beside the corridor. A corner's circle has the radius asked for, or less where the way is narrower than that: then
the string runs through the middle. Its arcs become short segments outside the circles. What it returns besides is the distance it
really keeps, the radius when there is room."""
from math import isnan, sqrt

from .erode import Ground, around
from .plane import distance, nearest_on_segment, orient_sign
from .rules import EPSILON, M, PORT
from .smooth import extract_portals, funnel

LINE = 1.02                                                     # a line round a circle stands out by less: 1/cos 11.25° is 1.0196


def funnel_portals(portals, radius, rules=PORT):
    """(waypoints, clearance) of the string through portals in order. Nothing is known of the ground but the portals, so the lines from
    the ends of one to the ends of the next count as walls. A radius that is not above 0 is that of a point."""
    if isnan(radius) or radius <= 0.0 or len(portals) < 2:
        return funnel(portals, rules), max(radius, 0.0) if not isnan(radius) else 0.0
    if not rules.round_corners:
        return funnel([_shrunk(p, radius, rules) for p in portals], rules), radius
    path, clear, first = [], radius, 0
    wide = min(radius, sum(max(c) - min(c) for c in zip(*(p for ends in portals for p in ends))))       # no gate has more room
    for k in range(1, len(portals)):                            # a portal without a width is passed at its point
        if k == len(portals) - 1 or portals[k][0] == portals[k][1]:
            gates = portals[first + 1:k]
            cells = [[], *([(1, a, c), (-1, b, d)] for (a, b), (c, d) in zip(gates, gates[1:])), []]
            some, rho, _ = _pull(portals[first][0], gates, portals[k][0], wide, cells)
            path += some[1:] if path else some
            clear = min([clear, *rho])
            first = k
    return _waypoints(path), M.f32(clear) if rules.narrow_reported else radius


def smooth_path(way, mesh, radius):
    """(waypoints, clearance) of a corridor's string, from the agent to the goal. It stays in the corridor's polygons and keeps
    away from their walls, and from those behind open borders. Without a string there is no clearance."""
    rules, rest = mesh.rules, way.polys[way.current:]
    if isnan(radius) or radius <= 0.0:
        return way.smooth_path(mesh), 0.0
    if not (rules.walls_known and rules.round_corners):
        portals = extract_portals(mesh, rest, way.position, way.goal)
        return funnel_portals(portals, radius, rules) if portals else (way.smooth_path(mesh), 0.0)
    ground = Ground(mesh, rules)
    portals = ground.portals(rest, way.position, way.goal) if rest and all(mesh.get(i) and ground.rings[i] for i in rest) else None
    if not portals:
        return way.smooth_path(mesh), 0.0
    gates = portals[1:-1]
    radius = min(radius, ground.across)
    walls = [ground.near(i, radius) for i in rest]
    held = [tuple(any(p in w for w in near) for p in gate) for gate, near in zip(gates, walls)]
    opens = [[(a, b) for a, b, j in ground.border[i] if j is not None and j not in rest[max(k - 1, 0):k + 2]] for k, i in enumerate(rest)]
    path, _, where = _pull(way.position, gates, way.goal, radius, (), held, walls, opens, [ground.rings[i] for i in rest], ground.hair)
    clear = radius
    for k, (a, b) in enumerate(zip(path, path[1:])):
        for i in range(where[k][0], where[k + 1][1] + 1):
            for c, d in walls[i]:
                clear = min(clear, _apart(a, b, c, d))
    if 0.0 < clear and radius - clear <= ground.hair:           # the walls are no more certain than that
        clear = radius
    return _waypoints(path), M.f32(clear) if rules.narrow_reported else radius


def _waypoints(path):
    out = []
    for x, y in path:
        p = M.f32(x), M.f32(y)
        if not out or out[-1] != p:
            out.append(p)
    return out


def _apart(a, b, c, d):
    """The distance between two segments; 0 when they cross."""
    if orient_sign(a, b, c) * orient_sign(a, b, d) < 0 and orient_sign(c, d, a) * orient_sign(c, d, b) < 0:
        return 0.0
    return min(*(distance(p, nearest_on_segment(p, c, d), float) for p in (a, b)),
               *(distance(p, nearest_on_segment(p, a, b), float) for p in (c, d)))


# ── how much room there is ──────────────────────────────────────────────────────────────────────────────────────────

def _scan(c, side, k, gates, cells, end, radius):
    """[(room, point)] for the circle round an end c of gate k, where only the portals are known, from what is in sight ahead: half the
    way to the sleeve's other side, and all of the way to the end of the string. Only where there is hardly more room than the
    radius. The sleeve may overlap itself."""
    left, right, out = None, None, []

    def take(q, share):
        room = distance(c, q, float) * share
        if room < radius * LINE and (left is None or orient_sign(c, left, q) <= 0 <= orient_sign(c, right, q)):
            out.append((room, q))
    take(gates[k][::side][1], 0.5)
    for m in range(k + 1, len(gates) + 1):
        for on, a, b in cells[m]:
            if on != side:
                take(nearest_on_segment(c, a, b), 0.5)
        if m == len(gates):
            take(end, 1.0)
            break
        own, other = gates[m][::side]
        if own != c:
            if distance(c, nearest_on_segment(c, own, other), float) >= 2.0 * LINE * radius:
                break
            a, b = gates[m]
            left = a if left is None or orient_sign(c, left, a) < 0 else left
            right = b if right is None or orient_sign(c, right, b) > 0 else right
            if orient_sign(c, left, right) >= 0:
                break
    return out


# ── the string ──────────────────────────────────────────────────────────────────────────────────────────────────────

class _Corner:
    """A circle the string can bend round: an end of the gates from `first` to `last`, on the left (side 1) or on the right (−1).
    What is seen from its centre is kept for a left corner, and in a mirror for a right one: so the string always turns left."""

    def __init__(self, at, side, radius, first, last, turned=(), stops=()):
        self.x, self.y = at
        self.side, self.radius, self.first, self.last = side, radius, first, last
        self.turned, self.stops = [self.view(p) for p in turned], [self.view(p) for p in stops]

    def view(self, p):
        return p[0], p[1] if self.side >= 0 else -p[1]

    def touch(self, u):
        """Where, from the centre, the string touches that runs in the direction u."""
        x, y = self.view(u)
        return y, -x

    def at(self, other):
        return (self.x, self.y) == (other.x, other.y)

    def same(self, other):
        return (self.x, self.y, self.side * self.radius) == (other.x, other.y, other.side * other.radius)


def _tangent(a, b):
    """The direction of the string from one corner to another."""
    dx, dy = b.x - a.x, b.y - a.y
    size = sqrt(dx * dx + dy * dy)
    if size == 0.0:
        return 0.0, 0.0
    dx, dy = dx / size, dy / size
    sine = min(max((b.side * b.radius - a.side * a.radius) / size, -1.0), 1.0)
    cosine = sqrt((1.0 - sine) * (1.0 + sine))
    return dx * cosine + dy * sine, dy * cosine - dx * sine


def _laps(a, b, c, u, v):
    """How many whole turns the string makes round b, coming in from a along u and going out to c along v; below 0 when it turns away
    from b. It turns with the gates that b is an end of, and by half a turn at most before the first and after the last, for the cells
    there are convex. A gate that it has crossed when it comes to b, or crosses after it has left, is as much as that behind."""
    p, laps, gates = b.touch(u), 0, b.turned
    at = p
    for k, g in enumerate([*gates, b.touch(v)]):
        before, after, left = p[0] * at[1] - p[1] * at[0], p[0] * g[1] - p[1] * g[0], at[0] * g[1] - at[1] * g[0]
        ahead = at[0] * g[0] + at[1] * g[1]
        back = gates and (a.first > b.first if k == 0 else k == len(gates) and c.last < b.last)
        if ahead < 0.0 and (0 < k < len(gates) or (-left if back else left) >= ahead * 2.0 ** -20):
            left = -1.0 if back else 1.0                        # half a turn, but for rounding; and gates never turn back
        laps += (before < 0.0 <= after and left > 0.0) - (after < 0.0 <= before and left < 0.0)
        at = g
    return laps


def _depth(c, a, b):
    """How far the straight string from a to b must give way to c, which it passes through its circle or on its wrong side; 0 when it
    does not pass c, or passes it well."""
    u = _tangent(a, b)
    (ax, ay), (bx, by) = a.view(a.touch(u)), b.view(b.touch(u))
    ax, ay = c.x - a.x - a.radius * ax, c.y - a.y - a.radius * ay
    bx, by = c.x - b.x - b.radius * bx, c.y - b.y - b.radius * by
    if not ax * u[0] + ay * u[1] > 0.0 > bx * u[0] + by * u[1]:
        return 0.0
    return max(c.radius - (u[0] * ay - u[1] * ax) * c.side, 0.0)


class _Funnel:
    """The strings to both ends of the last gate: the corners they bend round together, the last of them the apex, and from there on
    those on either side. It is a first string: a circle reaches beyond its gate, and so can still take a string off a corner that is
    settled here, or bring it back to one that is dropped."""

    def __init__(self, start):
        self.way, self.sides = [start], {1: [], -1: []}

    def press(self, a, b, c):
        """Whether the string from a round b to c presses on b."""
        return _laps(a, b, c, _tangent(a, b), _tangent(b, c)) >= 0

    def add(self, c, side):
        """The next end on one side."""
        way, mine, other = self.way, self.sides[side], self.sides[-side]
        while mine:
            if mine[-1].same(c):
                return
            if self.press(mine[-2] if len(mine) > 1 else way[-1], mine[-1], c):
                mine.append(c)
                return
            mine.pop()
        while not way[-1].same(c):
            if other and self.press(way[-1], other[0], c):      # it bends round what holds the other string
                way.append(other.pop(0))
            else:
                mine.append(c)
                return
        way[-1] = c                                             # an end at the start's own point, or at that of the last corner


class _Sleeve:
    """What the string runs through: the gates and their corners, and where they are known, for each cell between them, the walls
    that lie within the radius of it, whichever polygon has them, its open borders and its vertices."""

    def __init__(self, start, goal, gates, held, walls, opens, rings, radius, hair):
        self.start, self.goal, self.gates, self.radius = start, goal, gates, radius
        self.held, self.walls, self.opens, self.rings, self.hair = held, walls, opens, rings, hair
        self.middle = [start]                                   # a way through: by a point inside each cell and the middle of each gate
        for (a, b), ring in zip([*gates, (goal, goal)], rings):
            self.middle += [tuple(sum(c) / len(c) for c in zip(*ring)), ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)]
        self.spots = [dict.fromkeys(p for w in near for p in w) for near in walls]
        self.ends = {1: [], -1: []}                             # for each gate its corner on either side

    def opposite(self, w, low, high):
        """[(room, point)] for a circle round the end w of a wall, from what the string must pass on the other side: half the way to a
        wall, all of the way to an open border; and all of the way to the string's own ends. Only where there is hardly more room than
        the radius. The string passes w between the cells low and high. It goes between two points when any other way through the
        sleeve does, such as the one by the middles of its cells and gates."""
        reach = 2.0 * LINE * self.radius
        near = [(distance(w, p, float), p) for p, m in ((self.start, 0), (self.goal, len(self.gates))) if w in self.spots[m]]
        while low > 0 and distance(w, nearest_on_segment(w, *self.gates[low - 1]), float) < reach:
            low -= 1
        while high < len(self.gates) and distance(w, nearest_on_segment(w, *self.gates[high]), float) < reach:
            high += 1
        way = self.middle[2 * low:2 * high + 3]

        def take(q, share):
            room = distance(w, q, float) * share
            if room >= self.radius * LINE or (room, q) in near:
                return
            if sum((orient_sign(w, q, s) > 0) != (orient_sign(w, q, t) > 0) and orient_sign(s, t, w) * orient_sign(s, t, q) <= 0
                   for s, t in zip(way, way[1:])) % 2:
                near.append((room, q))
        for m in range(low, high + 1):
            for c, d in self.walls[m]:
                take(nearest_on_segment(w, c, d), 0.5)
            for c, d in self.opens[m]:
                take(nearest_on_segment(w, c, d), 1.0)
        return near

    def corner(self, w, a, b, low, high):
        """The end w of a wall, as a corner of the leg from a to b, which crosses the gates from low to high; None when the leg keeps
        the radius from it. It is no gate's end but lies beside a cell, and the leg has it on its left or on its right."""
        u = _tangent(a, b)
        (ax, ay), (bx, by) = a.view(a.touch(u)), b.view(b.touch(u))
        x, y = a.x + a.radius * ax, a.y + a.radius * ay
        size = u[0] * (b.x + b.radius * bx - x) + u[1] * (b.y + b.radius * by - y)

        def seen(p):
            """How far along the leg a point is, and how far to its left."""
            return u[0] * (p[0] - x) + u[1] * (p[1] - y), u[0] * (p[1] - y) - u[1] * (p[0] - x)
        along, off = seen(w)
        if not 0.0 < along < size or abs(off) >= self.radius:
            return None
        k, beside, hair = low, (x + along * u[0], y + along * u[1]), self.hair

        def through(p, q):
            """Whether the leg has gone through the gate from p to q where it passes w: it may run along the gate's own line."""
            far = ((q[0] - p[0]) * (beside[1] - p[1]) - (q[1] - p[1]) * (beside[0] - p[0])) / distance(p, q, float)
            return far > 0.0 if abs(far) > hair else max(seen(p)[0], seen(q)[0]) < along
        while k <= high and through(*self.gates[k]):
            k += 1                                              # the cell where the leg passes w
        across = [seen(p)[1] for p in self.rings[k]]
        left, right = max(across), min(across)
        if abs(off) <= hair and (left <= hair or right >= -hair):
            off = -left - right                                 # it runs along a side of the cell, and w is on that side
        side = 1 if off > 0.0 else -1
        near = self.opposite(w, k, k)
        r = min([self.radius, *(room for room, _ in near)])
        return _Corner(w, side, r, k, k - 1, (), [(q[0] - w[0], q[1] - w[1]) for room, q in near if 0.0 < room < r * LINE])


def _missed(a, b, sleeve, least):
    """The corner that the leg from a to b goes deepest into: an end of a gate it crosses, or else of a wall beside a cell on its way.
    None when it keeps off them all. A leg that misses a gate may have a wall's end on the wrong side, so the gates come first."""
    ends = sleeve.ends
    u = _tangent(a, b)
    p, q = a.touch(u), b.touch(u)
    low, high = a.last + 1, b.first - 1
    while low > a.first >= 0 and p[0] * a.turned[low - 1 - a.first][1] - p[1] * a.turned[low - 1 - a.first][0] > 0.0:
        low -= 1                                                # it leaves a before it crosses this gate of a
    while high < b.last < len(ends[1]) and b.turned[high + 1 - b.first][0] * q[1] - b.turned[high + 1 - b.first][1] * q[0] > 0.0:
        high += 1                                               # it has crossed this gate of b when it comes to b
    worst = None
    for m in range(low, high + 1):
        for c in (ends[1][m], ends[-1][m]):
            deep = 0.0 if c.at(a) or c.at(b) else _depth(c, a, b)
            if deep > least:
                worst, least = c, deep
    if worst:
        return worst
    for w in dict.fromkeys(w for near in sleeve.spots[low:high + 2] for w in near):
        c = sleeve.corner(w, a, b, low, high)
        deep = 0.0 if c is None or c.at(a) or c.at(b) else _depth(c, a, b)
        if deep > least:
            worst, least = c, deep
    return worst


def _held(a, b, c):
    """Whether the string from a round b to c bends there: it turns to b's side, or runs on straight after a whole turn."""
    u, v = _tangent(a, b), _tangent(b, c)
    return _laps(a, b, c, u, v) >= (1 if u == v else 0)


def _settled(way, sleeve):
    """The string pulled taut: a corner that it does not press on is left out, and one that a leg goes into is put in, until every
    corner holds it and every leg keeps off them all."""
    k, rest, least = 0, 4 * (len(sleeve.gates) + sum(map(len, sleeve.spots))), sleeve.radius * 2.0 ** -26
    while k + 1 < len(way):
        a, b = way[k], way[k + 1]
        if a.at(b):                                # a gate's end, met before as the end of a wall
            del way[k if k and a.last < a.first else k + 1]
            k = max(k - 1, 0)
        elif k and not _held(way[k - 1], a, b):
            del way[k]
            k -= 1
        else:
            c = _missed(a, b, sleeve, least) if rest else None
            if c:
                way.insert(k + 1, c)
                rest -= 1
            else:
                k += 1
    return way


def _pull(start, gates, goal, radius, cells, held=(), walls=(), opens=(), rings=(), hair=0.0):
    """(points in f64, the radius of each corner's circle, the (first, last) cell of each point). It works from the start as origin.
    `cells` are the sides of a sleeve where only the portals are known: [(1 on the left or −1, first, last)] for each cell. Else it
    has the `rings` of the cells, and no wall's end is known more exactly than `hair` and its rounding to f32."""
    ox, oy = start
    hair = max(hair, 2.0 * EPSILON * max(abs(c) for p in (start, goal, *(p for gate in gates for p in gate)) for c in p))

    def here(p):
        return p[0] - ox, p[1] - oy
    start, goal, gates, n = (0.0, 0.0), here(goal), [(here(a), here(b)) for a, b in gates], len(gates)
    cells = [[(on, here(a), here(b)) for on, a, b in cell] for cell in cells]
    back, swapped = [[(-on, a, b) for on, a, b in cell] for cell in cells[::-1]], [g[::-1] for g in gates[::-1]]
    walls, opens = ([[(here(a), here(b)) for a, b in some] for some in part or [[]] * (n + 1)] for part in (walls, opens))
    sleeve, rho = _Sleeve(start, goal, gates, held, walls, opens, [list(map(here, ring)) for ring in rings], radius, hair), []
    ends = sleeve.ends
    for side in (1, -1):
        for m, gate in enumerate(gates):
            c = gate[::side][0]
            if m and gates[m - 1][::side][0] == c:
                ends[side].append(ends[side][-1])
                continue
            last = m
            while last + 1 < n and gates[last + 1][::side][0] == c:
                last += 1
            r, near = 0.0, []
            if not held or any(held[k][::side][0] for k in range(m, last + 1)):
                near = sleeve.opposite(c, m, last + 1) if rings else [
                    *_scan(c, side, m, gates, cells, goal, radius), *_scan(c, -side, n - 1 - m, swapped, back, start, radius)]
                r = min([radius, *(room for room, _ in near)])
                rho.append(r)
            others = [g[::side][1] for g in gates[m:last + 1]]
            ends[side].append(_Corner(c, side, r, m, last, [(q[0] - c[0], q[1] - c[1]) for q in others],
                                      [(q[0] - c[0], q[1] - c[1]) for room, q in near if 0.0 < room < r * LINE]))
    f = _Funnel(_Corner(start, 0, 0.0, -1, -1))
    for m in range(n):
        f.add(ends[1][m], 1)
        f.add(ends[-1][m], -1)
    f.add(_Corner(goal, 0, 0.0, n, n), 1)
    way = [*f.way, *f.sides[1]]
    way = _settled([c for k, c in enumerate(way) if not k or not c.same(way[k - 1])], sleeve)
    legs = [_tangent(a, b) for a, b in zip(way, way[1:])]
    path, where = [start], [(0, 0)]
    for a, c, b, u, v in zip(way, way[1:], way[2:], legs, legs[1:]):
        for x, y in _bend(c, u, v, _laps(a, c, b, u, v)):
            path.append((c.x + x, c.y + y))
            where.append((c.first, c.last + 1))
    path.append(goal)
    where.append((n, n))
    return [(x + ox, y + oy) for x, y in path], rho, where


def _bend(c, u, v, laps):
    """The points of the string round a corner, from its centre; none where it only touches. The segments touch the circle also where
    there is hardly more room than it takes."""
    r, p, q, out = c.radius, c.touch(u), c.touch(v), []
    if r == 0.0:
        return [(0.0, 0.0)]
    stops = [(x / size, y / size) for x, y in c.stops for size in [sqrt(x * x + y * y)]]
    stops = sorted([*stops, (-p[0], -p[1])], key=lambda s: _ccw(p, s))
    for lap in range(laps + 1):
        way = [p, *(s for s in stops if lap < laps or _ccw(p, s) < _ccw(p, q)), p if lap < laps else q]
        out += [c.view((r * x, r * y)) for a, b in zip(way, way[1:]) if a != b for x, y in around(a, b)]
    return out


def _ccw(p, s):
    """A number that grows with the angle from p counter-clockwise to s, from 0 up to 4 for a whole turn."""
    x, y = p[0] * s[0] + p[1] * s[1], p[0] * s[1] - p[1] * s[0]
    part = y / (abs(x) + abs(y))
    return 2.0 - part if x < 0.0 else part if y >= 0.0 else 4.0 + part


# ── as 1.1.0 does it ────────────────────────────────────────────────────────────────────────────────────────────────

def _shrunk(portal, radius, rules):
    """Both ends moved along the portal by the radius; its middle, when it is narrower than twice that."""
    e, ((ax, ay), (bx, by)) = rules.e, portal
    dx, dy = e(bx - ax), e(by - ay)
    size = e(sqrt(e(e(dx * dx) + e(dy * dy))))
    if size < e(e(radius * 2.0) + EPSILON):
        middle = M.f32(e(e(ax + bx) * 0.5)), M.f32(e(e(ay + by) * 0.5))
        return middle, middle
    dx, dy = e(dx / size), e(dy / size)
    return ((M.f32(e(ax + e(dx * radius))), M.f32(e(ay + e(dy * radius)))),
            (M.f32(e(bx - e(dx * radius))), M.f32(e(by - e(dy * radius)))))
