"""The port's string pulling for an agent with a radius (choice E3).

The ends of the portals become circles, and the funnel compares the directions of tangents where it compared points. That gives a
first string, which is then pulled taut: corners it does not press on are left out, and those it goes into are put in, also the ends
of walls that lie beside the corridor. For that each leg and each arc is held against every end that it sees through the gates between.
How far the string turns round a corner is counted by way of the gates that it crosses, so that a sleeve can wind and lie over itself.
A corner's circle has the radius asked for, or less where the way is narrower than that: then the string runs through the middle. Its
arcs become short segments outside the circles. What it returns besides is the distance it really keeps, the radius when there is
room."""
from bisect import bisect_left
from heapq import heappop, heappush
from math import inf, isnan, sqrt

from .erode import Ground, around
from .plane import distance, finite, holds, nearest_on_segment, orient_sign
from .rules import EPSILON, M, PORT
from .smooth import extract_portals, funnel

LINE = 1.02                                                     # a line round a circle stands out by less: 1/cos 11.25° is 1.0196
TRIES = 8                                                       # how often a string that will not do is asked for again


def funnel_portals(portals, radius, rules=PORT):
    """(waypoints, clearance) of the string through portals in order. Nothing is known of the ground but the portals, so the lines from
    the ends of one to the ends of the next count as walls. A radius that is not above 0 is that of a point. Without a string there is no
    clearance."""
    if isnan(radius) or radius <= 0.0:
        return funnel(portals, rules), 0.0
    if not portals or rules.finite_only and not finite(*(p for ends in portals for p in ends)):
        return [], 0.0
    if len(portals) < 2:
        return funnel(portals, rules), radius
    if not rules.round_corners:
        return funnel([_shrunk(p, radius, rules) for p in portals], rules), radius
    path, clear, first = [], radius, 0
    wide = min(radius, sum(max(c) - min(c) for c in zip(*(p for ends in portals for p in ends))))       # no gate has more room
    for k in range(1, len(portals)):                            # a portal without a width is passed at its point
        if k == len(portals) - 1 or portals[k][0] == portals[k][1]:
            some, room = _pull(portals[first][0], portals[first + 1:k], portals[k][0], wide)
            path += some[1:] if path else some
            clear = min(clear, room) if room < wide else clear
            first = k
    return _waypoints(path), M.f32(clear) if rules.narrow_reported else radius


def smooth_path(way, mesh, radius, ground=None):
    """(waypoints, clearance) of a corridor's string, from the agent to the goal. It stays in the corridor's polygons and keeps
    away from their walls, and from those behind open borders. Without a string there is no clearance. `ground` is the mesh's own, where
    it is known already."""
    rules, rest = mesh.rules, way.polys[way.current:]
    if isnan(radius) or radius <= 0.0 or rules.finite_only and not finite(way.position, way.goal):
        return way.smooth_path(mesh), 0.0
    if not (rules.walls_known and rules.round_corners):
        portals = extract_portals(mesh, rest, way.position, way.goal)
        return funnel_portals(portals, radius, rules) if portals else (way.smooth_path(mesh), 0.0)
    ground = ground or Ground(mesh, rules)
    portals = ground.portals(rest, way.position, way.goal) if rest and all(mesh.get(i) and ground.rings[i] for i in rest) else None
    if not portals:
        return way.smooth_path(mesh), 0.0
    gates = portals[1:-1]
    radius = min(radius, ground.across)
    close = [ground.close(i, radius) for i in rest]
    walls, marks = ([[x for k in some for x in kind[k]] for some in close] for kind in (ground.walls, ground.marks))
    opens = [[(a, b) for j, _, a, b in ground.shared[i] if j not in rest[max(k - 1, 0):k + 2]] for k, i in enumerate(rest)]
    path, clear = _pull(way.position, gates, way.goal, radius, walls, opens, [ground.rings[i] for i in rest], ground.hair, marks)
    if not path:
        return way.smooth_path(mesh), 0.0
    if not (holds(ground.rings[rest[0]], path[0], rules) and holds(ground.rings[rest[-1]], path[-1], rules)):
        # From beside its polygon an agent can have any wall on its way, and not only on the first leg.
        for p, q in zip(path, path[1:]):
            for a, b in (w for some in ground.walls for w in some):
                if all(max(min(a[k], b[k]) - max(p[k], q[k]), min(p[k], q[k]) - max(a[k], b[k])) <= clear for k in (0, 1)):
                    clear = min(clear, _apart(p, q, a, b))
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

def _scan(c, side, k, gates, end, radius):
    """[(room, point)] for the circle round an end c of gate k, where only the portals are known, from what is in sight ahead: half the
    way to the sleeve's other side, and all of the way to the end of the string. Only where there is hardly more room than the
    radius. The sleeve may overlap itself."""
    left, right, out = None, None, []

    def off(p, q):
        """How far q lies to the left of the line from c through p; 0 where only rounding tells the side: q is no exact point."""
        one, two = (p[0] - c[0]) * (q[1] - c[1]), (p[1] - c[1]) * (q[0] - c[0])
        return one - two if abs(one - two) > 2.0 ** -40 * (abs(one) + abs(two)) else 0.0

    def take(q, share):
        room = distance(c, q, float) * share
        if room < radius * LINE and (left is None or off(left, q) <= 0.0 <= off(right, q)):
            out.append((room, q))
    take(gates[k][::side][1], 0.5)
    for m in range(k + 1, len(gates) + 1):
        if m == len(gates):
            take(end, 1.0)
            break
        own, other = gates[m][::side]
        take(nearest_on_segment(c, gates[m - 1][::side][1], other), 0.5)
        if own != c:
            if distance(c, nearest_on_segment(c, own, other), float) >= 2.0 * LINE * radius:
                break
            a, b = gates[m]
            left = a if left is None or orient_sign(c, left, a) < 0 else left
            right = b if right is None or orient_sign(c, right, b) > 0 else right
            if orient_sign(c, left, right) >= 0:
                break
    return out


def _berth(p, gates, radius):
    """How far p, an end of the string that lies before the gates, is from the walls that it sees through them; the radius at most."""
    left, right = None, None
    for (a, b), (c, d) in zip(gates, gates[1:]):
        if distance(p, nearest_on_segment(p, a, b), float) >= radius:
            break
        left = a if left is None or orient_sign(p, left, a) < 0 else left
        right = b if right is None or orient_sign(p, right, b) > 0 else right
        if orient_sign(p, left, right) >= 0:
            break
        for q in (nearest_on_segment(p, a, c), nearest_on_segment(p, b, d)):
            if orient_sign(p, left, q) <= 0 <= orient_sign(p, right, q):
                radius = min(radius, distance(p, q, float))
    return radius


# ── the string ──────────────────────────────────────────────────────────────────────────────────────────────────────

class _Corner:
    """A circle the string can bend round: an end of the gates from `first` to `last`, on the left (side 1) or on the
    right (−1). What is seen from its centre is kept for a left corner, and in a mirror for a right one: so the string
    always turns left. One that is no gate's end lies beside the cell `first`, and `last` is the gate before that cell.
    `turned` has where the string crosses the gates from `low` to `high`: those of the corner, and those beside them
    that end in its circle. `rooms` is the room there by what lies opposite, and by the string's own ends."""

    def __init__(self, at, side, radius, first, last, turned=(), stops=(), rooms=()):
        self.x, self.y = at
        self.side, self.radius, self.first, self.last = side, radius, first, last
        self.turned, self.stops = [self.view(p) for p in turned], [self.view(p) for p in stops]
        self.low, self.high, self.rooms = first, last, rooms

    def view(self, p):
        return p[0], p[1] if self.side >= 0 else -p[1]

    def touch(self, u):
        """Where, from the centre, the string touches that runs in the direction u."""
        x, y = self.view(u)
        return y, -x

    def at(self, other):
        return (self.x, self.y) == (other.x, other.y)

    def by(self, other, hair):
        """Whether both are about one point, or on one side about two that are no further apart than the walls are certain."""
        return self.at(other) or self.side == other.side and distance((self.x, self.y), (other.x, other.y), float) <= hair

    def same(self, other):
        return (self.x, self.y, self.side * self.radius) == (other.x, other.y, other.side * other.radius)

    def nearest(self, k):
        """The cell nearest to k of those round the corner's circle."""
        return min(max(k, self.low), self.high + 1)

    def about(self, k):
        """Whether the cell k is one of those round the corner itself."""
        return self.first <= k <= self.last + 1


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


class _Turn:
    """An angle seen from a corner's centre, counted from where the string touches: a direction, and how many whole
    turns it is on."""

    def __init__(self, touch):
        self.zero = self.at = touch
        self.laps = 0

    def to(self, g, way=1, sure=False):
        """On to the direction g, by less than half a turn. One of half a turn, but for rounding, goes to the left (1)
        or to the right (−1) as told, by a quarter first. When that way is `sure`, a turn of more than a quarter the
        other way is such a one."""
        p, at = self.zero, self.at
        left, ahead = at[0] * g[1] - at[1] * g[0], at[0] * g[0] + at[1] * g[1]
        if ahead < 0.0 and (sure and left * way < 0.0 or abs(left) <= ahead * -2.0 ** -20):
            self.to((-at[1] * way, at[0] * way))
            at, left, ahead = self.at, way, 0.0
        before, after = p[0] * at[1] - p[1] * at[0], p[0] * g[1] - p[1] * g[0]
        if ahead > 0.0:                                         # what lies on the touch, but for rounding, can seem to turn back
            left = (p[0] * (at[0] + g[0]) + p[1] * (at[1] + g[1]) > 0.0) * (1 if after >= 0.0 else -1)
        self.laps += (before < 0.0 <= after and left > 0) - (after < 0.0 <= before and left < 0)
        self.at = g


class _Leg:
    """The string between two corners: where it runs, straight from p to q along u, and through which cells. It leaves a
    in its cell `out` and comes to b in its cell `into`. A circle can reach through more gates, so that p and q lie in
    the cells `low` and `high`."""

    def __init__(self, a, b, sleeve):
        u = _tangent(a, b)
        (ax, ay), (bx, by) = a.view(a.touch(u)), b.view(b.touch(u))
        self.a, self.b, self.u, self.free = a, b, u, False
        self.p, self.q = (a.x + a.radius * ax, a.y + a.radius * ay), (b.x + b.radius * bx, b.y + b.radius * by)
        self.size = u[0] * (self.q[0] - self.p[0]) + u[1] * (self.q[1] - self.p[1])
        self.straight = sleeve.straight(a, b)
        alone = a.low == a.first and a.high == a.last           # no gate but its own ends in the circle of a
        self.hair = sleeve.hair
        there, here = a.view((b.x - a.x, b.y - a.y)), b.view((a.x - b.x, a.y - b.y))
        if alone:
            self.out = sleeve.leaves(self, b.last + 1, there)
            self.into = sleeve.comes(self, self.out, here)
        elif (k := sleeve.lies(a, self.p)) is not None:
            self.out, self.into = k, sleeve.comes(self, k, self.end(-1))
        else:
            self.out = sleeve.leaves(self, sleeve.comes(self, a.first, here), there)
            self.into = sleeve.comes(self, self.out, here)
        self.low, self.high = sleeve.cell(a, self.out, self.p), sleeve.cell(b, self.into, self.q)
        self.gates, self.passed = sleeve.gates, []              # how far along it has gone through each gate between these

    def end(self, on):
        """The end of the leg at b, as a sees it, for an `on` of 1, and the one at a, as b sees it, for −1; or the corner there when the leg
        touches the point that the one is about which looks."""
        c, d = (self.a, self.b) if on > 0 else (self.b, self.a)
        if c.radius == 0.0 and self.size <= self.hair:
            return c.view((d.x - c.x, d.y - c.y))
        (x, y), (p, q), size = c.view(self.u), c.touch(self.u), self.size * on
        return c.radius * p + size * x, c.radius * q + size * y

    def seen(self, w):
        """How far along the leg a point is, and how far to its left."""
        x, y = w[0] - self.p[0], w[1] - self.p[1]
        return self.u[0] * x + self.u[1] * y, self.u[0] * y - self.u[1] * x

    def place(self, along):
        """(the point so far along, the cell it is in)."""
        at, k = (self.p[0] + along * self.u[0], self.p[1] + along * self.u[1]), self.low
        while k > self.high and orient_sign(*self.gates[k - 1], at) < 0:
            k -= 1
        return at, k + bisect_left(self.passed, along)


def _between_two(u, v, hair):
    """Whether a corner that sees two points there lies on the line between them, but for rounding."""
    return abs(u[0] * v[1] - u[1] * v[0]) <= hair * distance(u, v, float)


def _laps(come, go, sleeve):
    """How many whole turns the string makes round the corner between two legs; below 0 when it turns away from it. It
    turns with a way from where the one leg begins to where the other ends, through all gates between."""
    b, i, j = come.b, come.low, go.high
    turn, way = _Turn(b.touch(come.u)), 1 if i <= j else -1
    turn.to(come.end(-1), -1, True)
    gates = range(i, j) if way > 0 else range(i - 1, j - 1, -1)
    for m in gates:
        if b.low <= m <= b.high:
            at = b.turned[m - b.low]
        else:
            leg, c, to = (come, come.a, 1) if m < b.low else (go, go.b, -1)
            at = b.view((c.x - b.x, c.y - b.y)) if leg.straight and leg.a.last < m < leg.b.first else sleeve.passes(m, c, b, to, way)
        # The cells round it are convex, so from gate to gate there the way is sure.
        turn.to(at, way, b.about(m if way > 0 else m + 1) if m != gates[0] else sleeve.sure(b, i, m, come.p, turn.at, at))
    at, last = turn.at, go.end(1)
    turn.to(last, way, sleeve.sure(b, j, gates[-1], go.q, at, last) if gates else _between_two(at, last, sleeve.hair))
    turn.to(b.touch(go.u), -1, True)
    return turn.laps


def _held(come, go, sleeve):
    """Whether the string bends round the corner between two legs: it turns to that side, or runs on straight after a
    whole turn."""
    return _laps(come, go, sleeve) >= (1 if come.u == go.u else 0)


class _Funnel:
    """The strings to both ends of the last gate: the corners they bend round together, the last of them the apex, and
    from there on those on either side. It is a first string, for which a turn from one corner to the next is taken for
    half a turn at most: a circle reaches beyond its gate, and so can still take a string off a corner that is settled
    here, or bring it back to one that is dropped."""

    def __init__(self, start):
        self.way, self.sides = [start], {1: [], -1: []}

    def press(self, a, b, c):
        """Whether the string from a round b to c presses on b."""
        turn = _Turn(b.touch(_tangent(a, b)))
        for m in range(b.first, b.last + 1):
            turn.to(b.turned[m - b.low], 1, m > b.first)
        turn.to(b.touch(_tangent(b, c)))
        return turn.laps >= 0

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


def _fresh(lists):
    """For each list what the one before it has not."""
    out, seen = [], {}
    for some in lists:
        out.append([x for x in some if x not in seen])
        seen = dict.fromkeys(some)
    return out


class _Sleeve:
    """What the string runs through: the gates and their corners, and where they are known, for each cell between them,
    the walls that lie within the radius of it, whichever polygon has them, its open borders and its vertices, and the
    corners of polygons in the middle of those walls."""

    def __init__(self, start, goal, gates, walls, opens, rings, radius, hair, marks):
        self.start, self.goal, self.gates, self.radius = start, goal, gates, radius
        self.walls, self.opens, self.rings, self.hair = [list(dict.fromkeys(some)) for some in walls], opens, rings, hair
        self.middle = [start]                                   # a way through: by a point inside each cell and the middle of each gate
        for (a, b), ring in zip([*gates, (goal, goal)], rings):
            x = y = 0.0                                         # Python's own sum() keeps what rounding loses
            for p in ring:
                x, y = x + p[0], y + p[1]
            self.middle += [(x / len(ring), y / len(ring)), ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)]
        self.spots = [dict.fromkeys(p for w in near for p in w) for near in walls]
        self.faces = [[*some, *((p, p) for p in dict.fromkeys(more))] for some, more in zip(self.walls, marks)]
        # What a cell has that the one before it has not, and the one behind it: so nothing is looked at for each cell anew.
        self.on, self.more = _fresh(self.walls), _fresh(self.spots)
        self.ahead, self.back = _fresh(self.faces), _fresh(self.faces[::-1])[::-1]
        self.ends = {1: [], -1: []}                             # for each gate its corner on either side
        self.after, self.before = {}, {}                        # where the wall that begins at a point ends, and the other way round
        for some in self.on:
            for a, b in some:
                if a not in self.after and b not in self.before:
                    self.after[a], self.before[b] = b, a
        self.posts, self.known, self.along = {}, {}, {}
        self.at = {}
        for m, some in enumerate(self.spots):                   # for each end of a wall the first and the last cell that it is near to
            for p in some:
                self.at[p] = self.at.get(p, (m, m))[0], m

    # ── what a corner sees ──

    def share(self):
        """Where only the portals are known. An end does not see what the next one hides: it has half the way to that
        one and what lies opposite there, or all of the way and what the string's own ends leave there. Nor may its
        circle reach over the place where the string has to pass at any other end that it sees."""
        n = len(self.gates)
        for side, some in self.ends.items():
            for way in (1, -1):
                for c, d in zip(some[::way], some[::way][1:]):
                    far = distance((c.x, c.y), (d.x, d.y), float)
                    d.rooms = min(d.rooms[0], c.rooms[0] + 0.5 * far), min(d.rooms[1], c.rooms[1] + far)
            for c in some:
                c.radius = min(c.rooms)
            for way in (1, -1):
                for m in range(n)[::way]:
                    if m == (some[m].last if way > 0 else some[m].first) and some[m].stops:
                        self.clears(some, m, way)

    def clears(self, some, m, way):
        """Keeps the circles of the ends behind the next one, on one side and as `way` goes, off the narrow place at the
        end of the gate m."""
        c = some[m]
        at, narrow = (c.x, c.y), []
        for x, y in map(c.view, c.stops):
            size = sqrt(x * x + y * y)
            narrow.append((c.x + x * c.radius / size, c.y + y * c.radius / size))
        for j in range(m + 2 * way, len(some) if way > 0 else -1, way):
            if distance(at, nearest_on_segment(at, *self.gates[j - way]), float) >= self.radius:
                break
            d = some[j]
            far = distance(at, (d.x, d.y), float)
            least = max(far, min(c.rooms[0] + 0.5 * far, c.rooms[1] + far))
            if d is not some[m + way] and 0.0 < far and least < d.radius and self.sees(
                    at, c.last + 1 if way > 0 else c.first, d):
                d.radius = min(d.radius, max(least, min(distance((d.x, d.y), p, float) for p in narrow)))

    def hold(self, c):
        """The gates beside those of c whose ends on its side lie in its circle: the string crosses them where they
        leave it. As far as c sees that: from one gate to the next, up to the wall."""
        def leaves(m, wall, last, way):
            """Where, as c sees it, the gate m comes out of the circle; None when its end is not in it."""
            (x, y), (i, j) = self.gates[m][::c.side]
            x, y, i, j = x - c.x, y - c.y, i - x, j - y
            inside, size, half = c.radius * c.radius - x * x - y * y, i * i + j * j, x * i + y * j
            if inside < -2.0 * c.radius * self.hair:            # one on the circle, but for rounding, is in it
                return None
            t = min(max((sqrt(max(half * half + size * inside, 0.0)) - half) / size, 0.0), 1.0)
            i, j = c.view((x + t * i, y + t * j))
            if wall:
                p, q = c.view((wall[0] - c.x, wall[1] - c.y))   # what lies on the wall's own line does so but for rounding
                if (p * j - q * i) * way < -self.hair * sqrt(p * p + q * q):
                    return None
            # One that begins in a gate's corner too, but for rounding, can lie on one line with the gate before it.
            least = -self.hair * distance((i, j), last, float) if c.first <= c.last and sqrt(x * x + y * y) <= self.hair else 0.0
            return (i, j) if (i * last[1] - j * last[0]) * way >= least else None

        def beside(m, last, way):
            """Where the gates from m on leave the circle. The end of one that is no wall's does not end what c sees, nor one that is c's own but
            for rounding."""
            out, k, wall = [], m, None
            while 0 <= k < len(self.gates):
                end = self.gates[k][::c.side][0]
                if not wall and (not self.rings or self.ends[c.side][k].radius > 0.0) and distance(end, (c.x, c.y), float) > self.hair:
                    wall = end
                p = leaves(k, wall, last, way)
                if not p:
                    break
                out.append(p)
                last, k = p, k - way
            return out
        none = 0.0, 0.0
        ahead = beside(c.last + 1, c.turned[-1] if c.turned else none, -1)
        behind = beside(c.first - 1, c.turned[0] if c.turned else none, 1)
        c.low, c.high, c.turned = c.first - len(behind), c.last + len(ahead), behind[::-1] + c.turned + ahead
        return c

    def sees(self, p, k, c):
        """Whether p, in the cell k, sees the corner c through the gates between."""
        q, way = (c.x, c.y), 1 if k < c.first else -1
        for m in range(k, c.first) if way > 0 else range(k - 1, c.last, -1):
            l, r = self.gates[m]
            if orient_sign(l, r, q) * way < 0 or not orient_sign(p, q, l) * way >= 0 >= orient_sign(p, q, r) * way:
                return False
        return True

    # ── where the string is ──

    def passes(self, m, a, c, way, on):
        """What the corner c sees of a way through the gate m to or from another corner, a: where the line between the
        two goes through it, or the end that the line passes on its wrong side. `way` is 1 when the string goes from a
        to c, −1 when it goes from c to a; `on` is 1 when it goes on through the gate, −1 when it comes back."""
        dx, dy = (c.x - a.x) * way, (c.y - a.y) * way
        (lx, ly), (rx, ry) = self.gates[m]
        lx, ly, rx, ry = lx - c.x, ly - c.y, rx - c.x, ry - c.y
        left, right = (dx * ly - dy * lx) * on, (dx * ry - dy * rx) * on
        if left < 0.0 or left == right:
            return c.view((lx, ly))
        if right > 0.0:
            return c.view((rx, ry))
        w = left / (left - right)
        x, y = lx + w * (rx - lx), ly + w * (ry - ly)
        return c.view((x, y) if (dx * x + dy * y) * way > 0.0 else (a.x - c.x, a.y - c.y))

    def sure(self, c, k, m, p, u, v):
        """Whether the string turns round the corner c as it does from gate to gate, between the gate m and the end p of a leg in the cell k, which
        c sees at u and v. So it does where that gate ends in c's circle or c lies on it, where c lies between the two, and where p is not in the
        cell. Else p can lie on either side of where the string crosses the gate, and less than half a turn from there."""
        at, gate = (c.x, c.y), self.gates[m]
        return c.about(k) and (
            not self.rings or distance(gate[::c.side][0], at, float) <= c.radius or distance(at, nearest_on_segment(at, *gate), float) <= self.hair or
            _between_two(u, v, self.hair) or not holds(self.rings[k], p))

    def straight(self, a, b):
        """Whether the line from one corner to another goes through all gates between their own, or by one of the ends. Then either
        sees all of them where the other one is."""
        if a.last >= b.first:
            return False
        dx, dy = b.x - a.x, b.y - a.y
        for l, r in self.gates[a.last + 1:b.first]:
            left, right = dx * (l[1] - a.y) - dy * (l[0] - a.x), dx * (r[1] - a.y) - dy * (r[0] - a.x)
            if not (left >= 0.0 >= right and left > right):
                return False
        return True

    def between(self, a, c, way, straight):
        """The same for all gates between a and the cells round c, on the way from a; none where that is straight."""
        if straight:
            return
        if a.last < c.low:
            for m in range(a.last + 1, c.low):
                yield self.passes(m, a, c, way, way)
        else:
            for m in range(a.first - 1, c.high, -1):
                yield self.passes(m, a, c, way, -way)

    def lies(self, c, p):
        """The cell that a point p of the circle of c lies in, of those round it; None where these are not known, or it lies in none."""
        return next((k for k in range(c.low, c.high + 2) if holds(self.rings[k], p)), None) if self.rings else None

    def leaves(self, leg, into, there):
        """The cell round a in which a leg leaves a for b, which it comes to in the cell `into` as far as is known: a leg does not go back
        through a gate, and what it has yet to cross at b it has not crossed here. `there` is where a sees the other end of the leg."""
        a, b, turn = leg.a, leg.b, _Turn(leg.a.touch(leg.u))
        turn.to(there, 1, True)
        for p in self.between(b, a, -1, leg.straight):
            turn.to(p, -1 if a.last < b.first else 1)
        k = a.nearest(into)
        while k > a.low:
            turn.to(a.turned[k - 1 - a.low], -1, a.about(k))
            if turn.laps < 0:
                break
            k -= 1
        return k

    def comes(self, leg, out, there):
        """The cell round b in which a leg from a comes to b. In the same way it has crossed here what it has crossed when it leaves a, in the
        cell `out`. `there` is where b sees the other end of the leg."""
        a, b, turn = leg.a, leg.b, _Turn(leg.b.touch(leg.u))
        turn.to(there, -1, True)
        for p in self.between(a, b, 1, leg.straight):
            turn.to(p, 1 if a.last < b.first else -1)
        k = b.nearest(out)
        while k <= b.high:
            turn.to(b.turned[k - b.low], 1, b.about(k))
            if turn.laps >= 0:
                break
            k += 1
        return k

    def cell(self, c, k, p):
        """The cell that the point p of c's circle is in, which lies in the cell k as c sees it: a circle can reach
        through gates."""
        at = c.x, c.y

        def through(m, way):
            if orient_sign(*self.gates[m], p) * way <= 0:
                return False
            return all(orient_sign(at, p, e) * way * side >= 0 or side == c.side and distance(at, e, float) < c.radius
                       for e, side in zip(self.gates[m], (1, -1)))
        m = k
        if c.radius > 0.0:
            while m > c.high and m < len(self.gates) and through(m, 1):
                m += 1
            while m <= k <= c.low and m > 0 and through(m - 1, -1):
                m -= 1
        return m

    # ── the ends of walls beside the gates ──

    def looks(self, w, p, k, side, sure=False):
        """The end w of a wall as p sees it, a place in the cell k: a corner of the gates, or one beside the cell where
        the line of sight leaves them. It is on the side where that is, but for `side`: that is `sure`, or for where
        there are no gates to tell it by. With it comes that cell when a wall may still hide the end. (None, None) when
        it is no end from there."""
        gates, m, way = self.gates, k, 0
        while way >= 0 and m < len(gates):
            l, r = gates[m]
            if w == l or w == r:
                return self.ends[1 if w == l else -1][m], None
            if orient_sign(l, r, w) < 0 or not orient_sign(p, w, l) >= 0 >= orient_sign(p, w, r):
                break
            m, way = m + 1, 1
        while way <= 0 and m > 0:
            l, r = gates[m - 1]
            if w == l or w == r:
                return self.ends[1 if w == l else -1][m - 1], None
            if orient_sign(l, r, w) > 0 or not orient_sign(p, w, l) <= 0 <= orient_sign(p, w, r):
                break
            m, way = m - 1, -1
        left = right = False
        if way > 0 and m < len(gates) or way < 0 and m > 0:
            l, r = gates[m if way > 0 else m - 1]
            left, right = orient_sign(p, w, l) * way < 0, orient_sign(p, w, r) * way > 0
        elif way == 0 and 0 < m < len(gates):
            (l, r), (i, j) = gates[m], gates[m - 1]
            left = orient_sign(p, l, w) >= 0 and orient_sign(p, w, i) >= 0
            right = orient_sign(p, j, w) >= 0 and orient_sign(p, w, r) >= 0
        if left != right and not sure:
            side = 1 if left else -1
        post, flat = self.post(w, m, side)
        if any(orient_sign(c, d, p) > 0 for c, d in flat):
            return None, None
        return post, None if w in self.rings[m] else m

    def meets(self, w, leg, k, off):
        """The same for an end that lies on a leg but for rounding, `off` to its left, in the cell k. When the leg runs
        along a side of the cell, the end is on that side."""
        for i in (k - 1, k):
            if 0 <= i < len(self.gates) and w in self.gates[i]:
                return self.ends[1 if w == self.gates[i][0] else -1][i], None
        across = [leg.seen(p)[1] for p in self.rings[k]]
        left, right = max(across), min(across)
        if left <= self.hair or right >= -self.hair:
            off = -left - right
        return self.post(w, k, 1 if off > 0.0 else -1)[0], None

    def around(self, b, k, way):
        """[(an end, its corner)] that the corner b may see from its cell k over the gates on one side, near enough for
        two circles to meet; the corner is None where it takes the walls to tell it."""
        if self.rings:
            return [(w, None) for w in self.spots[k]]
        out, at = [], (b.x, b.y)
        for m in range(k - 1, -1, -1) if way < 0 else range(k, len(self.gates)):
            if distance(at, nearest_on_segment(at, *self.gates[m]), float) >= b.radius + self.radius:
                break
            out.append((self.gates[m][::b.side][0], self.ends[b.side][m]))
        return out

    def hides(self, w, p, m):
        """Whether a wall near the cell m stands between p and w. One that p lies on, or that ends at w, but for
        rounding does not; nor does one from behind on which w lies."""
        for c, d in self.walls[m]:
            if (w != c and w != d and orient_sign(p, w, c) * orient_sign(p, w, d) < 0 and orient_sign(c, d, p) * orient_sign(c, d, w) < 0 and
                    min(distance(p, nearest_on_segment(p, c, d), float), distance(w, c, float), distance(w, d, float)) > self.hair and
                    (orient_sign(c, d, p) > 0 or distance(w, nearest_on_segment(w, c, d), float) > self.hair)):
                return True
        return False

    def post(self, w, k, side):
        """(the corner at the end w of a wall, which is no gate's end but lies beside the cell k, the walls near that
        cell that go straight on past it: from the ground before such a wall it is no end)."""
        if (w, k, side) not in self.posts:
            r, near = self.room(w)
            c = _Corner(w, side, r, k, k - 1, (), [(q[0] - w[0], q[1] - w[1]) for room, q in near if 0.0 < room < r * LINE])
            # Where there is room, what sticks out by a hair counts; how much room says nothing in a cell that w is not near to.
            flat = [(a, b) for a, b in self.walls[k]
                    if distance(w, nearest_on_segment(w, a, b), float) <= self.hair < min(distance(w, a, float), distance(w, b, float)) and
                    (r < self.radius or not self.at[w][0] <= k <= self.at[w][1] or orient_sign(a, b, w) <= 0)]
            self.posts[w, k, side] = self.hold(c), flat
        return self.posts[w, k, side]

    def alone(self, w):
        """(the room at the end w of a wall by what lies opposite, that by the string's own ends, what makes it, as
        `opposite` gives it)."""
        if w not in self.known:
            some, own = self.opposite(w, *self.at[w]), []
            for p, m in ((self.start, 0), (self.goal, len(self.gates))):
                around = *self.rings[m], *(q for gate in self.gates[max(m - 1, 0):m + 1] for q in gate)
                if w in self.spots[m] and (w in around or not self.hides(w, p, m)):     # it sees all those round its cell
                    own.append((distance(w, p, float), p))
            self.known[w] = *(min([self.radius, *(room for room, _ in near)]) for near in (some, own)), some + own
        return self.known[w]

    def base(self, w):
        """The same with what the ends of the walls that go on from w have, on either side: half the way there more by what lies opposite, and all
        of the way by the string's own ends. So a corner that is cut into many hides nothing behind it. The way goes along the walls, but pulled
        taut."""
        if w not in self.along:
            half, whole, near = self.alone(w)
            for chain, side in ((self.after, 1), (self.before, -1)):
                way, e = [(w, 0.0)], chain.get(w)
                while e in self.at and e != w:
                    while len(way) > 1 and orient_sign(way[-2][0], way[-1][0], e) * side >= 0:
                        way.pop()
                    far = way[-1][1] + distance(way[-1][0], e, float)
                    if 0.5 * far >= half:
                        break
                    way.append((e, far))
                    there = self.alone(e)
                    half, whole = min(half, there[0] + 0.5 * far), min(whole, there[1] + far)
                    e = chain.get(e)
            self.along[w] = half, whole, near
        return self.along[w]

    def room(self, w):
        """(the radius of the circle round the end w of a wall, `opposite`): no more than half the way to another end
        that it sees, and what that one has."""
        half, whole, near = self.base(w)
        r, (low, high) = min(half, whole), self.at[w]
        for m in range(low, high + 1):
            for e in self.spots[m] if m == low else self.more[m]:
                far = distance(w, e, float)
                if 0.0 < 0.5 * far < r:
                    half, whole, _ = self.base(e)
                    least = min(half + 0.5 * far, whole + far)
                    if least < r and not self.hides(e, w, m):
                        r = least
        return r, near

    def opposite(self, w, low, high):
        """[(room, point)] for a circle round the end w of a wall, from what the string must pass on the other side:
        half the way to a wall, all of the way to an open border; to the nearest point of each, to its ends, and to the
        corners of polygons on a wall, for the nearest may be on this side yet. Only where there is hardly more room
        than at the narrowest, or than the radius. The string passes w in the cells from low to high. The nearest is
        asked first, and so nothing has to be known of the cells that are further away. Each point is asked for in the
        cells up to the gates that are no further from w than it asks for, whatever was added for others: so its answer
        does not hang on them, and the port need not even list a point that cannot count, as its comments prove: a bound
        that is found first says so, or that all of `middle` lies to one side."""
        n, near, least, some, known = len(self.gates), [], self.radius, [], set()

        def take(q, share):
            room = distance(w, q, float) * share
            if room < self.radius * LINE and (room, q) not in known:
                known.add((room, q))
                heappush(some, (room, len(known), q))

        def cell(m, walls):
            for share, lines in ((0.5, walls), (1.0, self.opens[m])):
                for c, d in lines:
                    for q in (nearest_on_segment(w, c, d), c, d):
                        take(q, share)

        def gap(m):
            return distance(w, nearest_on_segment(w, *self.gates[m]), float) if 0 <= m < n else inf
        for m in range(low, high + 1):
            cell(m, self.faces[m] if m == low else self.ahead[m])
        before, behind = gap(low - 1), gap(high)
        while True:
            reach = 2.0 * (some[0][0] if some else least * LINE)
            if before <= reach or behind <= reach:
                if before <= reach and before < 2.0 * least * LINE:
                    low -= 1
                    cell(low, self.back[low])
                    before = gap(low - 1)
                    continue
                if behind <= reach and behind < 2.0 * least * LINE:
                    high += 1
                    cell(high, self.ahead[high])
                    behind = gap(high)
                    continue
            if not some or some[0][0] >= least * LINE:
                return near
            room, _, q = heappop(some)
            first, last = self.at[w]
            while gap(first - 1) <= 2.0 * room:
                first -= 1
            while gap(last) <= 2.0 * room:
                last += 1
            if self.parts(w, q, first, last):
                near.append((room, q))
                least = min(least, room)

    def parts(self, w, q, low, high):
        """Whether the string goes between two points in the cells from low to high. It does when any other way through
        them does, such as the one by the middles of the cells and gates: that crosses the line from one to the other an
        odd number of times, where this goes on from cell to cell through the gates."""
        def crosses(s, t):
            return orient_sign(s, t, w) * orient_sign(s, t, q) <= 0
        odd, side = False, orient_sign(w, q, self.middle[2 * low]) > 0
        for m in range(low, high + 1):
            for k in (2 * m, 2 * m + 1):
                last, side = side, orient_sign(w, q, self.middle[k + 1]) > 0
                odd ^= last != side and crosses(self.middle[k], self.middle[k + 1])
            l, r = self.gates[m] if m < high else (None, None)
            if odd and (m == high or not crosses(l, r) or orient_sign(w, q, l) * orient_sign(w, q, r) > 0):
                return True
        return False


def _between(a, c, b, sleeve):
    """The legs from a by c to b; None when the string would not bend round c, so that it does not help to put it
    there."""
    come, go = _Leg(a, c, sleeve), _Leg(c, b, sleeve)
    return (come, go) if _held(come, go, sleeve) else None


def _deepest(some, sleeve):
    """(a corner, the legs from a by way of it to b, and what else is noted with it): of some corners [(how deep the
    string goes into it, a, it, b, what tells whether it is seen from there, ...)] the one that it goes deepest into, is
    seen, and is one that the string bends round. None when there is none."""
    for k in sorted(range(len(some)), key=lambda k: -some[k][0]):
        _, a, c, b, seen, *more = some[k]
        if seen() and (legs := _between(a, c, b, sleeve)):
            return c, legs, *more
    return None


def _missed(leg, sleeve, least):
    """The corner that a leg goes deepest into, as `_deepest` gives it: an end of a gate it crosses, or else one that it
    sees. None when it keeps off them all. A leg that misses a gate may have a wall's end on the wrong side, so the
    gates come first."""
    a, b, ends, gates, some = leg.a, leg.b, sleeve.ends, sleeve.gates, []

    def into(c, crossed, seen):
        """Notes a corner that the leg goes into, or has on its wrong side when it crosses the gate there."""
        along, off = leg.seen((c.x, c.y))
        off *= c.side
        wrong = crossed and off < 0.0
        near = wrong or 0.0 < along < leg.size and off >= -sleeve.hair
        if c.radius - off > least and near and not (c.by(a, sleeve.hair) or c.by(b, sleeve.hair)):
            some.append((c.radius - off, a, c, b, seen or (lambda: wrong or sleeve.sees(*leg.place(along), c))))
    first, behind, turned = min(leg.low, leg.high), max(leg.low, leg.high), None
    for m in range(leg.low, leg.high):
        (i, left), (j, right) = leg.seen(gates[m][0]), leg.seen(gates[m][1])
        if right - left > least or leg.size == 0.0 and a.at(b):     # the way turns round, and the leg does not get there
            turned = m
            break
        # It crosses the gate, or runs along the gate's own line until both ends are behind it.
        far = max(i, j) if abs(left - right) <= sleeve.hair else i + (j - i) * left / (left - right)
        leg.passed.append(max(far, leg.passed[-1]) if leg.passed else far)
    crossed = first + len(leg.passed)
    for m in range(first, crossed):
        into(ends[1][m], True, None)
        into(ends[-1][m], True, None)
    if found := _deepest(some, sleeve):
        return found
    if turned is not None:
        (i, j), (k, l) = gates[max(turned - 1, leg.low)], gates[turned]
        side = 1 if (i[0] - j[0]) * (k[1] - l[1]) - (i[1] - j[1]) * (k[0] - l[0]) > 0.0 else -1
        for m in range(turned, behind):
            for c in (ends[side][m], ends[-side][m]):           # round the end about which it turns
                if not (c.by(a, sleeve.hair) or c.by(b, sleeve.hair)) and (legs := _between(a, c, b, sleeve)):
                    return c, legs
    some = []
    if not sleeve.rings:                                        # a circle reaches beyond its gate, and so into other cells
        for others in (range(first - 1, -1, -1), range(crossed, len(gates))):
            for m in others:
                if _apart(leg.p, leg.q, *gates[m]) >= sleeve.radius:
                    break
                into(ends[1][m], False, None)
                into(ends[-1][m], False, None)
        return _deepest(some, sleeve)
    for m in range(first, behind + 1):
        for w in sleeve.spots[m] if m == first else sleeve.more[m]:
            along, off = leg.seen(w)
            if 0.0 < along < leg.size and abs(off) < sleeve.radius:
                at, k = leg.place(along)
                c, near = sleeve.meets(w, leg, k, off) if abs(off) <= sleeve.hair else sleeve.looks(
                    w, at, k, 1 if off > 0.0 else -1)
                if c:
                    into(c, False, lambda w=w, at=at, near=near: near is None or not sleeve.hides(w, at, near))
    return _deepest(some, sleeve)


def _swept(come, go, sleeve, least):
    """(the corner that the arc between two legs goes deepest into, the legs by way of it, where in the string it
    belongs): −1 before the arc's own corner, 1 behind it, 0 between two arcs round that. It is one on the same side,
    which the arc's corner sees. None when there is none."""
    b, some, parts = come.b, [], []
    p, q, at = b.touch(come.u), b.touch(go.u), (b.x, b.y)
    # Where only the portals are known, an arc can go on to where its own corner is hidden, before the first of its gates (−1) or behind
    # the last (1). Then the one that hides it takes over, also when its circle lies in this one and touches it from within.
    lost = {-1: not sleeve.rings and come.high < b.first and not sleeve.sees(come.q, come.high, b),
            1: not sleeve.rings and go.low > b.last + 1 and not sleeve.sees(go.p, go.low, b)}
    # An end of the string can lie in the circle, where that does not see it: the arc begins or ends there, and not further out.
    reach = {way: min(b.radius, distance(at, (c.x, c.y), float)) if c.side == 0 else b.radius for way, c in ((-1, come.a), (1, go.b))}
    if come.into <= b.first:                                    # what lies before its first gate, and what lies behind its last
        parts.append((b.first, -1, p, q if go.out <= b.first else b.turned[b.first - b.low]))
    if go.out > b.last:
        parts.append((b.last + 1, 1, p if come.into > b.last else b.turned[b.last - b.low], q))
    for k, way, s, t in parts:
        for w, e in sleeve.around(b, k, way):
            far = distance(at, w, float)
            if not sleeve.hair < far < b.radius + sleeve.radius or far + sleeve.radius - b.radius <= -sleeve.hair:
                continue
            d, m = b.view((w[0] - b.x, w[1] - b.y)), None
            if _ccw(s, d) > _ccw(s, t):
                continue
            if e is None:                                       # when it is further away, the string goes between the two
                e, m = sleeve.looks(w, at, k, b.side if far <= b.radius else -b.side, far <= b.radius)
            elif not sleeve.sees(at, k, e):
                continue
            if e is None or e.side != b.side or e.by(come.a, sleeve.hair) or e.by(go.b, sleeve.hair) or not (
                    (-sleeve.hair if lost[way] else least) < far + e.radius - b.radius < 2.0 * e.radius):
                continue
            order = (e.first > b.last) - (e.last < b.first)     # on one side the string goes round them in the order of the gates
            # Else it is where it reaches beyond an end of the arc: when it does at both, first where it does so further.
            before, behind = p[0] * d[0] + p[1] * d[1], q[0] * d[0] + q[1] * d[1]
            ways = [order] if order else [-1] * (before > reach[-1] - e.radius) + [1] * (behind > reach[1] - e.radius) or [0]
            ways = ways[::-1] if behind > before else ways
            for place in ways:
                some.append((far + e.radius - b.radius, come.a if place < 0 else b, e, go.b if place > 0 else b,
                             lambda w=w, m=m: m is None or not sleeve.hides(w, at, m), place))
    return _deepest(some, sleeve)


def _settled(way, sleeve):
    """(the legs of the string pulled taut, whether they are): a corner that it does not press on is left out, and one
    that a leg or an arc goes into is put in, until every corner holds it and it keeps off them all. Through cells that
    are convex there is always an end to it; portals that are no way at all may have none, and then it is given up."""
    rest = 4 * (len(sleeve.gates) + sum(map(len, sleeve.more))) + 16
    k, legs, least = 0, [None] * (len(way) - 1), sleeve.radius * 2.0 ** -26

    def drop(i):
        del way[i]
        legs[i - 1:i + 1] = [None] if i < len(legs) else []

    def put(i, c, by):
        way.insert(i, c)
        legs[i - 1:i] = by
    while k + 1 < len(way):
        a, b = way[k], way[k + 1]
        if a.by(b, sleeve.hair) and len(way) > 2:               # a gate's end, met before as the end of a wall
            drop(k if k and a.last < a.first else k + 1)
            k = max(k - 1, 0)
            continue
        ends = (a.first <= a.last) + (b.first <= b.last)        # how many of the two are a gate's
        if rest and k and a.side == b.side and b.last < a.first and b.first <= a.last and ends == 2 - bool(sleeve.rings):
            # On one side the string goes round the gates' ends in their order, and round the others before or behind them. A leg that is no
            # more can have put one in too early. Of two that are no gate's ends only the cells beside which they were seen are known, and that
            # is no order.
            come, turned, go = _Leg(way[k - 1], b, sleeve), _Leg(b, a, sleeve), _Leg(a, way[k + 2], sleeve)
            kept = [b] * _held(come, turned, sleeve) + [a] * _held(turned, go, sleeve)
            way[k:k + 2], legs[k - 1:k + 2] = kept, [None] * (len(kept) + 1)
            k, rest = k - 1, rest - 1
            continue
        far = distance((a.x, a.y), (b.x, b.y), float)
        if k and a.side == b.side and far < abs(a.radius - b.radius) - sleeve.hair:
            # One circle lies in the other. It is needed where an end of the string next to it does so too, for the larger does not see that.
            small, large, c = (k, b, way[k - 1]) if a.radius < b.radius else (k + 1, a, way[k + 2])
            if c.side or distance((c.x, c.y), (large.x, large.y), float) >= large.radius:
                drop(small)
                k -= 1
                continue
        leg = legs[k] = legs[k] or _Leg(a, b, sleeve)
        if k and not _held(legs[k - 1], leg, sleeve):
            drop(k)
            k -= 1
            continue
        found = _missed(leg, sleeve, least) if rest and not leg.free else None
        if found:
            put(k + 1, *found)
        else:
            leg.free = True
            found = _swept(legs[k - 1], leg, sleeve, least) if rest and k else None
            if not found:
                k += 1
                continue
            c, by, place = found
            if place < 0:
                put(k, c, by)
                k -= 1
            elif place > 0:
                put(k + 1, c, by)
            else:
                way[k + 1:k + 1] = [c, a]
                legs[k:k] = by
        rest -= 1
    return legs, rest > 0


def _strung(start, goal, gates, radius, walls, opens, rings, hair, marks):
    """(the legs of the string for a radius, its sleeve, the distance that it keeps by the radii of its circles, whether it is taut)."""
    n = len(gates)
    swapped = [g[::-1] for g in gates[::-1]]
    clear = radius if rings else min(_berth(start, gates, radius), _berth(goal, swapped, radius))
    sleeve = _Sleeve(start, goal, gates, walls, opens, rings, radius, hair, marks)
    corners = sleeve.ends
    for side in (1, -1):
        for m, gate in enumerate(gates):
            c = gate[::side][0]
            if m and gates[m - 1][::side][0] == c:
                corners[side].append(corners[side][-1])
                continue
            last = m
            while last + 1 < n and gates[last + 1][::side][0] == c:
                last += 1
            r, near = 0.0, []
            if not rings or any(c in sleeve.spots[k] for k in range(m, last + 1)):
                if rings:
                    r, near = sleeve.room(c)
                else:
                    near = [*_scan(c, side, m, gates, goal, radius), *_scan(c, -side, n - 1 - m, swapped, start, radius)]
                    r = min([radius, *(room for room, _ in near)])
                    clear = min(clear, r)
            rooms = [min([radius, *(room for room, q in near if (q is start or q is goal) == own)]) for own in (False, True)]
            others = [g[::side][1] for g in gates[m:last + 1]]
            corners[side].append(_Corner(c, side, r, m, last, [(q[0] - c[0], q[1] - c[1]) for q in others],
                                         [(q[0] - c[0], q[1] - c[1]) for room, q in near if 0.0 < room < r * LINE], rooms))
    if not rings:
        sleeve.share()
    for some in corners.values():
        for m, c in enumerate(some):
            if m == c.first:
                sleeve.hold(c)
    f = _Funnel(_Corner(start, 0, 0.0, 0, -1))
    for m in range(n):
        f.add(corners[1][m], 1)
        f.add(corners[-1][m], -1)
    f.add(_Corner(goal, 0, 0.0, n, n - 1), 1)
    way = [*f.way, *f.sides[1]]
    legs, taut = _settled([c for k, c in enumerate(way) if not k or not c.same(way[k - 1])], sleeve)
    return legs, sleeve, clear, taut


def _pull(start, gates, goal, radius, walls=(), opens=(), rings=(), hair=0.0, marks=()):
    """(points in f64, the distance they keep, the radius when that is no less). It works from the start as origin.
    Where only the portals are known, the distance is the least radius of a corner's circle, or that of an end from the
    walls. With the `rings` of the cells it is that from their walls, and no wall's end is known more exactly than
    `hair` and its rounding to f32. A gate's end that is no wall's holds nothing. Where circles lie over each other because
    the way is much narrower than the agent, now and then no string is taut, or one is that goes through a wall. With `rings` one is asked for
    then for an agent as wide as the ends of the string leave, or else as the largest of the circles that it bends round, or three quarters as
    wide as before, and that again a few times; and there are no points when none of them will do. Portals that are no way have a string that is not taut, and what it
    keeps is not known."""
    (ox, oy), ends = start, (start, goal)                       # these two come back as they are
    hair = max(hair, 2.0 * EPSILON * max(abs(c) for p in (start, goal, *(p for gate in gates for p in gate)) for c in p))

    def here(p):
        return p[0] - ox, p[1] - oy
    start, goal, gates, n = (0.0, 0.0), here(goal), [(here(a), here(b)) for a, b in gates], len(gates)
    walls, opens = ([[(here(a), here(b)) for a, b in some] for some in part or [[]] * (n + 1)] for part in (walls, opens))
    marks, rings = [list(map(here, some)) for some in marks or [[]] * (n + 1)], [list(map(here, ring)) for ring in rings]

    def free(p, m):
        """The distance from the walls of an end of the string, the radius at most; 0 when it is not in its cell. No string keeps more, and
        where both have some there is one that touches no wall."""
        return min([radius, *(_apart(p, p, *w) for w in walls[m])]) if holds(rings[m], p) else 0.0
    for _ in range(TRIES + 1 if rings else 1):
        legs, sleeve, clear, taut = _strung(start, goal, gates, radius, walls, opens, rings, hair, marks)
        path, clear = _laid(legs, sleeve, clear) if taut or not rings else (None, 0.0)
        room = min(free(start, 0), free(goal, n)) if rings else 0.0
        if path and (clear > 0.0 or room == 0.0):
            return [ends[0], *((x + ox, y + oy) for x, y in path[1:-1]), ends[1]], clear if taut else 0.0
        most = room if 0.0 < room < radius else max(leg.b.radius for leg in legs)
        radius = most if 0.0 < most < radius else 0.75 * radius
    return None, 0.0


def _laid(legs, sleeve, clear):
    """(the points of the string along some legs, the distance that they keep, `clear` when that is no less)."""
    n = len(sleeve.gates)
    path, where = [sleeve.start], [(0, 0)]
    for come, go in zip(legs, legs[1:]):
        c = come.b
        for x, y in _bend(c, come.u, go.u, _laps(come, go, sleeve)):
            path.append((c.x + x, c.y + y))
            where.append((c.first, c.last + 1))
    path.append(sleeve.goal)
    where.append((n, n))
    for k, (a, b) in enumerate(zip(path, path[1:]) if sleeve.rings else ()):
        low, high = min(where[k][0], where[k + 1][0]), max(where[k][1], where[k + 1][1])
        for i in range(low, high + 1):
            for c, d in sleeve.walls[i] if i == low else sleeve.on[i]:
                clear = min(clear, _apart(a, b, c, d))
    return path, clear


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
