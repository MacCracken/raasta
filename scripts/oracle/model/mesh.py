"""The port's navmesh: triangulation and merging, the mesh, its searches, off-mesh links, carving, nearest points and rays.

The searches are one: `cheapest`, which `mesh3d`, `tiled` and `multilayer` share, and here `_search`, with what may be entered, a factor
on each cost, and links. A heap entry is (f, index), the lower first (ADR 008). A cost replaces another only when it is less. What an
agent's radius does is in `erode` and `pull`."""
from fractions import Fraction
from heapq import heappop, heappush
from math import inf, isnan, nan, prod

from .plane import (area2, as_middle, between, centroid, corner, cross, distance, finite, gap2, gap2_exact, holds, middle, nearer,
                    orient_sign, place_on_polygon, place_on_segment, placed, turn, winding, winding_at_lowest)
from .rules import EPSILON, M, PORT
from . import plane

TINY = 2.0 ** -1022                                             # the least normal f64


# ── triangulation ───────────────────────────────────────────────────────────────────────────────────────────────────

def triangulate(verts, rules=PORT):
    """Triangles as triples of indices, counter-clockwise, by cutting ears; [] for an outline on one line, or of fewer than three vertices
    that differ from the last. None is an outline that is refused (E19): with a vertex that is not finite, or one that touches or crosses itself
    and runs out of ears."""
    e = rules.e
    if rules.finite_only and not finite(*verts):
        return None
    if len(verts) < 3:
        return []

    def same(i, j):
        if rules.zero_tests:
            return verts[i] == verts[j]
        return gap2(verts[i], verts[j], e) <= e(1e-12)
    ring = []
    for i in range(len(verts)):
        if not ring or not same(ring[-1], i):
            ring.append(i)
    while len(ring) > 1 and same(ring[0], ring[-1]):
        ring.pop()
    if len(ring) < 3:
        return []
    way = winding_at_lowest([verts[i] for i in ring], rules)
    if way < 0:
        ring.reverse()
    elif way == 0 and rules.exact_signs:
        flat = all(orient_sign(verts[ring[0]], verts[ring[1]], verts[i]) == 0 for i in ring)
        return [] if flat or not rules.whole_outline else None
    if len(ring) == 3:                                          # `winding` has asked for its sign
        return [tuple(ring)]
    out, i, turns = [], 0, len(ring) ** 2
    while len(ring) > 3 and turns:
        turns -= 1
        ear = ring[i - 1], ring[i], ring[(i + 1) % len(ring)]
        if _is_ear(verts, ring, ear, rules):
            out.append(ear)
            del ring[i]
            if i >= len(ring):
                i = 0
        else:
            i = (i + 1) % len(ring)
    if rules.whole_outline and (len(ring) > 3 or corner(*(verts[i] for i in ring), rules) <= 0):
        return None
    if len(ring) == 3:
        out.append(tuple(ring))
    return out


def _is_ear(verts, ring, ear, rules):
    a, b, c = (verts[i] for i in ear)
    return corner(a, b, c, rules) > 0 and not any(_in_triangle(verts[i], a, b, c, rules) for i in ring if i not in ear)


def _in_triangle(p, a, b, c, rules):
    """Whether a counter-clockwise triangle holds p, its border included."""
    if rules.exact_signs:
        return turn(a, b, p, rules) >= 0 and turn(b, c, p, rules) >= 0 and turn(c, a, p, rules) >= 0
    e = rules.e
    (x0, y0), (x1, y1), (x2, y2) = ((e(q[0] - a[0]), e(q[1] - a[1])) for q in (c, b, p))

    def dot(ux, uy, vx, vy):
        return e(e(ux * vx) + e(uy * vy))
    d00, d01, d02, d11, d12 = dot(x0, y0, x0, y0), dot(x0, y0, x1, y1), dot(x0, y0, x2, y2), dot(x1, y1, x1, y1), dot(x1, y1, x2, y2)
    size = e(e(d00 * d11) - e(d01 * d01))
    if size == 0.0 or not rules.zero_tests and abs(size) < EPSILON:
        return False
    k = e(1.0 / size)
    u, v = e(e(e(d11 * d02) - e(d01 * d12)) * k), e(e(e(d00 * d12) - e(d01 * d02)) * k)
    return u >= 0.0 and v >= 0.0 and e(u + v) <= 1.0


def merge_convex(verts, triangles, rules=PORT):
    """Joins pairs that share an edge while the result is convex: the edges by ascending (lower, higher) index, from the start again
    after each. 1.1.0 walked them in the order of a hash map."""
    polys = [list(t) for t in triangles]
    owners = {}

    def edges(poly):
        return [(min(a, b), max(a, b)) for a, b in zip(poly, poly[1:] + poly[:1])]
    for k, poly in enumerate(polys):
        for edge in edges(poly):
            owners.setdefault(edge, []).append(k)
    again = True
    while again:
        again = False
        for edge in sorted(owners):
            if len(owners[edge]) != 2:
                continue
            a, b = owners[edge]
            if a == b or not (joined := _join(verts, polys[a], polys[b], edge, rules)):
                continue
            for k in (a, b):
                for old in edges(polys[k]):
                    owners[old] = [x for x in owners[old] if x != k]
            polys[a], polys[b], again = joined, None, True
            for new in edges(joined):
                owners.setdefault(new, []).append(a)
            break
    return [p for p in polys if p]


def _join(verts, one, two, edge, rules):
    """The polygon of two that share an edge, from the vertex after it in the first; None when it is not convex, or when the edge has no
    length: then they share a point, and no border."""
    if rules.once_round and verts[edge[0]] == verts[edge[1]]:
        return None
    def at(poly):
        return next(i for i in range(len(poly)) if tuple(sorted((poly[i], poly[(i + 1) % len(poly)]))) == edge)
    i, j = at(one), at(two)
    first = [one[(i + 2 + k) % len(one)] for k in range(len(one) - 1)]          # ends with the edge's first vertex
    second = [two[(j + 2 + k) % len(two)] for k in range(len(two) - 2)]         # the vertices off the edge
    out = first + second + [one[(i + 1) % len(one)]]
    return out if _is_convex(verts, out, rules) else None


def _is_convex(verts, poly, rules):
    """Whether every corner turns left or goes straight on, and the polygon goes round once: from edges that lead down, or level to the
    left, it comes to one that does not exactly once. A point that follows an equal one is passed over."""
    least, points = 0.0 if rules.zero_tests else -EPSILON, [verts[i] for i in poly]
    if rules.once_round:
        points = [p for k, p in enumerate(points) if p != points[k - 1]]
        up = [(a[1], a[0]) < (b[1], b[0]) for a, b in zip(points, points[1:] + points[:1])]
        if sum(up[k] and not up[k - 1] for k in range(len(up))) != 1:
            return False
    for k in range(len(points)):
        a, b, c = (points[(k + d) % len(points)] for d in range(3))
        s = corner(a, b, c, rules)
        if s < least:
            return False
        if s == 0 and rules.no_spikes and (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) < 0.0:
            return False
    return True


# ── the search ──────────────────────────────────────────────────────────────────────────────────────────────────────

def cheapest(first, out, ways, h, last, e):
    """The cheapest path from one of `first` to one of `out`, both {node: what the walk to it or from it costs}; None when there is none.
    `ways(i)` gives (node, cost) of what can be entered from i, and h(i) is no more than the rest of the way costs. `last` stands for the
    goal itself in the heap, and is greater than every node."""
    g, back, done, heap = {}, {}, set(), []
    for i, w in first.items():
        g[i] = w
        heappush(heap, (e(w + h(i)), i))
    best = inf
    while heap:
        f, i = heappop(heap)
        if i == last:
            return path_to(back, back[last])
        if i in out:
            total = e(g[i] + out[i])
            if total <= f:
                return path_to(back, i)
            if total < best:                                    # another end may still be cheaper: this one waits its turn
                best, back[last] = total, i
                heappush(heap, (total, last))
        if i in done:
            continue
        done.add(i)
        for j, cost in ways(i):
            total = e(g[i] + cost)
            if j not in done and total < g.get(j, inf):
                g[j], back[j] = total, i
                heappush(heap, (e(total + h(j)), j))
    return None


def path_to(back, i):
    path = [i]
    while i in back:
        i = back[i]
        path.append(i)
    return path[::-1]


def chance(r):
    """A number for a random point as one from 0 to 1. What is not above 0, a NaN and -0 among it, is 0."""
    return min(r, 1.0) if r > 0.0 else 0.0


# ── the mesh ────────────────────────────────────────────────────────────────────────────────────────────────────────

class NavPoly:
    def __init__(self, id, vertices, neighbors=(), cost=1.0, layer=0):
        self.id, self.vertices, self.neighbors, self.cost, self.layer = id, list(vertices), list(neighbors), cost, layer


class Link:
    """An off-mesh link as its registry holds it."""

    def __init__(self, id, start, end, start_poly, end_poly, cost, both, enabled=True):
        self.id, self.start, self.end, self.start_poly, self.end_poly = id, start, end, start_poly, end_poly
        self.cost, self.both, self.enabled = cost, both, enabled


class LinkRegistry:
    def __init__(self, rules=PORT):
        self.links, self.next_id, self.rules = [], 0, rules

    def add(self, start, end, start_poly, end_poly, cost, both):
        """The new link's id; None when its cost is NaN."""
        if isnan(cost):
            if self.rules.cost_checked:
                return None
            cost = 0.0
        self.links.append(Link(self.next_id, start, end, start_poly, end_poly, max(cost, 0.0), both))
        self.next_id = self.next_id + 1 & 2 ** 32 - 1            # as Rust's release build counts
        return self.links[-1].id

    def remove(self, id):
        """The last link takes the place of the one that goes."""
        for k, link in enumerate(self.links):
            if link.id == id:
                self.links[k] = self.links[-1]
                self.links.pop()
                return link
        return None

    def set_enabled(self, id, on):
        for link in self.links:
            if link.id == id:
                link.enabled = on

    def of_poly(self, id):
        return [k for k in self.links if k.enabled and (k.start_poly == id or k.both and k.end_poly == id)]


def _size2(verts, rules):
    """Twice the area of a polygon, by the fan of triangles from its first vertex. Of a ring that runs there and back rounding may leave a rest.
    So a sum near 0 is an area only when the triangles that have one all turn the same way."""
    size = abs(area2(verts, rules))
    if rules.folds_empty:
        wide, high = (max(c) - min(c) for c in zip(*verts))
        if 0.0 < size <= plane.ROOM * len(verts) * wide * high:
            turns = {orient_sign(verts[0], a, b) for a, b in zip(verts[1:], verts[2:])}
            if (1 in turns) == (-1 in turns):
                return 0.0
    return size


class NavMesh:
    def __init__(self, rules=PORT):
        self.polys, self.min_cost, self.rules = [], inf, rules

    @classmethod
    def bake(cls, outline, rules=PORT):
        mesh = cls(rules)
        parts = merge_convex(outline, triangulate(outline, rules) or [], rules)
        owners = {}
        for k, part in enumerate(parts):
            for a, b in zip(part, part[1:] + part[:1]):
                owners.setdefault((min(a, b), max(a, b)), []).append(k)
        beside = [set() for _ in parts]
        for who in owners.values():
            if len(who) == 2:
                beside[who[0]].add(who[1])
                beside[who[1]].add(who[0])
        for k, part in enumerate(parts):
            mesh.add_poly(NavPoly(k, [outline[i] for i in part], sorted(beside[k])))
        return mesh

    def add_poly(self, poly):
        if not isnan(poly.cost):
            self.min_cost = min(self.min_cost, poly.cost)
        self.polys.append(poly)

    def get(self, i):
        """A polygon by its id; None when no polygon has it at its own index."""
        return self.polys[i] if 0 <= i < len(self.polys) and self.polys[i].id == i else None

    def set_poly_cost(self, i, cost):
        poly = self.get(i)
        if poly is None or isnan(cost) and self.rules.cost_checked:
            return
        old, poly.cost = poly.cost, EPSILON if isnan(cost) else max(cost, EPSILON)
        if poly.cost < self.min_cost:
            self.min_cost = poly.cost
        elif old == self.min_cost and all(p.cost != old for p in self.polys):               # the last that held it has risen
            self.min_cost = min((p.cost for p in self.polys if not isnan(p.cost)), default=inf)

    # ── points ──

    def _whole(self):
        """The polygons whose corners are all finite. Another holds no point, and none is given on it."""
        return [q for q in self.polys if not self.rules.finite_only or finite(*q.vertices)]

    def find_poly_at(self, p):
        return next((q.id for q in self.polys if holds(q.vertices, p, self.rules)), None)

    def closest_point(self, p):
        """The point of the mesh nearest p, as an f32 point that the mesh holds; None for an empty mesh or a point that is not
        finite. The first of equals, by polygon and then by edge."""
        rules = self.rules
        if not self.polys or rules.finite_only and not finite(p):
            return None
        if self.find_poly_at(p) is not None:
            return p
        found = None
        for poly in self._whole():
            near = place_on_polygon(p, poly.vertices, rules)
            if near is None or not rules.finite_only and not distance(p, near.at, rules.e) < inf:
                continue
            if found is None or nearer(p, near, found[0], rules):
                found = near, poly.vertices
        if found is None:
            return None if rules.finite_only else p
        return placed(found[0].at, found[1], rules, [q.vertices for q in self.polys])

    def raycast(self, o, d):
        """The first point where a ray from o in the direction d meets an edge of a polygon; None when it meets none. An edge along
        the ray is met at its ends. The point is off by some 2^-52 of the edge's length, by more where the ray runs nearly along the edge; one
        that comes out behind o is o itself. That a ray crosses an edge is a sign in f64; on which hand of the edge o lies is an exact one."""
        if not self.rules.exact_signs:
            return self._raycast_1_1_0(o, d)
        if d == (0.0, 0.0) or not finite(o, d):
            return None
        best, found = inf, None
        for poly in self._whole():
            v = poly.vertices
            # Which side of the ray a vertex lies on is asked of the vertex, so that both its edges have the same answer.
            sides = [d[0] * (y - o[1]) - d[1] * (x - o[0]) for x, y in v]
            for k in range(len(v)):
                a, b, s, t, least = v[k], v[(k + 1) % len(v)], sides[k], sides[(k + 1) % len(v)], 0.0
                if s == 0.0:
                    hits = [a]
                elif s < 0.0 < t or t < 0.0 < s:
                    if orient_sign(a, b, o) * (t - s) <= 0.0:
                        continue                                # behind the ray, or it starts on the edge
                    w = s / (s - t)
                    hits = [(a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1]))]
                    if self.rules.near_walls:
                        if (d[0] * (b[1] - a[1]) - d[1] * (b[0] - a[0])) * (t - s) > 0.0:
                            least = TINY                        # the edge is ahead, though maybe by less than f64 can tell
                        elif self._along(o, d, hits[0]) <= 0.0:
                            hits = [a, b]                       # the ray leads away from the edge: s and t are rounding, and it runs along it
                else:
                    continue
                for hit in hits:
                    along = self._along(o, d, hit)
                    if along <= 0.0:
                        along, hit = least, o                   # nearer to an edge that is ahead than a point behind o is
                    if 0.0 < along < best:
                        best, found = along, hit
        return found and (M.f32(found[0]), M.f32(found[1]))

    @staticmethod
    def _along(o, d, p):
        return (p[0] - o[0]) * d[0] + (p[1] - o[1]) * d[1]

    def _raycast_1_1_0(self, o, d):
        e, least = self.rules.e, 0.0 if self.rules.zero_tests else EPSILON
        size = distance(d, (0.0, 0.0), e)
        if size < EPSILON and not self.rules.zero_tests or not size > 0.0:
            return None
        dx, dy = e(d[0] / size), e(d[1] / size)
        best = inf
        for poly in self.polys:
            v = poly.vertices
            for k in range(len(v)):
                (ax, ay), (bx, by) = v[k], v[(k + 1) % len(v)]
                ex, ey, fx, fy = e(bx - ax), e(by - ay), e(ax - o[0]), e(ay - o[1])
                slope = cross(dx, dy, ex, ey, e)
                if slope == 0.0 or abs(slope) < least:
                    continue
                t, u = e(cross(fx, fy, ex, ey, e) / slope), e(cross(fx, fy, dx, dy, e) / slope)
                if t > least and 0.0 <= u <= 1.0 and t < best:
                    best = t
        return None if best == inf else (M.f32(e(o[0] + e(dx * best))), M.f32(e(o[1] + e(dy * best))))

    def random_point(self, pick, u, v):
        """A point of the mesh for three numbers of [0, 1): evenly spread over its area when they are."""
        rules, whole = self.rules, self._whole()
        if rules.chances_held:
            pick, u, v = (chance(r) for r in (pick, u, v))
        e, least = rules.e, 0.0 if rules.zero_tests else EPSILON
        areas = [e(_size2(p.vertices, rules) * 0.5) if len(p.vertices) > 2 and p in whole else 0.0 for p in self.polys]
        total = 0.0
        for a in areas:
            total = e(total + a)
        if not total > least:
            return None
        k, _ = _pick(areas, e(pick * total), e)
        verts = self.polys[k].vertices
        return placed(self._in_polygon(verts, u, v, e, least), verts, rules, [q.vertices for q in self.polys])

    @staticmethod
    def _in_polygon(verts, u, v, e, least):
        ox, oy = verts[0]
        if len(verts) > 3:
            spokes = [(e(x - ox), e(y - oy)) for x, y in verts[1:]]
            fan = [e(abs(cross(*a, *b, e)) * 0.5) for a, b in zip(spokes, spokes[1:])]
            total = 0.0
            for a in fan:
                total = e(total + a)
            if not total > least:
                return verts[0]
            target = e(u * total)
            k, before = _pick(fan, target, e)
            u = min(max(e(e(target - before) / fan[k]), 0.0), 1.0) if fan[k] else 1.0
        else:
            k = 0
        (bx, by), (cx, cy) = verts[k + 1], verts[k + 2]
        if e(u + v) > 1.0:
            u, v = e(1.0 - u), e(1.0 - v)
        return (e(e(ox + e(e(bx - ox) * u)) + e(e(cx - ox) * v)), e(e(oy + e(e(by - oy) * u)) + e(e(cy - oy) * v)))

    # ── searches ──

    def _weight(self, i, factor):
        """What a unit of distance in polygon i costs: ∞ where it cannot be entered. Its own cost and the agent's factor count as 0 each when
        they are less, and one that is ∞ closes it whatever the other is."""
        cost = self.polys[i].cost
        if factor:
            own = (inf if isnan(c) else max(c, 0.0) for c in (cost, factor(i))) if self.rules.costs_apart else (cost, factor(i))
            cost = self.rules.e(prod(own))
        if self.rules.cost_checked:
            return inf if isnan(cost) else max(cost, 0.0)
        return max(0.0, cost) if factor else cost               # Rust's max takes a NaN for 0

    def holding(self, p, allowed=None):
        """[(polygon, 2 inside it or 1 on its border)] of those that hold p, up to the first that holds it inside."""
        out = []
        for i, poly in enumerate(self.polys):
            if allowed is None or allowed(poly):
                where = holds(poly.vertices, p, self.rules)
                if where and (poly.id == i or not self.rules.every_border):
                    out.append((i, where))
                if where == 2 or where and not self.rules.every_border:
                    break
        return out

    def _ends(self, p, allowed, factor):
        """The polygons a search may start or end in: those that hold p. Those of infinite cost only when there are no others."""
        out = [i for i, _ in self.holding(p, allowed)]
        return [i for i in out if self._weight(i, factor) < inf] or out if self.rules.every_border else out

    # A mesh in space has these three of its own.
    def _middle(self, i):
        """The middle of polygon i; none without corners, so that no path leads there, as none does to a corner that is not finite."""
        verts = self.polys[i].vertices
        return middle(verts, self.rules) if verts or not self.rules.finite_only else (nan,) * 4

    def _between(self, a, b):
        return between(a, b, self.rules.e)

    @staticmethod
    def _as_middle(p):
        return as_middle(p)

    def _walks(self, ends, p, at, factor=None):
        """{end: what the walk between p and its middle costs}. It decides between several, so that a single one needs none."""
        e, out = self.rules.e, {}
        for i in ends:
            w = self._weight(i, factor)
            out[i] = e(self._between(self._as_middle(p), at(i)) * w) if len(ends) > 1 and w < inf else 0.0
        return out

    def scale(self):
        return max(self.min_cost, 0.0) if self.min_cost < 1.0 else 1.0

    def _link_cost(self, link, a, b, factor):
        """What it costs to go from the middle of the link's first polygon to that of its other."""
        rules, e = self.rules, self.rules.e
        if not rules.walk_to_links:
            return link.cost
        there = e(between(a, as_middle(link.start), e) * self._weight(link.start_poly, factor))
        return e(e(there + max(link.cost, 0.0)) + e(between(as_middle(link.end), b, e) * self._weight(link.end_poly, factor)))

    def _search(self, start, goal, allowed=None, factor=None, least=1.0, links=None):
        """The path of polygon ids of least cost, from the middle of one to that of the next. `least` is a bound below every
        factor. Where start or goal lies on a border, the walk to the middle of each polygon it touches decides between them."""
        rules, e, n = self.rules, self.rules.e, len(self.polys)
        first, last = self._ends(start, allowed, factor), self._ends(goal, allowed, factor)
        if not first or not last:
            return None
        if not rules.every_border and self.polys[first[0]].id == self.polys[last[0]].id:
            return [self.polys[first[0]].id]                    # 1.1.0 compares ids before it looks a polygon up by one
        both = [i for i in first if i in last]
        if both:
            return [min(both, key=lambda i: (self._weight(i, factor), i))]
        if any(self.get(i) is None for i in (*first, *last)):
            return None
        middles = {}

        def at(i):
            if i not in middles:
                middles[i] = self._middle(i)
            return middles[i]

        scale = e(self.scale() * least)
        for link in links.links if links else ():
            if link.enabled and self.get(link.start_poly) and self.get(link.end_poly):
                a, b = at(link.start_poly), at(link.end_poly)
                far = self._between(a, b)
                if far > (0.0 if rules.zero_tests else EPSILON):
                    cost = self._link_cost(link, a, b, factor)
                    scale = min(scale, e(cost / far)) if cost == cost else scale
        scale, out = max(scale, 0.0), self._walks(last, goal, at, factor)

        def h(i):
            return min(e(e(self._between(at(i), at(k)) * scale) + w) for k, w in out.items())

        def ways(i):
            for j in self.polys[i].neighbors:
                if self.get(j) and (allowed is None or allowed(self.polys[j])):
                    yield j, e(self._between(at(i), at(j)) * self._weight(j, factor))
            for link in links.of_poly(i) if links else ():
                j = link.end_poly if link.start_poly == i else link.start_poly
                if self.get(j):
                    yield j, self._link_cost(link, at(link.start_poly), at(link.end_poly), factor)
        return cheapest(self._walks(first, start, at, factor), out, ways, h, n, e)

    def find_path(self, start, goal):
        return self._search(start, goal)

    def find_path_with_costs(self, start, goal, multipliers):
        """`multipliers`: {id: the agent's own factor}, or pairs of which the first for an id counts; 1 where none is given."""
        pairs = list(multipliers.items() if isinstance(multipliers, dict) else multipliers)
        least, first = min([1.0, *(m for _, m in pairs if not isnan(m))]), dict(reversed(pairs))
        return self._search(start, goal, factor=lambda i: first.get(self.polys[i].id, 1.0), least=max(least, 0.0))

    def find_path_with_links(self, start, goal, links):
        return self._search(start, goal, links=links)

    def find_path_filtered(self, start, goal, exclude=(), include_only=()):
        return self._search(start, goal, lambda p: p.id not in exclude and (not include_only or p.id in include_only))

    def find_path_carved(self, start, goal, carver):
        return self._search(start, goal, lambda p: p.id not in carver.blocked)

    def find_path_on_layers(self, start, goal, layers):
        return self._search(start, goal, lambda p: p.layer in layers)

    def find_path_partial(self, start, goal):
        """`find_path`, or else the cheapest path to the polygon nearest the goal: of equals the cheapest to reach, and of those
        the one that the search closes first: the lower index, unless it is reached only from the other by a step that costs nothing. A goal
        that is not finite is near to nothing: then the path stays where it starts. None only when no polygon holds the start."""
        rules, e = self.rules, self.rules.e
        first = self._ends(start, None, None)
        if not first:
            return None
        path = self._search(start, goal)
        if path:
            return path
        if any(self.get(i) is None for i in first):
            return None if rules.every_border else [self.polys[first[0]].id]
        middles = [self._middle(i) for i in range(len(self.polys))]
        far, aimed = {}, finite(goal) or not rules.finite_only

        def h(i):                                               # every polygon is visited, so only the order of a search needs it
            return 0.0 if rules.nearest_end else between(middles[i], as_middle(goal), e)
        g, back, done, heap = {}, {}, set(), []
        for i, w in self._walks(first, start, middles.__getitem__).items():
            g[i] = w
            heappush(heap, (e(w + h(i)), i))
        end = first[0]
        while heap:
            _, i = heappop(heap)
            if i in done:
                continue
            done.add(i)
            if aimed:
                far[i] = place_on_polygon(goal, self.polys[i].vertices, rules) if rules.nearest_end else h(i)
            if len(done) == 1 or aimed and (nearer(goal, far[i], far[end], rules) if rules.nearest_end else far[i] < far[end]):
                end = i
            for j in self.polys[i].neighbors:
                if self.get(j) and j not in done:
                    cost = between(middles[i], middles[j], e)
                    if rules.partial_charged:
                        cost = e(cost * self._weight(j, None))
                    if e(g[i] + cost) < g.get(j, inf):
                        g[j], back[j] = e(g[i] + cost), i
                        heappush(heap, (e(g[j] + h(j)), j))
        return path_to(back, end)


def _pick(sizes, target, e):
    """(the first index whose running sum reaches the target, the sum before it), skipping sizes of 0; the last one of some size
    when rounding leaves the target past them all."""
    total, last = 0.0, (0, 0.0)
    for k, a in enumerate(sizes):
        if a > 0.0:
            last = k, total
            total = e(total + a)
            if total >= target:
                break
    return last


# ── carving ─────────────────────────────────────────────────────────────────────────────────────────────────────────

class ObstacleCarver:
    """Obstacles, as (id, shape): ("circle", centre, radius) or ("rect", lo, hi). `blocked` holds the ids of the polygons they overlap.
    Ids are u32s, and begin again after the last."""

    def __init__(self, rules=PORT):
        self.blocked, self.obstacles, self.next_id, self.rules = [], [], 0, rules

    def add(self, mesh, shape):
        id = self.next_id
        self.obstacles.append((id, shape))
        self.next_id = (id + 1) % 2 ** 32
        self._mark(mesh)
        return id

    def remove(self, mesh, id):
        left = [o for o in self.obstacles if o[0] != id]        # a document can hold an id more than once
        if len(left) == len(self.obstacles):
            return False
        self.obstacles = left
        self._mark(mesh)
        return True

    def clear(self):
        self.blocked, self.obstacles = [], []

    def _mark(self, mesh):
        self.blocked = [p.id for p in mesh.polys if any(self.blocks(s, p.vertices) for _, s in self.obstacles)]

    def blocks(self, shape, verts):
        """Whether a point of the polygon lies inside the obstacle, and not only on its border: whether the two share ground, when the
        polygon has any. One with a corner that is not finite is nowhere."""
        rules, (kind, a, b) = self.rules, shape
        e = rules.e
        if not rules.overlap_blocks:
            x, y = centroid(verts, rules)
            if kind == "circle":
                return gap2(a, (x, y), e) <= e(b * b)
            return a[0] <= x <= b[0] and a[1] <= y <= b[1]
        if not verts or not finite(*verts):
            return False
        if kind == "circle":
            if not (b > 0.0 and finite(a)):
                return False
            if holds(verts, a, rules) or b == inf:
                return True
            if not rules.exact_places:
                return gap2(a, place_on_polygon(a, verts, rules).at, e) < e(b * b)
            return any(gap2_exact(a, place_on_segment(a, u, v)) < Fraction(b) ** 2 for u, v in zip(verts, verts[1:] + verts[:1]))
        return _box_blocks(a, b, verts, rules)


def _box_blocks(lo, hi, verts, rules):
    """The polygon's own bounds must lie in the box in part; an upright or a level line, or a point, then does. For any other the box is
    cut to these bounds, so that no coordinate is infinite, and an edge of the polygon must part the two, or they overlap."""
    if not (lo[0] < hi[0] and lo[1] < hi[1]):
        return False
    least, most = (tuple(f(v[k] for v in verts) for k in (0, 1)) for f in (min, max))
    if not all(lo[k] < most[k] and least[k] < hi[k] for k in (0, 1)):
        return False
    if least[0] == most[0] or least[1] == most[1]:
        return True
    lo, hi = tuple(map(max, lo, least)), tuple(map(min, hi, most))
    way = winding(verts, rules)
    corners = [lo, (hi[0], lo[1]), hi, (lo[0], hi[1])]
    for a, b in zip(verts, verts[1:] + verts[:1]):
        if a != b:
            sides = [turn(a, b, c, rules) for c in corners]
            if way >= 0 and all(s <= 0 for s in sides) or way <= 0 and all(s >= 0 for s in sides):
                return False
    return True
