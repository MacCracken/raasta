"""The port's navmesh in space: mesh3d.rs. A point is three f32 values, Y up.

Everything of a polygon is taken from its first vertex, in f64. Two tests say whether it has a point: `over`, straight above or below it,
by exact signs on the ground plan; and `foot`, with the point's foot on its plane, which no exact sign of hisab's decides. There a number
that f64 cannot tell from 0 counts as 0, so that a foot on a side is never lost to both its polygons."""
from itertools import product
from math import inf, nan, sqrt

from .mesh import NavMesh, _pick, chance
from .plane import about, finite, holds
from .rules import EPSILON, M, PORT

NOISE = 2.0 ** -49                                              # what f64 may be off by, over the products a sign is made from
LEVEL = 4.0 * EPSILON                                           # of the largest coordinate: polygons that meet are as near as this to a point


# ── a polygon in space ──────────────────────────────────────────────────────────────────────────────────────────────

def minus(a, b, e):
    return e(a[0] - b[0]), e(a[1] - b[1]), e(a[2] - b[2])


def dot(a, b, e):
    return e(e(e(a[0] * b[0]) + e(a[1] * b[1])) + e(a[2] * b[2]))


def cross(a, b, e):
    """a × b, and for each number the size of the two products it is the difference of."""
    pairs = [(e(a[i] * b[j]), e(a[j] * b[i])) for i, j in ((1, 2), (2, 0), (0, 1))]
    return tuple(e(x - y) for x, y in pairs), tuple(abs(x) + abs(y) for x, y in pairs)


def size_of(a, e):
    return e(sqrt(dot(a, a, e)))


def newell(verts, rules=PORT):
    """(twice the area along the normal, the size of the products in each of its numbers)."""
    e, total, sizes = rules.e, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    if not rules.own_origin:
        for c, d in zip(verts, verts[1:] + verts[:1]):
            total = tuple(e(total[k] + e(e(c[i] - d[i]) * e(c[j] + d[j]))) for k, i, j in ((0, 1, 2), (1, 2, 0), (2, 0, 1)))
    else:
        for a, b in zip(verts[1:], verts[2:]):
            n, s = cross(minus(a, verts[0], e), minus(b, verts[0], e), e)
            total, sizes = tuple(e(x + y) for x, y in zip(total, n)), tuple(x + y for x, y in zip(sizes, s))
        if rules.folds_empty and sum(sizes) < inf and all(abs(x) <= NOISE * s for x, s in zip(total, sizes)):
            total = (0.0, 0.0, 0.0)                             # what rounding left of a ring that runs there and back
    return total, sizes


def normal(verts, rules=PORT):
    """The unit normal, not yet rounded: up for fewer than three vertices, 0 for a polygon without area."""
    if len(verts) < 3:
        return 0.0, 1.0, 0.0
    e, (n, _) = rules.e, newell(verts, rules)
    size = size_of(n, e)
    return tuple(e(c / size) for c in n) if 0.0 < size < inf else (0.0, 0.0, 0.0)


def middle(verts, rules=PORT):
    """The centroid as the first vertex and an offset from there, as `plane.middle` has it: of the triangles from the first vertex, each
    by its area as seen along the normal."""
    e, n = rules.e, len(verts)
    if not verts:
        return (0.0,) * 6
    o = verts[0] if rules.own_origin else (0.0, 0.0, 0.0)
    if rules.area_centroid and n > 2:
        along, total, out = newell(verts, rules)[0], 0.0, (0.0, 0.0, 0.0)
        for a, b in zip(verts[1:], verts[2:]):
            a, b = minus(a, verts[0], e), minus(b, verts[0], e)
            w = dot(cross(a, b, e)[0], along, e)
            total, out = e(total + w), tuple(e(s + e(w * e(x + y))) for s, x, y in zip(out, a, b))
        if total > 0.0:
            total = e(3.0 * total)
            return *o, *(e(e(c / total) + e(v - w)) for c, v, w in zip(out, verts[0], o))
    out = (0.0, 0.0, 0.0)
    for v in verts:
        out = tuple(e(s + d) for s, d in zip(out, minus(v, o, e)))
    return *o, *(e(c / n) for c in out)


def centroid(verts, rules=PORT):
    m = middle(verts, rules)
    return tuple(rules.e(a + b) for a, b in zip(m, m[3:]))


def between(a, b, e):
    return size_of([e(e(a[k] - b[k]) + e(a[k + 3] - b[k + 3])) for k in range(3)], e)


# ── where a point is to it ──────────────────────────────────────────────────────────────────────────────────────────

def over(verts, x, z, rules=PORT):
    """Where a point lies to the polygon as seen from above: 2 inside, 1 on its border, 0 outside. One with a corner that is not finite, if
    only its height, is nowhere."""
    if rules.finite_only and not finite(*verts):
        return 0
    return holds([(v[0], v[2]) for v in verts], (x, z), rules)


def foot(verts, p, rules=PORT):
    """Whether the foot of p on the polygon's plane is in it, or on its border."""
    if not finite(p) or rules.finite_only and not finite(*verts):
        return False
    n, sizes = newell(verts, rules)
    if n == (0.0, 0.0, 0.0):
        return False
    if not rules.foot_on_plane:
        return _dropped_1_1_0(verts, p, rules)
    if beyond(verts, p, n, sizes):
        return False
    for c, d in zip(verts, verts[1:] + verts[:1]):              # inside is to the left of every side, as the normal has their turn
        s, noise = beside(c, d, p, n, sizes)
        if s < -noise:
            return False
    return True


def beyond(verts, p, n, sizes):
    """Whether the foot of p is so far from the first vertex that it is on nothing: more than √2 times as far as the farthest one, with room
    for what rounding may have done to the normal. It costs a tenth of asking every side."""
    w = minus(p, verts[0], float)
    far = 0.0
    for v in verts[1:]:
        a = minus(v, verts[0], float)
        far = max(far, dot(a, a, float))
    long, off, size = dot(n, n, float), dot(w, n, float), sizes[0] + sizes[1] + sizes[2]
    return dot(w, w, float) * (long - 2.0 * NOISE * (size * size)) - off * off > 2.0 * far * long


def beside(c, d, p, n, sizes):
    """(how far p is to the left of a side as seen along the normal, times the lengths of both; what rounding may have done to it)."""
    s, parts = cross(minus(d, c, float), minus(p, c, float), float)
    x, y, z = (a * abs(m) + abs(k) * b for a, b, k, m in zip(parts, sizes, s, n))
    # The error of s times n, and of n times s. Of a needle both are far smaller than the products they are made from.
    return dot(s, n, float), NOISE * (x + y + z)


def _dropped_1_1_0(verts, p, rules):
    """1.1.0 drops the axis nearest the normal from the point as it stands, and not from its foot."""
    x, y, z = (abs(c) for c in normal(verts, rules))
    i, j = (1, 2) if x >= y and x >= z else (0, 2) if y >= z else (0, 1)
    return holds([(v[i], v[j]) for v in verts], (p[i], p[j]), rules) > 0


def plane_gap(verts, p, rules=PORT):
    """How far p is from the polygon's plane."""
    return rules.e(abs(dot(normal(verts, rules), minus(p, verts[0], rules.e), rules.e)))


def side_gap(verts, p):
    """How far p is from the nearest side."""
    least = inf
    for a, b in zip(verts, verts[1:] + verts[:1]):
        u, w = minus(b, a, float), minus(p, a, float)
        full = dot(u, u, float)
        t = min(max(dot(u, w, float) / full, 0.0), 1.0) if full > 0.0 else 0.0
        least = min(least, size_of([w[k] - t * u[k] for k in range(3)], float))
    return least


def height(verts, x, z, rules=PORT):
    """The height of the polygon's plane over (x, z); None for one that stands upright."""
    e, (nx, ny, nz) = rules.e, newell(verts, rules)[0] if rules.zero_tests else normal(verts, rules)
    if ny == 0.0 or not rules.zero_tests and abs(ny) < EPSILON:
        return None
    o = verts[0]
    return e(o[1] - e(e(e(nx * e(x - o[0])) + e(nz * e(z - o[2]))) / ny))


def placed(p, verts, rules=PORT, others=()):
    """An f64 point of a polygon as an f32 one that it has under it or a foot on: the nearest of the 27 about it, or else one that another
    polygon has; the nearest of all when there is none."""
    r = tuple(map(M.f32, p))

    def has(v, c):
        return over(v, c[0], c[2], rules) or foot(v, c, rules)
    if not rules.on_the_mesh or has(verts, r):
        return r
    def gap(c):
        x, y, z = minus(p, c, float)
        return x * x + y * y + z * z
    reach = max(abs(c) for v in (*verts, r) for c in v)
    near = sorted(product(*(about(c, reach, rules) for c in r)), key=lambda c: (gap(c), c))
    return next((c for some in ([verts], others) for c in near if any(has(v, c) for v in some)), r)


# ── the mesh ────────────────────────────────────────────────────────────────────────────────────────────────────────

class NavMesh3D(NavMesh):
    """Its polygons are `NavPoly`s with corners in space. Costs, neighbours and the search are the flat mesh's."""

    def near(self, p):
        """[(distance, polygon)] of those that have p over them or its foot on them, in the mesh's order."""
        rules, out = self.rules, []
        for i, poly in enumerate(self.polys):
            v = poly.vertices
            if foot(v, p, rules):
                out.append((plane_gap(v, p, rules), i))
            elif rules.stands_over and finite(p) and over(v, p[0], p[2], rules):
                out.append((side_gap(v, p), i))
        return out

    def find_poly_at(self, p):
        """The nearest of them; of equals the first."""
        found = min(self.near(p), default=None)
        return found and self.polys[found[1]].id

    def _ends(self, p, allowed=None, factor=None):
        """All that are as near as the nearest, but for the rounding of corners to f32."""
        found = self.near(p)
        if not found:
            return []
        least, k = min(found)
        if not self.rules.every_border:
            return [k]

        def reach(i):
            return max(abs(c) for v in (*self.polys[i].vertices, p) for c in v)
        out = [i for d, i in found if self.polys[i].id == i and d <= least + LEVEL * max(reach(i), reach(k))]
        return [i for i in out if self._weight(i, factor) < inf] or out

    def _middle(self, i):
        """None without corners, or with one that is not finite, so that no path leads there."""
        verts = self.polys[i].vertices
        return middle(verts, self.rules) if verts and finite(*verts) or not self.rules.finite_only else (nan,) * 6

    def _between(self, a, b):
        return between(a, b, self.rules.e)

    @staticmethod
    def _as_middle(p):
        return *p, 0.0, 0.0, 0.0

    def heights(self, x, z):
        """The heights of the ground over (x, z), in the mesh's order."""
        found = (height(p.vertices, x, z, self.rules) for p in self.polys if over(p.vertices, x, z, self.rules))
        return [h for h in found if h is not None]

    def sample_height(self, x, z):
        found = self.heights(x, z)
        return M.f32(found[0]) if found else None

    def snap_to_surface(self, p):
        """p at the height of the ground nearest its own; of equals the first."""
        if self.rules.finite_only and not finite(p):
            return None
        found = self.heights(p[0], p[2])
        return (p[0], M.f32(min(found, key=lambda h: self.rules.e(abs(h - p[1])))), p[2]) if found else None

    def random_point(self, pick, u, v):
        """A point of the mesh for three numbers of [0, 1): evenly spread over its area when they are. A polygon with a corner that is not
        finite has none."""
        rules, whole = self.rules, self._whole()
        if rules.chances_held:
            pick, u, v = (chance(r) for r in (pick, u, v))
        e, least = rules.e, 0.0 if rules.zero_tests else EPSILON

        def fan(verts):
            return [e(size_of(cross(minus(a, verts[0], e), minus(b, verts[0], e), e)[0], e) * 0.5) for a, b in zip(verts[1:], verts[2:])]

        def added(sizes):
            total = 0.0
            for s in sizes:
                total = e(total + s)
            return total

        def area(verts):
            return e(size_of(newell(verts, rules)[0], e) * 0.5) if rules.folds_empty else added(fan(verts))
        areas = [area(p.vertices) if p in whole else 0.0 for p in self.polys]
        total = added(areas)
        if not total > least:
            return None
        k, _ = _pick(areas, e(pick * total), e)
        verts, m = self.polys[k].vertices, 0
        if len(verts) > 3:
            sizes = fan(verts)
            if not areas[k] > least:
                return verts[0]
            target = e(u * added(sizes))
            m, before = _pick(sizes, target, e)
            u = min(max(e(e(target - before) / sizes[m]), 0.0), 1.0) if sizes[m] else 1.0
        if e(u + v) > 1.0:
            u, v = e(1.0 - u), e(1.0 - v)
        o, a, b = verts[0], verts[m + 1], verts[m + 2]
        at = tuple(e(e(o[c] + e(e(a[c] - o[c]) * u)) + e(e(b[c] - o[c]) * v)) for c in range(3))
        return placed(at, verts, rules, [p.vertices for p in self.polys])
