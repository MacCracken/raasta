"""Plane geometry as the port computes it: signs, areas, centroids, membership, borders and nearest points.

A point is a pair of f32 values. A sign that decides structure is exact, by hisab's orient2d_sign, and so is which of two places is nearer
to a point; every other formula runs in f64 on coordinates moved to a vertex, and nothing is rounded to f32 before it is stored or
returned."""
from collections import namedtuple
from fractions import Fraction
from math import inf, isfinite, sqrt

from .rules import EPSILON, M, PORT

NEAR = 1e-4                                                     # world units within which two edges count as collinear


def orient_sign(a, b, c):
    """1 when c lies left of a → b, −1 when right, 0 when on that line. The points must be finite."""
    left, right = (b[0] - a[0]) * (c[1] - a[1]), (c[0] - a[0]) * (b[1] - a[1])
    det = left - right
    if abs(det) > 2.0 ** -50 * (abs(left) + abs(right)) + 2.0 ** -1022:     # the last for products that lose digits below f64's range
        return 1 if det > 0 else -1
    (ax, ay), (bx, by), (cx, cy) = ((Fraction(x), Fraction(y)) for x, y in (a, b, c))
    det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
    return (det > 0) - (det < 0)


def finite(*points):
    return all(isfinite(c) for p in points for c in p)


def cross(ux, uy, vx, vy, e):
    return e(e(ux * vy) - e(uy * vx))


def turn(a, b, c, rules=PORT):
    """A number with the sign of the turn from a → b to a → c: above 0 to the left."""
    if rules.exact_signs:
        return orient_sign(a, b, c)
    e = rules.e
    return cross(e(b[0] - a[0]), e(b[1] - a[1]), e(c[0] - a[0]), e(c[1] - a[1]), e)


def corner(a, b, c, rules=PORT):
    """The same turn as 1.1.0 takes it at a corner: from a → b to b → c."""
    if rules.exact_signs:
        return orient_sign(a, b, c)
    e = rules.e
    return cross(e(b[0] - a[0]), e(b[1] - a[1]), e(c[0] - b[0]), e(c[1] - b[1]), e)


def distance(a, b, e):
    dx, dy = e(a[0] - b[0]), e(a[1] - b[1])
    return e(sqrt(e(e(dx * dx) + e(dy * dy))))


def area2(verts, rules=PORT):
    """Twice the signed area: a fan from the first vertex."""
    e, total, n = rules.e, 0.0, len(verts)
    if not rules.own_origin:
        for k in range(n):
            (ax, ay), (bx, by) = verts[k], verts[(k + 1) % n]
            total = e(total + cross(ax, ay, bx, by, e))
        return total
    ox, oy = verts[0] if verts else (0.0, 0.0)
    for (ax, ay), (bx, by) in zip(verts[1:], verts[2:]):
        total = e(total + cross(e(ax - ox), e(ay - oy), e(bx - ox), e(by - oy), e))
    return total


def winding(verts, rules=PORT):
    """Above 0 for a polygon that runs counter-clockwise, below 0 for clockwise, 0 without area: the sign of its area, and where rounding could
    turn that, the turn at its lowest vertex. For a polygon that does not cross itself the two are the same. One whose vertices are off by a
    step of f32 can cross itself at a thin end, and there its lowest vertex can lie."""
    if not (rules.exact_signs and rules.own_origin):
        return area2(verts, rules)
    if len(verts) < 3 or not finite(*verts):
        return 0
    (ox, oy), total, size = verts[0], 0.0, 0.0
    for (ax, ay), (bx, by) in zip(verts[1:], verts[2:]):
        left, right = (ax - ox) * (by - oy), (ay - oy) * (bx - ox)
        total, size = total + (left - right), size + (abs(left) + abs(right))
    if abs(total) > size * (len(verts) * 2.0 ** -50):
        return 1 if total > 0.0 else -1
    return winding_at_lowest(verts, rules)


def winding_at_lowest(verts, rules=PORT):
    """The same for a simple polygon alone: the turn at its lowest vertex (least x, then least y), where it cannot be reflex or straight."""
    if not (rules.exact_signs and rules.own_origin):
        return area2(verts, rules)
    if len(verts) < 3 or not finite(*verts):
        return 0
    k, n = min(range(len(verts)), key=lambda i: verts[i]), len(verts)
    before = next((verts[k - d] for d in range(1, n) if verts[k - d] != verts[k]), None)
    after = next((verts[(k + d) % n] for d in range(1, n) if verts[(k + d) % n] != verts[k]), None)
    return 0 if before is None else orient_sign(before, verts[k], after)


def middle(verts, rules=PORT):
    """The centroid as (x, y, dx, dy): the first vertex, and from there in f64. So the distance of two of them does not depend on how
    far away they lie. It is that of the area, or of the vertices when there is no area; 0 without vertices."""
    e, n = rules.e, len(verts)
    if not verts:
        return 0.0, 0.0, 0.0, 0.0
    ox, oy = verts[0] if rules.own_origin else (0.0, 0.0)
    if rules.area_centroid:
        total = x = y = 0.0
        for k in range(n):
            (ax, ay), (bx, by) = verts[k], verts[(k + 1) % n]
            ax, ay, bx, by = e(ax - ox), e(ay - oy), e(bx - ox), e(by - oy)
            w = cross(ax, ay, bx, by, e)
            total, x, y = e(total + w), e(x + e(w * e(ax + bx))), e(y + e(w * e(ay + by)))
        if total != 0.0:
            total = e(3.0 * total)
            return ox, oy, e(x / total), e(y / total)
    x = y = 0.0
    for vx, vy in verts:
        x, y = e(x + e(vx - ox)), e(y + e(vy - oy))
    return ox, oy, e(x / n), e(y / n)


def centroid(verts, rules=PORT):
    """The centroid as a point, not yet rounded to f32."""
    ox, oy, dx, dy = middle(verts, rules)
    return rules.e(ox + dx), rules.e(oy + dy)


def as_middle(p):
    return p[0], p[1], 0.0, 0.0


def between(a, b, e):
    """The distance of two middles."""
    dx, dy = e(e(a[0] - b[0]) + e(a[2] - b[2])), e(e(a[1] - b[1]) + e(a[3] - b[3]))
    return e(sqrt(e(e(dx * dx) + e(dy * dy))))


def holds(verts, p, rules=PORT):
    """Where a point lies to a convex polygon of either winding: 2 inside it, 1 on its border, 0 outside. A polygon without area
    holds nothing."""
    if len(verts) < 3 or not finite(p) or rules.exact_signs and not finite(*verts):
        return 0
    left = right = level = False
    prev = verts[-1]
    for curr in verts:
        s = turn(prev, curr, p, rules)
        if s > 0:
            left = True
        elif s < 0:
            right = True
        elif prev != curr:
            level = True
        if left and right:
            return 0
        prev = curr
    return (1 if level else 2) if left or right else 0


def nearest_on_segment(p, a, b, rules=PORT):
    """The point of a segment nearest p, in f64; one of its ends exactly, where that is nearest."""
    e = rules.e
    ux, uy = e(b[0] - a[0]), e(b[1] - a[1])
    full = e(e(ux * ux) + e(uy * uy))
    if full == 0.0 or not rules.zero_tests and full < EPSILON:
        return a
    t = e(e(e(e(p[0] - a[0]) * ux) + e(e(p[1] - a[1]) * uy)) / full)
    if t <= 0.0:
        return a
    if t >= 1.0 and rules.f64:
        return b
    t = min(t, 1.0)
    return e(a[0] + e(ux * t)), e(a[1] + e(uy * t))


def gap2(p, q, e):
    """The square of a distance."""
    dx, dy = e(p[0] - q[0]), e(p[1] - q[1])
    return e(e(dx * dx) + e(dy * dy))


Place = namedtuple("Place", "at a b")
Place.__doc__ = """Where a segment is nearest to a point: the place in f64, and the segment from a to b that it lies on, whose ends are one where
it is an end exactly, or the point itself."""


def place_on_segment(p, a, b, rules=PORT):
    """Where a segment of f32 ends is nearest to p, an f32 point too. Which end that is, or that it is neither, is told exactly; and so is how
    far along it lies, where f64 cannot tell that to a 2⁻³⁰th of the segment, as from a million times its length away."""
    if not (rules.exact_places and (rules.finite_only or finite(p, a, b))):
        return Place(nearest_on_segment(p, a, b, rules), a, b)
    ux, uy = b[0] - a[0], b[1] - a[1]
    x, y, full = (p[0] - a[0]) * ux, (p[1] - a[1]) * uy, ux * ux + uy * uy
    along, room = x + y, 2.0 ** -50 * (abs(x) + abs(y) + full)
    if along < -room:
        return Place(a, a, a)
    if along > full + room:
        return Place(b, b, b)
    if not (room < along < full - room and room <= 2.0 ** -30 * full):
        (px, py), (ax, ay), (bx, by) = ((Fraction(x), Fraction(y)) for x, y in (p, a, b))
        exact, whole = (px - ax) * (bx - ax) + (py - ay) * (by - ay), (bx - ax) ** 2 + (by - ay) ** 2
        if exact <= 0 or exact >= whole:
            return Place(*[a if exact <= 0 else b] * 3)
        along = float(exact)
    t = along / full
    return Place((a[0] + ux * t, a[1] + uy * t) if t < 1.0 else b, a, b)


def gap2_exact(p, place):
    """The square of the distance from p to a place, exactly: to the line it lies on, or to an end."""
    (px, py), (ax, ay), (bx, by) = ((Fraction(x), Fraction(y)) for x, y in (p, place.a, place.b))
    if place.a == place.b:
        return (px - ax) ** 2 + (py - ay) ** 2
    return ((bx - ax) * (py - ay) - (by - ay) * (px - ax)) ** 2 / ((bx - ax) ** 2 + (by - ay) ** 2)


def nearer(p, one, two, rules=PORT):
    """Whether the first of two places is nearer to p than the second, exactly. In f64 the squares of the distances are not compared but
    subtracted, as (a − b)·(2p − a − b): seen from far away they are the same f64 for every point of a mesh. What that cannot tell for sure
    is worked out in fractions."""
    a, b = one.at, two.at
    if not rules.f64:
        return distance(p, a, rules.e) < distance(p, b, rules.e)
    x, y = a[0] - b[0], a[1] - b[1]
    less = x * ((p[0] - a[0]) + (p[0] - b[0])) + y * ((p[1] - a[1]) + (p[1] - b[1]))
    if not (rules.exact_places and (rules.finite_only or finite(p, *one, *two))):
        return less > 0.0
    size = sum(abs(c) for u, v in (one[1:], two[1:]) if u != v for c in (*u, v[0] - u[0], v[1] - u[1]))
    wide = sum(abs(p[k] - q[k]) for q in (a, b) for k in (0, 1))
    if abs(less) > 2.0 ** -48 * (abs(x) + abs(y) + size) * (wide + 2.0 ** -48 * size):
        return less > 0.0
    return gap2_exact(p, one) < gap2_exact(p, two)


def place_on_polygon(p, verts, rules=PORT):
    """The Place of a convex polygon that is nearest to p: p itself inside it, and of equals the first edge's. None without vertices."""
    if holds(verts, p, rules):
        return Place(p, p, p)
    best = None
    for a, b in zip(verts, verts[1:] + verts[:1]):
        near = place_on_segment(p, a, b, rules)
        if best is None or nearer(p, near, best, rules):
            best = near
    return best


def nearest_on_polygon(p, verts, rules=PORT):
    """The same as a point, in f64."""
    place = place_on_polygon(p, verts, rules)
    return place and place.at


# ── rounding a point that lies on a polygon ─────────────────────────────────────────────────────────────────────────

def next32(x, up):
    """The f32 beside x."""
    if x == 0.0:
        return M.from_bits32(1) if up else -M.from_bits32(1)
    b = M.bits32(x)
    return M.from_bits32(b + 1 if (x > 0) == up else b - 1)


ROOM = 2.0 ** -46


def about(x, reach, rules=PORT):
    """An f32 number between the two beside it. Those are no nearer than what f64 may be off by for numbers up to `reach`: near zero the
    next f32 numbers are, and a point that rounding took across a side at zero would not come back with them."""
    out = []
    for up in (False, True):
        c = next32(x, up)
        if rules.noise_room and abs(c - x) < ROOM * reach:
            c = M.f32(x + (1.0 if up else -1.0) * (ROOM * reach))
        out.append(c)
    return out[0], x, out[1]


def placed(p, verts, rules=PORT, others=()):
    """An f64 point of a polygon as an f32 one: the nearest of the nine about it that the polygon holds, or else that one of the
    others does; the nearest of all when none is held, as at the tip of a needle."""
    r = M.f32(p[0]), M.f32(p[1])
    if not rules.on_the_mesh or holds(verts, r, rules):
        return r
    reach = max(abs(c) for v in verts for c in v)
    near = [(x, y) for y in about(r[1], reach, rules) for x in about(r[0], reach, rules)]
    near = sorted(near, key=lambda q: gap2(p, q, float))
    return next((q for some in ([verts], others) for q in near if any(holds(v, q, rules) for v in some)), r)


# ── borders ─────────────────────────────────────────────────────────────────────────────────────────────────────────

def edge_overlap(a0, a1, b0, b1, rules=PORT, near=NEAR):
    """The part of a0 → a1 that b0–b1 lies along, as (first, last) in a's direction; None when they do not lie along each other over
    some length. Exactly collinear edges meet over any length. Others may be apart by as much as rounding their vertices to f32 can
    part them, or by `near`, and must then meet over more than that; when it is `near`, measured along the longer one, for the ends of the
    part can then be much farther apart than it is long. It is the shorter one's ends that are measured, from the line of the longer: the line
    through two rounded vertices close to each other leads anywhere."""
    part = _overlap(a0, a1, b0, b1, rules, near) if rules.exact_border else _overlap_1_1_0(a0, a1, b0, b1, rules)
    return part and part[:2]


def border_slack(points):
    """How far apart the borders of polygons with these vertices may be and still count as one."""
    return max(NEAR, 2.0 * EPSILON * max((abs(c) for p in points for c in p), default=0.0))


def _overlap(a0, a1, b0, b1, rules, near):
    """The same, and whether the two are exactly collinear, and how far apart they are: the shorter one's ends from the line of the longer."""
    e, off = rules.e, 0.0
    if a0 == a1 or b0 == b1 or not finite(a0, a1, b0, b1):
        return None
    dx, dy, slack = e(a1[0] - a0[0]), e(a1[1] - a0[1]), 0.0
    exact = turn(a0, a1, b0, rules) == 0 and turn(a0, a1, b1, rules) == 0
    if not exact:
        far, size, ends = a0, distance(a0, a1, e), (b0, b1)
        if distance(b0, b1, e) > size:
            dx, dy, far, size, ends = e(b1[0] - b0[0]), e(b1[1] - b0[1]), b0, distance(b0, b1, e), (a0, a1)
        for p in ends:
            off = max(off, abs(e(cross(dx, dy, e(p[0] - far[0]), e(p[1] - far[1]), e) / size)))
        slack = 2.0 * EPSILON * max(abs(c) for p in (a0, a1, b0, b1) for c in p) if rules.far_border else 0.0
        if off > slack:
            slack = near
            at = [e(e(e(p[0] - far[0]) * dx) + e(e(p[1] - far[1]) * dy)) for p in ends]    # along the longer one, times its length
            if off > slack or e(min(max(at), e(e(dx * dx) + e(dy * dy))) - max(min(at), 0.0)) <= e(slack * size):
                return None
    axis = 0 if abs(dx) >= abs(dy) else 1                       # the order along a line is that of one coordinate, which is exact
    up = 1.0 if a1[axis] > a0[axis] else -1.0

    def along(p):
        return p[axis] * up
    if along(b0) > along(b1):
        b0, b1 = b1, b0
    first = b0 if along(b0) > along(a0) else a0
    last = b1 if along(b1) < along(a1) else a1
    if along(first) >= along(last) or slack and distance(first, last, e) <= slack:
        return None
    return first, last, exact, off


def edge_gap(a0, a1, b0, b1, rules=PORT):
    """How far apart two edges are: the ends of the shorter one from the line of the longer, as `edge_overlap` measures them."""
    e, ends = rules.e, (b0, b1)
    if distance(b0, b1, e) > distance(a0, a1, e):
        a0, a1, ends = b0, b1, (a0, a1)
    dx, dy, size = e(a1[0] - a0[0]), e(a1[1] - a0[1]), distance(a0, a1, e)
    return max(abs(e(cross(dx, dy, e(p[0] - a0[0]), e(p[1] - a0[1]), e) / size)) for p in ends)


def border_gap(one, two, rules=PORT):
    """The least that the sides of two convex polygons may be apart for them to have a border: how far apart they are where they come nearest
    to each other over more than that. Infinite where they never do."""
    turned, gap = (winding(one, rules) > 0) != (winding(two, rules) > 0), inf
    for a0, a1 in zip(one, one[1:] + one[:1]):
        for b0, b1 in zip(two, two[1:] + two[:1]):
            along = (a1[0] - a0[0]) * (b1[0] - b0[0]) + (a1[1] - a0[1]) * (b1[1] - b0[1])
            if a0 != a1 and b0 != b1 and (along > 0) == turned and (off := edge_gap(a0, a1, b0, b1, rules)) < gap and edge_overlap(a0, a1, b0, b1, rules, off):
                gap = off
    return gap


def border_parts(one, two, rules=PORT, near=NEAR, ways=None):
    """[(edge of the first, first, last)] of the border of two convex polygons that lie beside each other. Their edges run against
    each other there, when both are wound the same way; `ways` says how, where that is known. Two needles can seem to meet on both sides:
    then the border is where they meet exactly, or else where they meet longest and each is on its own side. Where only their tips cross, over
    a few steps of f32, it is both sides: which is whose is rounding there, and a wall would stand on the other."""
    return [(k, p, q) for k, _, p, q, _ in border_edges(one, two, rules, near, ways)]


def _across(ring, p, q):
    """How far to the left of the middle between p and q a convex polygon lies on the line square to p → q there: the sum of its two ends,
    times the length of p → q."""
    ux, uy, total = q[0] - p[0], q[1] - p[1], 0.0
    x, y = p[0] + ux * 0.5, p[1] + uy * 0.5
    for a, b in zip(ring, ring[1:] + ring[:1]):
        s, t = (a[0] - x) * ux + (a[1] - y) * uy, (b[0] - x) * ux + (b[1] - y) * uy
        if (s < 0.0) != (t < 0.0):
            w = s / (s - t)
            total += ux * (a[1] - y + w * (b[1] - a[1])) - uy * (a[0] - x + w * (b[0] - a[0]))
    return total


def border_edges(one, two, rules=PORT, near=NEAR, ways=None):
    """The same with the edge of the second one, and how far apart the two edges are: [(edge of the first, of the second, first, last, apart)]."""
    way, other = ways or (winding(one, rules), winding(two, rules))
    found = []
    for k, (a0, a1) in enumerate(zip(one, one[1:] + one[:1])):
        for j, (b0, b1) in enumerate(zip(two, two[1:] + two[:1])):
            along = (a1[0] - a0[0]) * (b1[0] - b0[0]) + (a1[1] - a0[1]) * (b1[1] - b0[1])
            if other and way and (along > 0) == ((way > 0) == (other > 0)):
                continue                                        # side by side, not face to face
            part = _overlap(a0, a1, b0, b1, rules, near)
            if part:
                found.append((k, j, *part))
    if not found:
        return []

    def size(f):
        return f[4], gap2(f[2], f[3], rules.e)

    def on(f):
        """Whether a part runs the way of the best one. All count where none is the best."""
        if best is None:
            return True
        (a, b), (c, d) = best[2:4], f[2:4]
        return (b[0] - a[0]) * (d[0] - c[0]) + (b[1] - a[1]) * (d[1] - c[1]) > 0.0
    best = max(found, key=size)
    back = [f for f in found if not on(f)]
    few = 8.0 * EPSILON * max(abs(c) for p in best[2:4] for c in p)     # as f32 has them: near the origin borders may be farther apart
    if back and not best[4] and all(gap2(best[2], p, float) <= few * few for f in found for p in f[2:4]):
        best = None
    elif back and not best[4] and way and other:                # a polygon that runs counter-clockwise has the other one on its right there
        left = _across(one, *best[2:4]) - _across(two, *best[2:4])
        if (left if way > 0 else -left) < 0.0:
            best = max(back, key=size)
    return [(*f[:4], f[5]) for f in found if on(f)]


def _overlap_1_1_0(a0, a1, b0, b1, rules):
    e, slack = rules.e, rules.e(NEAR)
    slack = max(slack, e(EPSILON * max(abs(c) for p in (a0, a1, b0, b1) for c in p))) if rules.far_border else slack
    ex, ey = e(a1[0] - a0[0]), e(a1[1] - a0[1])
    size = e(sqrt(e(e(ex * ex) + e(ey * ey))))
    if size < slack:
        return None
    dx, dy = e(ex / size), e(ey / size)
    ts = []
    for b in (b0, b1):
        bx, by = e(b[0] - a0[0]), e(b[1] - a0[1])
        if abs(cross(dx, dy, bx, by, e)) > slack:
            return None
        ts.append(e(e(dx * bx) + e(dy * by)))
    lo, hi = max(min(ts), 0.0), min(max(ts), size)
    if e(hi - lo) <= slack:
        return None
    return tuple((M.f32(e(a0[0] + e(dx * t))), M.f32(e(a0[1] + e(dy * t)))) for t in (lo, hi))
