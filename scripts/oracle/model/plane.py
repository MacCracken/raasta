"""Plane geometry as the port computes it: signs, areas, centroids, membership, borders and nearest points.

A point is a pair of f32 values. A sign that decides structure is exact, by hisab's orient2d_sign; every other formula runs in f64
on coordinates moved to a vertex, and nothing is rounded to f32 before it is stored or returned."""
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
    """Above 0 for a simple polygon that runs counter-clockwise, below 0 for clockwise, 0 without area: the turn at its lowest
    vertex (least x, then least y), where a simple polygon cannot be reflex or straight."""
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


def nearer(p, a, b, rules=PORT):
    """Whether a lies nearer to p than b. The squares of the two distances are not compared but subtracted, as (a − b)·(2p − a − b):
    seen from far away they are the same f64 for every point of a mesh."""
    if not rules.f64:
        return distance(p, a, rules.e) < distance(p, b, rules.e)
    return (a[0] - b[0]) * ((p[0] - a[0]) + (p[0] - b[0])) + (a[1] - b[1]) * ((p[1] - a[1]) + (p[1] - b[1])) > 0.0


def nearest_on_polygon(p, verts, rules=PORT):
    """The point of a convex polygon nearest p, in f64: p itself inside it, and of equals the first edge's. None without vertices."""
    if holds(verts, p, rules):
        return p
    best = None
    for a, b in zip(verts, verts[1:] + verts[:1]):
        near = nearest_on_segment(p, a, b, rules)
        if best is None or nearer(p, near, best, rules):
            best = near
    return best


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
    part them, or by `near`, and must then meet over more than that. It is the shorter one's ends that are measured, from the line of
    the longer: the line through two rounded vertices close to each other leads anywhere."""
    part = _overlap(a0, a1, b0, b1, rules, near) if rules.exact_border else _overlap_1_1_0(a0, a1, b0, b1, rules)
    return part and part[:2]


def border_slack(points):
    """How far apart the borders of polygons with these vertices may be and still count as one."""
    return max(NEAR, 2.0 * EPSILON * max((abs(c) for p in points for c in p), default=0.0))


def _overlap(a0, a1, b0, b1, rules, near):
    """The same, and whether the two are exactly collinear."""
    e = rules.e
    if a0 == a1 or b0 == b1 or not finite(a0, a1, b0, b1):
        return None
    dx, dy, slack = e(a1[0] - a0[0]), e(a1[1] - a0[1]), 0.0
    exact = turn(a0, a1, b0, rules) == 0 and turn(a0, a1, b1, rules) == 0
    if not exact:
        far, size, off, ends = a0, distance(a0, a1, e), 0.0, (b0, b1)
        if distance(b0, b1, e) > size:
            dx, dy, far, size, ends = e(b1[0] - b0[0]), e(b1[1] - b0[1]), b0, distance(b0, b1, e), (a0, a1)
        for p in ends:
            off = max(off, abs(e(cross(dx, dy, e(p[0] - far[0]), e(p[1] - far[1]), e) / size)))
        slack = 2.0 * EPSILON * max(abs(c) for p in (a0, a1, b0, b1) for c in p) if rules.far_border else 0.0
        if off > slack:
            slack = near
        if off > slack:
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
    return first, last, exact


def border_parts(one, two, rules=PORT, near=NEAR, ways=None):
    """[(edge of the first, first, last)] of the border of two convex polygons that lie beside each other. Their edges run against
    each other there, when both are wound the same way; `ways` says how, where that is known. Two needles can seem to meet on both sides:
    then the border is where they meet exactly, or else where they meet longest."""
    way, other = ways or (winding(one, rules), winding(two, rules))
    found = []
    for k, (a0, a1) in enumerate(zip(one, one[1:] + one[:1])):
        for b0, b1 in zip(two, two[1:] + two[:1]):
            along = (a1[0] - a0[0]) * (b1[0] - b0[0]) + (a1[1] - a0[1]) * (b1[1] - b0[1])
            if other and way and (along > 0) == ((way > 0) == (other > 0)):
                continue                                        # side by side, not face to face
            part = _overlap(a0, a1, b0, b1, rules, near)
            if part:
                found.append((k, *part))
    if not found:
        return []
    _, u, v, _ = max(found, key=lambda f: (f[3], gap2(f[1], f[2], rules.e)))
    return [(k, p, q) for k, p, q, _ in found if (v[0] - u[0]) * (q[0] - p[0]) + (v[1] - u[1]) * (q[1] - p[1]) > 0.0]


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
