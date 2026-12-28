"""The port's outlines of impetus's colliders (ADR 010, src/physics.cyr): what a collider, moved and turned with its body, takes from the ground of
an agent who is between two heights.

All is f64, reckoned from the collider's own middle, so that no answer depends on where in the world it is; then moved there and rounded once to f32.
The corners of a polygon are the least that hold all of these points, told by exact signs, so their order and number are the points' own."""
from math import inf, isfinite, isnan, nan, sqrt

from .bridge import on_the_ground
from .plane import NEAR
from .rules import F32_MAX, M

BOX, BALL, CAPSULE, CONVEX_HULL, TRI_MESH, HEIGHTFIELD, SEGMENT = range(7)      # impetus's ImShapeKind
FINE = 0.015625                                                 # of a capsule's radius, a 64th: no corner stands farther off its outline
MOST_SIDES = 64                                                 # of a quarter of it


class Refused(ValueError):
    pass


def turned(q, v):
    """v turned by the quaternion q, (x, y, z, w): impetus's ImQuat_mul_vec3, operation by operation."""
    b, w = q[:3], q[3]
    k0 = w * w - (b[0] * b[0] + b[1] * b[1] + b[2] * b[2])
    k1 = (v[0] * b[0] + v[1] * b[1] + v[2] * b[2]) * 2.0
    k2 = w * 2.0
    c = (b[1] * v[2] - v[1] * b[2], b[2] * v[0] - v[2] * b[0], b[0] * v[1] - v[0] * b[1])
    return tuple(v[k] * k0 + b[k] * k1 + c[k] * k2 for k in range(3))


def outline(shape, offset, position, rotation, low, high, sensor=False):
    """None when the collider is not in the way; ("circle", (x, z), r); or ("poly", corners). `shape`: (kind, its numbers or points)."""
    kind, of = shape
    if isnan(low) or isnan(high) or low > high or kind not in (BOX, BALL, CAPSULE, CONVEX_HULL, SEGMENT):
        raise Refused
    middle = tuple(p + o for p, o in zip(position, turned(rotation, offset)))
    if not all(map(isfinite, (*middle, *rotation))):
        raise Refused
    if sensor:
        return None
    lo, hi = low - middle[1], high - middle[1]
    if kind in (BALL, CAPSULE):
        r, half = (of[0], 0.0) if kind == BALL else (of[1], of[0])
        if not (0.0 <= r < inf and 0.0 <= half < inf):
            raise Refused
        axis = turned(rotation, (0.0, half, 0.0))
        if not all(map(isfinite, axis)):
            raise Refused
        if axis[1] < 0.0:
            axis = tuple(-c for c in axis)
        long = sqrt(axis[0] * axis[0] + axis[2] * axis[2])
        return _sleeve(middle, axis, long, r, lo, hi) if long else _round(middle, axis, r, lo, hi)
    if kind == BOX:
        if not all(0.0 <= h < inf for h in of):
            raise Refused
        of = [(sx * of[0], sy * of[1], sz * of[2]) for sz in (-1.0, 1.0) for sy in (-1.0, 1.0) for sx in (-1.0, 1.0)]
    of = [turned(rotation, p) for p in of]
    if not all(isfinite(c) for p in of for c in p):
        raise Refused
    return _corners(of, middle, lo, hi, kind == BOX) if of else None


def clear(bottom, top, lo, hi):
    """Whether what reaches from `bottom` to `top` is not in the way: it reaches into the band by a hair at most."""
    return top <= lo + NEAR or bottom >= hi - NEAR


def fits(*numbers):
    if any(abs(M.f32(n)) == inf for n in numbers):
        raise Refused
    return tuple(M.f32(n) + 0.0 for n in numbers)               # -0 is 0


def _round(middle, axis, r, lo, hi):
    if clear(-axis[1] - r, axis[1] + r, lo, hi):
        return None
    d = max(0.0, lo - axis[1], -axis[1] - hi)
    x, z, r = fits(middle[0], middle[2], sqrt(max(0.0, r * r - d * d)))
    return "circle", (x, z), r


def raw_corners(points, lo, hi, box=False):
    """The points on the ground, from the middle, whose hull is what the hull of `points` has in the band: those in it, and where the line from
    one above an end of it to one below goes through that end. Of a hull nobody knows which lines are its edges, so all are taken; a box's go
    between corners that differ in one coordinate, and its others would only put corners on its sides, by rounding."""
    out = [on_the_ground(p) for p in points if lo <= p[1] <= hi]
    for end in (lo, hi):
        for i, a in enumerate(points):
            if a[1] > end:
                for j, b in enumerate(points):
                    if b[1] < end and (not box or i ^ j in (1, 2, 4)):
                        t = (end - b[1]) / (a[1] - b[1])
                        out.append((b[0] + t * (a[0] - b[0]), b[2] + t * (a[2] - b[2])))
    return out


def _corners(points, middle, lo, hi, box=False):
    if clear(min(p[1] for p in points), max(p[1] for p in points), lo, hi):
        return None
    return "poly", hull([fits(middle[0] + x, middle[2] + z) for x, z in raw_corners(points, lo, hi, box)])


def farthest(along, across, way, long, up, r, lo, hi):
    """(X, Y) of the outline farthest in the direction (along, across) of length 1, with X along the axis and Y beside it, `across` not below 0.
    `way` is the half that it is looked for in: 1 towards the end that is higher up, −1 towards the other. The axis goes from (−long, −up)
    to (long, up), and about each of its points is a ball of `r`, of which the band keeps a disc."""
    lean = along * long
    if up == 0.0:
        s = way
    else:
        size = sqrt(lean * lean + up * up)
        y = (hi if way > 0.0 else lo) + r * (lean / size if size else nan)
        s = min(1.0, max(-1.0, y / up))                         # of a NaN, the first
    d = max(0.0, lo - s * up, s * up - hi)
    disc = sqrt(max(0.0, r * r - d * d))
    return s * long + disc * along, disc * across


def raw_sleeve(long, up, r, lo, hi):
    """The corners of a polygon about a capsule's outline, along the axis and beside it, those not below it: sides that touch it, one more
    wherever two of them meet farther than FINE of the radius from the line between the places that they touch."""
    out = []
    for way in (1.0, -1.0):
        u, p, left = (way, 0.0), farthest(way, 0.0, way, long, up, r, lo, hi), [((0.0, 1.0), farthest(0.0, 1.0, way, long, up, r, lo, hi))]
        sides = 1
        while left:
            v, q = left[-1]
            dx, dy = q[0] - p[0], q[1] - p[1]
            turn = u[0] * v[1] - u[1] * v[0]
            t = (dx * v[0] + dy * v[1]) / turn                  # from p along the side that touches there, to where the two meet
            x, y = p[0] - t * u[1], p[1] + t * u[0]
            size = sqrt(dx * dx + dy * dy)
            stands = abs((x - p[0]) * dy - (y - p[1]) * dx)
            if stands > FINE * r * size and sides < MOST_SIDES:
                n = (way * dy / size, way * -dx / size)
                left.append((n, farthest(n[0], n[1], way, long, up, r, lo, hi)))
                sides += 1
                continue
            out.append((x, y))
            u, p = v, q
            left.pop()
    return out


def _sleeve(middle, axis, long, r, lo, hi):
    if clear(-axis[1] - r, axis[1] + r, lo, hi):
        return None
    ex, ez = axis[0] / long, axis[2] / long
    points = []
    for x, y in raw_sleeve(long, axis[1], r, lo, hi):
        for y in (y, -y):
            points.append(fits(middle[0] + (x * ex - y * ez), middle[2] + (x * ez + y * ex)))
    return "poly", hull(points)


def turn_sign(a, b, c):
    """hisab's orient2d_sign, by exact numbers."""
    from fractions import Fraction as F
    s = (F(b[0]) - F(a[0])) * (F(c[1]) - F(a[1])) - (F(b[1]) - F(a[1])) * (F(c[0]) - F(a[0]))
    return (s > 0) - (s < 0)


def hull(points):
    """The corners of the least convex polygon that holds all of `points`, from the one of least x, and least z among those, with all others on
    the left; one corner when they are all the same, two when they lie on a line. Found by going round, each time to the one that has no other
    on its right; of those on one line, to the farthest."""
    first = min(points)
    out, at = [first], first
    while True:
        best = None
        for p in points:
            if p == at:
                continue
            if best is None:
                best = p
                continue
            s = turn_sign(at, best, p)
            if s < 0 or s == 0 and beyond(at, best, p):
                best = p
        if best is None or best == first or len(out) > len(points):
            return out
        out.append(best)
        at = best


def beyond(at, one, two):
    """Whether `two`, on a line with `at` and `one`, is farther from `at`, on the side where `one` is. Seen from a corner of the polygon all lie on
    one side."""
    k = 0 if one[0] != at[0] else 1
    return two[k] > one[k] if one[k] > at[k] else two[k] < one[k]
