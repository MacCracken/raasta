"""The truth of the outlines of impetus's colliders: what the part of a solid between two heights covers of the ground, in exact arithmetic.

A box is its twelve edges, a hull all lines between its points, a capsule the balls about a line. Numbers are f64s or Fractions; what comes out is exact, but
for a capsule's reach, which is found to 200 bits. Nothing here knows how the port finds a corner."""
from fractions import Fraction

from . import real as R
from .exact import Wrong, q


def turned(rotation, v):
    """q v q*, as Hamilton multiplies: for a q of length 1 a turn, and for another what impetus makes of it, |q|² as large."""
    def times(a, b):
        return (a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2])
    r = tuple(map(q, rotation))
    return times(times(r, (*map(q, v), Fraction(0))), (-r[0], -r[1], -r[2], r[3]))[:3]


def placed(points, offset, position, rotation):
    """The points of a collider in the world: from its middle, which is `offset` from the body's place, all turned with the body."""
    at = tuple(q(p) + o for p, o in zip(position, turned(rotation, offset)))
    return [tuple(a + c for a, c in zip(at, turned(rotation, p))) for p in points]


def box_edges(half):
    """The twelve edges of a box, as pairs of corners: those that differ in one coordinate."""
    corners = [tuple(q(h) * (1 if n >> k & 1 else -1) for k, h in enumerate(half)) for n in range(8)]
    return corners, [(a, b) for a in range(8) for b in range(a) if (a ^ b).bit_count() == 1]


def covered(points, edges, low, high):
    """The corners of what a convex solid between two heights covers of the ground, or [] for nothing. Each edge is cut to the part in the
    band; the ends of what is left have all of the corners among them. `low` and `high` may be None, for no end."""
    ends = []
    for a, b in [(points[i], points[j]) for i, j in edges] + [(p, p) for p in points]:
        f, t = Fraction(0), Fraction(1)
        rise = b[1] - a[1]
        for h, up in ((low, 1), (high, -1)):
            if h is None:
                continue
            here, there = up * (a[1] - h), up * (b[1] - h)      # below 0: outside
            if here < 0 and there < 0:
                f, t = Fraction(1), Fraction(0)
            elif here < 0:
                f = max(f, (h - a[1]) / rise)
            elif there < 0:
                t = min(t, (h - a[1]) / rise)
        if f <= t:
            ends += [(a[0] + k * (b[0] - a[0]), a[2] + k * (b[2] - a[2])) for k in (f, t)]
    return around(ends)


def around(points):
    """The least convex polygon about some points, counter-clockwise: its lower side from left to right, then its upper side back."""
    points = sorted(set(points))
    if len(points) < 3:
        return points
    sides = []
    for some in (points, points[::-1]):
        side = []
        for p in some:
            while len(side) > 1 and cross(side[-2], side[-1], p) <= 0:
                side.pop()
            side.append(p)
        sides += side[:-1]
    return sides


def cross(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def beyond(p, polygon):
    """The square of how far a point is outside a convex polygon, a line or a point."""
    if len(polygon) > 2 and all(cross(a, b, p) >= 0 for a, b in zip(polygon, [*polygon[1:], polygon[0]])):
        return Fraction(0)
    least = None
    for a, b in zip(polygon, [*polygon[1:], polygon[0]]):
        d, e = (b[0] - a[0], b[1] - a[1]), (p[0] - a[0], p[1] - a[1])
        full = d[0] * d[0] + d[1] * d[1]
        t = min(Fraction(1), max(Fraction(0), (d[0] * e[0] + d[1] * e[1]) / full)) if full else Fraction(0)
        gap = (e[0] - t * d[0]) ** 2 + (e[1] - t * d[1]) ** 2
        least = gap if least is None or gap < least else least
    return least


def convex(corners):
    """Raises unless the corners are those of a convex polygon, each a true one, counter-clockwise from the least."""
    n = len(corners)
    if n != len(set(corners)) or corners[0] != min(corners):
        raise Wrong(f"corners that are there twice, or do not begin at the least: {corners[:4]}")
    if n > 2 and not all(cross(corners[k - 2], corners[k - 1], corners[k]) > 0 for k in range(n)):
        raise Wrong("a corner that is none")
    if n > 2 and around(corners) != corners:                    # each turn is to the left, but it goes round more than once
        raise Wrong("no polygon")


def same(corners, inner, outer, room):
    """Raises unless the polygon of `corners` holds `inner` and lies in `outer`, each to within `room`."""
    got = [tuple(map(q, c)) for c in corners]
    for p in inner:
        if beyond(p, got) > room * room:
            raise Wrong(f"({float(p[0])}, {float(p[1])}) is left out, by {float(beyond(p, got)) ** .5:.3g}")
    for p in got:
        if beyond(p, outer) > room * room:
            raise Wrong(f"({float(p[0])}, {float(p[1])}) is outside, by {float(beyond(p, outer)) ** .5:.3g}")


@R.wide
def reach(way, axis, radius, low, high):
    """How far a capsule between two heights reaches over the ground in a direction, from its middle: the most, along the axis, of how far the
    middle of the ball there is and what of the ball the band leaves. `axis` goes from the middle to one end. None where nothing is left.

    The sum is concave, so it is the most where it stops growing: found by halving where the slope, which is worked out by itself, changes its
    sign."""
    a, (ux, uz), r = [R.Real(q(c)) for c in axis], [R.Real(q(c)) for c in way], q(radius)
    size = R.sqrt(ux * ux + uz * uz)
    lean, up = ux * a[0] + uz * a[2], q(axis[1])
    least, most = Fraction(-1), Fraction(1)                     # where along the axis a ball reaches into the band
    for h, below in ((low, True), (high, False)):
        if h is None:
            continue
        edge = q(h) - r if below else q(h) + r
        if up == 0:
            if edge > 0 if below else edge < 0:
                return None
        elif (up > 0) == below:
            least = max(least, edge / up)
        else:
            most = min(most, edge / up)
    if least > most:
        return None

    def cut(s):
        """(how far the ball's middle at s is outside the band, how fast that grows with s)."""
        y = s * up
        if low is not None and y < q(low):
            return q(low) - y, -up
        if high is not None and y > q(high):
            return y - q(high), up
        return Fraction(0), Fraction(0)
    square = q(radius) ** 2
    for _ in range(200):
        s = (least + most) / 2
        d, grows = cut(s)
        left = square - d * d
        slope = lean - size * R.Real(d * grows) / R.sqrt(R.Real(left)) if left > 0 else R.Real(-d * grows)
        if slope > 0:
            least = s
        else:
            most = s
        if slope == 0:
            break
    d = cut(s)[0]
    return (lean * s + size * R.sqrt(R.Real(max(Fraction(0), square - d * d)))) / size


def ball(middle, radius, low, high):
    """The square of the radius of what a ball between two heights covers of the ground; None for nothing."""
    d = max([Fraction(0), *([q(low) - q(middle)] if low is not None else []), *([q(middle) - q(high)] if high is not None else [])])
    return q(radius) ** 2 - d * d if d <= q(radius) else None
