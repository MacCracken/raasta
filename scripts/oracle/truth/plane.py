"""The truth of polygons, in rationals: triangulations, convex parts, neighbours, walls, clearance, nearest points and rays.

Points are pairs of exact numbers (`exact.point`); polygons are lists of them, counter-clockwise unless said otherwise. A square
of a distance is rational where the distance is not, so distances are compared by their squares.
"""
from fractions import Fraction

from .exact import Wrong


# ── signs, areas, membership ────────────────────────────────────────────────────────────────────────────────────────

def orient(a, b, c):
    """Twice the signed area of a, b, c: positive when c lies to the left of a → b."""
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def edges(poly):
    return list(zip(poly, [*poly[1:], *poly[:1]]))


def area2(poly):
    """Twice the signed area."""
    return sum((orient(poly[0], a, b) for a, b in zip(poly[1:], poly[2:])), Fraction(0))


def centroid(poly):
    """The centroid of the area (choice E1); of the vertices, when there is no area."""
    total, x, y = area2(poly), 0, 0
    if total == 0:
        return tuple(Fraction(sum(c), len(poly)) for c in zip(*poly))
    o = poly[0]
    for a, b in zip(poly[1:], poly[2:]):
        w = orient(o, a, b)
        x, y = x + w * (o[0] + a[0] + b[0]), y + w * (o[1] + a[1] + b[1])
    return (x / (3 * total), y / (3 * total))


def contains(poly, p):
    """Whether a convex polygon of either winding holds p, its border included; one without area holds nothing."""
    turn = area2(poly) if len(poly) > 2 else 0
    return turn != 0 and all(orient(a, b, p) * turn >= 0 for a, b in edges(poly))


def on_segment(p, a, b):
    return orient(a, b, p) == 0 and min(a[0], b[0]) <= p[0] <= max(a[0], b[0]) and min(a[1], b[1]) <= p[1] <= max(a[1], b[1])


def place(poly, p):
    """1 inside a simple polygon, 0 on its border, −1 outside: by the edges a ray to the right crosses."""
    inside = False
    for a, b in edges(poly):
        if on_segment(p, a, b):
            return 0
        if (a[1] > p[1]) != (b[1] > p[1]):
            s = orient(a, b, p)
            if (s > 0) == (b[1] > a[1]):
                inside = not inside
    return 1 if inside else -1


def is_convex(poly, near=0):
    """Counter-clockwise, with area, and every vertex on the left of every edge or on it. Collinear vertices are allowed, and so is one
    that lies within `near` of the line between its neighbours, on the wrong side of it."""
    poly, k = list(poly), 0
    while near and len(poly) > 3 and k < len(poly):
        a, b, c = poly[k - 1], poly[k], poly[(k + 1) % len(poly)]
        if orient(a, b, c) < 0 and gap2(b, nearest_on_segment(b, a, c)) <= near * near:
            del poly[k]
            k = 0
        else:
            k += 1
    return len(poly) > 2 and area2(poly) > 0 and all(orient(a, b, p) >= 0 for a, b in edges(poly) for p in poly)


def is_simple(poly):
    """Whether no two edges of a polygon meet but at the vertex they share, and none turns back on the last."""
    sides, n = edges(poly), len(poly)
    if n < 3 or any(a == b for a, b in sides):
        return False
    for i, (a, b) in enumerate(sides):
        c = sides[(i + 1) % n][1]
        if orient(a, b, c) == 0 and (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) < 0:
            return False
        if any(cross(a, b, *sides[j]) for j in range(i + 2, n) if (j + 1) % n != i):
            return False
    return True


def apart(p, r):
    """Whether two convex polygons with area share no interior point: then an edge of one of them separates the two."""
    return any(all(orient(a, b, v) <= 0 for v in two) for one, two in ((p, r), (r, p)) for a, b in edges(one) if a != b)


def sunk(p, r, near):
    """Whether two convex polygons overlap by more than `near`: then each edge of either has a corner of the other that far inside."""
    return not any(all((s := orient(a, b, v)) <= 0 or s * s <= near * near * gap2(a, b) for v in two)
                   for one, two in ((p, r), (r, p)) for a, b in edges(one) if a != b)


def runs_inside(poly, a, b):
    """Whether part of the segment a, b lies strictly inside a convex polygon."""
    lo, hi = Fraction(0), Fraction(1)
    for u, v in edges(poly):
        s, t = orient(u, v, a), orient(u, v, b)                 # above 0 inside this edge
        if s <= 0 and t <= 0:
            return False
        if s < 0:
            lo = max(lo, Fraction(s, s - t))
        elif t < 0:
            hi = min(hi, Fraction(s, s - t))
    return lo < hi


def judge_parts(outline, parts):
    """`parts` must be convex, inside the outline, share no interior and cover its area: then they are a decomposition of it."""
    for k, part in enumerate(parts):
        if not is_convex(part):
            raise Wrong(f"part {k} is not convex and counter-clockwise")
        if any(runs_inside(part, a, b) for a, b in edges(outline)) or place(outline, inner_point(part)) < 0:
            raise Wrong(f"part {k} leaves the outline")
        for j in range(k):
            if not apart(part, parts[j]):
                raise Wrong(f"parts {j} and {k} overlap")
    covered, whole = sum(map(area2, parts)), abs(area2(outline))
    if covered != whole:
        raise Wrong(f"covers {float(covered / whole):.6g} of the outline")


def judge_joined(points, parts):
    """No two of `parts`, lists of indices, share an edge over which they could still be joined into one that is convex."""
    owner = {side: k for k, part in enumerate(parts) for side in zip(part, part[1:] + part[:1])}
    for (a, b), k in owner.items():
        r = owner.get((b, a), k)
        if r <= k or points[a] == points[b]:
            continue
        one, two = parts[k], parts[r]
        i, j = one.index(b), two.index(a)
        both = [points[v] for v in one[i:] + one[:i] + (two[j:] + two[:j])[1:-1]]
        if is_convex(both) and is_simple([p for n, p in enumerate(both) if p != both[n - 1]]):
            raise Wrong(f"parts {k} and {r} could be joined: {parts}")


def inner_point(poly):
    """A point strictly inside a convex polygon."""
    for a, b in zip(poly[1:], poly[2:]):
        if orient(poly[0], a, b):
            return tuple(sum(c) / 3 for c in zip(poly[0], a, b))
    raise ValueError("inner_point: no area")


# ── polygons beside each other ──────────────────────────────────────────────────────────────────────────────────────

def shared_part(a, b, c, d):
    """The ends of the part the edges a → b and c → d share when they run against each other, in a's direction; or None."""
    if orient(a, b, c) or orient(a, b, d):
        return None
    u = (b[0] - a[0], b[1] - a[1])

    def along(p):
        return (p[0] - a[0]) * u[0] + (p[1] - a[1]) * u[1]
    if along(d) >= along(c):
        return None
    lo, hi = max((a, d), key=along), min((b, c), key=along)
    return (lo, hi) if along(lo) < along(hi) else None


def border(p, r):
    """The whole border two convex polygons share, as (first, last) in p's direction; None when it has no length."""
    parts = [s for a, b in edges(p) for c, d in edges(r) if (s := shared_part(a, b, c, d))]
    if not parts:
        return None
    # Two convex polygons side by side share one segment, whatever vertices lie along it.
    a, b = parts[0]

    def along(v):
        return (v[0] - a[0]) * (b[0] - a[0]) + (v[1] - a[1]) * (b[1] - a[1])
    return min((s[0] for s in parts), key=along), max((s[1] for s in parts), key=along)


def judge_neighbours(polys, neighbours):
    """Each polygon's list must name the others it shares a border of some length with, and no more."""
    for k, p in enumerate(polys):
        want = {j for j, r in enumerate(polys) if j != k and border(p, r)}
        if set(neighbours[k]) != want or len(neighbours[k]) != len(want):
            raise Wrong(f"polygon {k} lists {sorted(neighbours[k])} and touches {sorted(want)}")


def walls(polys, joined=None):
    """The parts of the edges that no other polygon shares: the border of the walkable ground, for polygons that do not overlap.
    `joined(j, k)` says whether the border of two of them is open; without it each one is."""
    out = []
    for k, p in enumerate(polys):
        for a, b in edges(p):
            u = (b[0] - a[0], b[1] - a[1])
            full = u[0] * u[0] + u[1] * u[1]
            if not full:
                continue
            cuts = []
            for j, r in enumerate(polys):
                for c, d in edges(r) if j != k and (joined is None or joined(j, k)) else ():
                    s = shared_part(a, b, c, d)
                    if s:
                        cuts.append([((v[0] - a[0]) * u[0] + (v[1] - a[1]) * u[1]) / Fraction(full) for v in s])
            at = Fraction(0)
            for lo, hi in [*sorted(cuts), [Fraction(1), Fraction(1)]]:
                if lo > at:
                    out.append(tuple((a[0] + t * u[0], a[1] + t * u[1]) for t in (at, lo)))
                at = max(at, hi)
    return out


# ── distances ───────────────────────────────────────────────────────────────────────────────────────────────────────

def nearest_on_segment(p, a, b):
    """The point of a segment nearest p; `a` when it has no length."""
    ux, uy = b[0] - a[0], b[1] - a[1]
    full = ux * ux + uy * uy
    if not full:
        return a
    t = min(Fraction(1), max(Fraction(0), Fraction((p[0] - a[0]) * ux + (p[1] - a[1]) * uy) / full))
    return (a[0] + t * ux, a[1] + t * uy)


def gap2(p, r):
    return (p[0] - r[0]) ** 2 + (p[1] - r[1]) ** 2


def point_gap2(p, poly):
    """The square of the distance from a point to a convex polygon, a segment or a point."""
    if contains(poly, p):
        return Fraction(0)
    return min(gap2(p, nearest_on_segment(p, a, b)) for a, b in edges(poly))


def cross(a, b, c, d):
    """Whether two closed segments meet."""
    s, t, u, v = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    if ((s > 0 > t) or (s < 0 < t)) and ((u > 0 > v) or (u < 0 < v)):
        return True
    return on_segment(c, a, b) or on_segment(d, a, b) or on_segment(a, c, d) or on_segment(b, c, d)


def polygon_gap2(p, r):
    """The square of the distance between two convex polygons, segments or points: 0 when they meet. Otherwise a vertex of one
    of them is nearest to the other."""
    if contains(p, r[0]) or contains(r, p[0]) or any(cross(a, b, c, d) for a, b in edges(p) for c, d in edges(r)):
        return Fraction(0)
    return min(min(point_gap2(v, r) for v in p), min(point_gap2(v, p) for v in r))


def _box_gap2(p, r):
    """The square of the distance between the boxes round two sets of points: no more than between what they enclose."""
    out = 0
    for c in (0, 1):
        a, b = [v[c] for v in p], [v[c] for v in r]
        out += max(min(a) - max(b), min(b) - max(a), 0) ** 2
    return out


def least_gap2(p, others):
    """The least polygon_gap2 from p to any of the others, or point_gap2 for p of one point. They are taken by the distance of their
    boxes, until that alone is as far."""
    least = None
    for g, k in sorted((_box_gap2(p, r), k) for k, r in enumerate(others)):
        if least is not None and g >= least:
            break
        found = polygon_gap2(p, others[k]) if len(p) > 1 else point_gap2(p[0], others[k])
        least = found if least is None else min(least, found)
    return least


def nearest_points(polys, p):
    """(square of the least distance to any polygon, the points at that distance)."""
    found = [(Fraction(0), p)] if any(contains(poly, p) for poly in polys) else [
        (gap2(p, s), s) for poly in polys for a, b in edges(poly) for s in [nearest_on_segment(p, a, b)]]
    if not found:
        return None
    least = min(g for g, _ in found)
    return least, {s for g, s in found if g == least}


def ray_hit(polys, o, d):
    """The least t > 0 at which o + t·d meets an edge; None when it never does. An edge the ray runs along counts by its ends: for
    a ray that starts on it there would be no least t."""
    if d[0] == 0 and d[1] == 0:
        raise ValueError("ray_hit: no direction")
    best = None
    end = (o[0] + d[0], o[1] + d[1])
    for poly in polys:
        for a, b in edges(poly):
            s, t = orient(o, end, a), orient(o, end, b)
            hits = []
            if s == 0:
                hits.append(a)
            if t == 0:
                hits.append(b)
            if (s > 0 > t) or (s < 0 < t):
                w = Fraction(s) / (s - t)
                hits.append((a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1])))
            for h in hits:
                along = Fraction((h[0] - o[0]) * d[0] + (h[1] - o[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1])
                if along > 0 and (best is None or along < best):
                    best = along
    return best


# ── erosion and carving ─────────────────────────────────────────────────────────────────────────────────────────────

def judge_erosion(polys, eroded, radius, near=Fraction(0), joined=None):
    """Every eroded polygon must be convex, lie on the old ground, overlap no other and keep the radius from the walls (choice E3), all
    but for `near`. Returns the least clearance found, over the radius, squared; None when nothing is left."""
    border_of, least = walls(polys, joined), None
    for k, p in enumerate(eroded):
        if not is_convex(p, near):
            raise Wrong(f"eroded polygon {k} is not convex")
        if not any(point_gap2(inner_point(p), old) <= near * near for old in polys):
            raise Wrong(f"eroded polygon {k} leaves the ground")
        for j in range(k):
            if sunk(p, eroded[j], near):
                raise Wrong(f"eroded polygons {j} and {k} overlap")
        g = least_gap2(p, border_of)
        if g < max(Fraction(radius) - near, Fraction(0)) ** 2:
            raise Wrong(f"eroded polygon {k} comes within {float(g) ** .5 / float(radius):.6g} of the radius")
        g /= Fraction(radius) ** 2
        least = g if least is None else min(least, g)
    return least


def lost_ground(polys, eroded, radius, points, near=Fraction(0), joined=None):
    """Of the points that keep the radius from every wall, those that lie further than `near` from every eroded polygon:
    [(clearance/radius)² − 1], the ground the erosion gave away."""
    border_of, out = walls(polys, joined), []
    for p in points:
        if any(contains(old, p) for old in polys) and not any(
                _box_gap2([p], new) <= near * near and point_gap2(p, new) <= near * near for new in eroded):
            g = least_gap2([p], border_of) / Fraction(radius) ** 2
            if g >= 1:
                out.append(g - 1)
    return out


def disc_blocks(poly, centre, radius):
    """Whether a carved disc and a polygon share an interior point (choice E2). Touching is not overlapping."""
    return radius > 0 and point_gap2(centre, poly) < Fraction(radius) ** 2


def box_blocks(poly, lo, hi):
    """The same for a box."""
    return lo[0] < hi[0] and lo[1] < hi[1] and not apart(ccw(poly), [lo, (hi[0], lo[1]), hi, (lo[0], hi[1])])


def ccw(poly):
    return poly if area2(poly) > 0 else poly[::-1]
