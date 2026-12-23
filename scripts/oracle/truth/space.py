"""The truth of polygons in space, in rationals: the plane of a polygon, the point's foot on it, and heights over the ground.

The normal is Newell's: the sum of the cross products of successive vertices, seen from the first. The vertices of an f32
polygon seldom lie in one plane exactly, so the plane is the one with that normal through the first vertex, as 1.1.0 has it.
"""
from fractions import Fraction

from .exact import q
from .plane import contains


def points(poly):
    return [tuple(q(c) for c in v) for v in poly]


def minus(a, b):
    return tuple(x - y for x, y in zip(a, b))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def normal(poly):
    """Twice the area of the polygon along its unit normal; zero for one without area."""
    o, out = poly[0], (Fraction(0),) * 3
    for a, b in zip(poly[1:], poly[2:]):
        out = tuple(x + y for x, y in zip(out, cross(minus(a, o), minus(b, o))))
    return out


def foot(poly, p):
    """The foot of p on the polygon's plane."""
    n = normal(poly)
    k = dot(minus(p, poly[0]), n) / Fraction(dot(n, n))
    return tuple(c - k * m for c, m in zip(p, n))


def holds(poly, p):
    """Whether the foot of p lies in the polygon, its border included. Everything is projected at right angles to the plane, and
    then seen along the axis nearest the normal, which keeps inside and outside (M10)."""
    n = normal(poly)
    if not any(n):
        return False
    drop = max(range(3), key=lambda k: abs(n[k]))

    def seen(v):
        return tuple(c for k, c in enumerate(foot(poly, v)) if k != drop)
    return contains([seen(v) for v in poly], seen(p))


def plane_gap2(poly, p):
    """The square of the distance from p to the polygon's plane."""
    n = normal(poly)
    return dot(minus(p, poly[0]), n) ** 2 / Fraction(dot(n, n))


def polygons_at(polys, p):
    """The polygons that hold the foot of p on a plane nearest to p."""
    gaps = {i: plane_gap2(poly, p) for i, poly in enumerate(polys) if holds(poly, p)}
    return {i for i, g in gaps.items() if g == min(gaps.values())}


def heights(polys, x, z):
    """[(polygon, height)] of the ground above and below (x, z), in the mesh's order. A vertical polygon has none."""
    out = []
    for i, poly in enumerate(polys):
        n = normal(poly)
        if n[1] and contains([(v[0], v[2]) for v in poly], (x, z)):
            o = poly[0]
            out.append((i, o[1] - (n[0] * (x - o[0]) + n[2] * (z - o[2])) / Fraction(n[1])))
    return out


def snapped(polys, p):
    """The heights of the ground nearest to p over its own (x, z)."""
    found = [h for _, h in heights(polys, p[0], p[2])]
    return {h for h in found if abs(h - p[1]) == min(abs(g - p[1]) for g in found)}
