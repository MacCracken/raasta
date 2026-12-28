"""The golden module `triangulate`: outlines cut into triangles, and triangles joined into convex polygons (triangulate.rs); and the exact
sign that both decide by, which all that comes after them on a mesh shares.

The triangles and the parts are the model's (model/mesh.py), which `sweep.py --only mesh/` holds to the truth: `outlines`, `scales` and
`tangled` for the triangles, `outlines`, `patches`, `tangled` and `heaps` for the parts. The signs are those of the determinant in fractions.

Points are a text, 16 hexadecimal digits for each: the bits of its x and of its y. Triangles and polygons are a text too, `0,1,2|2,3,0`.
What is refused is `E:InvalidParameter`.
"""
import math
import random
from fractions import Fraction

import golden as G
import mpfr_ref as M
from model import mesh as model
from model.plane import orient_sign

INF, NAN = math.inf, math.nan
HUGE, LEAST = M.from_bits32(0x7F7FFFFF), 2.0 ** -149
REFUSED = [G.err("InvalidParameter")]


def points_token(points):
    return G.s("".join(f"{M.bits32(c):08x}" for p in points for c in p))


def polys_token(polys):
    return G.s("|".join(",".join(map(str, p)) for p in polys))


def f32s(points):
    return [tuple(M.f32(c) for c in p) for p in points]


def square(x, y, w, h):
    return [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]


def gon(n, r=1.0):
    """1.1.0's round outlines, whose angles are f32 products and whose sines are Rust's, rounded once here."""
    out = []
    for i in range(n):
        a = M.f32(M.f32(M.f32(math.tau) * i) / n)
        out.append((M.f32(M.f32(M.cos(a)) * r), M.f32(M.f32(M.sin(a)) * r)))
    return out


# ── rows ────────────────────────────────────────────────────────────────────────────────────────────────────────────

def cut(m, points, note="", more=False):
    """The outline's triangles; with `more` their points too, and the parts that they are joined into."""
    got = model.triangulate(points)
    m.row("triangulate", "S", [points_token(points)], REFUSED if got is None else [polys_token(got)], note)
    if more:
        m.row("triangulate_points", "S", [points_token(points)], REFUSED if got is None else [points_token([points[i] for t in got for i in t])], note)
        if got:
            joined(m, points, got, note)


def joined(m, points, triangles, note=""):
    good = all(0 <= i < len(points) for t in triangles for i in t) and all(math.isfinite(c) for p in points for c in p)
    m.row("merge_convex", "S", [points_token(points), polys_token(triangles)], [polys_token(model.merge_convex(points, triangles))] if good else REFUSED, note)


def exact_sign(*c):
    ax, ay, bx, by, cx, cy = map(Fraction, c)
    det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
    return (det > 0) - (det < 0)


def side(m, *c, note=""):
    sign = exact_sign(*c)
    if sign != orient_sign(c[:2], c[2:4], c[4:]):
        raise ValueError(f"the model's sign of {c}")
    m.row("orientation", "A", [G.f(x) for x in c], [G.i(sign)], note)


def fooled(a, b, c):
    """Whether f64 arithmetic has the wrong sign, and not only a 0."""
    det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
    return det != 0 and (det > 0) - (det < 0) != exact_sign(*a, *b, *c)


# Products that lose digits below f64's range: the sign of their difference is wrong here, though it is more than rounding alone comes to.
# One triple in 60,000 of this size is like that; these were found by drawing them.
FAINT = ("0x1.067eb11b95c02p-517 0x1.a52f3f25d0b14p-517 -0x1.f43c7285e52f0p-517 -0x1.20273d29a8fe0p-518 -0x1.34dbddf811cb0p-515 -0x1.58778e8c3b4d0p-516",
         "-0x1.e0df7b902dc58p-516 0x1.dc840b46a6b9ep-515 0x1.b2c80e0666614p-516 -0x1.c44eb37566c90p-515 0x1.4d94fd4d4cb42p-514 -0x1.5532a0671abcap-513",
         "-0x1.f16883920a090p-515 -0x1.76bff2218c9bep-515 -0x1.dd0f498393978p-517 0x1.b4f3d028b3818p-515 0x1.fed5ea311b208p-516 0x1.364e7ace2e91ap-513",
         "0x1.a17bb13222556p-515 0x1.b453919420ea4p-515 -0x1.9514a7d4acfecp-515 -0x1.093e33c350528p-516 -0x1.1a5fa9d194946p-513 -0x1.3cd73c29f76f2p-514")


# ── cases ───────────────────────────────────────────────────────────────────────────────────────────────────────────

ELL = [(0, 0), (2, 0), (2, 1), (1, 1), (1, 2), (0, 2)]
CORNER = square(0, 0, 1, 1)[:3] + [(2, 1), (2, 2), (1, 2), (1, 1), (0, 1)]
SLIT = [(0, 0), (6, 0), (6, 6), (0, 6), (0, 0), (2, 2), (2, 4), (4, 4), (4, 2), (2, 2)]


def outlines(m):
    """1.1.0's tests, each branch from both sides, and what is no outline."""
    unit = square(0, 0, 1, 1)
    for name, points in (
            ("a triangle", [(0, 0), (1, 0), (.5, 1)]), ("clockwise", [(0, 0), (0, 3), (3, 0)]), ("a square", unit), ("clockwise", unit[::-1]), ("five", gon(5)),
            ("six", gon(6)), ("twenty", gon(20, 10.0)), ("sixty", gon(60, 10.0)), ("an L", ELL), ("clockwise", ELL[::-1]), ("another", [(0, 0), (3, 0), (3, 1), (2, 1), (2, 2), (0, 2)]),
            ("closed", [*square(0, 0, 2, 2), (0, 0)]), ("closed twice", [*square(0, 0, 2, 2), (0, 0), (0, 0)]), ("a corner twice", [(0, 0), (4, 0), (4, 0), (4, 4), (0, 4)]),
            ("each thrice", [p for p in unit for _ in range(3)]), ("zeros of both signs", [(0.0, 0.0), (-0.0, 0.0), (1, -0.0), (1, 0.0), (1, 1), (0.0, 1), (0.0, -0.0)]),
            ("a triangle closed", [(0, 0), (1, 0), (0, 1), (0, 0)]), ("a triangle with a corner twice", [(0, 0), (1, 0), (1, 0), (0, 1)]),
            ("corners on straight sides", [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2), (1, 2), (0, 2), (0, 1)]), ("one on a triangle's side", [(0, 0), (1, 0), (2, 0), (0, 2)]),
            ("the lowest vertex reflex to an area", [(0, 0), (4, 0), (4, 4), (3, 1), (1, 1)]), ("two leftmost", [(0, 3), (0, 1), (2, 2)]), ("a dart", [(0, 0), (4, 0), (4, 4), (3, 1)]),
            ("the first in the middle of the left side", [(0, 1), (0, 0), (2, 0), (2, 2), (0, 2)]), ("clockwise", [(0, 1), (0, 2), (2, 2), (2, 0), (0, 0)]),
            ("the largest there are", [(-HUGE, -HUGE), (HUGE, -HUGE), (HUGE, HUGE), (-HUGE, HUGE)]), ("the least there are", [(0, 0), (LEAST, 0), (LEAST, LEAST), (0, LEAST)]),
            ("both", [(0, 0), (HUGE, 0), (HUGE, LEAST), (LEAST, LEAST), (LEAST, HUGE), (0, HUGE)]), ("where f32 loses the sign", [(0, 0), (1e-3, 0), (1e-3, 1e-4), (0, 1e-4)]),
            # no outline: nothing, or a refusal
            ("nothing", []), ("a point", [(0, 0)]), ("two", [(0, 0), (1, 1)]), ("one point", [(1, 1)] * 6), ("two points", [(0, 0), (1, 1)] * 3), ("two, closed", [(0, 0), (1, 1), (0, 0)]),
            ("a line", [(k, 2 * k) for k in range(5)]), ("a line and back", [(0, 0), (3, 3), (1, 1), (2, 2)]), ("a line that starts inside", [(1, 0), (3, 0), (0, 0), (2, 0)]),
            ("two squares at a corner", CORNER), ("a hole on a slit", SLIT), ("a bow", [(0, 0), (2, 2), (2, 0), (0, 2)]), ("a bow with a side", [(0, 0), (4, 0), (1, 3), (3, 3)]),
            ("a spike at the lowest", [(0, 0), (4, 0), (4, 4), (2, 0)]), ("a spike", [(0, 0), (4, 0), (6, 0), (4, 0), (4, 4)]), ("the last three clockwise", [(2, 0), (1, 1), (1, 0), (2, 1), (0, 1), (0, 1)]),
            ("the last corner in a row is the ear", [(1, 1), (3, 0), (2, 2), (2, 3), (0, 0), (2, 1), (0, 3)]), ("again", [(4, 2), (2, 3), (0, 0), (4, 0), (2, 2), (3, 1)]),
            ("round twice", [(0, 0), (4, 0), (4, 4), (0, 4), (1, 1), (3, 1), (3, 3), (1, 3)]),
            ("a NaN", [(0, 0), (1, NAN), (1, 1)]), ("an infinity", [(0, 0), (INF, 0), (1, 1)]), ("the last", [*unit, (0, -INF)]), ("a NaN alone", [(NAN, 0)]), ("of two", [(0, 0), (0, NAN)])):
        cut(m, f32s(points), name, more=True)


def shaped(m, rng):
    """Every kind of simple outline that the sweeps know, with corners twice and closed again; mixed scales; and large ones."""
    from sweeps.mesh import comb, needle, outline, spiral, staircase, star
    for k in range(420):
        points = outline(rng)
        if k % 3 == 0:
            points = [p for p in points for _ in range(rng.choice((1, 1, 1, 2)))] + points[:rng.choice((0, 1))]
        cut(m, points, more=k % 2 == 0)
    for _ in range(120):
        cut(m, [tuple(M.f32(math.ldexp(rng.choice((1, -1)) * rng.choice((1.0, 1.5, rng.uniform(1, 2))), rng.choice((-40, 20, rng.randint(-40, 20))))) for _ in "xy")
                for _ in range(rng.choice((3, 4, 4, 5)))], more=True)
    for points in (star(rng, 90, 50), staircase(rng, 25), comb(rng, 20), spiral(rng, 40), needle(rng, 40), [(100 * x, 100 * y) for x, y in star(rng, 150, 5)]):
        cut(m, f32s(points), "large", more=True)
        cut(m, f32s(points[::-1]), "large, the other way")


def walls(m):
    """A part with a long side that has many corners, along which it is joined to nothing: a hall with bays, pointed or square, and a comb."""
    n = 24
    pointed = [(0, -2), (4 * n, -2), *(p for k in range(n, 0, -1) for p in ((4 * k, 0), (4 * k - 2, 50))), (0, 0)]
    niches = [(0, -2), (4 * n, -2), *(p for k in range(n, 0, -1) for p in ((4 * k, 0), (4 * k - 1, 0), (4 * k - 1, 3), (4 * k - 3, 3), (4 * k - 3, 0)))]
    teeth = [(n - k, 0 if k in (0, 2 * n) else 1 if k % 2 else 100) for k in range(2 * n + 1)]
    for note, points in (("a wall with pointed bays", pointed), ("a wall with square bays", niches), ("a comb", teeth)):
        cut(m, f32s(points), note, more=True)
        cut(m, f32s(points[::-1]), f"{note}, clockwise" if note != "a comb" else "a comb, the other way", more=True)


def tangled(m, rng):
    """Outlines of a few whole numbers: most of them touch or cross themselves."""
    for _ in range(420):
        side = rng.choice((2, 3, 3, 4, 6))
        cut(m, [(float(rng.randint(0, side)), float(rng.randint(0, side))) for _ in range(rng.randint(3, 9))], more=True)


def patches(m, rng):
    """Triangles as they come, with vertices inside; and heaps of them, that overlap or have no area."""
    unit = f32s(square(0, 0, 1, 1))
    for name, points, triangles in (
            ("nothing", [], []), ("no triangles", unit, []), ("one", unit, [(0, 1, 2)]), ("two", unit, [(0, 1, 2), (0, 2, 3)]), ("the other first", unit, [(0, 2, 3), (0, 1, 2)]),
            ("turned", unit, [(2, 0, 1), (3, 0, 2)]), ("a dart", f32s([(0, 0), (4, 0), (4, 4), (3, 1)]), [(0, 1, 3), (1, 2, 3)]), ("apart", f32s([*square(0, 0, 1, 1), (3, 3), (4, 3), (3, 4)]), [(0, 1, 2), (4, 5, 6)]),
            ("a triangle in two", f32s([(0, 0), (1, 0), (2, 0), (0, 2)]), [(0, 1, 3), (1, 2, 3)]), ("one twice", unit, [(0, 1, 2), (0, 1, 2)]), ("one and its mirror", unit, [(0, 1, 2), (0, 2, 1)]),
            ("two on one side", f32s([(0, 0), (4, 0), (1, 2), (3, 2)]), [(0, 1, 2), (0, 1, 3)]), ("one side, the other way round", f32s([(0, 0), (4, 0), (2, 2), (2, -2)]), [(0, 1, 2), (0, 1, 3)]),
            ("three on an edge", f32s([(0, 0), (4, 0), (2, 2), (2, -2), (2, 3)]), [(0, 1, 2), (1, 0, 3), (0, 1, 4)]), ("clockwise", unit, [(0, 2, 1), (0, 3, 2)]),
            ("a vertex twice", unit, [(0, 0, 1), (0, 1, 2), (0, 2, 3)]), ("two of them", unit, [(0, 0, 1), (0, 0, 2)]), ("a point", unit, [(1, 1, 1), (1, 1, 1)]),
            ("equal points", f32s([(0, 0), (4, 0), (4, 4), (0, 4), (4, 4)]), [(0, 1, 2), (0, 4, 3)]), ("a point there twice on an edge", f32s([(0, 0), (4, 0), (4, 0), (4, 4), (0, 4)]), [(0, 1, 2), (0, 2, 3), (0, 3, 4)]),
            ("a corner behind one", f32s([(1, 1), (4, 0), (4, 4), (4, 4), (0, 4), (3, 2)]), [(0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 5, 1)]),
            ("two that share one point under two names", f32s([(2, 0), (2, 3), (3, 1), (3, 1), (3, 1)]), [(0, 3, 1), (4, 3, 0), (3, 4, 2)]), ("back to an edge that was passed", f32s([(1, 1), (4, 1), (4, 0), (0, 0), (1, 1), (1, 0)]), [(4, 5, 1), (5, 0, 4), (0, 3, 5)]),
            ("back to the lowest", f32s([(3, 3), (4, 4), (2, 2), (0, 0), (2, 0), (3, 4)]), [(1, 3, 4), (3, 1, 2), (2, 1, 0)]),
            ("a fan round a point", f32s([(0, 0), (1, 0), (0, 1), (-1, 0), (0, -1)]), [(0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 4, 1)]), ("past the end", unit, [(0, 1, 2), (0, 2, 4)]), ("below 0", unit, [(-1, 1, 2)]),
            ("no vertices", [], [(0, 0, 0)]), ("the largest index", unit, [(0, 1, 2 ** 62)]), ("a NaN", [*unit, (NAN, 0.0)], [(0, 1, 2)]), ("an infinity", [*unit[:2], (1.0, INF)], [(0, 1, 2)]), ("a NaN and no triangles", [(NAN, 0.0)], [])):
        joined(m, points, triangles, name)
    for k in range(300):
        if k % 3:
            points = [(float(rng.randint(0, 4)), float(rng.randint(0, 4))) for _ in range(rng.randint(4, 7))]
            triangles = [tuple(rng.sample(range(len(points)), 3)) if rng.random() < .95 else tuple(rng.choices(range(len(points)), k=3)) for _ in range(rng.randint(2, 9))]
            if k % 3 == 1:                                      # counter-clockwise, as they ought to be
                triangles = [t if orient_sign(*(points[i] for i in t)) >= 0 else t[::-1] for t in triangles]
        else:
            points, triangles = tiles(rng, rng.randint(1, 5), rng.randint(1, 5))
        joined(m, points, triangles)
    for w, h in ((14, 14), (30, 5)):
        joined(m, *tiles(rng, w, h), "large")


def tiles(rng, w, h):
    """A grid of squares, each cut in two or in four, some left out, in any order and with any corner first."""
    points = [(float(x), float(y)) for y in range(h + 1) for x in range(w + 1)]
    triangles = []
    for y in range(h):
        for x in range(w):
            a, b, c, d = y * (w + 1) + x, y * (w + 1) + x + 1, (y + 1) * (w + 1) + x + 1, (y + 1) * (w + 1) + x
            way = rng.random()
            if way < .25:
                points.append((x + .5, y + .5))
                triangles += [(p, q, len(points) - 1) for p, q in ((a, b), (b, c), (c, d), (d, a))]
            elif way < .93:
                triangles += [(a, b, c), (a, c, d)] if way < .6 else [(a, b, d), (b, c, d)]
    rng.shuffle(triangles)
    return points, [t[k:] + t[:k] for t in triangles for k in [rng.randrange(3)]]


def signs(m, rng):
    """The sign where each of its steps decides: the filter, the zeros without arithmetic, and hisab's exact tiers."""
    f32 = lambda span: M.f32(rng.uniform(-span, span))  # noqa: E731
    for c in ((0, 0, 1, 0, 0, 1), (0, 0, 0, 1, 1, 0), (0, 0, 1, 1, 2, 2), (1, 0, 1, 5, 1, 9), (0, 2, 5, 2, 9, 2), (3, 4, 3, 4, 7, 1), (3, 4, 7, 1, 3, 4), (3, 4, 7, 1, 7, 1), (3, 4, 3, 4, 3, 4),
              (1, 0, 1, 5, 2, 9), (1, 0, 1, 5, 0, 9), (0, 2, 5, 2, 9, 3), (0, 2, 5, 2, 9, 1), (0.0, -0.0, -0.0, 0.0, 1, 1), (2.0 ** -40, 0, 2.0 ** 20, 2.0 ** 20, -2.0 ** 20, -2.0 ** 20), (0, 2.0 ** -40, 2.0 ** 20, 2.0 ** 20, -2.0 ** 20, -2.0 ** 20),
              (-HUGE, -HUGE, HUGE, HUGE, 0, 0), (-HUGE, -HUGE, HUGE, HUGE, 0, LEAST), (-HUGE, -HUGE, HUGE, HUGE, LEAST, 0), (0, 0, LEAST, LEAST, 2 * LEAST, 2 * LEAST), (0, 0, LEAST, 0, 0, LEAST), (0, 0, 0, LEAST, LEAST, 0), (0, 0, LEAST, 0, HUGE, LEAST), (0, 0, HUGE, LEAST, LEAST, 0)):
        side(m, *map(float, c))
    for k in range(700):
        a, b = (f32(1024), f32(1024)), (f32(1024), f32(1024))
        if k % 7 == 0:
            c = (f32(1024), f32(1024))
        elif k % 7 == 1:                                        # put on the line, rounded to f32
            t = rng.uniform(-2, 3)
            c = tuple(M.f32(p + (q - p) * t) for p, q in zip(a, b))
        elif k % 7 == 2:                                        # exactly on it, or one f32 beside it
            a, b = ((float(rng.randint(-40, 40)), float(rng.randint(-40, 40))) for _ in "ab")
            t = rng.choice((-1, .5, 2, 3))
            c = tuple(p + (q - p) * t for p, q in zip(a, b))
            if rng.random() < .6:
                c = (c[0], M.from_bits32(M.bits32(c[1]) + rng.choice((1, -1))) if c[1] else LEAST)
        elif k % 7 == 3:                                        # scales far apart
            b, t = (f32(2 ** 20), f32(2 ** 20)), rng.choice((-1.0, -2.0, .5))
            a, c = (f32(2 ** -40), f32(2 ** -40)), (b[0] * t, b[1] * t)
        elif k % 7 == 4:                                        # a far map
            a, b = ((2.0 ** 20 + rng.randint(0, 63) / 8, 2.0 ** 20 + rng.randint(0, 63) / 8) for _ in "ab")
            c = (2 * b[0] - a[0], 2 * b[1] - a[1] + rng.choice((0, 0, .125, -.125)))
        elif k % 7 == 5:                                        # f64s, as centroids and projections are: in half of them f64 has the wrong sign
            while True:
                a, b = ((rng.uniform(-9, 9), rng.uniform(-9, 9)) for _ in "ab")
                t = rng.uniform(-1, 2)
                c = tuple(p + (q - p) * t for p, q in zip(a, b))
                if k % 2 or fooled(a, b, c):
                    break
        else:                                                   # products that lose digits below f64's range, or all of them
            small = 2.0 ** -rng.choice((525, 530, 533, 536, 540))
            a, b, t = (0.0, 0.0), (rng.uniform(1, 2) * small, rng.uniform(1, 2) * small), rng.choice((1.0, 3.0, 1.5))
            c = (b[0] * t, b[1] * t * (1 + rng.choice((0, 2.0 ** -52, -2.0 ** -52, 2.0 ** -9, -2.0 ** -9))))
        side(m, *a, *b, *c)
    x, y, z = 1.25 * 2.0 ** -535, 1.75 * 2.0 ** -536, 1.5 * 2.0 ** -534
    for a, b, c in (((0, 0), (x, 0), (z, y)), ((0, 0), (0, x), (y, z)), ((0, 0), (x, 0), (0, y)), ((0, 0), (x, y), (0, z)), ((0, 0), (x, y), (z, 0)), ((0, 0), (x, y), (x, z)), ((0, 0), (x, y), (z, y))):
        side(m, *a, *b, *c, note="so small that every step but the last sees a 0")
        side(m, *b, *a, *c)
    for c in FAINT:
        side(m, *map(float.fromhex, c.split()), note="wrong by more than 2^-50 of its products")


def emit():
    m = G.Module("triangulate")
    signs(m, random.Random(2101))
    outlines(m)
    shaped(m, random.Random(2102))
    tangled(m, random.Random(2103))
    patches(m, random.Random(2104))
    walls(m)
    return m
