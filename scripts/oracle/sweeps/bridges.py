"""The sweeps of the bridges (ADR 010): the six conversions between plain numbers, and the outlines of impetus's colliders."""
import math
from fractions import Fraction as F

import mpfr_ref as M
from model import bridge, outline
from model.plane import NEAR
from model.rules import EPSILON, F32_MAX
from truth import bridge as truth, outline as solid
from truth.exact import Wrong, q

from . import HAIR, INF, NAN, needs, sweep
from .baking import STEEPER
from .mesh import ulp
from .motion import close, near, somewhere

f = M.f32


@sweep(4)
def driven_off(rng, rules, t):
    """How strongly an agent is driven from a point: near it, at the end of the reach, far beyond, and on maps of every size."""
    for _ in range(900):
        p, size = somewhere(rng, 3)
        unit = rng.choice((1.0, 1.0, 2.0 ** -70, 2.0 ** 60))    # squares of these leave the f32s
        a = near(rng, p, size)
        if rng.random() < .2:                                   # a right triangle with whole sides, so that it can be just the reach
            k = rng.choice(((3, 4, 5), (5, 12, 13), (-8, 15, 17), (7, -24, 25), (0, 1, 1)))
            p, a, size = (0.0, 1.0, 0.0), (float(k[0]), -3.0, float(k[1])), k[2]
        p, a = (tuple(f(c * unit) for c in v) for v in (p, a))
        reach = f(unit * size * rng.choice((1, .5, 2, 1, rng.uniform(.1, 9), 0, -1)))
        if not all(map(math.isfinite, (*p, *a, reach))):
            continue
        close(t, "flee_point_to_repulsion", (bridge.repulsion(p, a, reach, rules),), [(truth.repulsion(p, a, reach),)], HAIR, says=f"{p} {a} within {reach}")


@sweep(4)
def winds(rng, rules, t):
    """What a wind makes of a way: along it, across, against it, at both ends of the line, and of two parts that all but cancel."""
    for _ in range(900):
        turn = rng.uniform(0, 2 * math.pi)
        way = rng.choice(((1.0, 0.0), (0.0, -1.0), (f(math.cos(turn)), f(math.sin(turn))), (f(math.cos(turn)), f(math.sin(turn))), (0.0, 0.0)))
        speed = rng.choice((5.0, -10.0, rng.uniform(-14, 9), rng.uniform(-14, 9), 1e-9, 3e30))
        wind = tuple(f(speed * c + s * across) for c, s, across in zip(way, (-way[1], way[0]), [rng.choice((0, 0, rng.uniform(-30, 30), 1e6))] * 2))
        close(t, "wind_to_movement_cost", (bridge.wind_cost(wind, way, rules),), [(truth.wind_cost(wind, way),)], HAIR, says=f"{wind} on a way of {way}")


@sweep(4)
def inclines(rng, rules, t):
    """What a slope leaves of the speed, by its angle and by the corners of a ramp drawn in tenths. One over 45 degrees by less than STEEPER
    may be walked or not; one that was drawn at 45 degrees or less is."""
    for _ in range(900):
        slope = f(rng.choice((rng.uniform(-.9, .9), rng.uniform(-.9, .9), rng.uniform(-9, 9), rng.uniform(-1, 1) * 1e-9)))
        if rng.random() < .3:
            slope = M.from_bits32(M.bits32(f(math.pi / 4)) + rng.choice((-900, -2, -1, 0, 1, 2, 800, 900, rng.randint(-2000, 2000)))) * rng.choice((1, -1))
        wants = [(truth.slope_speed(slope, more),) for more in (0, STEEPER)]
        close(t, "slope_to_speed_scale", (bridge.slope_speed(slope, rules),), wants, HAIR, says=f"{slope}")
        run, unit = rng.randint(20, 80), 10
        rise = run if rng.random() < .5 else rng.randint(1, run)
        x, y = rng.randint(-900, 900), rng.randint(-900, 900)
        low, high = ((f(a / unit), f(b / unit)) for a, b in ((x, y), (x + run, y + rise)))
        slope = f(math.atan2(high[1] - low[1], high[0] - low[0]))
        got = bridge.slope_speed(slope, rules)
        want = 1 - .75 * math.atan(rise / run) / (math.pi / 4)
        t.add("a ramp drawn at 45 degrees or less", wrong="" if abs(got - want) < 1e-4 else f"{got}, not {want}", says=f"{low} to {high}")


@sweep(1)
def odd_numbers(rng, rules, t):
    """The conversions that only leave something out, what is no number, and the examples of 1.1.0's audit."""
    def says(label, got, want):
        t.add("odd numbers of the bridges", wrong="" if got == want else f"{label}: {got}, not {want}", says=label)
    here, away = (0.0, 0.0, 0.0), (3.0, 100.0, 4.0)
    says("the ground is x and z", bridge.on_the_ground((1.0, 2.0, 3.0)), (1.0, 3.0))
    says("the height does not count", bridge.repulsion(here, away, 10.0, rules), .5)
    says("nor does the way round", bridge.repulsion(away, here, 10.0, rules), .5)
    says("on the spot", [bridge.repulsion(away, away, r, rules) for r in (F32_MAX, 2.0 ** -149, 0.0)], [1.0, 1.0, 0.0])
    says("S11: 2e19 of 1e20", abs(bridge.repulsion(here, (f(2e19), 0.0, 0.0), f(1e20), rules) - .8) < 1e-6, True)
    says("half of a very short reach", bridge.repulsion(here, (2.0 ** -80, 0.0, 0.0), 2.0 ** -79, rules), .5)
    says("a reach that is none", [bridge.repulsion(here, here, r, rules) for r in (NAN, -1.0, -INF)], [0.0] * 3)
    says("a reach without end", bridge.repulsion(here, (1e30, 0.0, 0.0), INF, rules), 1.0)
    for lost in (NAN, INF, -INF):
        says(f"an agent at {lost}", [bridge.repulsion(here, (lost, 0.0, 0.0), r, rules) for r in (5.0, INF)], [0.0] * 2)
        says(f"a point at {lost}", [bridge.repulsion((0.0, 0.0, lost), here, r, rules) for r in (5.0, INF)], [0.0] * 2)
        says(f"one height at {lost}", bridge.repulsion((0.0, lost, 0.0), away, 10.0, rules), .5)
    says("both at the same end of the world", bridge.repulsion((INF, 0.0, 0.0), (INF, 0.0, 0.0), 5.0, rules), 0.0)
    east = (1.0, 0.0)
    says("a wind that is none", [bridge.wind_cost(w, east, rules) for w in ((NAN, 0.0), (0.0, NAN), (0.0, INF))], [1.0] * 3)
    says("a way that is none", [bridge.wind_cost((-5.0, 0.0), w, rules) for w in ((NAN, 0.0), (0.0, 0.0))], [1.0] * 2)
    says("a wind without end", [bridge.wind_cost((w, 0.0), (1.0, 1.0), rules) for w in (INF, -INF)], [.5, 2.0])
    says("two that cancel", bridge.wind_cost((INF, -INF), (1.0, 1.0), rules), 1.0)
    says("a slope that is none", bridge.slope_speed(NAN, rules), 0.0)
    says("one without end", [bridge.slope_speed(s, rules) for s in (INF, -INF)], [0.0] * 2)
    says("level ground", [bridge.slope_speed(s, rules) for s in (0.0, -0.0)], [1.0] * 2)
    says("just 45 degrees", [abs(bridge.slope_speed(s * f(math.pi / 4), rules) - .25) < EPSILON for s in (1, -1)], [True] * 2)
    says("3 seconds of arc more", bridge.slope_speed(f(math.pi / 4 + 1.5e-5), rules) > .249, True)
    says("20 seconds of arc more", bridge.slope_speed(f(math.pi / 4 + 1e-4), rules), 0.0)


# ── the outlines of colliders ───────────────────────────────────────────────────────────────────────────────────────

UPRIGHT = (0.0, 0.0, 0.0, 1.0)


def a_pose(rng):
    """(offset, position, rotation) of a collider: upright, turned about the vertical, tilted by a little, lying, or any way at all."""
    def about(axis, angle):
        return (*(c * math.sin(angle / 2) for c in axis), math.cos(angle / 2))
    any_ = [rng.gauss(0, 1) for _ in range(4)]
    full = math.sqrt(sum(c * c for c in any_))
    turn = rng.choice((UPRIGHT, about((0.0, 1.0, 0.0), rng.uniform(-4, 4)), about((0.0, 0.0, 1.0), 10 ** rng.uniform(-9, -1)), about((1.0, 0.0, 0.0), math.pi / 2),
                       about((1.0, 0.0, 0.0), math.pi / 2 - 10 ** rng.uniform(-9, -1)), *[tuple(c / full for c in any_)] * 3))
    far = rng.choice((0, 0, 10, 1e4, 1e7))
    offset = rng.choice(((0.0, 0.0, 0.0), tuple(rng.uniform(-2, 2) for _ in range(3))))
    return offset, (rng.uniform(-far, far), rng.uniform(-3, 3) * rng.choice((1, 1, 1, 100)), rng.uniform(-far, far)), turn


def a_band(rng, bottom, top):
    """Two heights about a solid's: through it, just at its ends, off them by about NEAR, or without an end."""
    size = top - bottom
    ends = [bottom + size * rng.uniform(-.2, 1.2), bottom + size * rng.uniform(-.2, 1.2), bottom, top, bottom + NEAR * rng.uniform(0, 2), top - NEAR * rng.uniform(0, 2)]
    low, high = sorted(rng.sample(ends, 2))
    return rng.choice(((low, high), (low, high), (low, high), (low, low), (low, INF), (-INF, high)))


def end(h):
    return None if math.isinf(h) else q(h)


def in_the_way(got, bottom, top, low, high, hair):
    """Raises unless what is said of whether a solid is in the way is right; True when it is, False when it is not or nobody can tell."""
    near = q(NEAR)
    sure = [h for h in ((top - q(low) - near) if low > -INF else 1, (q(high) - near - bottom) if high < INF else 1)]
    if any(abs(h) <= hair for h in sure):
        return False
    if (got is None) == all(h > 0 for h in sure):
        raise Wrong(f"{'not ' if got is None else ''}in the way, from {float(bottom)} to {float(top)}")
    return got is not None


def widest(v):
    return max(abs(float(c)) for c in v)


@sweep(4)
def solids(rng, rules, t):
    """Boxes, hulls and segments against what they cover, exactly, of a band that is a hair wider and one that is a hair narrower."""
    for _ in range(190):
        offset, at, turn = a_pose(rng)
        kind = rng.choice((outline.BOX, outline.BOX, outline.CONVEX_HULL, outline.SEGMENT))
        size = rng.choice((1, 1, 30, .01))
        if kind == outline.BOX:
            of = tuple(rng.choice((.5, 1.0, rng.uniform(.05, 3), 0.0 if rng.random() < .2 else 2.0)) * size for _ in range(3))
            points, edges = solid.box_edges(of)
        else:
            n = 2 if kind == outline.SEGMENT else rng.choice((1, 2, 3, 4, 6, 9, 14))
            of = [tuple(rng.choice((rng.uniform(-2, 2), rng.randint(-2, 2) / 2.0)) * size for _ in range(3)) for _ in range(n)]
            points, edges = [tuple(map(q, p)) for p in of], [(a, b) for a in range(n) for b in range(a)]
        points = solid.placed(points, offset, at, turn)
        bottom, top = min(p[1] for p in points), max(p[1] for p in points)
        low, high = a_band(rng, float(bottom), float(top))
        hair = F(HAIR * (widest(at) + widest(offset) + 3 * size + (abs(low) if low > -INF else 0) + (abs(high) if high < INF else 0)))
        says = f"{kind} {of} off {offset} at {at} by {turn}, from {low} to {high}"

        def judge():
            got = outline.outline((kind, of), offset, at, turn, low, high)
            if not in_the_way(got, bottom, top, low, high, hair):
                return 0
            wide = solid.covered(points, edges, *(h if h is None else h + s * hair for h, s in ((end(low), -1), (end(high), 1))))
            tight = [end(low), end(high)]
            tight = [h if h is None else h + s * hair for h, s in zip(tight, (1, -1))]
            tight = [] if None not in tight and tight[0] > tight[1] else solid.covered(points, edges, *tight)
            solid.convex([tuple(map(q, c)) for c in got[1]])
            solid.same(got[1], tight, wide, hair + F(.75 * max(ulp(c) for p in got[1] for c in p)))
            if kind == outline.BOX and len(got[1]) > 12:
                raise Wrong(f"{len(got[1])} corners of a box")
            return 0
        t.judge("a box, a hull or a segment", says, judge)


@sweep(8)
def capsules(rng, rules, t):
    """Capsules: upright ones and balls against the disc that they cover; others against how far they reach over each side of the polygon,
    which has to hold them, to touch them with every side, and to have no corner farther off than a 64th of the radius."""
    for _ in range(42):
        offset, at, turn = a_pose(rng)
        r, half = rng.choice((.5, .3, rng.uniform(.01, 3), rng.uniform(.01, 3), 0.0)), rng.choice((0.0, .5, 1.0, rng.uniform(.1, 4), 40.0))
        kind = rng.choice((outline.BALL, *[outline.CAPSULE] * 4))
        axis = solid.turned(turn, (0.0, half if kind == outline.CAPSULE else 0.0, 0.0))
        middle = solid.placed([(0.0, 0.0, 0.0)], offset, at, turn)[0]
        bottom, top = middle[1] - abs(axis[1]) - q(r), middle[1] + abs(axis[1]) + q(r)
        low, high = a_band(rng, float(bottom), float(top))
        hair = F(HAIR * (widest(at) + widest(offset) + half + r + (abs(low) if low > -INF else 0) + (abs(high) if high < INF else 0)))
        says = f"{'a ball' if kind == outline.BALL else half} by {r}, off {offset} at {at} by {turn}, from {low} to {high}"

        def judge():
            got = outline.outline((kind, (r,) if kind == outline.BALL else (half, r)), offset, at, turn, low, high)
            if not in_the_way(got, bottom, top, low, high, hair):
                return 0
            lo, hi = (h if h is None else h - middle[1] for h in (end(low), end(high)))
            if got[0] == "circle":
                if axis[0] or axis[2]:
                    raise Wrong("a circle for one that leans")
                part = solid.ball(0, r, lo and lo - abs(axis[1]) if lo is not None else None, hi + abs(axis[1]) if hi is not None else None)
                off = max(abs(q(a) - b) for a, b in zip(got[1], (middle[0], middle[2])))
                if off > hair + F(.5 * max(map(ulp, got[1]))) or abs(q(got[2]) ** 2 - part) > 2 * q(r) * (hair + F(.5 * ulp(got[2]))) + hair ** 2:
                    raise Wrong(f"a circle about {got[1]} of {got[2]}, not of {float(part) ** .5}")
                return 0
            corners = [tuple(map(q, c)) for c in got[1]]
            solid.convex(corners)
            room = hair + F(.75 * max(ulp(c) for p in got[1] for c in p))
            flat = [(c[0] - middle[0], c[1] - middle[2]) for c in corners]
            steep = float(hair) * (1 + math.sqrt(r / (2 * NEAR)))        # what a hair of the band's height moves of a disc: a ball is cut NEAR deep at least
            sides = [(a, (b[1] - a[1], a[0] - b[0])) for a, b in zip(flat, [*flat[1:], flat[0]])]
            if len(flat) == 1:                                  # so far away that all of it is one place to an f32
                sides = [(flat[0], way) for way in ((F(1), F(0)), (F(-1), F(0)), (F(0), F(1)), (F(0), F(-1)))]
            for a, way in sides:
                far = solid.reach(way, axis, r, lo, hi)
                size = math.hypot(*map(float, way))
                off = float((way[0] * a[0] + way[1] * a[1]) / F(size)) - float(far)
                if off < -float(room) - steep:
                    raise Wrong(f"it reaches {-off:.3g} over a side of {size:.3g}")
                if off > float(room) + steep and size > 50 * float(room):
                    raise Wrong(f"a side of {size:.3g} is {off:.3g} away from it")
            for p in flat:
                if (off := stands_off(tuple(map(float, p)), tuple(map(float, axis)), r, lo, hi)) > outline.FINE * r + 2 * float(room):
                    raise Wrong(f"a corner {off / r:.3g} of the radius away from it")
            return 0
        t.judge("a ball or a capsule", says, judge)


def stands_off(p, axis, r, lo, hi):
    """How far a point is, at the most, from what a capsule in a band covers: the least, along the axis, of how far it is from the disc there."""
    lo, hi = -INF if lo is None else float(lo), INF if hi is None else float(hi)
    least, most = -1.0, 1.0
    if axis[1]:
        ends = sorted(((lo - r) / axis[1], (hi + r) / axis[1]))
        least, most = max(least, ends[0]), min(most, ends[1])

    def off(s):
        d = max(0.0, lo - s * axis[1], s * axis[1] - hi)
        return math.hypot(p[0] - s * axis[0], p[1] - s * axis[2]) - math.sqrt(max(0.0, r * r - d * d))
    for _ in range(100):
        a, b = least + (most - least) / 3, most - (most - least) / 3
        least, most = (least, b) if off(a) < off(b) else (a, most)
    return max(0.0, off((least + most) / 2))


@sweep(1)
def odd_outlines(rng, rules, t):
    """What is refused, what is not in the way, and shapes whose outline a drawing shows."""
    def says(label, got, want):
        t.add("odd outlines", wrong="" if got == want else f"{label}: {got}, not {want}", says=label)

    def of(shape, at=(0.0, 0.0, 0.0), turn=UPRIGHT, low=.1, high=2.0, offset=(0.0, 0.0, 0.0), **more):
        try:
            return outline.outline(shape, offset, at, turn, low, high, **more)
        except outline.Refused:
            return "refused"
    box, ball, pill, line = (outline.BOX, (1.0, 1.0, .5)), (outline.BALL, (1.0,)), (outline.CAPSULE, (1.0, .5)), (outline.SEGMENT, ((0.0, 0.0, 0.0), (4.0, 4.0, 0.0)))
    lies = (0.0, 0.0, math.sqrt(.5), math.sqrt(.5))
    plate = [(-1.0, -.5), (1.0, -.5), (1.0, .5), (-1.0, .5)]
    says("a box", of(box), ("poly", plate))
    says("the same as a hull, its points in any order", [of((outline.CONVEX_HULL, rng.sample([(x, y, z) for x in (-1.0, 1.0) for y in (-1.0, 1.0) for z in (-.5, .5)], 8))) for _ in range(3)], [("poly", plate)] * 3)
    says("one that is moved with its body", of(box, (5.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), offset=(2.0, 0.0, 1.0)), ("poly", [(2.0, -1.5), (4.0, -1.5), (4.0, -.5), (2.0, -.5)]))
    says("a ball at its middle, above it and below", [of(ball, (0.0, y, 0.0), low=0.0)[2] for y in (1.0, -.6, 2.6)], [1.0, M.f32(.8), M.f32(.8)])
    says("a capsule that stands", [of(pill, (3.0, y, 4.0), low=0.0) for y in (1.0, -1.3, 3.3)], [("circle", (3.0, 4.0), r) for r in (.5, M.f32(.4), M.f32(.4))])
    says("one that is upside down", of(pill, (3.0, 1.0, 4.0), (1.0, 0.0, 0.0, 0.0)), ("circle", (3.0, 4.0), .5))
    flat = of(pill, (0.0, .5, 0.0), lies, 0.0)
    says("one that lies", (flat[0], min(p[1] for p in flat[1]), max(p[1] for p in flat[1]), max(p[0] for p in flat[1]), 20 < len(flat[1]) < 50), ("poly", -.5, .5, 1.5, True))
    says("one without a radius", [of((outline.CAPSULE, (1.0, 0.0)), turn=q_, low=-3.0) for q_ in (lies, UPRIGHT)], [("poly", [(-1.0, 0.0), (1.0, 0.0)]), ("circle", (0.0, 0.0), 0.0)])
    says("one without a length", of((outline.CAPSULE, (0.0, .5)), turn=lies, low=0.0), ("circle", (0.0, 0.0), .5))
    says("a slanted wall", of(line, low=1.0), ("poly", [(1.0, 0.0), (2.0, 0.0)]))
    says("a post", of((outline.SEGMENT, ((3.0, 0.0, 1.0), (3.0, 9.0, 1.0)))), ("poly", [(3.0, 1.0)]))
    says("a floor just as high as the band is low", [of((outline.BOX, (50.0, .1, 50.0)), (0.0, y, 0.0), low=.3) for y in (.2, .2 + 9e-5, .1)], [None] * 3)
    says("one that is higher", of((outline.BOX, (50.0, .1, 50.0)), (0.0, .2002, 0.0), low=.3) is not None, True)
    says("a ceiling just as low as the band is high", [of(box, (0.0, y, 0.0)) for y in (3.0, 3.0 - 9e-5, 7.0)], [None] * 3)
    says("just 10⁻⁴ within the band", [of(box, low=1.0 - 1e-4, high=9.0), of(box, low=-9.0, high=-1.0 + 1e-4)], [None] * 2)
    says("a hair more", [of(box, low=1.0 - 1.0001e-4, high=9.0), of(box, low=-9.0, high=-1.0 + 1.0001e-4)], [("poly", plate)] * 2)
    cup = [(0.0, -1.0, 0.0), (2.0, 1.0, 0.0), (-1.0, 1.0, 2.0), (-1.0, 1.0, -2.0)]
    says("a cup as high as the band", of((outline.CONVEX_HULL, cup), low=0.0, high=1.0), ("poly", [(-1.0, -2.0), (2.0, 0.0), (-1.0, 2.0)]))
    says("a place below 0 that f32 has as 0", str(of(ball, (-1e-50, 0.0, -1e-50))[1]), "(0.0, 0.0)")
    says("a sensor", of(box, sensor=True), None)
    says("no points", of((outline.CONVEX_HULL, [])), None)
    says("what no body touches", [of((k, ())) for k in (outline.TRI_MESH, outline.HEIGHTFIELD, 7, -1)], ["refused"] * 4)
    says("no band", [of(box, low=a, high=b) for a, b in ((NAN, 1.0), (0.0, NAN), (1.0, .9))], ["refused"] * 3)
    says("a band without ends", [of(box, low=-INF, high=INF), of(ball, low=-INF, high=INF)], [("poly", plate), ("circle", (0.0, 0.0), 1.0)])
    says("a band of one height", of(box, low=0.0, high=0.0), ("poly", plate))
    says("a size below 0, or none", [of(s) for s in ((outline.BALL, (-1.0,)), (outline.BALL, (NAN,)), (outline.CAPSULE, (-1.0, 1.0)), (outline.CAPSULE, (1.0, INF)), (outline.BOX, (1.0, -1.0, 1.0)),
                                                     (outline.SEGMENT, ((0.0, NAN, 0.0), (1.0, 1.0, 1.0))))], ["refused"] * 6)
    says("a body that is nowhere", [of(box, (NAN, 0.0, 0.0)), of(box, turn=(0.0, INF, 0.0, 1.0)), of(box, offset=(0.0, 0.0, NAN)), of(box, (1e39, 0.0, 0.0)), of(box, (-1e39, 0.0, 0.0))], ["refused"] * 5)


needs("f64", "driven_off winds inclines odd_numbers")
needs("slope_snapped", "inclines odd_numbers")
needs("finite_only", "odd_numbers")
