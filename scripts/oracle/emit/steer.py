"""The golden modules `steer`, `steer3d` and `blend`: steering to a point and from it, among neighbours and past obstacles, and several outputs
made one (steer.rs, steer3d.rs, blend.rs).

The answers are the model's (model/steer.py), which `sweep.py --only motion/` holds to the truth. Each is rounded once.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import jsontext as J, steer
from model.rules import EPSILON, F32_MAX
from sweeps.motion import near, somewhere

from . import json as JSON

NAN, INF, TINY = math.nan, math.inf, 2.0 ** -149
KINDS = ("seek", "flee", "arrive")
STILL = (0.0, 0.0)
ODD = (NAN, INF, -INF, -0.0, 0.0, TINY, -TINY, EPSILON, M.f32(EPSILON * .99), F32_MAX, -F32_MAX)


def hs(*values):
    out = []
    for v in values:
        out += hs(*v) if isinstance(v, (tuple, list)) else [G.h(M.f32(v))]
    return out


def speed_of(v):
    return M.f32(steer.length(v, float))


# ── to a point ──────────────────────────────────────────────────────────────────────────────────────────────────────

def to_point(m, kind, target, slow, p, s, note=""):
    target, p, s, slow = (tuple(map(M.f32, v)) if isinstance(v, (tuple, list)) else M.f32(v) for v in (target, p, s, slow))
    got = steer.stored(steer.arrive(p, target, s, slow) if kind == 2 else (steer.seek, steer.flee)[kind](p, target, s))
    m.row("compute_steer" if len(p) == 2 else "compute_steer_3d", "B", [G.i(kind), *hs(target, slow, p, s)], [*hs(got), G.h(speed_of(got))], note)


def points(m, rng, size):
    zero, one = (0.0,) * size, (3.0, 4.0, 12.0)[:size]
    for kind in range(3):
        for target, slow, p, s, note in ((one, 2, zero, 5, "outside the slow radius"), (one, 26, zero, 5, "inside it"), (one, 5 if size == 2 else 13, zero, 5, "at it"), (zero, 1, zero, 5, "there already"),
                                         ((10.0,) * size, 5, (7.0,) * size, 5, "1.1.0's bench"), (one, 0, zero, 5, "no slow radius"), (one, NAN, zero, 5, "a slow radius that is none"), (one, INF, zero, 5, "one without end"), (one, -1, zero, 5, "one below 0")):
            to_point(m, kind, target, slow, p, s, f"{KINDS[kind]}: {note}")
        for x in ODD:
            to_point(m, kind, (x, *one[1:]), 2, zero, 5, f"{KINDS[kind]}: a target at {x}")
            to_point(m, kind, (x, *zero[1:]), 2, zero, 5, f"{KINDS[kind]}: only {x} away")
            to_point(m, kind, one, 2, (x, *zero[1:]), 5, f"{KINDS[kind]}: from {x}")
            to_point(m, kind, one, 9, zero, x, f"{KINDS[kind]}: a speed of {x}")
    for _ in range(160):
        p, far = somewhere(rng, size)
        to_point(m, rng.randrange(3), near(rng, p, far), rng.choice((0, .5, 1, 2)) * far, p, rng.uniform(.1, 9))


# ── moving, wandering, flocking, obstacles ──────────────────────────────────────────────────────────────────────────

def moving(m, p, a, v, s, note=""):
    p, a, v, s = (tuple(map(M.f32, x)) if isinstance(x, tuple) else M.f32(x) for x in (p, a, v, s))
    for name, away in (("pursuit", False), ("evade", True)):
        m.row(name, "B", hs(p, a, v, s), hs(steer.stored(steer.pursuit(p, a, v, s, away=away))), note)


def wandering(m, p, v, *of, note=""):
    p, v, of = tuple(map(M.f32, p)), tuple(map(M.f32, v)), [M.f32(x) for x in of]
    m.row("wander", "B", hs(p, v, of), hs(steer.stored(steer.wander(p, v, *of))), note)


def flock(m, name, own, others, *of, note=""):
    own, others, of = tuple(map(M.f32, own)), [tuple(map(M.f32, o)) for o in others], [M.f32(x) for x in of]
    m.row(name, "B", hs(own, of, others), hs(steer.stored(getattr(steer, name)(own, others, *of))), note)


def passing(m, p, v, look, force, rocks, note=""):
    p, v, look, force = tuple(map(M.f32, p)), tuple(map(M.f32, v)), M.f32(look), M.f32(force)
    rocks = [(tuple(map(M.f32, c)), M.f32(r)) for c, r in rocks]
    m.row("avoid_obstacles", "B", hs(p, v, look, force, rocks), hs(steer.stored(steer.avoid_obstacles(p, v, rocks, look, force))), note)


def named(m):
    moving(m, (0, -5), (5, 0), (1, 0), 5, "1.1.0's test")
    moving(m, STILL, (5, 0), (-5, 0), 5, "E7: a threat that is just met")
    for x in ODD:
        moving(m, STILL, (5, 0), (0, 1), x, f"a speed of {x}")
        moving(m, STILL, (5, 0), (0, x), 5, f"a velocity of {x}")
        moving(m, STILL, (x, 0), (0, 1), 5, f"{x} away")
        wandering(m, STILL, (x, 0), 5, 2, 1, .5, note=f"at {x}")
        wandering(m, (x, x), (1, 0), 5, 2, 1, .5, note=f"where {x} is")
        wandering(m, STILL, (1, 0), 5, 2, 1, x, note=f"an angle of {x}")
        wandering(m, STILL, (1, 0), 5, x, 0, 1, note=f"a circle {x} ahead")
        flock(m, "separation", STILL, [(x, 0), (0, 2)], 5, 3, note=f"a neighbour at {x}")
        flock(m, "separation", STILL, [(1, 0), (0, 2)], x, 3, note=f"a radius of {x}")
        flock(m, "separation", STILL, [(1, 0), (0, 2)], 5, x, note=f"a force of {x}")
        flock(m, "separation", (x, 0), [(1, 0), (0, 2)], 5, 3, note=f"from {x}")
        for name in ("alignment", "cohesion"):
            flock(m, name, STILL, [(x, 0), (0, 2)], 3, note=f"a neighbour at {x}")
            flock(m, name, (1, 1), [(x, 1)], 3, note=f"one neighbour, at {x}")
            flock(m, name, STILL, [(1, 0)], x, note=f"a size of {x}")
        rock = [((5, .5), 1)]
        passing(m, STILL, (1, 0), 10, 5, [((x, .5), 1)], f"a rock at {x}")
        passing(m, STILL, (1, 0), 10, 5, [((5, .5), x)], f"one of radius {x}")
        passing(m, STILL, (x, 0), 10, 5, rock, f"at {x}")
        passing(m, STILL, (1, 0), x, 5, rock, f"looking {x} ahead")
        passing(m, STILL, (1, 0), 10, x, rock, f"a force of {x}")
        passing(m, (x, 0), (1, 0), 10, 5, rock, f"from {x}")
    for name, of in (("separation", (5, 3)), ("alignment", (3,)), ("cohesion", (3,))):
        flock(m, name, (1, 2), [], *of, note="nobody else")
        flock(m, name, (1, 2), [(1, 2)] * 3, *of, note="all on one spot")
    for many, note in (([(1, 0), (-1, 0)], "1.1.0's test: balance"), ([(1, 0), (-1.01, 0)], "all but balance"), ([(1, 0), (-1 - 2 * EPSILON, 0)], "a hair from balance"), ([(3, 0)] * 5, "a crowd on one side"),
                       ([(5, 0)], "at the radius"), ([(5 - 5 * EPSILON, 0)], "just inside it"), ([(100, 0)], "out of range"), ([(1, 0), (0, 1), (-1, 0), (0, -1)], "on all sides"), ([(1, 0), (0, 4)], "one near, one far")):
        flock(m, "separation", STILL, many, 5, 10, note=note)
    flock(m, "separation", STILL, [(2.5, 0), (0, 5 / 3)], 5, 1, note="just the whole force, or a hair off")
    flock(m, "separation", STILL, [(1, 0)], 5, -4, note="a force below 0 draws near")
    two = [((3, .5), 1), ((3, -.5), 1)]
    for rocks, note in (([], "nothing there"), ([((5, .5), 1)], "ahead, to the left"), ([((5, -.5), 1)], "to the right"), ([((5, 0), 1)], "dead ahead"), ([((-5, 0), 1)], "behind"), ([((5, 10), 1)], "far aside"), ([((5, 1), 1)], "touched"),
                        ([((0, .5), 1)], "round the agent"), ([((-.9, .9), 1)], "behind, and beside"), ([((-1, 0), 1)], "just left"), ([((10.5, 0), 1)], "at the end of the ray"), ([((11, 0), 1)], "touched by its end"), ([((15, 0), 1)], "past it"),
                        ([((8, .5), 1), ((3, .5), 1)], "the nearer one"), ([((8, -1), 6), ((5, .3), .5)], "the one entered first"), (two, "two as near"), (two[::-1], "the same, the other way round"), ([((0, 1), 1), ((0, -1), 1)], "inside neither")):
        passing(m, STILL, (1, 0), 10, 5, rocks, note)


def flocking(m, rng):
    for _ in range(140):
        p, size = somewhere(rng)
        others = [near(rng, p, size) for _ in range(rng.choice((1, 2, 3, 7, 19)))]
        if rng.random() < .3:
            others += [tuple(M.f32(2 * a - b) for a, b in zip(p, o)) for o in others[:4]]
        flock(m, "separation", p, others, size * rng.choice((.5, 1, 2)), rng.uniform(.1, 9))
        flock(m, "cohesion", p, others, rng.uniform(.1, 9))
        v = near(rng, STILL, 10)
        flock(m, "alignment", v, [v if rng.random() < .7 else near(rng, v, rng.choice((3, 1e-5))) for _ in range(rng.randint(1, 19))], rng.uniform(.1, 9))
        moving(m, p, near(rng, p, size), near(rng, STILL, rng.choice((5, 1e-3))), rng.uniform(.1, 9))
        wandering(m, p, rng.choice((near(rng, STILL, 5), STILL)), rng.uniform(.1, 9), rng.uniform(0, 5), rng.uniform(.1, 3), rng.uniform(-7, 7))
    for _ in range(320):
        p, v = rng.choice((STILL, near(rng, STILL, 9), near(rng, (1e4, -1e4), 9))), near(rng, STILL, 3)
        passing(m, p, v, rng.uniform(1, 12), rng.uniform(.1, 9), [(near(rng, p, 9), rng.uniform(.1, 4)) for _ in range(rng.choice((1, 2, 5, 12)))])


# ── documents ───────────────────────────────────────────────────────────────────────────────────────────────────────

def number_of(rng):
    return lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))


def behaviours(m, rng, ty, size):
    number = number_of(rng)
    vector = lambda: [number() for _ in range(size)]  # noqa: E731
    docs = [J.text(ty, v)[0] for v in (("Seek", [vector()]), ("Flee", [vector()]), ("Arrive", [vector(), number()]))]
    one, less, more = ("[" + ",".join(map(str, range(1, k + 1))) + "]" for k in (size, size - 1, size + 1))
    for name in ("Seek", "Flee", "Arrive"):
        for body in ("null", "{}", "[]", f"[{one}]", f"[{one},3]", f"[{one},3,4]", f"[{less}]", f"[{more},3]", f'{{"target":{one}}}', f'{{"target":{one},"slow_radius":2}}', f'{{"slow_radius":2,"target":{one},"x":[]}}', f'{{"slow_radius":1e39,"target":{one}}}',
                     f'{{"target":{one},"target":{one}}}', f'{{"target":{less},"slow_radius":1}}', f'{{"target":{one},"slow_radius":null}}', f'{{"target":{one},"slow_radius":"2"}}', '{"target":null}', "7"):
            docs.append(f'{{"{name}":{body}}}')
        docs += [f'"{name}"', f'{{"{name.lower()}":{{"target":{one}}}}}']
    docs = [d.encode() for d in docs + [f'{{"Wander":{{"target":{one}}}}}', "null", "{}"]]
    for doc in docs + JSON.mutations(docs[:3], rng, 60):
        JSON.read_row(m, ty, doc)


def structs(m, rng, ty, some):
    docs = JSON.struct_docs(ty, some)
    for doc in docs + JSON.mutations(docs[:len(some)], rng, 60):
        JSON.read_row(m, ty, doc)


def steering():
    m, rng = G.Module("steer"), random.Random(7001)
    number = number_of(rng)
    points(m, rng, 2)
    named(m)
    flocking(m, rng)
    behaviours(m, rng, "SteerBehavior", 2)
    structs(m, rng, "SteerOutput", [[[number(), number()]] for _ in range(3)])
    structs(m, rng, "Obstacle", [[[number(), number()], number()] for _ in range(3)])
    return m


def in_space():
    m, rng = G.Module("steer3d"), random.Random(7002)
    number = number_of(rng)
    points(m, rng, 3)
    behaviours(m, rng, "SteerBehavior3D", 3)
    structs(m, rng, "SteerOutput3D", [[[number() for _ in "xyz"]] for _ in range(3)])
    return m


# ── blending ────────────────────────────────────────────────────────────────────────────────────────────────────────

def weighed(m, inputs, s, note=""):
    inputs, s = [(tuple(map(M.f32, v)), M.f32(w)) for v, w in inputs], M.f32(s)
    m.row("blend_weighted", "B", hs(s, inputs), hs(steer.stored(steer.blend_weighted(inputs, s))), note)


def ranked(m, inputs, s, least, note=""):
    inputs, s, least = [(tuple(map(M.f32, v)), p, M.f32(w)) for v, p, w in inputs], M.f32(s), M.f32(least)
    told = [t for v, p, w in inputs for t in (*hs(v), G.i(p), *hs(w))]
    m.row("blend_priority", "B", [*hs(s, least), *told], hs(steer.stored(steer.blend_priority(inputs, s, least))), note)


def blending():
    m, rng = G.Module("blend"), random.Random(7003)
    number, last = number_of(rng), 2 ** 32 - 1
    for inputs, s, note in (([], 5, "nothing"), ([((3, 4), 1)], 10, "one"), ([((4, 0), 1), ((0, 4), 1)], 10, "two alike"), ([((10, 0), 3), ((0, 10), 1)], 100, "one with thrice the say"), ([((100, 0), 1)], 5, "held to the speed"), ([((10, 0), 0)], 5, "no weight"),
                            ([((5, 0), 1), ((-5, 0), 1)], 10, "against each other"), ([((3, 4), 1e-8)], 9, "S9: a small weight"), ([((3, 4), 1), ((1, 4), -1)], 9, "weights that add up to 0"), ([((4, 0), .001), ((0, 4), -.002)], 99, "to less"), ([((3, 4), 1)], 0, "no speed"),
                            ([((3, 4), 1)], -2, "a speed below 0"), ([((3, 4), 1)], NAN, "a speed that is none"), ([((3, 4), 1)], INF, "no limit"), ([((3, 4), 1)], 5, "at the limit"), ([((k, 8 - k), 1) for k in range(8)], 5, "1.1.0's bench"), ([((-0.0, 0), 1)], 5, "a zero's sign")):
        weighed(m, inputs, s, note)
    for x in ODD:
        weighed(m, [((3, 4), x), ((1, 0), 1)], 9, f"a weight of {x}")
        weighed(m, [((x, 4), 2)], 9, f"a velocity of {x}")
        ranked(m, [((3, 4), 1, 1), ((x, 1), 0, 1)], 9, 1, f"a velocity of {x} first")
        ranked(m, [((3, 4), 1, 1), ((2, 1), 0, 1)], 9, x, f"a threshold of {x}")
    for inputs, s, least, note in (([], 5, .1, "nothing"), ([((5, 0), 0, 1), ((0, 5), 1, 1)], 10, .1, "the first wins"), ([((0, 0), 0, 1), ((0, 5), 1, 1)], 10, .1, "it asks for nothing"), ([((4, 0), 0, 1), ((0, 4), 0, 1)], 10, .1, "two of one priority"),
                                   ([((0, 0), 0, 1), ((0, 5), 1, 1)], 10, 0, "a threshold of 0"), ([((9, 1), 0, 1), ((0, 1), 1, 1)], 3, 3, "S10: a threshold at the limit"), ([((3, 0), 0, 1), ((0, 1), 1, 1)], 9, 3, "just the threshold"),
                                   ([((1, 0), 3, 1), ((2, 0), 1, 1), ((3, 0), last, 1), ((4, 0), 0, 1)], 9, 5, "none is fast enough: the last"), ([((1, 0), last, 1), ((0, 2), last, 3)], 9, 5, "all in the last"), ([((1, 0), 0, 0), ((0, 2), 0, 0)], 9, 0, "no weight at all")):
        ranked(m, inputs, s, least, note)
    for _ in range(260):
        some = [(near(rng, STILL, 5), rng.choice((0, .5, 1, 1, 3, 1e-8, -1))) for _ in range(rng.randint(1, 9))]
        weighed(m, some, rng.uniform(.1, 5))
        levels = rng.choice(((0, 1, 2), (7, 7, 7), (last, 0, 5, 3), range(9)))
        s = M.f32(rng.uniform(.1, 5))
        ranked(m, [(v, rng.choice(levels), w) for v, w in some], s, rng.choice((0, .1, 1, 3, s)))
    out = lambda: [[number(), number()]]  # noqa: E731
    structs(m, rng, "WeightedSteer", [[out(), number()] for _ in range(3)])
    structs(m, rng, "PrioritizedSteer", [[out(), k, number()] for k in (0, 3, last)])
    for x in ("-1", "4294967296", "1.0", "-0", "4294967295"):
        JSON.read_row(m, "PrioritizedSteer", f'[[[1,2]],{x},1]'.encode())
    return m
