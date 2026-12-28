"""The golden module `bridge`: the six conversions between raasta and impetus, jantu and pavan (bridge.rs, ADR 010).

The answers are the model's (model/bridge.py), which `sweep.py --only bridges/` holds to the truth. Each is rounded once.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import bridge
from sweeps.motion import near, somewhere

from .steer import ODD, hs

QUARTER = M.f32(math.pi / 4)


def f32s(v):
    return tuple(map(M.f32, v))


def moved(m, p, r):
    p, r = f32s(p), M.f32(r)
    m.row("collider_to_obstacle", "A", hs(p, r), hs(bridge.on_the_ground(p), r))
    for name in ("velocity_3d_to_2d", "group_target_to_destination"):
        m.row(name, "A", hs(p), hs(bridge.on_the_ground(p)))


def driven(m, p, a, reach, note=""):
    p, a, reach = f32s(p), f32s(a), M.f32(reach)
    m.row("flee_point_to_repulsion", "B", hs(p, a, reach), hs(bridge.on_the_ground(p), bridge.repulsion(p, a, reach)), note)


def blown(m, wind, way, note=""):
    wind, way = f32s(wind), f32s(way)
    m.row("wind_to_movement_cost", "B", hs(wind, way), hs(bridge.wind_cost(wind, way)), note)


def climbed(m, slope, note=""):
    m.row("slope_to_speed_scale", "B", hs(slope), hs(bridge.slope_speed(M.f32(slope))), note)


def emit():
    m, rng = G.Module("bridge"), random.Random(20261228)
    here, there = (0, 0, 0), (3, 100, 4)
    for x in ODD:
        for k in range(3):
            moved(m, tuple(x if i == k else i + 1.5 for i in range(3)), x)
            driven(m, tuple(x if i == k else 0 for i in range(3)), there, 10, f"a point with {x}")
            driven(m, here, tuple(x if i == k else c for i, c in enumerate(there)), 10, f"an agent with {x}")
        driven(m, here, there, x, f"a reach of {x}")
        driven(m, there, there, x, f"on the spot, a reach of {x}")
        driven(m, (x, 0, 0), (x, 0, 0), x, f"all of it {x}")
        for k in range(4):
            of = [x if i == k else c for i, c in enumerate((-3, 2, 1, 1))]
            blown(m, of[:2], of[2:], f"with {x}")
        blown(m, (x, -x), (1, 1), f"{x} against itself")
        climbed(m, x)
    for reach in (4, 5, 6, 10, 1e30, 2.0 ** -100):
        driven(m, here, there, reach, "a right triangle")
    driven(m, here, (2e19, 0, 0), 1e20, "S11: a square that no f32 holds")
    driven(m, here, (2.0 ** -80, 0, 0), 2.0 ** -79, "one that is no f32 at all")
    for wind, way, note in (((5, 0), (1, 0), "1.1.0's test: behind"), ((-5, 0), (1, 0), "1.1.0's test: against"), ((0, 5), (1, 0), "across"), ((0, 0), (1, 0), "none"), ((-100, 0), (1, 0), "a storm against"),
                            ((100, 0), (1, 0), "one behind"), ((-10, 0), (1, 0), "just twice"), ((0, 5), (0, 1), "just a half"), ((-3, -4), (.6, .8), "at a slant"), ((1e30, -1e30), (1, 1), "two that cancel"), ((3, 4), (0, 0), "no way")):
        blown(m, wind, way, note)
    for of in ((.1, .3, .7, -.7), (1e-9, 0, 1, 0), (-1e-9, 0, 1, 0), (9.99, 1, -1, .01)):
        blown(m, of[:2], of[2:])
    top = M.bits32(M.f32(math.pi / 4 + 5e-5))
    for slope in (0.26, math.pi / 2, .5, -.5, math.pi, 1e-9, *(M.from_bits32(M.bits32(QUARTER) + k) for k in (-1, 0, 1, 2)), *(M.from_bits32(top + k) for k in range(-3, 4))):
        for s in (slope, -slope):
            climbed(m, s, "about 45 degrees" if abs(abs(s) - QUARTER) < 1e-4 else "")
    for _ in range(140):
        p, size = somewhere(rng, 3)
        moved(m, p, rng.uniform(.1, 9))
        for _ in range(2):
            driven(m, p, near(rng, p, size), size * rng.choice((.5, 1, 2, rng.uniform(.1, 5))))
        turn, speed = rng.uniform(0, 2 * math.pi), rng.uniform(-14, 9)
        blown(m, (rng.uniform(-9, 9), rng.uniform(-9, 9)), (math.cos(turn), math.sin(turn)))
        blown(m, (speed * math.cos(turn), speed * math.sin(turn)), (math.cos(turn), math.sin(turn)), "along the way")
        climbed(m, rng.uniform(-.9, .9))
    return m
