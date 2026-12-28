"""The sweeps of the bridges (ADR 010): the six conversions between plain numbers."""
import math
from fractions import Fraction as F

import mpfr_ref as M
from model import bridge
from model.rules import EPSILON, F32_MAX
from truth import bridge as truth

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


needs("f64", "driven_off winds inclines odd_numbers")
needs("slope_snapped", "inclines odd_numbers")
needs("finite_only", "odd_numbers")
