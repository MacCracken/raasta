"""The golden modules `rvo` and `crowd`: half-planes, the best velocity, and groups of agents tick by tick (rvo.rs, crowd.rs).

The answers are the model's (model/rvo.py), which `sweep.py --only motion/` holds to the truth.
"""
import copy
import math
import random

import golden as G
import mpfr_ref as M
from model import rvo as V
from model.rules import EPSILON, F32_MAX
from sweeps.motion import near, pair, scene, some_planes, some_walls

from . import json as JSON
from .steer import INF, NAN, ODD, STILL, hs, number_of, structs

TICK = M.from_decimal32("0.016")


def agent(at, v=STILL, want=STILL, r=.5, most=2.0):
    return V.RvoAgent(tuple(map(float, at)), tuple(map(M.f32, v)), tuple(map(M.f32, want)), M.f32(r), M.f32(most))


def told_of(a):
    return [*map(G.f, a.position), *hs(a.velocity, a.preferred, a.radius, a.max_speed)]


# ── a pair, and a set of planes ─────────────────────────────────────────────────────────────────────────────────────

def planes_of(m, a, b, tau, note=""):
    tau = M.f32(tau)
    for one, other in ((a, b), (b, a)):
        try:
            got = V.orca_half_plane(one, other, tau)
        except ValueError:
            got = None
        m.row("compute_orca_half_plane", "B", [G.h(tau), *told_of(one), *told_of(other)], hs(got) if got else [G.err("InvalidParameter")], note)


def solved(m, planes, want, most, note=""):
    planes, want, most = [tuple(tuple(map(M.f32, x)) for x in p) for p in planes], tuple(map(M.f32, want)), M.f32(most)
    m.row("solve_velocity", "B", hs(want, most, planes), hs(V.solve_velocity(planes, want, most)), note)


def pairs(m, rng):
    head = agent(STILL, (1, 0)), agent((3, 0), (-1, 0))
    for tau in (5, 2, .5, 1e-5, 0, -1, *ODD):
        planes_of(m, *head, tau, f"head on, a horizon of {tau}")
        planes_of(m, agent(STILL), agent((.5, 0), (0, 1)), tau, f"overlapping, a horizon of {tau}")
    for a, b, note in ((agent(STILL, (-1, 0)), agent((5, 0), (1, 0)), "apart"), (agent(STILL, (1, .2), r=1), agent((4, 0), (-1, 0), r=1), "the left leg"), (agent(STILL, (1, 0)), agent((3, -3), (0, 1)), "crossing"), (agent(STILL), agent(STILL), "one spot"),
                       (agent(STILL, (1, 2)), agent(STILL, (1, 2)), "one spot, one velocity"), (agent(STILL, (0, 1)), agent(STILL, (1, 2)), "one spot, two velocities"), (agent(STILL, r=0), agent((1, 0), r=0), "without radii"), (agent(STILL, r=0), agent(STILL, r=0), "without radii, on one spot"),
                       (agent(STILL, (1, 0)), agent((1, 0)), "touching"), (agent(STILL, (1, 0)), agent((.5, 0)), "about to land on it"), (agent((1e6, 1e6), (1, 0)), agent((1e6 + 3, 1e6), (-1, 0)), "far out"), (agent(STILL, r=-1), agent((3, 0), r=.25), "radii below 0")):
        for tau in (5, 2):
            planes_of(m, a, b, tau, note)
    for x in ODD:
        planes_of(m, agent(STILL, (x, 0)), agent((3, 0)), 2, f"a velocity of {x}")
        planes_of(m, agent((x, 0), (1, 0)), agent((3, 0)), 2, f"one at {x}")
        planes_of(m, agent(STILL, (1, 0), r=x), agent((3, 0)), 2, f"a radius of {x}")
    for _ in range(220):
        a, b = pair(rng)
        planes_of(m, a, b, rng.uniform(.3, 5))


def velocities(m, rng):
    up, down, left, right = (0, 1), (0, -1), (-1, 0), (1, 0)
    for planes, want, most, note in (([], (1, 0), 5, "nothing in the way"), ([], (10, 0), 5, "held to the speed"), ([], (1e20, 0), 2, "S11: a wish of 1e20"), ([(STILL, left)], right, 5, "not to the right"), ([((0, 1), down), ((0, -1), up)], (3, 3), 5, "a corridor"), ([((100, .75), up), ((100, -.75), down)], STILL, 1, "a point far along the line"),
                                     ([(STILL, up), ((-2, 0), (-1, 1)), ((0, 1), down)], (0, 5), 10, "between parallels"), ([((-1, 0), left)], (1, 5), 2, "on the circle"), ([((5, 0), right), (STILL, (1, -1))], (0, 10), 20, "a corner"), ([((0, .5), (-1, 1)), ((-100, 1), down)], (2, 5), 10, "no way, near a corner"),
                                     ([((1, 0), left), ((2, 0), right)], (5, .5), 10, "squeezed"), ([((1, 0), left), ((2, 0), right)], STILL, 10, "squeezed at rest"), ([(STILL, STILL), ((0, 6), up)], STILL, 5, "S4: a plane without a direction, and one out of reach"), ([((INF, 0), right), ((0, 1), up)], right, 2, "a plane that is nowhere"),
                                     ([((0, NAN), right)], right, 2, "a point that is none"), ([((0, 0), (NAN, 1))], right, 2, "a normal that is none"), ([((0, 0), (INF, 1))], right, 2, "one without end"), ([((1, 0), (40, 0))], STILL, 5, "a long normal"), ([((1, 0), (1e-9, 0))], STILL, 5, "a short one"),
                                     ([((1, 1), right), ((1, 1), up), ((1, 1), left), ((1, 1), down)], (5, 5), 5, "one point is left"), ([((3, 0), right)], STILL, 3, "touching the circle"), ([((3, 0), right)] * 4, STILL, 2, "the same out of reach, four times"), ([((2, 0), right), ((-2, 0), left), ((0, 2), up), ((0, -2), down)], (.3, .1), 5, "outward on all sides")):
        solved(m, planes, want, most, note)
        for limit in (0, 1e6, 1e18, INF):
            solved(m, planes, want, limit, f"{note}, a limit of {limit:g}")
    for x in ODD:
        solved(m, [((1, 0), left), ((0, 1), (-3, -4))], (5, 5), x, f"a limit of {x}")
        solved(m, [((1, 0), left), ((0, 1), (-3, -4))], (5, x), 4, f"a wish of {x}")
    for _ in range(700):
        planes = some_planes(rng)
        limit = rng.choice((2, 2, 1, rng.uniform(.1, 9), 0, 1e3, 1e9, F32_MAX, INF))
        solved(m, planes, rng.choice((near(rng, STILL, 3), near(rng, STILL, 3), STILL, (1e20, 1.0), (min(limit, 9.0), 0.0))), limit)
    away = random.Random(70071)                                 # beside one that is far away, and must not loosen the others
    for far in (1e3, 1e6, 1e8, 1e10, 1e30):
        for limit in (5, 1e9, INF):
            solved(m, [(right, right), ((0, -far), up), (left, left)], (5, 0), limit, f"squeezed, and a plane {far:g} away, a limit of {limit:g}")
    for _ in range(120):
        planes, turn, far = some_planes(away), away.uniform(0, math.tau), 10 ** away.uniform(3, 12)
        n = math.cos(turn), math.sin(turn)
        planes.insert(away.randint(0, len(planes)), (tuple(-far * c for c in n), n))
        solved(m, planes, away.choice((near(away, STILL, 3), STILL)), away.choice((2, 1e6, 1e14, INF)))
    walls = [((-3, 1), (1, 1)), ((0, -3), (-2, 3)), ((1, -3), (-2, -3))]
    rest = [(STILL, (1, -5)), (right, right), ((-3, 0), (-1, 4))]
    alike = [((-1, 0), (-7997575, -1032188)), ((-1, 0), (-2628321, -339218))]
    for limit in (10, 50, 1e6, INF):
        for k in (1, 3, 7, 11):
            solved(m, [*walls, ((-3, 1), (k, k))], up, limit, f"squeezed, and a wall again with a normal {k} times as long, a limit of {limit:g}")
            solved(m, [*rest, (STILL, (k, -5 * k))], (-1, 1), limit, f"the same with one that goes through rest, {k} times as long, a limit of {limit:g}")
            solved(m, [((0, 1), (2, -5)), ((0, 1), (-2 * k, 5 * k))], right, limit, f"back to back, the one normal {k} times as long, a limit of {limit:g}")
            solved(m, [((0, 1), (2, -5)), ((0, 2), (-2 * k, 5 * k))], right, limit, f"back to back with nothing between, the one normal {k} times as long, a limit of {limit:g}")
        solved(m, alike, (1.1138850450515747, 1.2467279434204102), limit, f"almost alike, and not parallel, a limit of {limit:g}")
    # Three walls each: two back to back through rest, or so near that they overlap by a hair, and one across them.
    for planes, want in (([((-4, 10), (-10, -4)), ((2, -5), (15, 6)), ((2, -3), (2, 2))], (1, -4)), ([((10, 4), (-4, 10)), ((-25, -10), (6, -15)), ((-35, 45), (12, 9))], (-4, 1)),
                         ([((75, 30), (-8, 20)), ((75, 30), (6, -15)), ((-9, -1), (0, 4))], (-4, 1)), *(([((-2.0 ** -k, -2.0 ** -k), (-1, -1)), (STILL, (9, 9)), ((-2, 1), (2, -9))], (0, 3)) for k in range(24, 60, 3))):
        for limit in (5, 50, INF):
            solved(m, planes, want, limit, f"back to back near rest, and one across, a limit of {limit:g}")
    # One line, given again by points along it; and points as far along as they go.
    for planes, want in (([((-58, 60), (6, 6)), ((194, -192), (4, 4)), ((-136, 138), (-12, -12)), ((-244, 246), (12, 12))], (1, 0)), ([((909, 308), (-33, 99)), ((-3, 4), (-3, 9)), ((1200, 405), (6, -18)), ((-3, 4), (-63, 189))], (4, 4)),
                         ([((0, -1), (-45, -35)), ((-105, 134), (-27, -21)), ((0, -1), (9, 7)), ((91, -118), (-36, -28))], (-3, -2)), ([((-180, -543), (-9, 3)), ((-102, -309), (-54, 18)), ((-36, -111), (18, -6)), ((0, -3), (-45, 15)), ((246, 735), (-18, 6))], (-2, -3)),
                         ([((-397, -633), (-40, 25)), ((18, 31), (-72, 45)), ((-1127, -1801), (56, -35)), ((-2, -1), (-48, 30)), ((-537, -857), (-40, 25))], (3, 3)), *(([((4 * 2.0 ** k, -3 * 2.0 ** k), (3, 4))], (-1, -2)) for k in (20, 30, 40, 60, 100))):
        for limit in (10, 50, INF):
            solved(m, planes, want, limit, f"one line, by points along it, a limit of {limit:g}")
    # Through one point, and one that cuts it off: they leave a narrow wedge.
    for planes, want in (([((2, -5), (19, -58)), ((2, -5), (-19, 59)), ((2, -5), (54, -60)), ((1.984375, -4.984375), (-16, 50))], (-3, -1)), ([((-2, -4), (-53, -37)), ((-2, -4), (54, 37)), ((-2, -4), (-47, -69)), ((-1.984375, -4.015625), (51, 35))], (-4, 4)),
                         ([((0, -4), (339, 333)), ((0, -4), (-371, -375)), ((0, -4), (6, -10)), ((.03125, -4.03125), (-293, -297))], (0, -3)), ([((0, 1), (831, 3307)), ((0, 1), (-6580, -26371)), ((0, 1), (31, 22)), ((.25, .9375), (-8009, -32053)), ((0, 1), (11, -24))], (-3, 3))):
        for limit in (5, 10, 1e6, INF):
            solved(m, planes, want, limit, f"a narrow wedge whose point is cut off, a limit of {limit:g}")
    # Out of reach by so much that f64 cannot tell which is broken most.
    for planes, want in (([((0, -2), up), ((0, -1e8), down), ((1e8, 0), right), ((0, -1e8), down)], (-2, 0)), ([((5e11, 12e11), (5, 12)), ((-12e11, 5e11), (-12, 5)), ((5e11, 12e11), (5, 12))], (-1, -3)), ([((0, -1e11), down), ((-1e11, 0), left), ((0, -1e11), down), ((3, 4), (3, 4))], up)):
        for limit in (1, 5):
            solved(m, planes, want, limit, f"far out of reach, a limit of {limit:g}")
    again = random.Random(70073)
    for kind in ("often", "across", "corner"):                  # the replay takes rows of 128 numbers at the most
        for _ in range(60):
            solved(m, some_walls(again, kind)[:30], (again.randint(-4, 4), again.randint(-4, 4)), again.choice((10, 50, 1e6, INF)), f"walls {kind}")
    twice = random.Random(70072)
    for kind in ("again", "back", "close"):
        for _ in range(60):
            solved(m, some_walls(twice, kind), (twice.randint(-4, 4), twice.randint(-4, 4)), twice.choice((10, 50, 1e6, INF)), f"walls {kind}")


# ── groups ──────────────────────────────────────────────────────────────────────────────────────────────────────────

def moved(m, group, tau, far, dt, ticks, note=""):
    """Where all are after so many ticks, and how fast. `far` None is the default distance."""
    tau, far, dt = M.f32(tau), None if far is None else M.f32(far), M.f32(dt)
    told = [G.i(ticks), *hs(tau), G.NONE if far is None else G.h(far), G.h(dt), *(t for a in group for t in told_of(a))]
    try:
        sim = V.RvoSimulation(tau, far)
    except ValueError:
        m.row("RvoSimulation::step", "S", told, [G.err("InvalidParameter")], note)
        return
    for a in group:
        sim.add_agent(copy.copy(a))
    for _ in range(ticks):
        sim.step(dt)
    out = [t for a in sim.agents for t in (*map(G.f, a.position), *hs(a.velocity))]
    m.row("RvoSimulation::step", "S", told, out or [G.i(0)], note)


def crowded(m, group, tau, size, most, dt, ticks, note=""):
    """As `moved`, with how many were in each one's cell before the last tick, asked from where it stands now."""
    tau, size, most, dt = map(M.f32, (tau, size, most, dt))
    told = [G.i(ticks), *hs(tau, size, most, dt), *(t for a in group for t in told_of(a))]
    try:
        sim = V.CrowdSimulation(tau, size, most)
    except ValueError:
        m.row("CrowdSimulation::step", "S", told, [G.err("InvalidParameter")], note)
        return
    for a in group:
        sim.rvo.add_agent(copy.copy(a))
    for _ in range(ticks):
        sim.step(dt)
    out = [t for a in sim.rvo.agents for t in (*map(G.f, a.position), *hs(a.velocity), G.h(sim.density_at(tuple(map(M.f32, a.position)))))]
    m.row("CrowdSimulation::step", "S", told, out or [G.i(0)], note)


def ring(n, radius, s=2.0):
    out = []
    for k in range(n):
        at = M.f32(M.f32(math.cos(math.tau * k / n)) * radius), M.f32(M.f32(math.sin(math.tau * k / n)) * radius)
        size = math.hypot(*at)
        out.append(agent(at, want=(-at[0] / size * s, -at[1] / size * s)))
    return out


def odd_groups():
    one = agent(STILL, want=(1, 0))
    for x in ODD:
        yield [one, agent((x, 0), want=(1, 0))], f"one at {x}"
        yield [one, agent((1.5, 0), (x, 0))], f"a velocity of {x}"
        yield [agent(STILL, want=(x, 1)), agent((1.5, 0))], f"a wish of {x}"
        yield [agent(STILL, want=(1, 0), r=x), agent((1.5, 0))], f"a radius of {x}"
        yield [agent(STILL, want=(1, 0), most=x), agent((1.5, 0), want=(-1, 0), most=x)], f"a limit of {x}"
    yield [], "nobody"
    yield [one], "alone"
    yield [one, agent((5, 0), want=(-1, 0))], "head on"
    yield [agent(STILL), agent(STILL)], "on one spot"
    yield [agent(STILL), agent(STILL), agent(STILL)], "three on one spot"
    yield [agent(STILL), agent((0, .9), (0, -1)), agent((0, -.9), (0, 1))], "S3: squeezed"
    yield [agent((0, y), (100, 0), most=1, r=1) for y in (0, .5, -.5)], "1.1.0's dense overlap"
    yield [agent((-5, 0), want=(1, 0)), agent((5, 0), want=(-1, 0)), agent((0, -5), want=(0, 1)), agent((0, 5), want=(0, -1))], "1.1.0's crossing"
    yield [agent((3 * k, 0), want=(1, 0)) for k in (3, 0, 2, 1)], "a row, out of order"
    yield [agent((1e18 * k, -1e18), want=(1, 0)) for k in (-9, 9, 0)], "past the last cell"


def shut_in():
    """One without a speed limit who wants to go to the right, in a ring of six that touch it; and one more who is far away, or soon will be."""
    ring_ = [agent((.99 * math.cos(a), .99 * math.sin(a)), most=0) for a in ((k + .3) * math.tau / 6 for k in range(6))]
    for other, note in ((None, "nobody else"), (agent((0, 1e6), most=0), "one 10⁶ away"), (agent((0, 1e9), most=0), "one 10⁹ away"), (agent((0, 1e11), most=0), "one 10¹¹ away"), (agent((0, 10), (0, 1e11), most=0), "one that flies off")):
        yield [agent(STILL, want=(5, 0), most=INF), *ring_, *([other] if other else [])], f"shut in, and {note}"


def between(rng):
    """One at rest between two that touch it from opposite sides, and a third ahead that it reaches if it slides out."""
    turn, (left, right) = rng.uniform(0, math.tau), (rng.choice((.5, 1.0, 2.0)) for _ in "ab")
    (x, y), ahead, aside, fast = (math.cos(turn), math.sin(turn)), rng.uniform(1.5, 3), rng.uniform(-.5, .5), rng.uniform(1, 2)
    who = agent(STILL, want=(-y * fast, x * fast)), agent(STILL, r=left), agent(STILL, r=right), agent(STILL)
    for a, at in zip(who[1:], (((.5 + left) * x, (.5 + left) * y), (-(.5 + right) * x, -(.5 + right) * y), (-y * ahead + x * aside, x * ahead + y * aside))):
        a.position = at
    return list(who)


def pressed(rng):
    """One at rest that is pressed from three sides, each by some on one spot but for the last bit of an f64."""
    turn, out = rng.uniform(0, math.tau), [agent((rng.uniform(-1, 1), rng.uniform(-1, 1)), want=near(rng, STILL, 3))]
    for a in (turn, turn + rng.uniform(1.7, 2.5), turn - rng.uniform(1.7, 2.5)):
        r, v, spot = rng.choice((.5, 1.5)), rng.choice((STILL, near(rng, STILL, 1))), rng.uniform(.99, 1)
        for _ in range(rng.randint(1, 5)):
            one = agent(STILL, v, v, r)
            one.position = tuple((at := c + (.5 + r) * spot * d) + rng.randint(-1, 1) * math.ulp(at) for c, d in zip(out[0].position, (math.cos(a), math.sin(a))))
            out.append(one)
    return out[:1] + rng.sample(out[1:], len(out) - 1)          # in any order


def groups():
    m, rng = G.Module("rvo"), random.Random(7007)
    number = number_of(rng)
    pairs(m, rng)
    velocities(m, rng)
    for group, note in odd_groups():
        for ticks in (1, 5):
            moved(m, group, 2, 20, .05, ticks, note)
        moved(m, group, 2, 2, .05, 2, f"{note}, seen from near")
    for group, note in shut_in():
        moved(m, group, 1, INF, .05, 1, note)
    for seed in (178, 270, 466, 525, *range(40)):               # in the first ones two lines back to back cross where a third does
        moved(m, between(random.Random(seed)), 2, 10, TICK, 1, "between two that touch it, and a third ahead")
    for seed in (21291, 5434, 21639, *range(20)):               # in these the last bits tell which line is broken most
        moved(m, pressed(random.Random(seed)), 2, 10, TICK, 1, "pressed by some on one spot")
    head = [agent(STILL, want=(1, 0)), agent((1.5, 0), want=(-1, 0))]
    for x in ODD:
        moved(m, head, x, 5, .05, 2, f"a horizon of {x}")
        moved(m, head, x, None, .05, 2, f"a horizon of {x}, and the default distance")
        moved(m, head, 2, x, .05, 2, f"a distance of {x}")
        moved(m, head, 2, 5, x, 2, f"a step of {x}")
        moved(m, [agent(STILL), agent((.5, 0))], 2, 5, x, 2, f"overlapping, a step of {x}")
    moved(m, ring(12, 10), 3, None, TICK, 1, "a ring")
    moved(m, ring(12, 4), 3, None, .05, 60, "a ring that meets")
    moved(m, [agent((3 * (k % 4), 3 * (k // 4)), want=(1, 0)) for k in range(12)], 3, None, TICK, 3, "a block")
    for _ in range(150):
        moved(m, scene(rng), rng.choice((2, .5, 1)), rng.choice((None, 3, 5, 1.1, 40)), rng.choice((TICK, .1, 0, .5)), rng.choice((1, 1, 3, 10)))
    for _ in range(40):                                         # many small cells
        moved(m, [agent(near(rng, STILL, 4), near(rng, STILL, 1), near(rng, STILL, 2), rng.uniform(.05, .4), rng.uniform(.5, 3)) for _ in range(14)], 1, rng.uniform(.3, 2), .1, rng.choice((1, 4)))
    vector = lambda: [number(), number()]  # noqa: E731
    structs(m, rng, "HalfPlane", [[vector(), vector()] for _ in range(3)])
    structs(m, rng, "RvoAgent", [[vector(), vector(), vector(), number(), number()] for _ in range(3)])
    for doc in ("[[0.1,1e300],[1,2],[3,4],5,6]", "[[1e400,1],[1,2],[3,4],5,6]", "[[1,2],[1,2],[3,4],5]", "[[1,2],[1,2],[3,4],5,6,7]", "[[1,null],[1,2],[3,4],5,6]", "[[1,2,3],[1,2],[3,4],5,6]", "[[1,2],[1,2],[3,1e39],5,1e39]"):
        JSON.read_row(m, "RvoAgent", doc.encode())
    return m


def crowds():
    m, rng = G.Module("crowd"), random.Random(7008)
    for group, note in odd_groups():
        crowded(m, group, 2, 2, 1, .05, 2, note)
    pack = [agent((.1 * k, 0), want=(5, 0), r=.1, most=5) for k in range(5)]
    for x in ODD:
        crowded(m, pack, x, 2, 2, .1, 1, f"a horizon of {x}")
        crowded(m, pack, 3, x, 2, .1, 1, f"cells of {x}")
        crowded(m, pack, 3, 2, x, .1, 1, f"room for {x}")
        crowded(m, pack, 3, 2, 2, x, 2, f"a step of {x}")
    crowded(m, pack, 3, 2, 2, .1, 1, "1.1.0's test")
    crowded(m, ring(12, 10), 3, 2, 5, TICK, 1, "a ring")
    for _ in range(150):
        crowded(m, scene(rng), rng.choice((2, .5, 1)), rng.choice((1, 2, .7, .001, 40)), rng.choice((1, 2, 3, 0, 1.5, INF)), rng.choice((TICK, .1, 0)), rng.choice((1, 1, 3, 8)))
    world = V.CrowdSimulation(2.0, .5, 1.0)
    for x in (0.0, -0.0, .5, math.nextafter(.5, 0), -.5, math.nextafter(-.5, -1), 2.0 ** 28, 2.0 ** 28 + .5, -2.0 ** 28, math.nextafter(2.0 ** 28, 0), 2.0 ** 52, 2.0 ** 52 - .5, -2.0 ** 52, -2.0 ** 53, 2.0 ** 54, 2.0 ** 62, math.nextafter(2.0 ** 62, 0), -2.0 ** 62, 1e30, -1e30, 1.7e308, 5e-324, -5e-324):
        m.row("CrowdSimulation::cell", "A", [G.h(.5), G.f(x), G.f(-x)], [G.i(k) for k in world.cell((x, -x))], f"{x!r} in cells of 0.5")
    for size in (3.3, .1, 1e9):                                 # a hair to either side of 0, where the quotient is 0
        size, world = M.f32(size), V.CrowdSimulation(2.0, M.f32(size), 1.0)
        m.row("CrowdSimulation::cell", "A", [G.h(size), G.f(-5e-324), G.f(5e-324)], [G.i(k) for k in world.cell((-5e-324, 5e-324))], f"beside 0, in cells of {size:g}")
    for _ in range(260):                                        # cells whose border the quotient cannot tell
        size = M.f32(rng.choice((.1, .7, 1, .5, 3.3, .001, rng.uniform(.01, 9))))
        spots = []
        for _ in range(rng.randint(1, 3)):
            k = [rng.choice((1, -1)) * rng.randint(0, 10 ** rng.randint(0, 17)) for _ in "xy"]
            spots.append(tuple(rng.choice((c := i * size, math.nextafter(c, INF), math.nextafter(c, -INF), c + size * rng.random())) for i in k))
        some = [agent(p, r=0, most=0) for p in spots for _ in range(rng.randint(1, 2))]
        rng.shuffle(some)
        world = V.CrowdSimulation(2.0, size, 1.0)
        for a in some:
            world.rvo.add_agent(copy.copy(a))
        world.step(0.0)
        for p in spots:
            m.row("CrowdSimulation::cell", "A", [G.h(size), *map(G.f, p)], [G.i(k) for k in world.cell(p)])
        m.row("CrowdSimulation::count", "A", [G.h(size), *(G.f(c) for a in some for c in a.position)], [G.i(world.density.get(world.cell(a.position), 0)) for a in some])
    return m
