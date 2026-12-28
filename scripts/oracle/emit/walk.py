"""The golden module `walk`: the velocities of bodies of impetus's that walk as raasta's agents and crowds (ADR 010, src/physics_walk.cyr).

The answers are the model's (model/walk.py), which `sweep.py --only bridges/` holds to the truth. Between two steps of a row the bodies move freely: the
replay lets a world of impetus's do it that has no gravity, and in which nothing meets.

A body is 7 tokens: `i:` what it is, 0 dynamic, 1 static, 2 kinematic and 3 one that the world does not have, then its place and its velocity, f64s with y up.
The inputs of `walk` are the grip, the timestep, the wish and a body, and its output the body's velocity; or `i:-1` when it is refused, as everywhere here.
Those of `agent_step`: how many steps, rocks and waypoints (-1: no path), the grip, the timestep, the body, the agent's velocity and its limits, the follower's
threshold and slow radius, the rocks and the waypoints; and after each step the force, the agent's place and velocity, and the body's velocity.
Those of `rvo_step` and `crowd_step`: how many steps, the grip, the timestep, the horizon, then the distance or the cells and their room, and for each agent its
radius, its greatest speed, its wish and its body; and at the end each agent's place and velocity, and the body's velocity.
"""
import copy
import math
import random

import golden as G
import mpfr_ref as M
from model import agent as A, rvo as V, steer, walk as W
from model.rules import F32_MAX
from model.walk import DYNAMIC
from sweeps.motion import near, scene

from .rvo import agent, pressed, ring
from .steer import INF, NAN, STILL, hs

GONE = 3
STEP = 1 / 60
ODD_ = (NAN, INF, -INF, 1e39, -1e39, 3.4028235677973366e38, 3.4028235677973362e38, 1e308, 5e-324, -0.0, -1.0)


def body_of(kind, at, v):
    return None if kind == GONE else W.Body(tuple(map(float, at)), tuple(map(float, v)), kind)


def told(kind, at, v):
    return [G.i(kind), *map(G.f, map(float, (*at, *v)))]


def walked(m, wish, grip, span=STEP, at=(1.0, 2.0, 3.0), v=(0.0, 0.0, 0.0), kind=DYNAMIC, note=""):
    wish, body = tuple(map(M.f32, wish)), body_of(kind, at, v)
    try:
        W.walk(body, wish, grip, span)
        said = list(map(G.f, body.velocity))
    except W.Refused:
        said = [G.i(-1)]
    m.row("walk", "S", [G.f(grip), G.f(span), *hs(wish), *told(kind, at, v)], said, note)


def stepped(m, steps, grip, span, kind, at, v, own, most, force, near_, slow, rocks, route, note=""):
    own, most, force, near_, slow = tuple(map(M.f32, own)), *map(M.f32, (most, force, near_, slow))
    rocks, route = [(tuple(map(M.f32, c)), M.f32(r)) for c, r in rocks], None if route is None else [tuple(map(M.f32, p)) for p in route]
    a, body, out = A.Agent((7.0, 7.0), most, force), body_of(kind, at, v), []
    a.velocity = own
    if route is not None:
        a.follower = A.PathFollower(route, near_, slow)
    try:
        for k in range(steps):
            pushed = steer.stored(W.agent_step(a, rocks, body, grip, span))
            out += [*hs(pushed), *map(G.f, a.position), *hs(a.velocity), *map(G.f, body.velocity)]
            W.free(body, span)
    except W.Refused:
        out = [G.i(-1)]
    m.row("agent_step", "S", [G.i(steps), G.i(len(rocks)), G.i(-1 if route is None else len(route)), G.f(grip), G.f(span), *told(kind, at, v), *hs(own, most, force, near_, slow, rocks, route or [])], out, note)


def together(m, steps, grip, span, group, kinds, lifts, tau=2.0, far=5.0, cells=None, note=""):
    """`cells`: (size, room) for a crowd. Each body is where its agent of `group` is, and as fast."""
    tau, far = M.f32(tau), M.f32(far)
    if cells:
        cells = tuple(map(M.f32, cells))
    world = V.CrowdSimulation(tau, *cells) if cells else V.RvoSimulation(tau, far)
    sim, bodies, who = getattr(world, "rvo", world), [], []
    for a, kind, (y, fall) in zip(group, kinds, lifts):
        at, v = (a.position[0], y, a.position[1]), (a.velocity[0], fall, a.velocity[1])
        who += [*hs(a.radius, a.max_speed, a.preferred), *told(kind, at, v)]
        bodies.append(body_of(kind, at, v))
        a = copy.copy(a)
        a.position, a.velocity = (7.0, 7.0), (7.0, 7.0)
        sim.add_agent(a)
    try:
        for k in range(steps):
            W.group_step(world, bodies, grip, span)
            if k < steps - 1:
                for b in bodies:
                    W.free(b, span)
        out = [t for a, b in zip(sim.agents, bodies) for t in (*map(G.f, a.position), *hs(a.velocity), *map(G.f, b.velocity))] or [G.i(0)]
    except W.Refused:
        out = [G.i(-1)]
    m.row("crowd_step" if cells else "rvo_step", "S", [G.i(steps), G.f(grip), G.f(span), *hs(tau, cells or far), *who], out, note)


def emit():
    m, rng = G.Module("walk"), random.Random(20261230)
    for wish, grip, v, note in (((1.5, 0), INF, (0, 0, 0), "at once"), ((3, 4), 60, (0, -2, 0), "a part of the way"), ((3, 4), 300, (0, -2, 0), "just all of it"), ((3, 4), 299.99, (0, -2, 0), "a hair less"), ((1, 1), 0, (2, 3, 4), "no grip"),
                                ((-0.0, -0.0), INF, (0, 1, 0), "a zero for a zero"), ((0, 0), INF, (-0.0, 1, -0.0), "one with a sign"), ((1, 0), INF, (1, 5, 0), "what it has already"), ((1, 2), INF, (1, 5, 0), "one of the two"), ((2, 0), INF, (1, 5, 0), "the other"),
                                ((0, 0), 10, (30, 9, -40), "hit hard"), ((.1, .2), INF, (0, 0, 0), "what no f64 says shortly"), ((F32_MAX, -F32_MAX), 10, (-3e38, 0, 3e38), "as fast as an f32 can say")):
        for kind in range(4):
            walked(m, wish, grip, v=v, kind=kind, note=f"{note}, {('dynamic', 'static', 'kinematic', 'gone')[kind]}")
    for x in ODD_:
        walked(m, (x, 1), 10, note=f"a wish of {x}")
        walked(m, (1, x), 10, note=f"another of {x}")
        walked(m, (1, 0), x, note=f"a grip of {x}")
        walked(m, (1, 0), 10, x, note=f"a timestep of {x}")
        walked(m, (1, 0), INF, x, note=f"a timestep of {x} for an endless grip")
        for k in range(3):
            walked(m, (1, 0), 10, at=[x if j == k else 1 for j in range(3)], note=f"a place with {x}")
            walked(m, (1, 0), 10, v=[x if j == k else 1 for j in range(3)], note=f"a velocity with {x}")
    for _ in range(300):
        size = rng.choice((1, 5, 5, 100, 1e-6, 1e20))
        v = tuple(rng.uniform(-size, size) for _ in "xyz")
        wish = rng.choice((near(rng, STILL, size), near(rng, (v[0], v[2]), size / 100), STILL))
        grip = rng.choice((INF, 10, rng.uniform(0, 2) * math.dist(wish, (v[0], v[2])) / STEP))
        walked(m, wish, float(grip), rng.choice((STEP, 1 / 64, .5)), [rng.uniform(-50, 50) for _ in "xyz"], v, rng.choice((0, 0, 2)))

    route = [(2, .1), (2.1, 2.3), (.2, 2.7)]
    for kind in range(4):
        stepped(m, 3, INF, STEP, kind, (0, .9, 0), (0, 0, 0), STILL, 1.5, 100, .05, 0, [], route, "a path")
        stepped(m, 3, 10.0, STEP, kind, (0, .9, 0), (0, -3, 5), (1.5, 0), 1.5, 100, .05, 0, [((3, 0), .95)], route, "past a pillar, and hit from the side")
        stepped(m, 1, INF, STEP, kind, (0, .9, 0), (3, 0, 0), STILL, 1.5, 4, .05, 0, [((3, 0), .95)], None, "no path")
    stepped(m, 1, INF, STEP, DYNAMIC, (2.05, .9, 0), (0, 0, 0), (1.5, 0), 1.5, 4, .1, 0, [((3, 0), .95)], [(6, 0)], "it presses against a pillar: it goes by the velocity that it wants")
    for x in ODD_:
        stepped(m, 1, x, STEP, DYNAMIC, (0, 1, 0), (0, 0, 0), (1, 0), 1.5, 4, .05, 0, [], route, f"a grip of {x}")
        stepped(m, 1, 10.0, x, DYNAMIC, (0, 1, 0), (0, 0, 0), (1, 0), 1.5, 4, .05, 0, [], route, f"a timestep of {x}")
        stepped(m, 1, 10.0, STEP, DYNAMIC, (x, 1, 0), (0, 0, 0), (1, 0), 1.5, 4, .05, 0, [], route, f"a body at {x}")
        stepped(m, 1, 10.0, STEP, DYNAMIC, (0, 1, 0), (0, 0, x), (1, 0), 1.5, 4, .05, 0, [], route, f"a body at a speed of {x}")
        stepped(m, 1, INF, STEP, DYNAMIC, (0, 1, 0), (0, 0, 0), (1, 0), x, 4, .05, 0, [], route, f"an agent with a limit of {x}")
        stepped(m, 1, INF, STEP, DYNAMIC, (0, 1, 0), (0, 0, 0), (1, 0), 1.5, x, .05, 0, [((3, 0), .95)], route, f"an agent with a force of {x}")
    for _ in range(120):
        far = rng.choice((0, 0, 1e4))
        at = (far + rng.uniform(-5, 5), rng.uniform(-2, 2), -far + rng.uniform(-5, 5))
        path = rng.choice((None, [near(rng, (at[0], at[2]), 8) for _ in range(rng.randint(0, 4))]))
        rocks = [(near(rng, (at[0], at[2]), 6), rng.uniform(.2, 1)) for _ in range(rng.choice((0, 1, 3)))]
        stepped(m, rng.choice((1, 4, 8)), rng.choice((INF, 10.0, 3.0)), rng.choice((STEP, 1 / 64)), rng.choice((0, 0, 0, 1, 2)), at, [rng.uniform(-4, 4) for _ in "xyz"], near(rng, STILL, 2), rng.uniform(.5, 4), rng.choice((100, 4)), rng.choice((.05, .5)), rng.choice((0, 2)), rocks, path)

    flat = lambda n: [(0.0, 0.0)] * n  # noqa: E731
    pair = [agent(STILL, want=(1, 0)), agent((3, .1), want=(-1, 0))]
    for cells in (None, (2, 1)):
        for kinds in ((0, 0), (0, 1), (1, 0), (2, 0), (0, 3), (3, 0)):
            for grip in (INF, 10.0):
                together(m, 6, grip, STEP, pair, kinds, [(.9, 0.0), (.9, -2.0)], cells=cells, note=f"two that meet: {kinds}")
        together(m, 1, INF, STEP, [], [], [], cells=cells, note="nobody")
        for x in ODD_:
            together(m, 1, x, STEP, pair, (0, 0), flat(2), cells=cells, note=f"a grip of {x}")
            together(m, 1, 10.0, x, pair, (0, 0), flat(2), cells=cells, note=f"a timestep of {x}")
            for k in (0, 1):
                lost = [copy.copy(a) for a in pair]
                lost[k].position = (x, 0.0)
                together(m, 1, 10.0, STEP, lost, (0, 0), flat(2), cells=cells, note=f"number {k} at {x}")
                lost[k].position, lost[k].velocity = pair[k].position, (0.0, x)
                together(m, 1, 10.0, STEP, lost, (0, 0), flat(2), cells=cells, note=f"number {k} at a speed of {x}")
        together(m, 8, INF, STEP, ring(12, 4), [0] * 12, flat(12), 3, 20, cells, "a ring that meets")
        for seed in range(6):
            group = pressed(random.Random(seed))
            together(m, 2, INF, STEP, group, [0] * len(group), flat(len(group)), cells=cells, note="pressed by some on one spot")
        for _ in range(60):
            group = scene(rng)
            together(m, rng.choice((1, 3, 8)), rng.choice((INF, INF, 10.0, 3.0)), rng.choice((STEP, 1 / 64)), group, [rng.choice((0, 0, 0, 0, 1, 2)) for _ in group], [(rng.uniform(-1, 9), rng.uniform(-9, 9)) for _ in group],
                     rng.choice((2, .5, 1)), rng.choice((3, 5, 40)), cells and (rng.choice((1, 2, .7)), rng.choice((1, 2, 0, 1.5))))
    return m
