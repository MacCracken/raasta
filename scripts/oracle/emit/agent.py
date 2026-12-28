"""The golden modules `follow`, `agent` and `formation`: going along a path, one agent's ticks, and the places round a leader (follow.rs,
agent.rs, formation.rs).

The answers are the model's (model/agent.py), which `sweep.py --only motion/` holds to the truth.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import agent as A, jsontext as J, steer
from model.rules import EPSILON, F32_MAX
from sweeps.motion import near, somewhere

from . import json as JSON
from .steer import INF, NAN, ODD, STILL, hs, number_of, structs

LAST = 2 ** 63 - 1
TICK = M.from_decimal32("0.016")


def f32s(points):
    return [tuple(map(M.f32, p)) for p in points]


# ── following ───────────────────────────────────────────────────────────────────────────────────────────────────────

def followed(m, route, near_, slow, s, places, note=""):
    """The index and the velocity after each place that the agent is at; at the end the follower is reset and asked once more from the last."""
    route, places, near_, slow, s = f32s(route), f32s(places), M.f32(near_), M.f32(slow), M.f32(s)
    told = [G.i(len(route)), *hs(near_, slow, s, route, places)]
    try:
        f = A.PathFollower(route, near_, slow)
    except ValueError:
        m.row("PathFollower::steer", "S", told, [G.err("InvalidParameter")], note or "refused")
        return
    out = []
    for k, p in enumerate([*places, places[-1]]):
        if k == len(places):
            f.current = 0
        v = steer.stored(f.steer(p, s))
        target = f.current_target()
        out += [G.i(f.current_index()), *hs(v), *(hs(target) if target else [G.NONE])]
    m.row("PathFollower::steer", "S", told, out, note)


def follow():
    m, rng = G.Module("follow"), random.Random(7004)
    number = number_of(rng)
    three = [(1, 0), (2, 0), (3, 0)]
    for route, near_, slow, s, places, note in (([], .5, 2, 5, [STILL], "no path"), ([(10, 0)], .5, 5, 5, [STILL, (9, 0), (9.6, 0), STILL], "one waypoint"), (three, .5, 1, 5, [STILL, (.9, 0), (1.9, 0), (2.4, 0), (2.9, 0)], "three"),
                                                ([(3, 0)], .1, 5, 10, [STILL], "slowing down"), ([(5, 0), (10, 0)], .5, 3, 5, [STILL, (4, 0)], "at full speed to the first"), ([(3, 4), (9, 0)], 5, 1, 5, [STILL], "as far as the threshold"),
                                                (three, 9, 1, 5, [STILL], "all are near"), (three, 0, 1, 5, [(1, 0), (2, 0)], "a threshold of 0"), (three, -1, 1, 5, [(1, 0)], "one below 0"), ([(1, 0)] * 3, .5, 1, 5, [(1, 0)], "the same thrice"), ([(1, 0)] * 3, .5, 1, 5, [STILL], "the same thrice, from afar")):
        followed(m, route, near_, slow, s, places, note)
    for x in ODD:
        followed(m, three, x, 1, 5, [STILL, (.9, 0)], f"a threshold of {x}")
        followed(m, three[:1], .1, x, 5, [STILL, (.9, 0)], f"a slow radius of {x}")
        followed(m, three, .1, 1, x, [STILL, (2.95, 0)], f"a speed of {x}")
        followed(m, [(1, 0), (x, 0)], .1, 1, 5, [(1, 0)], f"a waypoint at {x}")
        followed(m, [(0, x), (1, 0)], .1, 1, 5, [(1, 0)], f"the first at {x}")
        followed(m, three, .5, 1, 5, [(x, 0), (0, x), STILL], f"from {x}")
    for _ in range(200):
        p, size = somewhere(rng)
        route = [p]
        for _ in range(rng.randint(1, 7)):
            route.append(near(rng, route[-1], size))
        places = [near(rng, rng.choice(route), size * rng.choice((.01, .3, 1))) for _ in range(rng.randint(1, 6))]
        followed(m, route[1:], size * rng.choice((.01, .1, .5)), size * rng.choice((0, .5, 2)), rng.uniform(.1, 9), places)
    for many in (0, 1, 3):                                      # what a document may hold
        for current in (0, 1, 2, 3, 4, LAST):
            f = A.PathFollower([(1.0, 2.0)] * many, .5, 1.0)
            f.current = current
            m.row("PathFollower::current_index", "A", [G.i(many), G.i(current)], [G.i(f.current_index()), G.i(int(f.is_finished()))], f"at {current} of {many}")
    points = lambda n: [[number(), number()] for _ in range(n)]  # noqa: E731
    structs(m, rng, "PathFollower", [[points(2), 0, number(), number()], [points(0), 0, 1.0, 0.0], [points(5), LAST, number(), number()]])
    for doc in ("[[[1,2]],9223372036854775808,1,2]", "[[[1,2]],7,1,2]", "[[[1e39,2]],0,1,2]", "[[[1,-1e39]],0,1,2]", "[[[1,2]],0,1e39,2]", "[[[1,2]],0,null,2]", "[[[1,2,3]],0,1,2]", "[[[1,2]],-1,1,2]", "[[[1,2]],1.0,1,2]"):
        JSON.read_row(m, "PathFollower", doc.encode())
    return m


# ── an agent ────────────────────────────────────────────────────────────────────────────────────────────────────────

def ticked(m, at, v, most, force, route, near_, slow, rocks, dt, ticks, note=""):
    """Every tick, or the last of more than 12: the force, the velocity, the position and the waypoint. `route` is None for no path."""
    at, v, most, force, near_, slow, dt = tuple(map(float, at)), tuple(map(M.f32, v)), *map(M.f32, (most, force, near_, slow, dt))
    rocks = [(tuple(map(M.f32, c)), M.f32(r)) for c, r in rocks]
    a = A.Agent(at, most, force)
    a.velocity = v
    if route is not None:
        a.follower = A.PathFollower(f32s(route), near_, slow)
    told = [G.i(ticks), G.i(len(rocks)), G.i(-1 if route is None else len(route)), G.f(at[0]), G.f(at[1]), *hs(v, most, force, near_, slow, dt, rocks, f32s(route or []))]
    out = []
    for k in range(ticks):
        push = a.update(dt, rocks)
        if ticks <= 12 or k == ticks - 1:
            out += [*hs(push, a.velocity), *map(G.f, a.position), G.i(a.follower.current_index() if a.follower else -1)]
    m.row("Agent::update", "S", told, out, note)


def ticks():
    m, rng = G.Module("agent"), random.Random(7005)
    number = number_of(rng)
    five = [((10 + 8 * k, 2), 1.5) for k in range(5)]
    ticked(m, STILL, STILL, 10, 20, [(50, 0), (50, 50)], 1, 5, five, TICK, 3, "1.1.0's bench")
    ticked(m, STILL, STILL, 5, 10, [(10, 0)], .5, 2, [], .1, 100, "1.1.0's test: on its way")
    ticked(m, STILL, STILL, 10, 20, [(5, 0), (5, 5), (10, 5)], 1, 2, [], .02, 400, "three waypoints")
    ticked(m, STILL, STILL, 10, 20, [(5.5, 0), (10, 0)], .3, 2, [], .1, 200, "steps longer than the threshold")
    ticked(m, STILL, STILL, 5, 10, [(20, 0)], .5, 2, [((5, 0), 2)], .05, 200, "past a rock")
    ticked(m, STILL, STILL, 10, 10, [(k / 10, 0) for k in range(1, 21)], .05, 0, [], .1, 12, "E7: one waypoint a tick")
    ticked(m, (3, 3), STILL, 5, 10, None, 0, 0, [], .1, 2, "no path")
    ticked(m, (3, 3), (1, 0), 5, 10, None, 0, 0, [((5, 3), 1)], .1, 3, "no path, and a rock ahead")
    ticked(m, (3, 3), (1, 0), 5, 10, [], 0, 0, [((5, 3), 1)], .1, 3, "an empty path")
    ticked(m, (1e6, 1e6), STILL, .1, 1, [(1e6, 1e6 + 5)], .5, 0, [], TICK, 600, "S5: small steps far out")
    for v in ((3e-4, 0), (4e-4, 0)):
        ticked(m, STILL, v, 5, 10, [(20, 0)], .5, 2, [((5, 0), 2)], .05, 2, f"a rock, at {v[0]} m/s")
    for x in ODD:
        ticked(m, STILL, (1, 0), x, 10, [(9, 1)], .5, 2, five, .1, 2, f"a speed of {x}")
        ticked(m, STILL, (1, 0), 5, x, [(9, 1)], .5, 2, five, .1, 2, f"a force of {x}")
        ticked(m, STILL, (1, 0), 5, 10, [(9, 1)], .5, 2, five, x, 2, f"a step of {x}")
        ticked(m, (x, 0), (1, 0), 5, 10, [(9, 1)], .5, 2, five, .1, 2, f"from {x}")
        ticked(m, STILL, (x, 0), 5, 10, [(9, 1)], .5, 2, five, .1, 2, f"with a velocity of {x}")
        ticked(m, STILL, (1, 0), 5, 10, [(9, 1)], .5, 2, [((x, 0), 1)], .1, 2, f"a rock at {x}")
    for _ in range(320):
        at, size = rng.choice(((STILL, 10), ((1e4, 10), 10), (STILL, 1e-2), ((-1e6, 0), 10)))
        most = rng.uniform(.5, 9)
        route = [near(rng, at, size) for _ in range(rng.randint(1, 5))] if rng.random() < .9 else None
        rocks = [(near(rng, at, size), size * rng.uniform(.01, .3)) for _ in range(rng.choice((0, 0, 1, 3, 7)))]
        ticked(m, near(rng, at, size), rng.choice((STILL, near(rng, STILL, most))), most, rng.choice((20, rng.uniform(.5, 9))), route, size * rng.choice((.01, .1)), size * rng.choice((0, .2, 1)), rocks, rng.choice((TICK, .1, size / most, 0, -.1)), rng.choice((1, 3, 12, 60)))
    small = random.Random(70051)                                # the same in kilometres: every speed is small
    for unit, note in ((1, "in metres"), (1e-3, "in kilometres"), (1e-4, "in units of 10 km")):
        ticked(m, STILL, STILL, .3 * unit, unit, [(20 * unit, 0)], .5 * unit, 2 * unit, [((5 * unit, .1 * unit), unit)], .5, 200, f"past a rock at 0.3 m/s, {note}")
    for _ in range(60):
        at, size, unit = small.choice((STILL, (1, -1))), .01, small.choice((1e-3, 1e-4))
        rocks = [(near(small, at, size), size * small.uniform(.05, .3)) for _ in range(small.choice((1, 3)))]
        ticked(m, near(small, at, size), near(small, STILL, 2 * unit), small.uniform(.5, 3) * unit, small.uniform(.5, 9) * unit, [near(small, at, size) for _ in range(2)], size / 100, 0, rocks, .5, small.choice((1, 3, 12)))
    for most, force in ((INF, INF), (INF, NAN), (-INF, INF), (NAN, INF), (NAN, NAN), (INF, 10), (5, INF), (5, NAN), (5, -INF), (F32_MAX, F32_MAX), (F32_MAX, INF), (-5, INF)):
        for route, rocks, note in ((None, [((5, .5), 1)], "a rock"), ([(9, 1)], [], "a path"), ([(9, 0)], [], "a path along x"), ([(9, 1)], [((5, .5), 1)], "a path and a rock")):
            ticked(m, STILL, (3, 0), most, force, route, .5, 2, rocks, .1, 3, f"a speed of {most}, a force of {force}, {note}")
    path = lambda n: [[[number(), number()] for _ in range(n)], n // 2, number(), number()]  # noqa: E731
    place = lambda: [rng.uniform(-9, 9), rng.choice((.1, 1e300, 5e-324, -0.0, 1e16))]  # noqa: E731
    some = [[place(), [number(), number()], number(), number(), p] for p in (path(3), None, path(0))]
    docs = [J.text("Agent", v, wide=True)[0] for v in some]
    docs += [docs[0].replace('"follower"', '"path"'), docs[1].replace(',"follower":null', ""), docs[1].replace("null", "7"), docs[1].replace("null", "{}"), "[[1,2],[3,4],5,6]", "[[1,2],[3,4],5,6,null]", "[[1,2],[3,4],5,6,null,7]", "[[1,2],[3,4],5,6,[[[1,2]],0,1,2]]", "[[1,2],[3,4],5,6,[[[1e39,2]],0,1,2]]",
             "[[1e39,2],[3,4],5,6,null]", "[[1e400,2],[3,4],5,6,null]", "[[1,2],[1e39,4],5,6,null]", "[[1],[3,4],5,6,null]", "[[1,2,3],[3,4],5,6,null]", "[[1,null],[3,4],5,6,null]", "[null,[3,4],5,6,null]", "[[0.30000000000000004,16777217],[3,4],5,6,null]", "[[1,2],[3,4],5,6,true]",
             '{"position":[1,2],"position":[1,2],"velocity":[0,0],"max_speed":1,"max_force":1,"follower":null}', '{"position":[1,2],"velocity":[0,0],"max_speed":1,"follower":null}']
    docs = [d.encode() for d in docs]
    for doc in docs + JSON.mutations(docs[:4], rng, 120):
        JSON.read_row(m, "Agent", doc)
    return m


# ── formations ──────────────────────────────────────────────────────────────────────────────────────────────────────

KINDS = ("line", "wedge", "circle", "grid", "custom")


def shaped(m, shape, at, forward, indexes, raw=False, note=""):
    """The leader's direction, then each slot, and the way there from (1, 2) at a speed of 3. `raw`: the direction is stored as it is."""
    kind, *of = shape
    at, forward = f32s([at, forward])
    spacing, angle, radius, columns, offsets = 0.0, 0.0, 0.0, 0, []
    if kind == "circle":
        radius = M.f32(of[0])
        of = [radius]
    elif kind == "custom":
        of = [offsets := f32s(of[0])]
    else:
        spacing = M.f32(of[0])
        of = [spacing] + ([angle := M.f32(of[1])] if kind == "wedge" else [columns := of[1]] if kind == "grid" else [])
    f = A.Formation((kind, *of))
    f.update_leader(at, forward)
    if raw:
        f.forward = forward
    told = [G.i(KINDS.index(kind)), G.i(columns), G.i(len(offsets)), G.i(int(raw)), *hs(spacing, angle, radius, at, forward, offsets), *map(G.i, indexes)]
    out = hs(f.forward)
    for k in indexes:
        out += hs(f.slot_position(k), steer.stored(f.steer_to_slot((1.0, 2.0), k, 3.0)))
    m.row("Formation::slot_position", "B", told, out, note)


def formation():
    m, rng = G.Module("formation"), random.Random(7006)
    number = number_of(rng)
    shapes = [("line", 2), ("wedge", 2, 0), ("wedge", 2, math.pi / 2), ("wedge", 3, .5), ("circle", 5), ("grid", 2, 5), ("grid", 2, 0), ("grid", 2, 1), ("grid", 1.5, 4), ("custom", [(1, 2), (-3, 4), (0, -1)]), ("custom", [])]
    first = list(range(9))
    for shape in shapes:
        shaped(m, shape, STILL, (1, 0), first, note=f"{shape[0]} {shape[1:]}")
        shaped(m, shape, (5, 3), (0, 1), first, note="ahead is up")
        shaped(m, shape, (5, 3), (-3, -4), [2 ** 31, 2 ** 53 + 1, LAST, LAST - 1, 2 ** 62, 2 ** 62 + 1], note="far down the list")
        for forward in (STILL, (0, 1e-8), (2e19, 2e19), (1e-30, 0), (-0.0, -0.0), (NAN, 0), (INF, 0)):
            shaped(m, shape, (1, -1), forward, [1, 2, 5], note=f"facing {forward}")
            if all(map(math.isfinite, forward)):
                shaped(m, shape, (1, -1), forward, [1, 2, 5], True, f"stored as {forward}")
    for x in ODD:
        for shape in (("line", x), ("wedge", x, 1), ("wedge", 1, x), ("circle", x), ("grid", x, 3), ("custom", [(x, 1)])):
            shaped(m, shape, (1, -1), (3, 4), [1, 2, 3], note=f"{shape[0]} {shape[1:]}")
        shaped(m, ("line", 1), (x, 0), (3, 4), [0, 1, 2], note=f"a leader at {x}")
    for _ in range(260):
        at, size = somewhere(rng)
        size = min(size, 1e3)
        gap = size * rng.uniform(.1, 1)
        shape = rng.choice((("line", gap), ("wedge", gap, rng.uniform(0, 1.6)), ("circle", gap), ("grid", gap, rng.randint(0, 7)), ("custom", [near(rng, STILL, size) for _ in range(rng.randint(0, 9))])))
        shaped(m, shape, at, near(rng, STILL, 2), [0, 1, rng.randint(2, 9), rng.randint(3, 40), rng.randint(3, 10 ** 6), rng.randint(3, LAST)], rng.random() < .2)
    vector = lambda: [number(), number()]  # noqa: E731
    kinds = [("Line", [number()]), ("Wedge", [number(), number()]), ("Circle", [number()]), ("Grid", [number(), 3]), ("Custom", [[vector(), vector()]]), ("Custom", [[]])]
    docs = [J.text("FormationShape", s)[0] for s in kinds]
    for name in ("Line", "Wedge", "Circle", "Grid", "Custom"):
        for body in ("null", "{}", "[]", "[1]", "[1,2]", "[1,2,3]", "[[[1,2]]]", "[[[1,2],[3]]]", '{"spacing":1}', '{"radius":1}', '{"spacing":1,"angle":2}', '{"spacing":1,"columns":2}', '{"columns":0,"spacing":1,"x":0}', '{"spacing":1,"columns":-1}', '{"spacing":1,"columns":1.0}', '{"spacing":1,"columns":9223372036854775808}',
                     '{"spacing":1,"columns":18446744073709551616}', '{"spacing":null,"angle":1}', '{"spacing":1e39,"angle":1}', '{"offsets":[]}', '{"offsets":[[1,2]],"offsets":[]}', '{"offsets":null}', "7"):
            docs.append(f'{{"{name}":{body}}}')
        docs.append(f'"{name}"')
    docs = [d.encode() for d in docs + ['{"Ring":[1]}', "null"]]
    for doc in docs + JSON.mutations(docs[:6], rng, 120):
        JSON.read_row(m, "FormationShape", doc)
    structs(m, rng, "Formation", [[s, vector(), vector()] for s in kinds[1:5]])
    return m
