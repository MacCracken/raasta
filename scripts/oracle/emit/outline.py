"""The golden module `outline`: what colliders of impetus's take from the ground of agents between two heights (ADR 010, src/physics.cyr).

The answers are the model's (model/outline.py), which `sweep.py --only bridges/` holds to the truth. A row's inputs are the kind, whether it is a sensor, the
offset, the body's position and rotation, the band, and the shape's numbers, all f64s; its outputs `i:-1` when it is refused, `i:0` when it is not in the way,
`i:1` with a circle's middle and radius, or `i:2` with the corners.
"""
import math
import random

import golden as G
from model import outline as O
from sweeps.bridges import UPRIGHT, a_band, a_pose

NAN, INF = math.nan, math.inf
STILL = (0.0, 0.0, 0.0)
LIES = (0.0, 0.0, math.sqrt(.5), math.sqrt(.5))


def about(axis, angle):
    return (*(c * math.sin(angle / 2) for c in axis), math.cos(angle / 2))


def put(m, shape, at=STILL, turn=UPRIGHT, low=.1, high=2.0, offset=STILL, sensor=False, note=""):
    kind, of = shape
    flat = [c for p in of for c in (p if isinstance(p, tuple) else (p,))]
    try:
        got = O.outline(shape, offset, at, turn, low, high, sensor)
        said = [G.i(0)] if got is None else [G.i(1), *map(G.h, (*got[1], got[2]))] if got[0] == "circle" else [G.i(2), *(G.h(c) for p in got[1] for c in p)]
    except O.Refused:
        said = [G.i(-1)]
    m.row("outline", "S", [G.i(kind), G.i(sensor), *map(G.f, (*offset, *at, *turn, low, high, *flat))], said, note)


def emit():
    m, rng = G.Module("outline"), random.Random(20261229)
    box, ball, pill = (O.BOX, (1.0, 1.0, .5)), (O.BALL, (1.0,)), (O.CAPSULE, (1.0, .5))
    line = (O.SEGMENT, ((0.0, 0.0, 0.0), (4.0, 4.0, 0.0)))
    cube = (O.CONVEX_HULL, [(x, y, z) for x in (-1.0, 1.0) for y in (-1.0, 1.0) for z in (-.5, .5)])
    every = {"a box": box, "a ball": ball, "a capsule": pill, "a segment": line, "a hull": cube}
    for name, s in every.items():
        put(m, s, note=f"{name}, as it stands")
        put(m, s, turn=LIES, note=f"{name} that lies")
        put(m, s, turn=about((0.0, 1.0, 0.0), .5), note=f"{name}, turned about the vertical")
        put(m, s, turn=about((.6, 0.0, .8), 1.0), at=(3.0, .5, -7.0), offset=(.25, -.5, 1.0), note=f"{name}, moved and turned with its body")
        put(m, s, low=-INF, high=INF, turn=about((.6, 0.0, .8), 1.0), note=f"{name}, without a band")
        put(m, s, low=.5, high=.5, turn=about((.6, 0.0, .8), 1.0), note=f"{name} at one height")
        put(m, s, sensor=True, note=f"{name} that is a sensor")
        for x in (NAN, INF, -INF, 1e39, -1e39, 3.4028235677973366e38, -0.0, 1e-50, -1e-50):
            put(m, s, at=(x, 0.0, 0.0), note=f"{name} at {x}")
            put(m, s, at=(0.0, x, 0.0), note=f"{name} at a height of {x}")
            put(m, s, offset=(0.0, 0.0, x), note=f"{name} off by {x}")
            put(m, s, turn=(x, 0.0, 0.0, 1.0), note=f"{name}, a rotation with {x}")
            put(m, s, low=x, note=f"{name}, from {x}")
            put(m, s, high=x, note=f"{name}, up to {x}")
    for of in ((O.BALL, (-1.0,)), (O.BALL, (NAN,)), (O.BALL, (INF,)), (O.BALL, (0.0,)), (O.CAPSULE, (-1.0, .5)), (O.CAPSULE, (1.0, -.5)), (O.CAPSULE, (NAN, .5)), (O.CAPSULE, (0.0, .5)), (O.CAPSULE, (1.0, 0.0)),
               (O.BOX, (-1.0, 1.0, 1.0)), (O.BOX, (1.0, -1.0, 1.0)), (O.BOX, (1.0, 1.0, -1.0)), (O.BOX, (1.0, NAN, 1.0)), (O.BOX, (1.0, 1.0, INF)), (O.BOX, (1.0, 1.0, 0.0)), (O.BOX, (0.0, 1.0, 0.0)), (O.BOX, (1.0, 0.0, 1.0)), (O.CONVEX_HULL, []), (O.CONVEX_HULL, [(0.0, .5, 0.0)]),
               (O.CONVEX_HULL, [(0.0, .5, NAN)]), (O.CONVEX_HULL, [(1.0, .5, 2.0)] * 5), (O.CONVEX_HULL, [(0.0, 1.0, 0.0), (1.0, 1.0, 1.0), (2.0, 1.0, 2.0), (3.0, 1.0, 3.0)]),
               (O.SEGMENT, ((3.0, 0.0, 1.0), (3.0, 9.0, 1.0))), (O.SEGMENT, ((1.0, 1.0, 1.0), (1.0, 1.0, 1.0))), (O.SEGMENT, ((1.0, 1.0, 1.0), (1.0, 1.0, NAN))), (O.SEGMENT, ((NAN, 1.0, 1.0), (1.0, 1.0, 1.0))), (O.TRI_MESH, ()), (O.HEIGHTFIELD, ()), (7, ()), (-1, ())):
        for turn in (UPRIGHT, LIES):
            put(m, of, turn=turn, low=-.25, note="an odd shape")
    for y in (.2, .2 + 9e-5, .2 + 1e-4, .2 + 1.1e-4, .19, .1, 2.1 - 1e-4, 2.1 - 1.1e-4, 2.1, 5.0):
        put(m, (O.BOX, (50.0, .1, 50.0)), (0.0, y, 0.0), low=.3, high=2.0, note="a floor or a ceiling beside the band")
        put(m, (O.BALL, (.1,)), (0.0, y, 0.0), low=.3, high=2.0, note="a ball beside it")
        put(m, (O.CAPSULE, (3.0, .1)), (0.0, y, 0.0), LIES, low=.3, high=2.0, note="a capsule that lies beside it")
    for lean in (1e-12, 1e-6, .001, .01, .1, .5, 1.0, 1.5, 1.57):
        for low, high in ((.1, 2.0), (-.3, .3), (0.0, 0.0), (.6, 9.0), (-9.0, -.55)):
            for half in (1.0, 40.0):
                put(m, (O.CAPSULE, (half, .5)), turn=about((0.0, 0.0, 1.0), math.pi / 2 - lean), low=low, high=high, note=f"a capsule that rises by {lean}")
                put(m, (O.CAPSULE, (half, .5)), turn=about((0.0, 0.0, 1.0), math.pi / 2 + lean), low=low, high=high, note=f"one that falls by {lean}")
    askew = about((.6, 0.0, .8), 1.0)
    cup = (O.CONVEX_HULL, [(0.0, -1.0, 0.0), (2.0, 1.0, 0.0), (-1.0, 1.0, 2.0), (-1.0, 1.0, -2.0)])
    for low, high in ((1.0 - 1e-4, 9.0), (1.0 - 1.0001e-4, 9.0), (-9.0, -1.0 + 1e-4), (-9.0, -1.0 + 1.0001e-4), (0.0, 1.0), (-1.0, 0.0), (1.0, 1.0), (-1.0, -1.0)):
        for s in (box, ball, cup, (O.CAPSULE, (.5, .5)), (O.SEGMENT, ((0.0, -1.0, 0.0), (2.0, 1.0, 1.0)))):
            put(m, s, low=low, high=high, note="an end of the band just at the solid's, or 10⁻⁴ within it")
        put(m, (O.CONVEX_HULL, [(x, -y, z) for x, y, z in cup[1]]), low=low, high=high, note="a pyramid, for a cup")
    for half in (0.0, .5, 1.0, 1e-170, 1e-300):
        for r in (0.0, .5, 1e-170):
            for turn in (askew, about((0.0, 0.0, 1.0), .3), about((1.0, 0.0, 0.0), 2.5), LIES):
                put(m, (O.CAPSULE, (half, r)), (0.0, .3, 0.0), turn, note="a capsule with hardly a length or a radius")
    for q in ((1e200, 0.0, 0.0, 1.0), (0.0, 0.0, 1e200, 1e200), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 2.0)):
        for s in every.values():
            put(m, s, turn=q, note="a rotation that is none")
    top = 3.4028234e38
    for at in ((0.0, .5, top), (0.0, .5, -top), (top, .5, 0.0), (-top, .5, 0.0)):
        for r in (1e30, 1e31, 1e32):
            put(m, (O.CAPSULE, (r, r)), at, LIES, low=-INF, high=INF, note="one of whose sides alone is past f32's range")
            put(m, (O.BOX, (r, 1.0, r)), at, UPRIGHT, low=-INF, high=INF, note="the same for a box")
    ring = [(math.cos(k * 2 * math.pi / 36), (-1.0) ** k * (1 + k / 50), math.sin(k * 2 * math.pi / 36)) for k in range(36)]
    put(m, (O.CONVEX_HULL, ring), low=-.5, high=.5, note="a hull that is cut in some 650 places")
    put(m, (O.CONVEX_HULL, ring), turn=about((.6, 0.0, .8), 1.0), low=-.5, high=.5, note="the same, turned")
    for _ in range(420):
        offset, at, turn = a_pose(rng)
        kind, size = rng.choice((O.BOX, O.BOX, O.BALL, O.CAPSULE, O.CAPSULE, O.CAPSULE, O.CONVEX_HULL, O.SEGMENT)), rng.choice((1, 1, 30, .01))
        if kind == O.BOX:
            of = tuple(rng.uniform(.05, 3) * size for _ in range(3))
        elif kind == O.BALL:
            of = (rng.uniform(.1, 2) * size,)
        elif kind == O.CAPSULE:
            of = (rng.uniform(.1, 4) * size, rng.uniform(.1, 1) * size)
        else:
            of = [tuple(rng.choice((rng.uniform(-2, 2), rng.randint(-2, 2) / 2.0)) * size for _ in range(3)) for _ in range(2 if kind == O.SEGMENT else rng.choice((3, 5, 9, 14)))]
        put(m, (kind, of), at, turn, *a_band(rng, at[1] + offset[1] - 2 * size, at[1] + offset[1] + 2 * size), offset, note="any")
    return m
