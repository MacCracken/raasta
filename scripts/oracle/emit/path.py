"""The golden module `path`: the results 1.1.0's PathResult constructors give, and the length each stores (path.rs).

The length is the model's (model/paths.py), which `sweep.py --only grid/lengths` holds to the exact sum of the exact roots: the
segments add up in f64, and the sum is rounded once.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model.paths import path_length

NAMES = {"found": "Found", "partial": "Partial"}


def polylines(rng):
    """Waypoints: none, one, equal ones, straight and winding ones, far from the origin, and what an f32 sum gets wrong."""
    top, tiny = M.from_bits32(0x7F7FFFFF), 2.0 ** -149
    out = [[], [(5.0, 5.0)], [(0.0, 0.0), (3.0, 4.0)], [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)], [(1.0, 1.0)] * 4, [(0.0, 0.0), (-0.0, -0.0)],
           [(top, top), (-top, -top)], [(0.0, 0.0), (top, 0.0)], [(0.0, 0.0), (top, 0.0), (0.0, 0.0)], [(0.0, 0.0), (tiny, tiny)], [(tiny, 0.0), (0.0, 0.0)] * 8,
           [(math.inf, 0.0), (0.0, 0.0)], [(math.inf, 0.0), (math.inf, 1.0)], [(math.nan, 0.0)], [(math.nan, 0.0), (0.0, 0.0)], [(0.0, -math.inf), (0.0, math.inf)]]
    out += [[(M.f32((k + 0.5) * size),) * 2 for k in range(n)] for size in (M.f32(0.1), 1.0) for n in (5, 60)]
    for _ in range(150):
        n, scale, off = rng.choice((2, 2, 3, 5, 12, 60)), 10.0 ** rng.uniform(-6, 6), rng.choice((0.0, 0.0, 1e3, 1e6))
        out.append([(M.f32(off + rng.uniform(-scale, scale)), M.f32(rng.uniform(-scale, scale) - off)) for _ in range(n)])
    return out


def emit():
    m = G.Module("path")
    rng = random.Random(345)
    for k, points in enumerate(polylines(rng)):
        for name in ("found", "partial") if k < 20 else ("found",):
            told = [G.h(x) for p in points for x in p]
            m.row(f"PathResult::{name}", "B", told, [G.e("PathStatus", NAMES[name]), G.h(path_length(points)), G.v(len(points)), *told])
    m.row("PathResult::not_found", "S", [], [G.e("PathStatus", "NotFound"), G.h(0.0), G.v(0)])
    m.row("PathResult::invalid", "S", [], [G.e("PathStatus", "Invalid"), G.h(0.0), G.v(0)])
    return m
