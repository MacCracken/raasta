"""The `model` lines of scripts/probes/p6_loops.cyr, computed by the oracle's model on the same scenes.

    python3 -I -B scripts/probes/p6_model.py            # the lines, in the order of p6_loops.cyr
    python3 -I -B scripts/probes/p6_model.py --counts   # how often each bench runs each loop (p6_report.py reads it)
"""
import struct
import sys
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "oracle"))

import mpfr_ref as M  # noqa: E402
from model import agent, bake, dstar, erode, grid, hpa, mesh, navbytes, paths, plane, rvo, smooth, steer, tiled  # noqa: E402
from model.rules import PORT  # noqa: E402

MASK = (1 << 64) - 1
F = M.f32
AS_1_1_0 = replace(PORT, f64=False)                             # f32 throughout, for the loops that measure what D1 costs


def bits(x):
    return struct.unpack("<Q", struct.pack("<d", x))[0]


def pair(p):
    return struct.unpack("<Q", struct.pack("<2f", *p))[0]


def words(data):
    return [struct.unpack_from("<Q", data, k)[0] for k in range(0, len(data) // 8 * 8, 8)]


def digest(ws):
    h = 0xCBF29CE484222325
    for w in ws:
        h = ((h ^ (w & MASK)) * 0x100000001B3) & MASK
        h ^= h >> 32
    return h


def rng(s):
    while True:
        s = (s * 6364136223846793005 + 1442695040888963407) & MASK
        yield float((s >> 40 & 0xFFFFFF) - 8388608) * 2.0 ** -23


# ── the scenes ──────────────────────────────────────────────────────────────────────────────────────────────────────

def open_grid(side, rules=PORT):
    return grid.NavGrid(side, side, 1.0, rules)


def maze(side, apart, door, rules=PORT):
    g = open_grid(side, rules)
    for y in range(0, side, apart):
        for x in range(side - door):
            g.set_walkable(x, y, False)
    for y in range(apart // 2, side, apart):
        for x in range(door, side):
            g.set_walkable(x, y, False)
    return g


def closed(side, cells):
    g = open_grid(side)
    for x, y in cells:
        g.set_walkable(x, y, False)
    return g


def square(x, y, size):
    return [(x, y), (x + size, y), (x + size, y + size), (x, y + size)]


def line_of(n):
    m = mesh.NavMesh()
    for i in range(n):
        m.add_poly(mesh.NavPoly(i, square(2.0 * i, 0.0, 2.0), [j for j in (i - 1, i + 1) if 0 <= j < n]))
    return m


GON = [(F(M.cos(0.31415926535897932 * i) * 10.0), F(M.sin(0.31415926535897932 * i) * 10.0)) for i in range(20)]
L = [(0.0, 0.0), (6.0, 0.0), (6.0, 3.0), (3.0, 3.0), (3.0, 6.0), (0.0, 6.0)]
CIRCLES = [((3.0 * i + 5.0, float(i * 7 % 5) - 2.0), 1.0) for i in range(10)]
ZIGZAG = [(float(i), 1.0 if i % 3 == 0 else 0.0) for i in range(20)]
BATCH = [((i * 7 % 50, i * 13 % 50), ((i * 11 + 3) % 50, (i * 17 + 7) % 50)) for i in range(100)]
FAR = [(((i * 7 + 1) % 190 + 1, (i * 13 + 1) % 19 + 1), ((i * 11 + 3) % 190 + 1, 199 - i * 3 % 19)) for i in range(20)]


def sign_triples():
    from itertools import islice
    from math import floor
    r, out = rng(20261224), []
    for i in range(256):
        ax, ay, bx, by, cx, cy = (x * 1024.0 for x in islice(r, 6))
        if 64 <= i < 128:
            ax, ay, bx, by = (float(floor(x)) for x in (ax, ay, bx, by))
            cx, cy = ax + (bx - ax) * 2.0, ay + (by - ay) * 2.0
        elif i >= 128:
            tiny = 2.0 ** (-560 if i >= 192 else -64)
            ax, ay, cx, cy = ax * tiny, ay * tiny, -bx, -by
        out.append(((ax, ay), (bx, by), (cx, cy)))
    return out


def points_and_portals():
    r = rng(7)
    points = [(F(next(r) * 11.0), F(next(r) * 11.0)) for _ in range(64)]
    winding, steps, cx, cy = [], [], 0.0, 0.0
    for i in range(33):
        y = next(r) * 4.0
        winding.append(((F(1.7 * i), F(y + 1.0 + next(r) * 0.5)), (F(1.7 * i + 0.3), F(y - 1.0))))
        if i % 8 < 4:
            steps.append(((cx + 1.0, cy + 1.0), (cx + 1.0, cy)))
            cx += 1.0
        else:
            steps.append(((cx, cy + 1.0), (cx + 1.0, cy + 1.0)))
            cy += 1.0
    winding[0], winding[-1] = (winding[0][0],) * 2, (winding[-1][0],) * 2
    steps[0], steps[-1] = ((0.5, 0.5),) * 2, ((16.5, 16.5),) * 2
    return points, winding, steps


POINTS, WINDING, STEPS = points_and_portals()
CELL_POINTS = [(5.0 + 0.5 * (i % 8), 4.0 + 2.0 * (i // 8 & 1)) for i in range(64)]
NOTCHED = [f(2.0 * i) for f in (lambda d: (d, 0.0), lambda d: (10.0, d), lambda d: (10.0 - d, 10.0), lambda d: (0.0, 10.0 - d)) for i in range(5)]


def crowd(n):
    s = rvo.RvoSimulation(3.0)
    for i in range(n):
        if n == 20:
            a = 0.31415926535897932 * i
            s.add_agent(rvo.RvoAgent(GON[i], (0.0, 0.0), (F(-2.0 * M.cos(a)), F(-2.0 * M.sin(a))), 0.5, 2.0))
        else:
            s.add_agent(rvo.RvoAgent((3.0 * (i % 10), 3.0 * (i // 10)), (0.0, 0.0), (1.0, 0.0), 0.5, 2.0))
    return s


def triangles():
    """The floor's two, then the obstacles' scene, in f32 as the bench computes them."""
    def p(*v):
        return tuple(map(F, v))

    def quad(x0, z0, x1, z1, y):
        return [[p(x0, y, z0), p(x0, y, z1), p(x1, y, z1)], [p(x0, y, z0), p(x1, y, z1), p(x1, y, z0)]]

    def wall_x(x, z0, z1, y0, y1):
        return [[p(x, y0, z0), p(x, y0, z1), p(x, y1, z1)], [p(x, y0, z0), p(x, y1, z1), p(x, y1, z0)]]

    def wall_z(z, x0, x1, y0, y1):
        return [[p(x0, y0, z), p(x1, y0, z), p(x1, y1, z)], [p(x0, y0, z), p(x1, y1, z), p(x0, y1, z)]]
    floor = [[p(0, 0, 0), p(20, 0, 20), p(20, 0, 0)], [p(0, 0, 0), p(0, 0, 20), p(20, 0, 20)]]
    out = quad(0, 0, 20, 14, 0)
    for x, z in ((3.3, 3.3), (8.7, 3.1), (3.2, 9.4), (9.1, 8.8)):
        x, z = F(x), F(z)
        x1, z1 = F(x + F(2.1)), F(z + F(1.9))
        out += quad(x, z, x1, z1, 1.5) + wall_x(x, z, z1, 0, 1.5) + wall_x(x1, z, z1, 0, 1.5)
        out += wall_z(z, x, x1, 0, 1.5) + wall_z(z1, x, x1, 0, 1.5)
    out += wall_x(14.2, 1, 12, 0, 3)
    for i in range(6):
        y = F(F(0.2) * float(i + 1))
        out += quad(0, 14 + i, 20, 15 + i, y) + wall_z(14 + i, 0, 20, F(y - F(0.2)), y)
    return floor, out


FLOOR, SCENE = triangles()
COLLIDERS = [("circle", (10.0, 10.0), 3.0), ("box", (15.0, 2.0), (18.0, 8.0))]


# ── the answers, as words ───────────────────────────────────────────────────────────────────────────────────────────

def path(g, found):
    return [g.index(*c) for c in found] if found else []


def base3(values):
    total = 0
    for v in values:
        total = total * 3 + v
    return [total]


def values_of(change):
    m = paths.InfluenceMap(100, 100, 1.0)
    m.values = [F(0.5 + i * 0.0001) for i in range(10000)]
    change(m)
    return [pair(m.values[i:i + 2]) for i in range(0, 10000, 2)]


def way(g, d):
    return 4 if d is None else (d[1] + 1) * 3 + d[0] + 1


def flow(side):
    g = open_grid(side)
    field = g.flow_field((side - 1, side - 1))
    return [way(g, d) for d in getattr(field, "directions", field)]


def repaired(g):
    d = dstar.DStarLite(g, (0, 0), (49, 49))
    d.compute_path()
    return [bits(d.g[d.start])] + path(g, d.path())


def tick():
    a = agent.Agent((0.0, 0.0), 10.0, 20.0)
    a.follower = agent.PathFollower([(50.0, 0.0), (50.0, 50.0)], 1.0, 5.0)
    force = a.update(F(0.016))
    return [M.bits32(c) for c in force + a.velocity] + [bits(c) for c in a.position]


def slots():
    f = agent.Formation(("grid", 2.0, 5))
    f.update_leader((50.0, 50.0), (1.0, 0.0))
    return [pair(f.slot_position(i)) for i in range(20)]


def stepped(n):
    s = crowd(n)
    s.step(F(0.016))
    return [w for a in s.agents for w in (pair(a.velocity), *map(bits, a.position))]


def clipped(rules):
    """The loop of rvo._on_line, over all pairs of P1's planes, without its early ends."""
    e, out = rules.e, []
    lines = [(F(M.cos(0.4 * i)), F(M.sin(0.4 * i)), F(0.03 * i - 2.0)) for i in range(32)]
    for k, (nx, ny, c) in enumerate(lines):
        x, y, dx, dy, lo, hi = e(c * nx), e(c * ny), ny, -nx, -1000.0, 1000.0
        for mx, my, b in lines[:k]:
            slope, short = e(e(dx * mx) + e(dy * my)), e(b - e(e(mx * x) + e(my * y)))
            lo, hi = (max(lo, e(short / slope)), hi) if slope > 0.0 else (lo, min(hi, e(short / slope)))
        out.append(bits(lo) ^ bits(hi) if rules.f64 else M.bits32(lo) ^ M.bits32(hi))
    return out


def clear():
    w, h, ok, _ = bake.clear_cells(square(0.0, 0.0, 20.0), COLLIDERS, 0.5, 0.5)
    return w, h, ok


def rects():
    w, h, ok = clear()
    ids = bake.regions(ok, w, lambda a, b: True, 4)
    return ids, bake.rectangles(ids, w, h, lambda a, b: ids[a] == ids[b])


def field():
    return bake.Heightfield((-0.5, -F(0.2), -0.5), (20.5, 10.0, 20.5), 0.5, F(0.2))


def raster(tris):
    f = field()
    return [w for t in tris for x, z, lo, hi, top in f.cells_of(t) for w in (z * f.width + x, lo, hi, bits(top))]


def read_back():
    _, polys = navbytes.read(line_bytes())
    return [w for pid, v, near, _, _ in polys for w in (pid, words(b"".join(v[2]))[0], len(near), near[0])]


def line_bytes():
    f4 = struct.Struct("<f").pack
    return navbytes.write(b"RNAV", 2, [(p.id, [tuple(map(f4, v)) for v in p.vertices], p.neighbors, f4(p.cost), 0) for p in line_of(100).polys])


def ends_of(n):
    return (1.0, 1.0), (2.0 * n - 1.0, 1.0)


def ears(verts):
    return [i for t in mesh.triangulate(verts) for i in t]


def many(g, ends):
    return [w for a, b in ends for w in (path(g, g.find_path(a, b)) or [-1])]


def answers():
    s = sign_triples()
    signs = [base3([plane.orient_sign(*t) + 1 for t in s[k:k + 64]]) for k in range(0, 256, 64)]
    corner, far = (0, 0), (49, 49)
    maze50, open50 = maze(50, 4, 2), open_grid(50)
    in_f32 = open_grid(50, AS_1_1_0), maze(50, 4, 2, AS_1_1_0)
    w, _, ok = clear()
    ids, rs = rects()
    yield "floor", []
    for name, words_ in zip(("filter", "certificate", "expansion", "integers"), signs):
        yield "sign_" + name, words_
    yield "holds_round", base3([plane.holds(GON, p) for p in POINTS])
    yield "holds_cells", base3([plane.holds(square(6.0, 4.0, 2.0), p) for p in CELL_POINTS])
    yield "ears_round", ears(GON)
    yield "ears_cells", ears(NOTCHED)
    yield "funnel_round", [pair(p) for p in smooth.funnel(WINDING)]
    yield "funnel_cells", [pair(p) for p in smooth.funnel(STEPS)]
    for n in (10, 100, 500, 1000):
        yield f"mesh_{n}", line_of(n).find_path(*ends_of(n))
    for n in (10, 50, 100):
        g = open_grid(n)
        yield f"astar_{n}", path(g, g.find_path(corner, (n - 1, n - 1)))
    yield "astar_maze", path(maze50, maze50.find_path((0, 1), far))
    yield "astar_w2", path(open50, open50.find_path_weighted(corner, far, 2.0))
    yield "astar_batch", many(open50, BATCH)
    yield "astar_200", many(maze(200, 20, 10), FAR)
    yield "astar_half", []
    yield "astar32_50", path(open50, in_f32[0].find_path(corner, far))
    yield "astar32_maze", path(open50, in_f32[1].find_path((0, 1), far))
    yield "fill_200", []
    yield "fill_lanes", []
    yield "theta_50", path(open50, open50.find_path_theta(corner, far))
    yield "theta_maze", path(maze50, maze50.find_path_theta((0, 1), far))
    yield "jps_50", path(open50, open50.find_path_jps(corner, far))
    g = open_grid(100)
    yield "jps_100", path(g, g.find_path_jps(corner, (99, 99)))
    yield "jps_maze", path(maze50, maze50.find_path_jps((0, 1), far))
    yield "flow_20", flow(20)
    yield "flow_50", flow(50)
    yield "components", [-1 if i is None else i for i in open50.connected_components()]
    yield "dstar", repaired(open_grid(50))
    yield "dstar_wall", repaired(closed(50, [(25, 25)]))
    yield "smooth", [pair(p) for p in smooth.funnel_smooth(ZIGZAG)]
    yield "to_bytes", words(line_bytes())
    yield "from_bytes", read_back()
    yield "ears_square", ears(square(0.0, 0.0, 10.0))
    yield "ears_l", ears(L)
    yield "arrive", [M.bits32(F(c)) for c in steer.arrive((7.0, 7.0), (10.0, 10.0), 5.0, 5.0)]
    yield "avoid", [M.bits32(F(c)) for c in steer.avoid_obstacles((0.0, 0.0), (1.0, 0.0), CIRCLES, 30.0, 5.0)]
    yield "tick", tick()
    yield "blend", [M.bits32(F(c)) for c in steer.blend_weighted([((float(i), float(8 - i)), 1.0) for i in range(8)], 5.0)]
    yield "slots", slots()
    yield "stamp", values_of(lambda m: m.stamp_circle((50.0, 50.0), 10.0, 1.0))
    for name in ("decay", "decay_lanes"):
        yield name, values_of(lambda m: m.decay(F(0.95)))
    yield "rvo_20", stepped(20)
    yield "rvo_100", stepped(100)
    yield "clip64", clipped(PORT)
    yield "clip_widened", clipped(PORT)
    yield "clip32", clipped(AS_1_1_0)
    for name in ("clear_cells", "clear_near"):
        yield name, words(bytes(ok))
    yield "regions", ids
    yield "rectangles", [v for r in rs for v in r[:4]]
    yield "raster_floor", raster(FLOOR)
    yield "raster_scene", raster(SCENE)


# ── how often a bench runs a loop ───────────────────────────────────────────────────────────────────────────────────

class Counted:
    """Counts the calls of functions, by replacing them where they are looked up."""

    def __init__(self, **where):
        self.n, self.was = dict.fromkeys(where, 0), where

    def __enter__(self):
        for name, (owner, attribute) in self.was.items():
            old = getattr(owner, attribute)

            def new(*args, _old=old, _name=name, **more):
                self.n[_name] += 1
                return _old(*args, **more)
            self.was[name] = owner, attribute, old
            setattr(owner, attribute, new)
        return self.n

    def __exit__(self, *_):
        for owner, attribute, old in self.was.values():
            setattr(owner, attribute, old)


CELLS = {"cells": (grid.NavGrid, "neighbours")}


def counts():
    """{bench: what the oracle's model does in it}, for the benches that no loop runs whole."""
    corner, far, out, open50 = (0, 0), (49, 49), {}, open_grid(50)
    with Counted(cells=(grid.NavGrid, "neighbours"), sights=(grid.NavGrid, "has_line_of_sight")) as n:
        open50.find_path_theta(corner, far)
    out["theta_50x50"] = n
    with Counted(cells=(grid.NavGrid, "neighbours"), sights=(grid.NavGrid, "has_line_of_sight")) as n:
        open50.find_path_lazy_theta(corner, far)
    out["lazy_theta_50x50"] = n
    for name, call in (("bidirectional_50x50", open50.find_path_bidirectional), ("fringe_50x50", open50.find_path_fringe)):
        with Counted(**CELLS) as n:
            call(corner, far)
        out[name] = n
    g = closed(50, [(25, y) for y in range(50)])
    with Counted(**CELLS) as n:
        g.find_path_partial(corner, far)
    out["partial_path_50x50_blocked"] = n
    g = maze(200, 20, 10)
    with Counted(**CELLS) as n:
        clusters = hpa.GridClusters(g, 16)
        graph = hpa.AbstractGraph(g, clusters)
    out["hpa_build_200x200"] = n
    with Counted(cells=(grid.NavGrid, "neighbours"), steps=(hpa, "legal_step"), nodes=(hpa, "heappush")) as n:
        for a, b in FAR:
            graph.find_path(g, clusters, a, b)
    n["cells"] -= n["steps"]                                    # a step's check asks for the neighbours too
    out["hpa_200x200_batch20"] = n
    for name, side, a, b in (("tiled_path_8x8_tiles_long", 8, (1.0, 1.0), (79.0, 79.0)),
                             ("tiled_path_32x32_tiles_short", 32, (151.0, 155.0), (168.0, 155.0))):
        world = tiles(side)
        with Counted(entered=(mesh, "heappush"), signs=(plane, "orient_sign")) as n:
            world.find_path(a, b)
        out[name] = n
    for name, outline in (("navmesh_bake_square", square(0.0, 0.0, 10.0)), ("navmesh_bake_l_shape", L)):
        with Counted(signs=(plane, "orient_sign")) as n:
            mesh.NavMesh.bake(outline)
        with Counted(signs=(plane, "orient_sign")) as cut:
            mesh.triangulate(outline)
        out[name] = {"signs": n["signs"] - cut["signs"]}
    with Counted(signs=(plane, "orient_sign"), parts=(erode, "_part")) as n:
        erode.erode_navmesh(line_of(20), F(0.3))
    out["erode_navmesh_20"] = n
    return out


def tiles(side):
    """The bench's world of side × side tiles, each of 4 × 4 squares."""
    m = mesh.NavMesh()
    for j in range(4):
        for i in range(4):
            near = [k for k, ok in ((j * 4 + i - 1, i > 0), (j * 4 + i + 1, i < 3), (j * 4 + i - 4, j > 0), (j * 4 + i + 4, j < 3)) if ok]
            m.add_poly(mesh.NavPoly(j * 4 + i, square(i * 2.5, j * 2.5, 2.5), near))
    world = tiled.TiledNavMesh(10.0)
    for y in range(side):
        for x in range(side):
            world.load_tile((x, y), m)
    world.rebuild_connections()
    return world


def tiers():
    """{loop: [signs, those that the filter in the loop decides, zeros seen without arithmetic, calls of orient2d_sign]}"""
    seen, was = [0, 0, 0, 0], plane.orient_sign

    def sign(a, b, c):
        seen[0] += 1
        left, right = (b[0] - a[0]) * (c[1] - a[1]), (c[0] - a[0]) * (b[1] - a[1])
        in_line = any(a[k] == b[k] == c[k] for k in (0, 1)) or a == b or a == c or b == c
        seen[1 if abs(left - right) > 2.0 ** -50 * (abs(left) + abs(right)) else 2 if in_line else 3] += 1
        return was(a, b, c)
    scenes = {
        "holds_round": lambda: [plane.holds(GON, p) for p in POINTS], "holds_cells": lambda: [plane.holds(square(6.0, 4.0, 2.0), p) for p in CELL_POINTS],
        "ears_round": lambda: ears(GON), "ears_cells": lambda: ears(NOTCHED),
        "funnel_round": lambda: smooth.funnel(WINDING), "funnel_cells": lambda: smooth.funnel(STEPS),
        **{f"mesh_{n}": lambda n=n: line_of(n).find_path(*ends_of(n)) for n in (10, 100, 500, 1000)}}
    out, plane.orient_sign = {}, sign
    for name, run in scenes.items():
        seen[:] = 0, 0, 0, 0
        run()
        out[name] = list(seen)
    plane.orient_sign = was
    return out


if __name__ == "__main__":
    if "--counts" in sys.argv:
        import json
        print(json.dumps({"benches": counts(), "signs": tiers()}, indent=1))
    else:
        for name, ws in answers():
            print(f"model {name} {digest(ws):x}")
