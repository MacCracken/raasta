"""The golden modules `debug_draw`, `soorat` and `parallel`: drawings and overlays (debug_draw.rs, integration/soorat.rs), and batches (parallel.rs).

The answers are the model's: model/draw.py, which `sweep.py --only drawing/` holds to the truth, and the searches of model/grid.py and
model/mesh.py one after the other, since a batch gives what each search gives by itself.

A drawing is told as two texts, its lines and its points, and an overlay as a text for each of its lists: eight hexadecimal digits for each
f32, a NaN as 7fc00000. Steps and cells are given so too, as i32s. A batch is told as a text, its answers with `|` between them: a path as in
`grid_search`, `-` for none; a result as its status, the hexadecimal points and the length; a path over a mesh as its ids.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import draw, hpa
from model.grid import NavGrid
from model.paths import path_length
from model.rules import EPSILON, F32_MAX, PORT
from sweeps.drawing import CLEAR, INK, RUST, some_size, some_step
from sweeps.grid import COSTS, ground, some_cell
from sweeps.mesh import any_mesh, spot

from . import json as JSON, mesh as MESH
from .grid import drawn
from .grid_search import map_tokens, maze, of_rows, open_map
from .path import polylines
from .steer import INF, NAN, hs, number_of, structs

ODD_SIZES = (1.0, M.f32(.1), M.f32(3.3), EPSILON, F32_MAX, 1e30, 1e6)
I32 = 2 ** 31 - 1


def some_map(rng, most):
    """A random map whose costs fit the letters that a row has for them."""
    return ground(rng, PORT, most, [c for c in COSTS if c != "any"])


def flat(v):
    return [x for c in v for x in flat(c)] if isinstance(v, (list, tuple)) else [v]


def reals(v):
    """A text of f32s, however they are nested."""
    return G.s("".join(f"{M.bits32(M.f32(c)):08x}" for c in flat(v)))


def ints(v):
    return G.s("".join(f"{c & 0xFFFFFFFF:08x}" for c in flat(v)))


def of_size(g, size):
    """A grid as it is given: its sides, the side of its cells, and which are open."""
    g.cell_size = M.f32(size)
    return [G.i(g.width), G.i(g.height), drawn(g), G.h(g.cell_size)]


def told(name, m, given, args, note=""):
    d = draw.Drawing()
    getattr(d, name)(*args)
    m.row(f"DebugDraw::draw_{name}", "B", given, [reals(d.lines), reals(d.points)], note)


def meshes(rng):
    square = MESH.square
    yield "nothing", MESH.made()
    yield "no corners", MESH.made(([],))
    yield "one, two and three corners", MESH.made(([(3, 4)],), ([(0, 0), (4, 2)],), ([(0, 0), (3, 0), (0, 3)],))
    yield "a square, and one the other way round", MESH.made((square(0, 0, 1, 1),), (square(1, 0, 1, 1)[::-1],))
    yield "far away", MESH.made((square(1e6, -1e6, 1, 1),))
    yield "corners that are no numbers", MESH.made(([(0, 0), (1, NAN), (1, 1)],), ([(0, 0), (INF, 0), (1, 1)],))
    for _ in range(40):
        yield "", any_mesh(rng, PORT)


def steps(rng, n):
    return [some_step(rng) for _ in range(n)]


def grids(rng):
    for size in ODD_SIZES:
        yield f"cells of {size:g}", open_map(3, 2), size
    yield "no cells", open_map(0, 0), 1.0
    yield "a row", open_map(40, 1), M.f32(.7)
    yield "a column", open_map(1, 40), M.f32(.7)
    for _ in range(50):
        yield "", some_map(rng, 7), some_size(rng)


def drawings():
    m, rng = G.Module("debug_draw"), random.Random(8001)
    number = number_of(rng)
    for note, mesh in meshes(rng):
        told("navmesh", m, [MESH.token(mesh), reals(INK)], (mesh, INK), note)
    for points in polylines(rng)[:70]:
        told("path", m, [reals(points), reals(RUST)], (points, RUST))
    for note, g, size in grids(rng):
        given = of_size(g, size)
        path = [some_cell(rng, g) for _ in range(rng.randint(0, 6))] if g.width else [(0, 0), (3, -2)]
        told("grid_path", m, [*given, ints(path), reals(INK)], (g, path, INK), note)
        told("grid_walkability", m, [*given, reals(INK), reals(RUST)], (g, INK, RUST), note)
        n = g.width * g.height
        for many in {n, max(n - 2, 0), n + 3, 0}:
            field = steps(rng, many)
            told("flow_field", m, [*given, ints(field), reals(CLEAR)], (g, field, CLEAR), note)
    edge = NavGrid(2, 1, 1.0)
    field = [(-I32 - 1, -I32 - 1), (I32, 1)]
    told("flow_field", m, [*of_size(edge, 1.0), ints(field), reals(INK)], (edge, field, INK), "the longest steps")
    vector = lambda n: [number() for _ in range(n)]  # noqa: E731
    line, point = lambda: [vector(2), vector(2), vector(4)], lambda: [vector(2), vector(4)]  # noqa: E731
    structs(m, rng, "DebugLine", [line() for _ in range(3)])
    structs(m, rng, "DebugPoint", [point() for _ in range(3)])
    structs(m, rng, "DebugDraw", [[[line() for _ in range(a)], [point() for _ in range(b)]] for a, b in ((0, 0), (2, 1), (0, 2), (1, 0))])
    return m


# ── overlays ──────────────────────────────────────────────

def clusters(m, g, size, cluster, other=None, note=""):
    """The clusters of a map; `other`: over a grid of those sides instead of their own."""
    parts = hpa.GridClusters(g, cluster)
    over = g if other is None else NavGrid(*other)
    over.cell_size = M.f32(size)
    rects, joined = draw.clusters_overlay(parts, over)
    m.row("HpaOverlay::from_clusters", "B", [*map_tokens(g), G.h(over.cell_size), G.i(cluster), G.i(over.width), G.i(over.height)],
          [reals(rects), G.s(";".join(f"{a},{b}" for a, b in joined))], note)


def overlays():
    m, rng = G.Module("soorat"), random.Random(8002)
    number = number_of(rng)
    for note, mesh in meshes(rng):
        edges, count = draw.wireframe(mesh)
        m.row("NavMeshWireframe::from_navmesh", "B", [MESH.token(mesh)], [reals(edges), G.i(count)], note)
    for points in polylines(rng):
        waypoints, costs, total = draw.path_overlay(points)
        m.row("PathVisualization::from_path_result", "B", [reals(points)], [reals(waypoints), reals(costs), G.h(total)])
    for note, g, size in grids(rng):
        given, field = of_size(g, size), steps(rng, rng.choice((g.width * g.height, 0, 5)))
        directions, (w, h), cell, origin = draw.flow_overlay(field, g)
        m.row("FlowFieldVisualization::from_flow_field", "B", [*given, ints(field)], [reals(directions), G.i(w), G.i(h), G.h(cell), reals(origin)], note)
    g, field = open_map(2, 1), [(I32, 0), (-I32 - 1, -I32 - 1), (1, -I32), (3, 4), (-1, 1)]
    m.row("FlowFieldVisualization::from_flow_field", "B", [*of_size(g, 1), ints(field)], [reals(draw.flow_overlay(field, g)[0]), G.i(2), G.i(1), G.h(1.0), reals((0.0, 0.0))], "the longest steps")
    for k in range(40):
        far = rng.choice((9, 1e6, 1e38))
        who = [((rng.uniform(-far, far), rng.uniform(-far, far)), (number(), number()), number()) for _ in range(k % 7)]
        if k in (8, 9):
            who[0] = ((INF, NAN) if k == 8 else (1e39, -1e-50), (NAN, -INF), -0.0)
        m.row("CrowdVisualization::from_crowd", "B", [t for p, v, r in who for t in (*map(G.f, p), *hs(v, r))], [*map(reals, draw.crowd_overlay(who))])
    for size in ODD_SIZES:
        clusters(m, open_map(3, 2), size, 2, note=f"cells of {size:g}")
    for cluster in (0, 1, 8, 16, 2 ** 31 - 1, 2 ** 32 - 1):
        clusters(m, open_map(16, 16), 1, cluster, note=f"clusters of {cluster}")
        clusters(m, open_map(0, 0), 1, cluster, note="no cells")
    for other in ((3, 9), (9, 3), (1, 1), (0, 0), (30, 30)):
        clusters(m, open_map(9, 9), .5, 2, other, f"over another grid, {other[0]} by {other[1]}")
    clusters(m, of_rows("..#..", "..#..", "..#..", "..#.."), 1, 2, note="a wall between")
    clusters(m, of_rows(".#.#.#", ".#.#.#", "......", "......"), 1, 2, note="more than one entrance")
    for _ in range(90):
        clusters(m, some_map(rng, 14), some_size(rng), rng.choice((1, 2, 3, 5)))
    vector, count = lambda n: [number() for _ in range(n)], lambda: rng.choice((0, 1, 7, 2 ** 32, 2 ** 63 - 1))  # noqa: E731
    structs(m, rng, "NavMeshWireframe", [[[[vector(3), vector(3)] for _ in range(n)], count()] for n in (0, 1, 2)])
    structs(m, rng, "PathVisualization", [[[vector(3) for _ in range(n)], vector(k), number()] for n, k in ((0, 0), (2, 2), (1, 3))])
    structs(m, rng, "FlowFieldVisualization", [[[vector(2) for _ in range(n)], [count(), count()], number(), vector(2)] for n in (0, 1, 3)])
    structs(m, rng, "CrowdVisualization", [[[vector(3) for _ in range(a)], [vector(2) for _ in range(b)], vector(c)] for a, b, c in ((0, 0, 0), (2, 2, 2), (1, 0, 3))])
    three, two = "[1,2,3]", "[1,2]"
    for edge in ("", three, f"{three},{three},{three}", f"{three},{two}", f"{two},{three}", f"{three},7", f"{three},null", f"{three},{three}"):
        JSON.read_row(m, "NavMeshWireframe", f'{{"edges":[[{edge}]],"poly_count":1}}'.encode())
    for pair in ("", "1", "1,2,3", "1,-2", "1,2.0", "null,2", "18446744073709551615,0", "0,9223372036854775807"):
        JSON.read_row(m, "HpaOverlay", f'{{"clusters":[],"connections":[[1,2],[{pair}]]}}'.encode())
        JSON.read_row(m, "FlowFieldVisualization", f'{{"directions":[],"dimensions":[{pair}],"cell_size":1,"origin":[0,0]}}'.encode())
    structs(m, rng, "HpaOverlay", [[[vector(4) for _ in range(n)], [[count(), count()] for _ in range(k)]] for n, k in ((0, 0), (2, 1), (1, 3))])
    return m


# ── batches ───────────────────────────────────────────────

def path_text(path):
    return "-" if path is None else ";".join(f"{x},{y}" for x, y in path)


def result_text(g, path):
    if path is None:
        return "NotFound:"
    points = [g.grid_to_world(c) for c in path]
    return f"Found:{reals(points)[2:]}:{M.bits32(path_length(points)):08x}"


def batches():
    m, rng = G.Module("parallel"), random.Random(8003)
    maps = [(open_map(20, 20), [((0, 0), (19, 19)), ((0, 0), (10, 10)), ((5, 5), (15, 15))]), (maze(50, 4, 2), [((0, 1), (49, 49))] * 9), (open_map(5, 5), []), (open_map(0, 0), [((0, 0), (0, 0))] * 2)]
    maps.append((open_map(50, 50), [((0, 0), (i % 50, i // 2 % 50)) for i in range(100)]))
    wall = open_map(20, 20)
    wall.fill_rect(10, 0, 10, 19, False)
    maps.append((wall, [((0, 0), (5, 5)), ((0, 0), (15, 15)), ((-1, 0), (3, 3)), ((3, 3), (3, 3)), ((10, 3), (0, 0))]))
    for _ in range(60):
        g = some_map(rng, 12)
        maps.append((g, [(some_cell(rng, g), some_cell(rng, g)) for _ in range(rng.randint(1, 12))]))
    for g, asked in maps:
        given = [*map_tokens(g), ints(asked)]
        for name, find in (("find_paths", g.find_path), ("find_paths_jps", g.find_path_jps), ("find_paths_theta", g.find_path_theta), ("find_paths_custom", g.find_path_lazy_theta)):
            m.row(f"{name}_parallel", "S", given, [G.i(len(asked)), G.s("|".join(path_text(find(a, b)) for a, b in asked))])
        m.row("find_path_results_parallel", "S", given, [G.i(len(asked)), G.s("|".join(result_text(g, g.find_path(a, b)) for a, b in asked))])
        goals = [b for _, b in asked][:6]
        m.row("flow_fields_parallel", "S", [*map_tokens(g), ints(goals)], [G.i(len(goals)), G.s("|".join("".join(str((y + 1) * 3 + x + 1) for x, y in g.flow_field(b)) for b in goals))])
    for _ in range(60):
        mesh = any_mesh(rng, PORT)
        asked = [(spot(rng, mesh), spot(rng, mesh)) for _ in range(rng.randint(0, 9))]
        paths = [mesh.find_path(a, b) for a, b in asked]
        m.row("find_mesh_paths_parallel", "S", [MESH.token(mesh), reals(asked)], [G.i(len(asked)), G.s("|".join("-" if p is None else ",".join(map(str, p)) for p in paths))])
    return m
