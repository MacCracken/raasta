"""The sweeps of `debug_draw` and `integration/soorat`: what is drawn on a grid, and the overlays."""
import math
from types import SimpleNamespace

import mpfr_ref as M
from model import draw, hpa
from model.grid import NavGrid
from model.rules import F32_MAX
from truth import draw as truth, plane, real as R
from truth.exact import q

from . import HAIR, INF, NAN, needs, sweep
from .grid import ground
from .mesh import any_mesh
from .motion import close

INK, RUST, CLEAR = (1.0, 0.5, 0.25, 1.0), (0.5, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 0.0)
I32 = 2 ** 31 - 1


def some_size(rng):
    return M.f32(rng.choice((1, .1, .7, 3.3, 1e-3, 1e6, rng.uniform(.01, 50))))


def some_step(rng):
    kind = rng.random()
    if kind < .15:
        return 0, 0
    most = 1 if kind < .7 else 9 if kind < .85 else I32
    return rng.randint(-most, most), rng.randint(-most, most)


def reals(p):
    return tuple(map(R.Real, p))


@sweep(4)
def drawn_grids(rng, rules, t):
    """Arrows and squares, on small grids and on the far cells of long ones."""
    for _ in range(60):
        wide = rng.choice((0, 0, 0, rng.randint(1000, 40000)))
        g = NavGrid(wide or rng.randint(1, 9), 1 if wide else rng.randint(1, 9), some_size(rng), rules)
        if wide and rng.random() < .5:
            g = NavGrid(1, wide, g.cell_size, rules)
        n, size = g.width * g.height, g.cell_size
        there = sorted(rng.sample(range(n), 40)) if wide else range(n)
        shut = {k for k in there if rng.random() < .3}
        for k in shut:
            g.set_walkable(k % g.width, k // g.width, False)
        field = [(0, 0)] * n
        for k in there:
            field[k] = some_step(rng)
        flow, squares = draw.Drawing(rules), draw.Drawing(rules)
        flow.flow_field(g, field, INK)
        squares.grid_walkability(g, INK, RUST)
        told = [k for k in range(n) if field[k] != (0, 0)]
        t.add("an arrow for each step", wrong="" if len(flow.lines) == len(told) else f"{len(flow.lines)}", says=f"{len(told)}")
        t.add("four sides to a cell", wrong="" if len(squares.lines) == 4 * n else f"{len(squares.lines)}", says=f"{n}")
        with R.wide_range():
            for k, (a, b, colour) in zip(told, flow.lines):
                cell = k % g.width, k // g.width
                start, end = truth.arrow(cell, size, field[k])
                room, says = (max(cell) + 1) * size * HAIR, f"cell {cell} of {size}, step {field[k]}"
                t.add("the arrow's colour", wrong="" if colour == INK else f"{colour}", says=says)
                close(t, "where an arrow begins", a, [start], room, says, stored=True)
                close(t, "where an arrow ends", b, [end], room, says, stored=True)
            for k in there:
                cell = k % g.width, k // g.width
                left, low, right, high = truth.square(cell, size)
                room, says = (max(cell) + 1) * size * HAIR, f"cell {cell} of {size}"
                corners = (left, low), (right, low), (right, high), (left, high)
                for side, (a, b, colour) in enumerate(squares.lines[4 * k:4 * k + 4]):
                    t.add("the colour of a cell", wrong="" if colour == (RUST if k in shut else INK) else f"{colour}", says=says)
                    close(t, "the sides of a cell's square", (*a, *b), [reals(corners[side] + corners[(side + 1) % 4])], room, says, stored=True)


@sweep(4)
def overlays(rng, rules, t):
    """Directions, clusters and what joins them, crowds, meshes and their middles."""
    for _ in range(60):
        g = ground(rng, rules, most=14)
        g.cell_size, size = some_size(rng), rng.choice((1, 2, 3, 5, 20))
        parts = hpa.GridClusters(g, size)
        rects, joined = draw.clusters_overlay(parts, g)
        want = truth.cluster_rects(g.width, g.height, g.cell_size, size)
        order = sorted(want, key=lambda c: (c[1], c[0]))
        says = f"{g.width}x{g.height} of {g.cell_size}, clusters of {size}"
        t.add("a rectangle for each cluster", wrong="" if len(rects) == len(want) else f"{len(rects)}, not {len(want)}", says=says)
        with R.wide_range():
            for c, rect in zip(order, rects):
                close(t, "the rectangle of a cluster", rect, [reals(want[c])], float(want[c][2] + want[c][3]) * HAIR, f"{says}: {c}", stored=True)
        pairs = truth.joined_clusters(g.width, g.height, lambda x, y: g.walkable(x, y) and g.cost(x, y) != INF, size)
        pairs = {tuple(sorted(map(order.index, two))) for two in pairs}
        t.add("the joined clusters, once each", wrong="" if len(joined) == len(pairs) and set(joined) == pairs else f"{joined}, not {pairs}", says=says)
    for _ in range(40):
        field = [some_step(rng) for _ in range(rng.randint(0, 40))]
        out = draw.flow_overlay(field, NavGrid(3, 2, 1.0, rules), rules)[0]
        t.add("a direction for each step", wrong="" if len(out) == len(field) else f"{len(out)}", says=f"{len(field)}")
        for step, got in zip(field, out):
            if step == (0, 0):
                t.add("no step, no direction", wrong="" if got == (0.0, 0.0) else f"{got}", says="")
            else:
                close(t, "the direction of a step", got, [truth.heading(step)], HAIR, f"{step}", stored=True)
    for _ in range(40):
        mesh, lines = any_mesh(rng, rules), draw.Drawing(rules)
        lines.navmesh(mesh, INK)
        edges, count = draw.wireframe(mesh)
        at, says = 0, f"{[p.vertices for p in mesh.polys]}"[:300]
        same = [((a[0], 0.0, a[1]), (b[0], 0.0, b[1])) for a, b, _ in lines.lines] == edges and count == len(mesh.polys) == len(lines.points)
        t.add("the wireframe is what is drawn", wrong="" if same else "another", says=says)
        for poly, (middle, _) in zip(mesh.polys, lines.points):
            sides, n = lines.lines[at:at + len(poly.vertices)], len(poly.vertices)
            at += n
            round_ = [a for a, _, _ in sides] == poly.vertices and all(sides[k][1] == sides[(k + 1) % n][0] for k in range(n))
            t.add("the sides of a polygon", wrong="" if round_ else f"{sides}", says=says)
            if n > 2 and plane.area2(poly.vertices):
                want = plane.centroid(poly.vertices)
                size = max(abs(c) for p in poly.vertices for c in p)
                close(t, "the middle of a polygon", middle, [reals(want)], size * 2.0 ** -40, says, stored=True)
    for _ in range(40):
        who = [((rng.uniform(-1e6, 1e6), rng.uniform(-9, 9)), (M.f32(rng.uniform(-9, 9)), 0.0), M.f32(rng.uniform(0, 2))) for _ in range(rng.randint(0, 9))]
        places, speeds, radii = draw.crowd_overlay(who)
        good = [(q(M.f32(p[0])), 0, q(M.f32(p[1]))) for p, _, _ in who] == [tuple(map(q, p)) for p in places] and list(zip(speeds, radii)) == [a[1:] for a in who]
        t.add("where a crowd is", wrong="" if good else f"{places}", says=f"{who}"[:300])


@sweep(1)
def odd_drawings(_, rules, t):
    """What is empty, too short, too long or without end, by the documentation or by what stands beside it."""
    def says(label, got, want):
        t.add("odd drawings", wrong="" if got == want else f"{label}: {got}, not {want}", says=label)

    def drawn(name, *args):
        d = draw.Drawing(rules)
        getattr(d, name)(*args)
        return d

    def mesh(*polys):
        return SimpleNamespace(polys=[SimpleNamespace(vertices=[tuple(map(float, p)) for p in poly]) for poly in polys])
    g, right = NavGrid(2, 2, 1.0, rules), (1, 0)
    says("a field that is too short", len(drawn("flow_field", g, [right] * 3, INK).lines), 3)
    says("a field that is too long", len(drawn("flow_field", g, [right] * 9, INK).lines), 4)
    says("no field", drawn("flow_field", g, [], INK).value(), [[], []])
    says("no path", drawn("path", [], INK).value(), [[], []])
    three = [(1.0, 2.0), (4.0, 6.0), (0.0, 0.0)]
    says("a path of three points", drawn("path", three, INK).value(), [[[three[0], three[1], INK], [three[1], three[2], INK]], [[p, INK] for p in three]])
    says("a path of one point", drawn("path", [(1.0, 2.0)], INK).value(), [[], [[(1.0, 2.0), INK]]])
    says("a path over the grid's border", drawn("grid_path", g, [(-1, 5), (0, 0)], INK).points, [((-.5, 5.5), INK), ((.5, .5), INK)])
    says("a mesh of nothing", drawn("navmesh", mesh(), INK).value(), [[], []])
    says("a polygon without corners", drawn("navmesh", mesh([]), INK).value(), [[], [[(0.0, 0.0), INK]]])
    says("a polygon of one corner", drawn("navmesh", mesh([(3, 4)]), INK).value(), [[[(3.0, 4.0), (3.0, 4.0), INK]], [[(3.0, 4.0), INK]]])
    empty = NavGrid(0, 0, 1.0, rules)
    says("a grid without cells", (drawn("flow_field", empty, [right], INK).value(), drawn("grid_walkability", empty, INK, RUST).value()), ([[], []], [[], []]))
    says("no path to show", draw.path_overlay([], rules), [[], [], 0.0])
    says("a path of one point to show", draw.path_overlay([(1.0, 2.0)], rules), [[(1.0, 0.0, 2.0)], [0.0], 0.0])
    says("clusters of nothing", draw.clusters_overlay(hpa.GridClusters(g, 0), g), [[], []])
    big = NavGrid(2, 1, F32_MAX, rules)
    says("cells as large as can be", draw.clusters_overlay(hpa.GridClusters(big, 1), big)[0][0], (0.0, 0.0, F32_MAX, F32_MAX))
    says("a step as long as can be", draw.flow_overlay([(-I32 - 1, 0), (0, I32)], g, rules)[0], [(-1.0, 0.0), (0.0, 1.0)])
    nan = draw.path_overlay([(0.0, 0.0), (NAN, 0.0), (1.0, 0.0)], rules)[1]
    says("a path through nowhere", [math.isnan(c) for c in nan], [False, True, True])


needs("f64", "drawn_grids overlays")
needs("area_centroid", "overlays")
