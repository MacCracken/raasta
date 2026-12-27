"""The port's drawings (debug_draw.rs) and overlays (integration/soorat.rs).

A line is (from, to, colour), a point (place, colour). An overlay is the list of its written fields, as `jsontext` has a struct. What
is laid out on a grid is reckoned from the cells themselves and rounded once: 1.1.0 goes on from middles that are rounded already."""
from math import sqrt

from .grid import centre_along
from .paths import lengths_along
from .plane import centroid
from .rules import M, PORT

REACH = .4                                                      # of a cell: how long an arrow is, and half the side of a cell's square


def rounded(p):
    return tuple(map(M.f32, p))


def ring(corners):
    """The sides of a polygon, the last of them back to its first corner."""
    return list(zip(corners, [*corners[1:], *corners[:1]]))


def unit(step, e):
    """The direction of a step of two integers, not yet rounded to f32; (0, 0) for none."""
    x, y = (e(float(c)) for c in step)
    n = e(sqrt(e(e(x * x) + e(y * y))))
    return (e(x / n), e(y / n)) if n > 0.0 else (0.0, 0.0)


class Drawing:
    def __init__(self, rules=PORT):
        self.lines, self.points, self.rules = [], [], rules

    def navmesh(self, mesh, colour):
        for poly in mesh.polys:
            self.lines += [(a, b, colour) for a, b in ring(poly.vertices)]
            self.points.append((rounded(centroid(poly.vertices, self.rules)), colour))

    def path(self, waypoints, colour):
        self.lines += [(a, b, colour) for a, b in zip(waypoints, waypoints[1:])]
        self.points += [(p, colour) for p in waypoints]

    def grid_path(self, grid, cells, colour):
        self.path([grid.grid_to_world(c) for c in cells], colour)

    def _middle(self, grid, cell):
        """The middle of a cell: not yet rounded, but for 1.1.0."""
        return tuple(self.rules.e(centre_along(k, grid.cell_size, self.rules)) for k in cell)

    def flow_field(self, grid, field, colour):
        """An arrow from the middle of each cell that has a step. A field that is too short ends where it ends, and what it has too much is
        left out."""
        e = self.rules.e
        reach = e(grid.cell_size * e(REACH))
        for i, step in enumerate(field[:grid.width * grid.height]):
            if step != (0, 0):
                at = self._middle(grid, (i % grid.width, i // grid.width))
                self.lines.append((rounded(at), rounded(c + e(d * reach) for c, d in zip(at, unit(step, e))), colour))

    def grid_walkability(self, grid, open_, closed):
        e = self.rules.e
        half = e(grid.cell_size * e(REACH))
        for y in range(grid.height):
            for x in range(grid.width):
                cx, cy = self._middle(grid, (x, y))
                left, right, low, high = M.f32(cx - half), M.f32(cx + half), M.f32(cy - half), M.f32(cy + half)
                colour = open_ if grid.walkable(x, y) else closed
                self.lines += [(a, b, colour) for a, b in ring([(left, low), (right, low), (right, high), (left, high)])]

    def value(self):
        return [[list(line) for line in self.lines], [list(p) for p in self.points]]


# ── overlays ────────────────────────────────────────────────────────────────────────────────────────────────────────

def on_floor(p):
    """A place of the plane on the floor of space, whose height is y."""
    return p[0], 0.0, p[1]


def wireframe(mesh):
    return [[(on_floor(a), on_floor(b)) for poly in mesh.polys for a, b in ring(poly.vertices)], len(mesh.polys)]


def path_overlay(waypoints, rules=PORT):
    lengths = lengths_along(waypoints, rules)
    return [[on_floor(p) for p in waypoints], lengths, lengths[-1] if lengths else 0.0]


def flow_overlay(field, grid, rules=PORT):
    return [[rounded(unit(step, rules.e)) for step in field], (grid.width, grid.height), grid.cell_size, (0.0, 0.0)]


def crowd_overlay(agents):
    """`agents` as (position, velocity, radius). A position is an f64 (ADR 005 row 15), and is rounded here."""
    return [[on_floor(rounded(p)) for p, _, _ in agents], [v for _, v, _ in agents], [r for _, _, r in agents]]


def clusters_overlay(clusters, grid):
    """The rectangle of each cluster, row by row: from the near edge of its first cell to the far edge of its last. And which two are
    joined, by their places in that list, in the order of the first entrance of each two."""
    rules, size, rects, joined = grid.rules, grid.cell_size, [], []
    for cy in range(clusters.high):
        for cx in range(clusters.wide):
            low, high = clusters.cluster_bounds((cx, cy), grid)
            if rules.f64:
                rects.append(rounded([k * size for k in low] + [(k + 1) * size for k in high]))
            else:
                half = rules.e(size * .5)
                rects.append(rounded([c - half for c in grid.grid_to_world(low)] + [c + half for c in grid.grid_to_world(high)]))
    for _, a, b in clusters.entrances:
        pair = tuple(sorted(y * clusters.wide + x for x, y in (a, b)))
        if pair not in joined:
            joined.append(pair)
    return [rects, joined]
