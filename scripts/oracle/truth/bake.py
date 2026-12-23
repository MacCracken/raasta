"""The truth of baking: cells against colliders, triangles in columns, slopes, erosion, climb, and the mesh made of cells.

The choices here are the maintainer's: a cell is clear when its whole square is (E4), and heightfield distances are in world
units, to a cell's square and between exact heights (E5). What the voxels round is the method's resolution, and is measured
against these.
"""
from fractions import Fraction

from mpfr_ref import round_exact32

from . import real as R
from .exact import Wrong, point, q
from .plane import apart, contains, edges, judge_neighbours, judge_parts, orient, place, polygon_gap2, runs_inside
from .space import cross as cross3
from .space import dot, minus, points


# ── cells against colliders (E4) ────────────────────────────────────────────────────────────────────────────────────

def square(cell, origin, size):
    """The square of a cell, counter-clockwise from its least corner."""
    x, y = (q(o) + c * q(size) for o, c in zip(origin, cell))
    s = q(size)
    return [(x, y), (x + s, y), (x + s, y + s), (x, y + s)]


def _meets_inside(sq, shape):
    """Whether a closed convex shape — a polygon, a segment or a point — meets the inside of a square."""
    if len(shape) == 1:
        return place(sq, shape[0]) > 0
    if len(shape) > 2 and any(orient(shape[0], a, b) for a, b in zip(shape[1:], shape[2:])):
        return not apart(sq, shape)
    return any(runs_inside(sq, a, b) for a, b in edges(shape))


def blocks(shape, padding, sq):
    """Whether a collider, grown by the padding on all sides, covers part of the inside of a square. A shape is ("circle", centre,
    radius), ("box", least, greatest) or ("poly", vertices)."""
    kind, *of = shape
    pad = q(padding)
    if kind == "circle":
        reach, body = q(of[1]) + pad, [point(of[0])]
        if reach < 0:
            return False                                        # K4: a circle shrunk to nothing blocks nothing
    else:
        if pad < 0:
            raise ValueError("blocks: no document says what a negative padding does to a box or a polygon")
        if kind == "box":
            (ax, ay), (bx, by) = point(of[0]), point(of[1])
            if ax > bx or ay > by:
                return False
            corners = [(ax, ay), (bx, ay), (bx, by), (ax, by)]
        else:
            corners = [point(v) for v in of[0]]
        body, reach = [v for k, v in enumerate(corners) if v != corners[k - 1] or len(corners) == 1] or corners[:1], pad
    if reach == 0:
        return _meets_inside(sq, body)
    return polygon_gap2(sq, body) < reach * reach


def within(outline, sq):
    """Whether a whole square lies in a simple outline; its border may touch."""
    return place(outline, _middle(sq)) > 0 and not any(runs_inside(sq, a, b) for a, b in edges(outline))


def _middle(sq):
    return tuple(sum(c) / 4 for c in zip(*sq))


def clear_cells(outline, shapes, size, padding):
    """((width, height), the cells that are clear), on the grid laid from the least corner of the outline."""
    outline = [point(v) for v in outline]
    low = [min(c) for c in zip(*outline)]
    count = [-(-(max(c) - lo) // q(size)) for c, lo in zip(zip(*outline), low)]
    out = set()
    for y in range(count[1]):
        for x in range(count[0]):
            sq = square((x, y), low, size)
            if within(outline, sq) and not any(blocks(s, padding, sq) for s in shapes):
                out.add((x, y))
    return tuple(count), out


# ── the mesh made of cells ──────────────────────────────────────────────────────────────────────────────────────────

def regions(cells, linked=None):
    """The cells in groups joined by their sides, where `linked(a, b)` allows it."""
    left, out = set(cells), []
    while left:
        group, todo = set(), [left.pop()]
        while todo:
            x, y = todo.pop()
            group.add((x, y))
            for c in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if c in left and (linked is None or linked((x, y), c)):
                    left.remove(c)
                    todo.append(c)
        out.append(group)
    return out


def judge_cell_mesh(cells, polys, neighbours, origin, size, linked=None):
    """The polygons must be whole cells joined together: every corner the f32 nearest a corner of the grid, each polygon
    convex, none overlapping, all the cells covered and no more. Two are neighbours when linked cells lie along their border."""
    grid = []
    for k, poly in enumerate(polys):
        corners = []
        for v in poly:
            at = tuple(round((q(c) - q(o)) / q(size)) for c, o in zip(v, origin))
            if any(round_exact32(q(o) + a * q(size)) != c for a, o, c in zip(at, origin, v)):
                raise Wrong(f"polygon {k} has the corner {v}, which is no corner of a cell")
            corners.append(tuple(map(Fraction, at)))
        grid.append(corners)
    owner = {}
    for k, poly in enumerate(grid):
        judge_parts(poly, [poly])
        for c in cells:
            if contains(poly, (c[0] + Fraction(1, 2), c[1] + Fraction(1, 2))):
                if c in owner:
                    raise Wrong(f"polygons {owner[c]} and {k} both cover {c}")
                owner[c] = k
        held = sum(1 for c in owner if owner[c] == k)
        if sum(orient(poly[0], a, b) for a, b in zip(poly[1:], poly[2:])) != 2 * held:
            raise Wrong(f"polygon {k} covers more or less than its {held} cells")
    if len(owner) != len(cells):
        raise Wrong(f"{len(cells) - len(owner)} cells are not covered")
    if linked is None:
        judge_neighbours(grid, neighbours)
        return
    want = [set() for _ in grid]
    for x, y in cells:
        for c in ((x + 1, y), (x, y + 1)):
            if c in owner and owner[c] != owner[x, y] and linked((x, y), c):
                want[owner[c]].add(owner[x, y])
                want[owner[x, y]].add(owner[c])
    for k, w in enumerate(want):
        if sorted(neighbours[k]) != sorted(w):
            raise Wrong(f"polygon {k} lists {sorted(neighbours[k])} and is linked to {sorted(w)}")


# ── triangles in columns ────────────────────────────────────────────────────────────────────────────────────────────

def column(triangle, sq):
    """(lowest, highest, kind) of a triangle over a closed square of the ground; None when they do not meet. The kind is "area",
    "wall" for a vertical triangle that runs through the square's inside, or "edge" when they only touch."""
    shape = points(triangle)
    flat = [(v[0], v[2]) for v in shape]
    body = [v for v in shape]
    for a, b in edges(sq):
        nxt = []
        for u, v in zip(body, [*body[1:], *body[:1]]):
            s, t = orient(a, b, (u[0], u[2])), orient(a, b, (v[0], v[2]))
            if s >= 0:
                nxt.append(u)
            if (s > 0 > t) or (s < 0 < t):
                w = Fraction(s) / (s - t)
                nxt.append(tuple(c + w * (d - c) for c, d in zip(u, v)))
        body = nxt
    if not body:
        return None
    low, high = min(v[1] for v in body), max(v[1] for v in body)
    if orient(*flat):
        ground = [(v[0], v[2]) for v in body]
        return low, high, "area" if any(orient(ground[0], a, b) for a, b in zip(ground[1:], ground[2:])) else "edge"
    return low, high, "wall" if any(runs_inside(sq, a, b) for a, b in edges(flat)) else "edge"


@R.wide
def walkable_slope(triangle, limit):
    """Whether a triangle faces up at no more than `limit` radians from level: normal.y ≥ cos(limit)·|normal|, and above 0 (H5)."""
    a, b, c = points(triangle)
    n = cross3(minus(b, a), minus(c, a))
    if n[1] <= 0:
        return False
    least = R.cos(R.Real(q(limit)))
    return least <= 0 or R.Real(n[1] ** 2) >= least * least * dot(n, n)


# ── erosion and climb (E5) ──────────────────────────────────────────────────────────────────────────────────────────

def cell_gap2(a, b, size):
    """The square of the distance between the squares of two cells."""
    return sum(max(abs(x - y) - 1, 0) ** 2 for x, y in zip(a, b)) * q(size) ** 2


def eroded(open_cells, blocked, size, radius):
    """The open cells whose square keeps the radius from the square of every blocked cell."""
    if q(radius) <= 0:
        return set(open_cells)
    return {c for c in open_cells if all(cell_gap2(c, b, size) >= q(radius) ** 2 for b in blocked)}


def climbs(a, b, most):
    """Whether two exact heights differ by no more than the climb."""
    return abs(q(a) - q(b)) <= max(q(most), 0)


def has_room(floor, ceiling, height):
    return ceiling is None or q(ceiling) - q(floor) >= q(height)
