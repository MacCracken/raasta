"""The truth of baking: cells against colliders, triangles in columns, slopes, erosion, climb, and the mesh made of cells.

The choices here are the maintainer's: a cell is clear when its whole square is (E4), and heightfield distances are in world
units, to a cell's square and between exact heights (E5). What the voxels round is the method's resolution, and is measured
against these.
"""
from fractions import Fraction

from mpfr_ref import round_exact32

from . import real as R
from .exact import Wrong, point, q
from .plane import apart, contains, edges, judge_neighbours, judge_parts, orient, place, polygon_gap2, runs_inside, shared_part
from .space import cross as cross3
from .space import dot, minus, points


# ── cells against colliders (E4) ────────────────────────────────────────────────────────────────────────────────────

def square(cell, origin, size, off=0):
    """The square of a cell, counter-clockwise from its least corner; larger by `off` of its side all round, or smaller."""
    more, s = q(off) * q(size), q(size)
    (x, y), (u, v) = zip(*((q(o) + c * s - more, q(o) + (c + 1) * s + more) for o, c in zip(origin, cell)))
    return [(x, y), (u, y), (u, v), (x, v)]


def _meets_inside(sq, shape):
    """Whether a closed convex shape — a polygon, a segment or a point — meets the inside of a square."""
    if len(shape) == 1:
        return place(sq, shape[0]) > 0
    if len(shape) > 2 and any(orient(shape[0], a, b) for a, b in zip(shape[1:], shape[2:])):
        return not apart(sq, shape)
    return any(runs_inside(sq, a, b) for a, b in edges(shape))


def _body(shape, padding):
    """(the corners of a collider, how far it reaches round them) for a padding; None when that leaves nothing of it."""
    kind, *of = shape
    pad = q(padding)
    if kind == "circle":
        reach, body = q(of[1]) + pad, [point(of[0])]
        if reach < 0:
            return None
    else:
        if kind == "box":
            less, pad = max(-pad, 0), max(pad, 0)
            (ax, ay), (bx, by) = (c + less for c in point(of[0])), (c - less for c in point(of[1]))
            if ax > bx or ay > by:
                return None
            corners = [(ax, ay), (bx, ay), (bx, by), (ax, by)]
        else:
            corners, pad = [point(v) for v in of[0]], max(pad, 0)
        body, reach = [v for k, v in enumerate(corners) if v != corners[k - 1] or len(corners) == 1] or corners[:1], pad
    return body, reach


def blocks(shape, padding, sq):
    """Whether a collider, grown by the padding on all sides, covers part of the inside of a square. A shape is ("circle", centre,
    radius), ("box", least, greatest) or ("poly", vertices). A negative padding makes a circle or a box smaller, and what it leaves
    nothing of blocks nothing (K4); a polygon stays as it is, as in 1.1.0."""
    left = _body(shape, padding)
    if left is None:
        return False
    body, reach = left
    if reach == 0:
        return _meets_inside(sq, body)
    return polygon_gap2(sq, body) < reach * reach


def _walls(shapes, padding):
    """The colliders that have a length, as `_body` gives them: a point is a post, and round it goes a way on either side."""
    return [(body, reach) for shape in shapes for body, reach in [_body(shape, padding) or ((), 0)] if len(set(body)) > 1]


def walled(cells, shapes, low, size, padding, near=0):
    """The cells, of `cells`, which are clear, that a wall parts from another of them. A stretch of it lies on the side between the two, so it
    is inside neither, and yet nobody gets from the one to the other. With `near`, also where a collider only comes as near to the side as
    that part of a cell."""
    out, s, walls = set(), q(size), _walls(shapes, padding)
    for x, y in cells:
        for other in ((x + 1, y), (x, y + 1)):
            if other in cells:                                  # whose least corner is one end of the side
                side = [tuple(q(o) + c * s for o, c in zip(low, v)) for v in (other, (x + 1, y + 1))]
                if any(polygon_gap2(side, body) < (near * s) ** 2 if near else reach == 0 and _along(body, side) for body, reach in walls):
                    out |= {(x, y), other}
    return out


def _along(body, side):
    """Whether a part of a segment, longer than nothing, is on a body without area: its border goes there and back."""
    return any(shared_part(a, b, *side) for a, b in edges(body) if a != b)


def walked_through(cells, shapes, low, size, padding):
    """Two of these cells side by side with a collider in the way that leads straight from the middle of the one to that of the other; None when
    there are none."""
    s, walls = q(size), _walls(shapes, padding)
    for x, y in sorted(cells):
        for other in ((x + 1, y), (x, y + 1)):
            if other in cells:
                way = [tuple(q(o) + (c + Fraction(1, 2)) * s for o, c in zip(low, v)) for v in ((x, y), other)]
                if any((gap := polygon_gap2(way, body)) < reach * reach or gap == 0 for body, reach in walls):
                    return (x, y), other
    return None


def within(outline, sq):
    """Whether a whole square lies in a simple outline; its border may touch."""
    return place(outline, _middle(sq)) > 0 and not any(runs_inside(sq, a, b) for a, b in edges(outline))


def _middle(sq):
    return tuple(sum(c) / 4 for c in zip(*sq))


def clear_cells(outline, shapes, size, padding, off=0):
    """((width, height), the cells that are clear), on the grid laid from the least corner of the outline. `off` as for `square`."""
    outline = [point(v) for v in outline]
    low = [min(c) for c in zip(*outline)]
    count = [-(-(max(c) - lo) // q(size)) for c, lo in zip(zip(*outline), low)]
    out = set()
    for y in range(count[1]):
        for x in range(count[0]):
            sq = square((x, y), low, size, off)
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
    convex, none overlapping, all the cells covered and no more. Two are neighbours when linked cells lie along their border. No
    polygon holds two cells side by side that are not linked, and no border has both kinds."""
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
    want, parted = [set() for _ in grid], set()
    for x, y in cells:
        for c in ((x + 1, y), (x, y + 1)):
            if c in owner:
                j, k = sorted((owner[c], owner[x, y]))
                if not linked((x, y), c):
                    parted.add((j, k))
                elif j != k:
                    want[j].add(k)
                    want[k].add(j)
    for j, k in parted:
        if j == k:
            raise Wrong(f"polygon {k} runs over a step")
        if k in want[j]:
            raise Wrong(f"polygons {j} and {k} are linked along part of their border only")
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


def facing(triangle):
    """Above 0 for a triangle seen from above, below 0 from below, 0 for a vertical one; None for one without area."""
    a, b, c = points(triangle)
    n = cross3(minus(b, a), minus(c, a))
    return n[1] if any(n) else None


@R.wide
def walkable_slope(triangle, limit):
    """Whether a triangle faces up at no more than `limit` radians from level: normal.y ≥ cos(limit)·|normal|, and above 0 (H5)."""
    a, b, c = points(triangle)
    n = cross3(minus(b, a), minus(c, a))
    if n[1] <= 0 or limit < 0:
        return False
    if R.Real(q(limit)) * 2 >= R.pi():
        return True
    least = R.cos(R.Real(q(limit)))
    return R.Real(n[1] ** 2) >= least * least * dot(n, n)


def over_cell(triangle, cell, origin, size, height, off=0):
    """`column` of a triangle over a cell of a heightfield, its heights in voxels above the origin. `off` as for `square`."""
    got = column(triangle, square(cell, (origin[0], origin[2]), size, off))
    return got and ((got[0] - q(origin[1])) / q(height), (got[1] - q(origin[1])) / q(height), got[2])


def joined(spans):
    """Ranges [least, end) of voxels as the fewest that hold the same voxels, in order: those that overlap or touch become one."""
    out = []
    for lo, hi in sorted(spans):
        if out and lo <= out[-1][1]:
            out[-1][1] = max(out[-1][1], hi)
        else:
            out.append([lo, hi])
    return [tuple(s) for s in out]


def stands(pieces, climb):
    """Whether an agent can stand on what triangles fill in one cell without a gap. `pieces`: [(highest point, "walk" for a slope it can
    walk on, "steep" for another that faces up or a wall, "down")], in voxels. The slope must come within one voxel of the top; or within
    the climb, when the top is not a ceiling: then the rest is a step, a curb or a riser (H1)."""
    top, walk = max(h for h, _ in pieces), [h for h, way in pieces if way == "walk"]
    if not walk:
        return False
    return top - max(walk) <= 1 or top - max(walk) <= climb and any(h == top and way != "down" for h, way in pieces)


# ── erosion and climb (E5) ──────────────────────────────────────────────────────────────────────────────────────────

def cell_gap2(a, b, size):
    """The square of the distance between the squares of two cells."""
    return sum(max(abs(x - y) - 1, 0) ** 2 for x, y in zip(a, b)) * q(size) ** 2


def eroded(open_cells, blocked, size, radius):
    """The open cells whose square keeps the radius from the square of every blocked cell."""
    if q(radius) <= 0:
        return set(open_cells)
    return {c for c in open_cells if all(cell_gap2(c, b, size) >= q(radius) ** 2 for b in blocked)}


def kept(heights, count, size, radius, climb):
    """The cells that erosion leaves, of `heights`: {cell: the height of its surface} on a grid of `count` cells. Every cell whose square
    is nearer than the radius must be on the grid, have a surface, and be reached over cells as near, by steps of no more than the climb."""
    if q(radius) <= 0:
        return set(heights)
    far = 1
    while cell_gap2((0, 0), (far, 0), size) < q(radius) ** 2:
        far += 1
    disc = [(x, y) for x in range(-far, far + 1) for y in range(-far, far + 1) if cell_gap2((0, 0), (x, y), size) < q(radius) ** 2]
    out = set()
    for x, y in heights:
        near = [(x + a, y + b) for a, b in disc]
        if all(0 <= a < count[0] and 0 <= b < count[1] and (a, b) in heights for a, b in near) and \
                len(regions(near, lambda a, b: climb is None or climbs(heights[a], heights[b], climb))) == 1:
            out.add((x, y))
    return out


def climbs(a, b, most):
    """Whether two exact heights differ by no more than the climb."""
    return abs(q(a) - q(b)) <= max(q(most), 0)


def has_room(floor, ceiling, height):
    return ceiling is None or q(ceiling) - q(floor) >= q(height)
