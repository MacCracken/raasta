"""The port's bakers: cells joined into rectangles (region_mesh), cells clear of colliders (collider_nav), and triangles in columns
of voxels (heightfield).

Cells are indices, so nothing of a mesh's structure hangs on rounding: a corner is the grid's origin and a whole number of cells, in f64,
rounded once. What is measured against a cell or a voxel counts from SNAP of it on: the f32 nearest to a decimal is seldom a whole
number of cells away from another, and 0.6 / 0.12 is a hair more than 5."""
from math import ceil, floor, inf, isfinite, isnan, sqrt

from .mesh import NavMesh, NavPoly
from .rules import EPSILON, M, PORT

SNAP = 1e-4                                                     # of a cell or a voxel (1.1.0's CLIP_EPS)
SLOPE_SNAP = 5e-5                                               # radians: at 45°, SNAP of the run more
MOST_CELLS = 2 ** 31 - 1                                        # of a grid
TOP_1_1_0, TOP = 2 ** 16 - 1, 2 ** 32 - 1                       # the highest voxel
CONN, SEAM, MIXED = 1, 2, 3


# ── cells joined into rectangles ────────────────────────────────────────────────────────────────────────────────────

def regions(open_cells, width, linked, least):
    """A number for each cell: 0 where it is closed, or in a group of fewer than `least` cells; the groups in order of their first
    cell from 1 on. `linked(a, b)` says whether one can step between two open cells side by side."""
    n, ids, name = len(open_cells), [0] * len(open_cells), 1
    dropped = -1                                                # until the end, so that no group is walked twice
    for start in range(n):
        if ids[start] or not open_cells[start]:
            continue
        ids[start], members, todo = name, [], [start]
        while todo:
            i = todo.pop()
            members.append(i)
            x = i % width
            for j, there in ((i - 1, x > 0), (i + 1, x + 1 < width), (i - width, i >= width), (i + width, i + width < n)):
                if there and ids[j] == 0 and open_cells[j] and linked(i, j):
                    ids[j] = name
                    todo.append(j)
        if len(members) < least:
            for i in members:
                ids[i] = dropped
        else:
            name += 1
    return [max(i, 0) for i in ids]


def rectangles(ids, width, height, linked):
    """[x0, x1, y0, y1, left, right]: runs of a row, each joined to the one below it that has the same columns. No rectangle holds a
    pair of cells that is not linked, and no side of one has pairs of both kinds."""
    def state(a, b):
        return 0 if b is None or ids[a] != ids[b] else CONN if linked(a, b) else SEAM

    rects, ending = [], []                                      # `ending`: those that end on the row before, by their first column
    for y in range(height):
        base, going, at, x = y * width, [], 0, 0

        def below(i):
            return i - width if y > 0 else None

        def above(i):
            return i + width if y + 1 < height else None
        while x < width:
            name = ids[base + x]
            if name == 0:
                x += 1
                continue
            x0, i = x, base + x
            down, up = state(i, below(i)), state(i, above(i))
            x += 1
            while x < width and ids[base + x] == name and linked(base + x - 1, base + x):
                i = base + x
                d, u = down | state(i, below(i)), up | state(i, above(i))
                if d == MIXED or u == MIXED:
                    break
                down, up, x = d, u, x + 1
            left = state(base + x0, base + x0 - 1 if x0 > 0 else None)
            right = state(base + x - 1, base + x if x < width else None)
            while at < len(ending) and rects[ending[at]][0] < x0:
                at += 1
            r = rects[ending[at]] if at < len(ending) else None
            if r and r[0] == x0 and r[1] == x and ids[base - width + x0] == name and down == CONN and \
                    r[4] | left != MIXED and r[5] | right != MIXED:
                r[3], r[4], r[5] = y + 1, r[4] | left, r[5] | right
                going.append(ending[at])
                at += 1
            else:
                rects.append([x0, x, y, y + 1, left, right])
                going.append(len(rects) - 1)
        ending = going
    return rects


def beside(rects, width, height, linked):
    """The neighbours of each rectangle, in order. A side has pairs of one kind only, so the first pair speaks for all."""
    by_x, by_y = [[] for _ in range(width + 1)], [[] for _ in range(height + 1)]
    for k, (x0, _, y0, *_) in enumerate(rects):
        by_x[x0].append(k)
        by_y[y0].append(k)
    out = [[] for _ in rects]
    for k, (x0, x1, y0, y1, *_) in enumerate(rects):
        for j in by_y[y1]:
            s = max(x0, rects[j][0])
            if s < min(x1, rects[j][1]) and linked((y1 - 1) * width + s, y1 * width + s):
                out[k].append(j)
                out[j].append(k)
        for j in by_x[x1]:
            s = max(y0, rects[j][2])
            if s < min(y1, rects[j][3]) and linked(s * width + x1 - 1, s * width + x1):
                out[k].append(j)
                out[j].append(k)
    return [sorted(near) for near in out]


def mesh_of_cells(ids, width, height, origin, size, connected=lambda a, b: True, rules=PORT):
    def linked(a, b):
        return ids[a] == ids[b] and connected(a, b)

    def corner(x, y):
        return tuple(M.f32(o + rules.e(rules.e(float(k)) * size)) for o, k in zip(origin, (x, y)))
    rects, mesh = rectangles(ids, width, height, linked), NavMesh(rules)
    for k, ((x0, x1, y0, y1, *_), near) in enumerate(zip(rects, beside(rects, width, height, linked))):
        mesh.add_poly(NavPoly(k, [corner(x0, y0), corner(x1, y0), corner(x1, y1), corner(x0, y1)], near))
    return mesh


def cells_across(extent, size, rules=PORT):
    """How many cells cover an extent, but for less than SNAP of one; as Rust casts it: 0 for a NaN, and no more than a usize holds."""
    k = rules.e(rules.e(extent) / size)
    k = k - SNAP if rules.snapped else k
    return 0 if isnan(k) or k <= 0.0 else 2 ** 64 - 1 if k >= 2.0 ** 64 else ceil(k)


def fits(width, height, rules=PORT):
    return width * height <= (MOST_CELLS if rules.grid_limited else 2 ** 64 - 1)


def usable(size):
    return 0.0 < size < inf


# ── cells clear of colliders ────────────────────────────────────────────────────────────────────────────────────────

def navmesh_from_colliders(boundary, colliders, cell_size=.5, agent_radius=0.0, min_region_area=4, rules=PORT):
    """Colliders: ("circle", centre, radius), ("box", least, greatest) or ("poly", vertices). A cell is ground when its whole square is
    inside the boundary and no collider, grown by the radius, reaches into it. Both to within SNAP of a cell."""
    found = clear_cells(boundary, colliders, cell_size, agent_radius, rules)
    if found is None:
        return NavMesh(rules)
    width, height, clear, low = found
    ids = regions(clear, width, lambda a, b: True, min_region_area)
    return mesh_of_cells(ids, width, height, low, cell_size, rules=rules)


def clear_cells(boundary, colliders, size, padding, rules=PORT):
    """(width, height, whether each cell is clear, the grid's least corner); None for what has no grid."""
    if len(boundary) < 3 or not usable(size):
        return None
    if rules.finite_only and (isnan(padding) or not all(map(isfinite, (c for v in boundary for c in v)))):
        return None
    low = tuple(min(v[k] for v in boundary) for k in (0, 1))
    width, height = (cells_across(max(v[k] for v in boundary) - low[k], size, rules) for k in (0, 1))
    if width == 0 or height == 0 or not fits(width, height, rules):
        return None
    if not rules.whole_squares:
        return width, height, _by_centres(boundary, colliders, size, padding, width, height, low, rules), low
    outline, off = _from(boundary, low), SNAP * size if rules.snapped else 0.0

    def box(x, y):
        return (x * size + off, y * size + off), ((x + 1) * size - off, (y + 1) * size - off)
    clear = [_inside(outline, _middle(box(x, y))) for y in range(height) for x in range(width)]
    for side in _sides(outline) if rules.snapped else ():       # without SNAP a side that only touches a square would close it
        across = "side", side, 0.0
        for y in _span(across, 1, size, height):
            for x in _span(across, 0, size, width):
                if clear[y * width + x] and _meets(*side, *box(x, y)):
                    clear[y * width + x] = False
    shapes = [s for shape in colliders if (s := _seen_from(low, shape, padding, rules))]
    for shape in shapes:
        for y in _span(shape, 1, size, height):
            for x in _span(shape, 0, size, width):
                if clear[y * width + x] and _reaches(shape, *box(x, y), rules):
                    clear[y * width + x] = False
    if rules.walls_between:
        for pair in {p for shape in shapes for p in _between(shape, size, off, width, height) if all(clear[i] for i in p)}:
            for i in pair:
                clear[i] = False
    return width, height, clear, low


def _between(shape, size, off, width, height):
    """The pairs of cells side by side that a collider comes between: into the gap that their squares, smaller by `off`, leave between them.
    When it reaches into neither of them it lies along a line of the grid, thinner than the gap, and is a wall there. One that reaches as
    far as a gap is wide on one side gets to the squares by itself, and what has no length is a post: neither is asked."""
    kind, points, reach = shape
    if reach >= off:
        return
    for k in (0, 1):                                            # along x, between two rows; then along y, between two columns
        along, across, step, over = (width, height, 1, width) if k == 0 else (height, width, width, 1)
        if kind == "box" and not points[1][1 - k] - points[0][1 - k] <= 2.0 * off:
            continue
        for lo, hi, ends in _lines(points, k):                  # of a box, the line from corner to corner is as good as all of it in a gap
            for row in _span(("side", ((lo,), (hi,)), 0.0), 0, size, across):
                under, above = (row + 1) * size - off, (row + 1) * size + off
                if row + 1 == across or hi < under or lo > above:
                    continue
                first, last = ends(under, above)
                for i in _span(("side", ((first,), (last,)), 0.0), 0, size, along):
                    if last >= i * size + off and first <= (i + 1) * size - off:
                        yield row * over + i * step, (row + 1) * over + i * step


def _lines(points, k):
    """Of each side of a polygon that has a length: from where to where it goes across the axis k, and a function for the stretch along k that
    it has between two such places."""
    for a, b in _sides(points):
        if a == b:
            continue
        if a[1 - k] > b[1 - k]:
            a, b = b, a
        (u, s), (v, t) = (a[k], a[1 - k]), (b[k], b[1 - k])

        def ends(under, above, u=u, s=s, v=v, t=t):
            p = u if s >= under else u + (v - u) * ((under - s) / (t - s))
            r = v if t <= above else u + (v - u) * ((above - s) / (t - s))
            return min(p, r), max(p, r)
        yield s, t, ends


def _from(points, low):
    return [tuple(c - o for c, o in zip(p, low)) for p in points]


def _middle(b):
    return tuple((lo + hi) / 2 for lo, hi in zip(*b))


def _sides(poly):
    return list(zip(poly, poly[-1:] + poly[:-1]))


def _seen_from(low, shape, padding, rules):
    """A collider from the grid's corner, as (kind, points, reach); None when it blocks nothing: what is not a number, a polygon that has
    no whole outline, and what a negative radius leaves nothing of."""
    kind, *of = shape
    points = [of[0]] if kind == "circle" else list(of[0]) if kind == "poly" else of
    if any(isnan(c) or kind == "poly" and not isfinite(c) for p in points for c in p) or not points:
        return None
    points, reach = _from(points, low), max(padding, 0.0)
    if kind == "circle":
        reach = of[1] + padding
        if isnan(reach):
            return None
        if reach < 0.0:
            if rules.radius_checked:
                return None
            reach = -reach
    elif kind == "box":
        less = max(-padding, 0.0)
        points = [tuple(c + less for c in points[0]), tuple(c - less for c in points[1])]
        if points[0][0] > points[1][0] or points[0][1] > points[1][1]:
            return None
    return kind, points, reach


def _span(shape, axis, size, count):
    """The rows or columns that a collider may reach."""
    _, points, reach = shape
    at = [p[axis] for p in points]
    lo, hi = (min(at) - reach) / size, (max(at) + reach) / size
    if not hi >= 0.0 or not lo <= count:
        return range(0)
    return range(int(max(floor(max(lo, 0.0)) - 1, 0)), int(min(ceil(min(hi, count)) + 1, count)))


def _reaches(shape, lo, hi, rules):
    """Whether a collider comes as near to a box as it reaches."""
    kind, points, reach = shape
    if kind == "poly":
        near = 0.0 if len(points) > 2 and _inside(points, _middle((lo, hi))) else _edges_gap2(points, lo, hi)
    else:
        a, b = points[0], points[-1]
        if kind == "box" and not rules.round_corners_kept:
            return all(a[k] - reach <= hi[k] and b[k] + reach >= lo[k] for k in (0, 1))
        dx, dy = (max(a[k] - hi[k], lo[k] - b[k], 0.0) for k in (0, 1))
        near = dx * dx + dy * dy
    return near <= reach * reach


def _inside(poly, p):
    """Whether a point is in a polygon of any shape, by the edges to its right. It is never near an edge here."""
    inside, (x, y) = False, p
    for (ax, ay), (bx, by) in _sides(poly):
        if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
            inside = not inside
    return inside


def _edges_gap2(poly, lo, hi):
    return min(_edge_gap2(a, b, lo, hi) for a, b in _sides(poly))


def _corners(lo, hi):
    return lo, (hi[0], lo[1]), hi, (lo[0], hi[1])


def _meets(a, b, lo, hi):
    """Whether a segment comes into a box, or touches it."""
    if any(max(a[k], b[k]) < lo[k] or min(a[k], b[k]) > hi[k] for k in (0, 1)):
        return False
    turns = [(b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]) for x, y in _corners(lo, hi)]
    return min(turns) <= 0.0 <= max(turns)


def _edge_gap2(a, b, lo, hi):
    """The square of the distance between a segment and a box, but for the end b, which begins another side; 0 when they meet."""
    if _meets(a, b, lo, hi):
        return 0.0
    ux, uy = b[0] - a[0], b[1] - a[1]
    dx, dy = (max(lo[k] - a[k], a[k] - hi[k], 0.0) for k in (0, 1))
    out, full = dx * dx + dy * dy, ux * ux + uy * uy
    for x, y in _corners(lo, hi) if full else ():
        t = min(max(((x - a[0]) * ux + (y - a[1]) * uy) / full, 0.0), 1.0)
        dx, dy = x - (a[0] + ux * t), y - (a[1] + uy * t)
        out = min(out, dx * dx + dy * dy)
    return out


def _by_centres(boundary, colliders, size, padding, width, height, low, rules):
    """1.1.0: a cell is judged by its centre."""
    e, clear = rules.e, []
    for y in range(height):
        for x in range(width):
            p = tuple(e(o + e(e(float(k) + .5) * size)) for o, k in zip(low, (x, y)))
            clear.append(_holds_1_1_0(boundary, p, e) and not any(_covers_1_1_0(s, p, padding, e) for s in colliders))
    return clear


def _holds_1_1_0(poly, p, e):
    inside = False
    for (ax, ay), (bx, by) in zip(poly, poly[-1:] + poly[:-1]):
        if (ay > p[1]) != (by > p[1]) and p[0] < e(e(e(e(bx - ax) * e(p[1] - ay)) / e(by - ay)) + ax):
            inside = not inside
    return len(poly) > 2 and inside


def _covers_1_1_0(shape, p, padding, e):
    kind, *of = shape

    def far2(a, b):
        dx, dy = e(a[0] - b[0]), e(a[1] - b[1])
        return e(e(dx * dx) + e(dy * dy))
    if kind == "circle":
        r = e(of[1] + padding)
        return far2(of[0], p) <= e(r * r)
    if kind == "box":
        return all(e(of[0][k] - padding) <= p[k] <= e(of[1][k] + padding) for k in (0, 1))
    if _holds_1_1_0(of[0], p, e):
        return True
    if padding > EPSILON:
        for a, b in zip(of[0], of[0][1:] + of[0][:1]):
            ux, uy = e(b[0] - a[0]), e(b[1] - a[1])
            full = e(e(ux * ux) + e(uy * uy))
            near = a
            if full >= EPSILON:
                t = min(max(e(e(e(e(p[0] - a[0]) * ux) + e(e(p[1] - a[1]) * uy)) / full), 0.0), 1.0)
                near = e(a[0] + e(ux * t)), e(a[1] + e(uy * t))
            if e(sqrt(far2(p, near))) <= padding:
                return True
    return False


# ── triangles in columns ────────────────────────────────────────────────────────────────────────────────────────────

class Span:
    """What is solid in a column, from voxel `min` to before `max`. `top` is its exact height, in voxels."""
    __slots__ = ("min", "max", "top", "walkable")

    def __init__(self, lo, hi, top, walkable=False):
        self.min, self.max, self.top, self.walkable = lo, hi, top, walkable

    def __repr__(self):
        return f"[{self.min}, {self.max}) top {self.top:.9g}{' walkable' if self.walkable else ''}"


class Heightfield:
    def __init__(self, low, high, cell_size, cell_height, rules=PORT):
        """One cell, for sizes that are no sizes and a grid of too many cells."""
        self.origin, self.rules, self.width, self.depth = tuple(low), rules, 1, 1
        sound = usable(cell_size) and usable(cell_height)
        self.cell_size, self.cell_height = (c if usable(c) else 1.0 for c in (cell_size, cell_height))
        if sound:
            width, depth = (max(cells_across(high[k] - low[k], cell_size, rules), 1) for k in (0, 2))
            if fits(width, depth, rules):
                self.width, self.depth = width, depth
        self.spans = [[] for _ in range(self.width * self.depth)] if self.width * self.depth < 2 ** 22 else None

    @classmethod
    def loaded(cls, width, depth, origin, cell_size, cell_height, spans, rules=PORT):
        """From a file: each column as (min, max, walkable, top or None), in any order. Without its top a span ends with its last voxel."""
        hf = cls(origin, origin, cell_size, cell_height, rules)
        hf.width, hf.depth = width, depth
        hf.spans = [sorted((Span(lo, hi, float(hi) if top is None else top, on) for lo, hi, on, top in column), key=lambda s: s.min) for column in spans]
        return hf

    def spans_at(self, x, z):
        return self.spans[z * self.width + x] if 0 <= x < self.width and 0 <= z < self.depth else []

    # ── filling ──

    def rasterize(self, triangles):
        for tri in triangles:
            for x, z, lo, hi, top in self.cells_of(tri):
                add_span(self.spans[z * self.width + x], lo, hi, top, self.rules)

    def rasterize_indexed(self, vertices, indices):
        """Three indices a triangle. One out of range leaves out its triangle, and so does a last one that is not whole."""
        for tri in zip(*[iter(indices)] * 3):
            if all(0 <= i < len(vertices) for i in tri):
                self.rasterize([[vertices[i] for i in tri]])

    def cells_of(self, tri, use_plane=True):
        """(x, z, least voxel, end, highest point in voxels) of a triangle in each cell it runs through. Touching along a side does
        not count, but a vertical triangle does, also on the border of two cells: it is in both."""
        n = normal(tri, self.rules)
        if n is None:
            return
        size, height, o, most = self.cell_size, self.cell_height, self.origin, TOP if self.rules.wide_integers else TOP_1_1_0
        poly = [((v[0] - o[0]) / size, (v[1] - o[1]) / height, (v[2] - o[2]) / size) for v in tri]
        if self.rules.finite_only and not all(map(isfinite, o)):
            return                                              # a grid that is nowhere
        plane = plane_of(poly) if use_plane else None
        for z in _touched(poly, 2, self.depth):
            row = _slab(poly, 2, float(z))
            if len(row) < 3:
                continue
            full = _full_x(row, float(z)) if plane else None
            for x in _touched(row, 0, self.width):
                if full and full[0] <= x and x + 1.0 <= full[1]:
                    lo, hi = plane_range(plane, float(x), float(z))
                else:
                    cell = _slab(row, 0, float(x))
                    if len(cell) < 3:
                        continue
                    lo, hi = min(p[1] for p in cell), max(p[1] for p in cell)
                if hi < (-SNAP if self.rules.snapped else 0.0):
                    continue                                    # below the heightfield
                least = int(min(max(0.0, _down(lo + SNAP)), most - 1.0))
                yield x, z, least, max(int(min(most, -_down(SNAP - hi))), least + 1), hi

    # ── walkable tops ──

    def mark_walkable(self, _max_slope=None):
        """Every span, whatever its slope: `mark_walkable_from_triangles` looks at that."""
        for column in self.spans:
            column.sort(key=lambda s: s.min)
            for s in column:
                s.walkable = True

    def mark_walkable_from_triangles(self, triangles, max_slope, max_climb=0.0):
        """A span is walkable when a triangle that faces up, no steeper than `max_slope`, comes within one voxel of its top; or within
        `max_climb`, when the top is not that of a triangle that faces down. So a low riser or a curb is stepped on (H1)."""
        rules = self.rules
        for column in self.spans:
            for s in column:
                s.walkable = False
        if not rules.low_steps:
            self._mark_1_1_0(triangles, max_slope)
            return
        reach, best = climb_of(max_climb, self.cell_height, rules), {}   # best: {span: [the highest that is no ceiling, the highest walkable]}
        for tri in triangles:
            n = normal(tri, rules)
            if n is None or n[1] < 0.0:
                continue
            walk = walkable(n, max_slope, rules)
            for x, z, lo, hi, top in self.cells_of(tri):
                for s in self.spans[z * self.width + x]:
                    if s.min <= lo and hi <= s.max:
                        high = best.setdefault(id(s), [s, -inf, -inf])
                        high[1] = max(high[1], top)
                        high[2] = max(high[2], top if walk else -inf)
        for s, high, walk in best.values():
            s.walkable = walk >= s.top - 1.0 - SNAP or -inf < walk >= s.top - reach and high >= s.top - SNAP    # also for a climb without end

    def _mark_1_1_0(self, triangles, max_slope):
        for tri in triangles:
            n = normal(tri, self.rules)
            if n is None or not walkable(n, max_slope, self.rules):
                continue
            for x, z, _, hi, _ in self.cells_of(tri):
                s = next((s for s in self.spans[z * self.width + x] if s.min <= hi <= s.max), None)
                if s and hi + 1 >= s.max:
                    s.walkable = True

    def filter_clearance(self, agent_height):
        """A walkable span needs as much air above it as the agent is high, from its exact top to the voxel that the next one begins in; the
        last one has it."""
        rules = self.rules
        need = rules.e(agent_height / self.cell_height)
        if isnan(need):
            return
        need = need - SNAP if rules.snapped else need
        for column in self.spans:
            column.sort(key=lambda s: s.min)
            for s, above in zip(column, column[1:]):
                if above.min - (s.top if rules.exact_room else s.max) < (need if rules.wide_integers else min(ceil(need), TOP_1_1_0)):
                    s.walkable = False

    # ── erosion ──

    def surfaces(self):
        """The top of the lowest walkable span of each column, in voxels; None without one."""
        out = []
        for column in self.spans:
            s = min((s for s in column if s.walkable), key=lambda s: s.max, default=None)
            out.append(None if s is None else s.top if self.rules.exact_tops else s.max)
        return out

    def climb(self, max_climb):
        return climb_of(max_climb, self.cell_height, self.rules)

    def erode_walkable(self, agent_radius):
        self.erode_walkable_climb(agent_radius, inf)

    def erode_walkable_climb(self, agent_radius, max_climb):
        """Clears a column when one whose square is nearer than the radius is off the grid, has no surface, or is not reached over
        columns as near by steps that can be climbed."""
        rules, w, d = self.rules, self.width, self.depth
        reach = rules.e(agent_radius / self.cell_size)
        if not rules.square_gaps:
            reach = ceil(reach) if isfinite(reach) else reach
            if isnan(reach) or reach < 1.0:
                return
        else:
            reach = reach - SNAP if rules.snapped else reach
            if isnan(reach) or reach <= 0.0:
                return
        # Past half the grid every window leaves it.
        r = int(min(ceil(min(reach, 2.0 ** 31)), max(w, d) // 2 + 1))

        def near(x, z):
            if not rules.square_gaps:
                return x * x + z * z <= r * r
            x, z = max(abs(x) - 1, 0), max(abs(z) - 1, 0)
            return x * x + z * z < reach * reach
        disc = [(x, z) for z in range(-r, r + 1) for x in range(-r, r + 1) if near(x, z)]
        window, tops, climb, cut = set(disc), self.surfaces(), self.climb(max_climb), []
        for z in range(d):
            for x in range(w):
                here = z * w + x
                if tops[here] is None:
                    continue
                if x < r or z < r or x + r >= w or z + r >= d:
                    cut.append(here)
                    continue
                seen = [tops[here + b * w + a] for a, b in disc]
                if None in seen or max(seen) - min(seen) > climb and not _reach_all(tops, w, here, window, climb):
                    cut.append(here)
        for i in cut:
            for s in self.spans[i]:
                s.walkable = False

    # ── baking ──

    def bake(self, max_climb, min_region_area):
        tops, climb = self.surfaces(), self.climb(max_climb)

        def connected(a, b):
            return abs(tops[a] - tops[b]) <= climb
        ids = regions([t is not None for t in tops], self.width, connected, min_region_area)
        return mesh_of_cells(ids, self.width, self.depth, (self.origin[0], self.origin[2]), self.cell_size, connected, self.rules)


def _reach_all(tops, w, here, window, climb):
    seen, todo = {(0, 0)}, [(0, 0)]
    while todo:
        x, z = todo.pop()
        h = tops[here + z * w + x]
        for c in ((x + 1, z), (x - 1, z), (x, z + 1), (x, z - 1)):
            if c in window and c not in seen and abs(tops[here + c[1] * w + c[0]] - h) <= climb:
                seen.add(c)
                todo.append(c)
    return len(seen) == len(window)


def climb_of(max_climb, cell_height, rules=PORT):
    """The highest step in voxels, with SNAP: 0 for a NaN or below 0. 1.1.0 rounds it down to whole voxels."""
    v = max_climb / cell_height
    v = 0.0 if isnan(v) or v < 0.0 else v + SNAP
    return v if rules.exact_tops else min(floor(v) if isfinite(v) else v, TOP_1_1_0)


def add_span(column, lo, hi, top, rules=PORT):
    """Adds what is solid to a column, as one with all that it overlaps or touches; the column stays in order."""
    gap = 0 if rules.touching_only else 1
    k = 0
    while k < len(column):
        s = column[k]
        if s.min <= hi + gap and s.max >= max(lo - gap, 0):
            lo, hi, top = min(lo, s.min), max(hi, s.max), max(top, s.top)
            if rules.columns_in_order:
                del column[k]
            else:                                               # 1.1.0 moves the last one into the gap
                column[k] = column[-1]
                column.pop()
        else:
            k += 1
    new = Span(lo, hi, top)
    if rules.columns_in_order:
        column.insert(sum(s.min < lo for s in column), new)
    else:
        column.append(new)


def normal(tri, rules=PORT):
    """(v1 − v0) × (v2 − v0), not of length 1; None for a triangle that is not finite or has no area, which nothing is made of."""
    if not all(isfinite(c) for v in tri for c in v):
        return None
    e = rules.e
    (ux, uy, uz), (vx, vy, vz) = (tuple(e(b - a) for a, b in zip(tri[0], v)) for v in tri[1:])
    n = e(e(uy * vz) - e(vy * uz)), e(e(uz * vx) - e(vz * ux)), e(e(ux * vy) - e(vx * uy))
    if rules.zero_tests and rules.f64:
        return n if any(n) else None
    return None if _length(n, e) < EPSILON else n


def _length(n, e):
    return e(sqrt(e(e(e(n[0] * n[0]) + e(n[1] * n[1])) + e(n[2] * n[2]))))


def walkable(n, max_slope, rules=PORT):
    """Whether a triangle with this normal faces up, no steeper than the slope but for SLOPE_SNAP. No slope, or one below 0, admits
    nothing."""
    e, size = rules.e, _length(n, rules.e)
    if not rules.slope_checked:
        return not e(n[1] / size) < e(M.cos(max_slope)) if isfinite(max_slope) else True
    if not n[1] > 0.0 or not max_slope >= 0.0:
        return False
    return max_slope >= 1.5707963267948966 or n[1] >= M.cos(max_slope + SLOPE_SNAP if rules.slope_snapped else max_slope) * size


def _touched(poly, axis, count):
    """The cells along an axis that a polygon may touch."""
    first, last = max(0, _down(min(p[axis] for p in poly) - SNAP)), min(count - 1, _down(max(p[axis] for p in poly) + SNAP))
    return range(int(first), int(last) + 1) if first <= last else range(0)


def _down(x):
    """The floor; what is not finite stays, and a NaN then loses to the first argument of `min` and `max`, as in Rust."""
    return floor(x) if isfinite(x) else x


def _clip(poly, axis, bound, sign):
    """The part of a polygon on one side of a line; what is within SNAP of it is on it."""
    def side(p):
        d = sign * (p[axis] - bound)
        return 0.0 if abs(d) <= SNAP else d
    out = []
    for a, b in zip(poly[-1:] + poly[:-1], poly):
        s, t = side(a), side(b)
        if s > 0.0 > t or s < 0.0 < t:
            k = s / (s - t)
            out.append(tuple(x + (y - x) * k for x, y in zip(a, b)))
        if t >= 0.0:
            out.append(b)
    return out


def _slab(poly, axis, lo):
    return _clip(_clip(poly, axis, lo, 1.0), axis, lo + 1.0, -1.0)


def plane_of(p):
    """(a corner, rise along x, rise along z) of a triangle's plane, in voxels a cell; None when it is too steep to be read from."""
    u, w = ([b - a for a, b in zip(p[0], q)] for q in p[1:])
    nx, ny, nz = u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]
    if abs(ny) < 1e-9:
        return None
    bx, bz = -nx / ny, -nz / ny
    return (p[0], bx, bz) if abs(bx) <= 64.0 and abs(bz) <= 64.0 else None


def plane_range(plane, x, z):
    """The least and the greatest height over a whole cell: they are at its corners."""
    o, bx, bz = plane
    y = o[1] + bx * (x - o[0]) + bz * (z - o[2])
    return y + min(bx, 0.0) + min(bz, 0.0), y + max(bx, 0.0) + max(bz, 0.0)


def _full_x(row, z):
    """Of a polygon cut to a row, the stretch of x that it covers over the row's whole depth; None when it covers none."""
    if min(p[2] for p in row) > z + SNAP or max(p[2] for p in row) < z + 1.0 - SNAP:
        return None
    ends = [[p[0] for p in row if abs(p[2] - line) <= SNAP] for line in (z, z + 1.0)]
    if not all(ends):
        return None
    left, right = max(min(xs) for xs in ends), min(max(xs) for xs in ends)
    return (left, right) if left < right else None


def bake_navmesh_from_geometry(triangles, cell_size=.3, cell_height=.2, max_slope=None, agent_height=2.0, agent_radius=.6, min_region_area=8,
                               max_climb=.9, rules=PORT):
    """The whole of it: a grid with a cell and a voxel to spare round the triangles that count, then each step of the way."""
    hf = field_of(triangles, cell_size, cell_height, max_slope, agent_height, agent_radius, max_climb, rules)
    return NavMesh(rules) if hf is None else hf.bake(M.f32(max_climb), min_region_area)


def field_of(triangles, cell_size, cell_height, max_slope, agent_height, agent_radius, max_climb, rules=PORT):
    """The heightfield as it is when the mesh is taken from it; None when there is none."""
    cell_size, cell_height, agent_height, agent_radius, max_climb = map(M.f32, (cell_size, cell_height, agent_height, agent_radius, max_climb))
    max_slope = M.f32(0.7853981633974483 if max_slope is None else max_slope)
    counted = [t for t in triangles if normal(t, rules)] if rules.own_bounds else triangles
    if not counted or not usable(cell_size) or not usable(cell_height):
        return None
    spare = cell_size, cell_height, cell_size
    corners = [v for t in counted for v in t]
    low = tuple(M.f32(min((v[k] for v in corners if not isnan(v[k])), default=inf) - spare[k]) for k in range(3))
    high = tuple(rules.e(max((v[k] for v in corners if not isnan(v[k])), default=-inf) + spare[k]) for k in range(3))
    if rules.grid_limited and not fits(*(max(cells_across(high[k] - low[k], cell_size, rules), 1) for k in (0, 2)), rules):
        return None                                             # the one cell of its heightfield may hold ground, far from the origin (M6)
    hf = Heightfield(low, high, cell_size, cell_height, rules)
    hf.rasterize(triangles)
    hf.mark_walkable_from_triangles(triangles, max_slope, max_climb)
    hf.filter_clearance(agent_height)
    hf.erode_walkable_climb(agent_radius, max_climb)
    return hf
