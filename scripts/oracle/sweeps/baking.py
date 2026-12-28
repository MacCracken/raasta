"""The sweeps of `region_mesh`, `collider_nav`, `heightfield` and `voxel`."""
import math
from fractions import Fraction as F
from itertools import product

import mpfr_ref as M
from model import bake as model, voxel
from truth import bake as truth, grid as cells, plane
from truth.exact import Wrong, point, q

from . import HAIR, INF, NAN, needs, sweep
from .grid import beside as next_to, last_before, past_half
from .mesh import comb, spiral, staircase, star

SNAP = F(1001, 10 ** 7)                                         # a little more than the model's
STEEPER = F(501, 10 ** 7)                                       # radians: a little more than the model's
SURE = F(1, 2000)                                               # of a voxel: what is nearer to a limit than this is not asked
SIZES = ("0.1", "0.15", "0.2", "0.25", "0.3", "0.5", "0.7", "1", "1.5")


def tenths(text):
    """A decimal as a caller writes it, and the f32 that he gives."""
    return F(text), M.from_decimal32(text)


def f(x):
    return M.f32(float(x))


# ── triangles in cells ──────────────────────────────────────────────────────────────────────────────────────────────

def field(rng, rules, n=6):
    """An empty heightfield, near the origin and far from it."""
    far = rng.choice((0, 0, 0, 1000, -3e4))
    size, height = (M.from_decimal32(rng.choice(SIZES)) for _ in range(2))
    low = tuple(M.f32(far + rng.uniform(-3, 3)) if rng.random() < .7 else M.f32(far) for _ in range(3))
    high = tuple(l + c * k for l, c, k in zip(low, (size, height, size), (rng.randint(1, n), 9, rng.randint(1, n))))
    return model.Heightfield(low, high, size, height, rules)


def some_triangle(rng, hf, tall=6):
    """Of any slope: level, on a voxel's edge or between two, vertical, along the lines of the grid, thin, or partly off the grid."""
    o, size, height = hf.origin, hf.cell_size, hf.cell_height

    def at(x, y, z):
        return M.f32(o[0] + x * size), M.f32(o[1] + y * height), M.f32(o[2] + z * size)

    def across(n):
        return rng.choice((rng.uniform(-1, n + 1), rng.uniform(0, n), float(rng.randint(0, n))))
    kind = rng.randrange(6)
    y = rng.choice((rng.uniform(-1, tall), float(rng.randint(0, tall))))
    tri = [at(across(hf.width), y if kind < 2 else rng.uniform(-1, tall), across(hf.depth)) for _ in range(3)]
    if kind == 2:                                               # vertical, any way or along a line of the grid
        a, b = tri[0], tri[1]
        if rng.random() < .6:
            k = rng.choice((0, 2))
            b = tuple(a[i] if i == k else b[i] for i in range(3))
        tri = [a, b, (rng.choice((a, b))[0], M.f32(a[1] + rng.uniform(.1, 5) * height), None)]
        tri[2] = (tri[2][0], tri[2][1], a[2] if tri[2][0] == a[0] and a[0] != b[0] else b[2])
    elif kind == 3:                                             # thin
        tri[2] = tuple(M.f32(c + rng.uniform(-1, 1) * s * 1e-3) for c, s in zip(tri[1], (size, height, size)))
    return tri


@sweep(4)
def whole_triangles(rng, rules, t):
    """Triangles with their corners on whole cells and voxels, whose sizes are decimals: what only touches a cell along a side is not in
    it, a wall between two cells is in both, and a top on a voxel's edge ends there. Few of the f32s are whole numbers of cells apart. The
    heightfield is a piece of a world, with as many cells as it is long, and its lowest corner may be an f32 off, as a sum of f32s is."""
    for _ in range(330):
        (size, size32), (high, high32) = tenths(rng.choice(SIZES)), tenths(rng.choice(("0.1", "0.2", "0.25", "0.3")))
        first, wide, deep = [rng.randint(-20, 20) for _ in range(3)], rng.randint(1, 90), rng.randint(1, 90)
        o, end = (tuple(f((k + n) * s) for k, n, s in zip(first, more, (size, high, size))) for more in ((0, 0, 0), (wide, 1, deep)))
        hf = model.Heightfield((o[0], next_to(o[1], rng.randint(-1, 1)), o[2]), end, size32, high32, rules)
        t.add("a piece of a world", wrong="" if (hf.width, hf.depth) == (wide, deep) else f"{hf.width} by {hf.depth} cells, not {wide} by {deep}",
              says=f"{o} to {end} in cells of {size32}")
        hf.width = hf.depth = 5
        a, b = ([rng.randint(0, 5), rng.randint(0, 6), rng.randint(0, 5)] for _ in range(2))
        c = [rng.choice((x, y)) for x, y in zip(a, b)]
        tri = [tuple(f((n + k) * s) for n, s, k in zip(first, (size, high, size), v)) for v in (a, b, c)]
        way = truth.facing((a, b, c))
        if way is None:
            continue
        want = {}
        for cell in product(range(5), repeat=2):
            over = truth.over_cell((a, b, c), cell, (0, 0, 0), 1, 1)
            if over and (over[2] == "area" or way == 0 and over[2] == "wall"):
                least = math.floor(over[0])
                want[cell] = least, max(math.ceil(over[1]), least + 1), over[1]
        for x, z in product(range(5), repeat=2) if way == 0 else ():        # along a line of the grid it runs through no cell
            for k, i in ((0, x), (2, z)):
                j, n = 2 - k, (z, x)[k // 2]
                ends = sorted(v[j] for v in (a, b))
                if a[k] == b[k] and a[k] in (i, i + 1) and ends[0] <= n < ends[1]:
                    ys = [p[1] for p in cut([a, b, c], j, n, n + 1)]
                    least = math.floor(min(ys))
                    want[x, z] = least, max(math.ceil(max(ys)), least + 1), max(ys)
        got = {(x, z): (lo, hi, top) for x, z, lo, hi, top in hf.cells_of(tri)}
        same = got.keys() == want.keys() and all(got[c][:2] == want[c][:2] and abs(got[c][2] - want[c][2]) < 1e-4 for c in got)
        t.add("a triangle on whole numbers", wrong="" if same else f"{got}, not {want}", says=f"{a} {b} {c} from {first}, cells of {size32}, voxels of {high32}")


def cut(tri, axis, lo, hi):
    """The ends of what a flat strip between two values of one coordinate keeps of each side of a triangle."""
    out = []
    for a, b in zip(tri, tri[1:] + tri[:1]):
        a, b = sorted((tuple(map(q, a)), tuple(map(q, b))), key=lambda p: p[axis])
        first, last = max(a[axis], q(lo)), min(b[axis], q(hi))
        if first <= last:
            whole = b[axis] - a[axis]
            out += [tuple(x + (c - a[axis]) / whole * (y - x) for x, y in zip(a, b)) for c in (first, last)] if whole else [a, b]
    return out


@sweep(12)
def filled(rng, rules, t):
    """What one triangle fills of each cell: its exact range there, in voxels, and in no cell that it does not run through."""
    for _ in range(26):
        hf = field(rng, rules)
        for _ in range(3):
            tri = some_triangle(rng, hf)
            if not truth.facing(tri):
                if truth.facing(tri) is None:
                    continue
            got = {}
            for x, z, *rest in hf.cells_of(tri):
                got[x, z] = rest
            plain = {(x, z): rest for x, z, *rest in hf.cells_of(tri, use_plane=False)}
            says = f"{tri} on {hf.origin} by {hf.cell_size}, {hf.cell_height}, {hf.width}×{hf.depth}"
            same = got.keys() == plain.keys() and all(got[c][0] == plain[c][0] and abs(got[c][2] - plain[c][2]) < 1e-2 for c in got)
            t.add("the plane against cutting", wrong="" if same else f"{got}, not {plain}", says=says)
            for cell in product(range(hf.width), range(hf.depth)):
                less, more = (truth.over_cell(tri, cell, hf.origin, hf.cell_size, hf.cell_height, k * SNAP) for k in (-1, 1))
                if more is None:
                    if cell in got:
                        t.add("a cell that is not touched", wrong=f"{cell} has {got[cell]}", says=says)
                    continue
                t.add("a triangle over a cell", wrong=filled_wrong(got.get(cell), less, more), says=f"{cell} of {says}")


def filled_wrong(got, less, more):
    sure = less and less[2] != "edge" and less[1] > SNAP
    if got is None:
        return f"nothing, not {float(less[0])} to {float(less[1])}" if sure else ""
    lo, hi, top = got
    inner = less or more
    if more[1] < -SNAP:
        return f"{got}, but it is below the origin"
    if not math.floor(max(more[0], 0)) <= lo <= math.floor(max(inner[0] + SNAP, 0)):
        return f"starts in voxel {lo}, not at {float(inner[0])}"
    if not (less[1] if sure else -9) - F(1, 2 ** 30) <= q(top) <= more[1] + F(1, 2 ** 30):
        return f"top {top}, not {float(inner[1])}"
    if not max(q(top) - SNAP, lo + 1) <= hi < max(q(top) + 1, lo + 2):
        return f"ends before voxel {hi}, and its top is {top}"
    return ""


# ── columns ─────────────────────────────────────────────────────────────────────────────────────────────────────────

def level(x0, z0, x1, z1, y, up=True):
    """A level rectangle, seen from above or from below."""
    a, b, c, d = (x0, y, z0), (x0, y, z1), (x1, y, z1), (x1, y, z0)
    return [[a, b, c], [a, c, d]] if up else [[a, c, b], [a, d, c]]


def upright(x0, z0, x1, z1, lo, hi):
    a, b, c, d = (x0, lo, z0), (x1, lo, z1), (x1, hi, z1), (x0, hi, z0)
    return [[a, b, c], [a, c, d]]


def block(x0, z0, x1, z1, lo, hi, bottom=False):
    """A box: four sides and a top."""
    return level(x0, z0, x1, z1, hi) + [s for a in ((x0, z0, x1, z0), (x0, z1, x1, z1), (x0, z0, x0, z1), (x1, z0, x1, z1)) for s in upright(*a, lo, hi)] + \
        (level(x0, z0, x1, z1, lo, up=False) if bottom else [])


def ramp(x, y, u, v, z=6.0):
    """A slope from the height y at x to v at u, that faces up."""
    return [[(x, y, 0.0), (x, y, z), (u, v, z)], [(x, y, 0.0), (u, v, z), (u, v, 0.0)]]


def deck(high, beneath=True, sheet=None):
    """A floor from x = 0 to 24, and right across it a deck from 10 to 14 with a ramp up to it and one down. The floor goes on beneath all of it
    or is cut out there, and a sheet that faces down can hang under the deck."""
    floor = level(0.0, 0.0, 24.0, 6.0, 0.0) if beneath else level(0.0, 0.0, 5.0, 6.0, 0.0) + level(19.0, 0.0, 24.0, 6.0, 0.0)
    return floor + ramp(5.0, 0.0, 10.0, high) + level(10.0, 0.0, 14.0, 6.0, high) + ramp(14.0, high, 19.0, 0.0) + (level(10.0, 0.0, 14.0, 6.0, sheet, up=False) if sheet else [])


@sweep(12)
def columns(rng, rules, t):
    """Several triangles in the same columns: what is solid, which tops can be stood on, and how much air is above them."""
    for _ in range(26):
        hf = field(rng, rules, 4)
        tris = [some_triangle(rng, hf, rng.choice((6, 3))) for _ in range(rng.randint(1, 5))]
        if rng.random() < .7:                                   # a floor, and what may stand on it
            n = (*(o - 1.0 for o in hf.origin[::2]), *(o + s * 8.0 for o, s in zip(hf.origin[::2], (hf.cell_size,) * 2)))
            y = M.f32(hf.origin[1] + hf.cell_height * rng.choice((1, 1.5, rng.uniform(0, 3))))
            tris += level(*map(M.f32, n), y)
        rng.shuffle(tris)
        hf.rasterize(tris)
        slope = M.f32(rng.choice((math.pi / 4, math.pi / 4, .2, 1.2, 2.0, NAN, -1.0)))
        high = rng.choice((*map(M.from_decimal32, ("0", "0.4", "0.9", "2")), INF))
        hf.mark_walkable_from_triangles(tris, slope, high)
        says = f"{tris} on {hf.origin} by {hf.cell_size}, {hf.cell_height}, {hf.width}×{hf.depth}, slope {slope}, climb {high}"
        pieces = {}
        for k, tri in enumerate(tris):
            for x, z, lo, hi, top in hf.cells_of(tri):
                pieces.setdefault((x, z), []).append((lo, hi, top, k))
        for (x, z), some in pieces.items():
            spans, want = hf.spans_at(x, z), truth.joined((lo, hi) for lo, hi, *_ in some)
            t.add("what is solid in a column", wrong="" if sorted((s.min, s.max) for s in spans) == want else f"{spans}, not {want}", says=says)
            t.add("the order of a column", wrong="" if [s.min for s in spans] == sorted(s.min for s in spans) else f"{spans}", says=says)
            for s in spans:
                inside = [p for p in some if s.min <= p[0] and p[1] <= s.max]
                t.add("the top of a solid", wrong="" if not inside or s.top == max(p[2] for p in inside) else f"{s}", says=says)
                want = stands_sure([tris[p[3]] for p in inside], (x, z), hf, slope, high)
                if want is not None:
                    t.add("whether one can stand there", wrong="" if s.walkable == want else f"{s}, not {want}", says=f"{(x, z)} of {says}")
        room(rng, hf, t, says)


def stands_sure(tris, cell, hf, slope, climb):
    """What the solver says, when nothing within SNAP, SURE or STEEPER of what it is asked would change that."""
    if slope >= 0 and any(truth.walkable_slope(tri, slope) != truth.walkable_slope(tri, q(slope) + STEEPER) for tri in tris):
        return None
    kinds = [("down" if way < 0 else "walk" if truth.walkable_slope(tri, slope) else "steep") if slope == slope else "steep" if way >= 0 else "down"
             for tri in tris for way in [truth.facing(tri)]]
    said = set()
    for off, slack in product((-SNAP, SNAP), (-SURE, SURE)):
        pieces = [(p[1] + (slack if kind == "walk" else 0), kind) for tri, kind in zip(tris, kinds)
                  for p in [truth.over_cell(tri, cell, hf.origin, hf.cell_size, hf.cell_height, off)] if p]
        said.add(truth.stands(pieces, INF if climb == INF else max(q(climb), 0) / q(hf.cell_height)) if pieces else None)
    return said.pop() if len(said) == 1 else None


def room(rng, hf, t, says):
    """The air above a span, from its exact top to the voxel that the next one begins in, against the height of an agent, as decimals: 5 voxels
    of 0.12 are 0.6. A top that is a hair from a voxel's edge is on it, and one that is as near to a limit as rounding goes is not asked."""
    size, hf.cell_height = tenths(rng.choice(("0.1", "0.12", "0.15", "0.2", "0.3")))
    high = size * rng.randint(0, 12) if rng.random() < .8 else F(rng.randint(0, 200), 100)
    before = [[(s.min, s.top, s.walkable) for s in column] for column in hf.spans]
    hf.filter_clearance(f(high))
    for old, new in zip(before, hf.spans):
        old.sort()
        ends = [lo for lo, *_ in old[1:]] + [None]
        for (lo, top, walk), above, s in zip(old, ends, new):
            tops = {q(round(top))} if abs(top - round(top)) < 1e-5 else {q(top) - SNAP, q(top) + SNAP}
            wants = {walk and truth.has_room(y * size, None if above is None else above * size, high) for y in tops}
            if len(wants) == 1:
                t.add("room above a floor", wrong="" if s.walkable in wants else f"{s.walkable} below {above} for {float(high)}, voxels of {float(size)}",
                      says=f"from voxel {lo} to {top} in {says}")


@sweep(4)
def headroom(rng, rules, t):
    """A floor under a ceiling, and a lower floor beside them, all decimals: it is ground just when the agent has room in the air up to the edge
    of the voxel that the ceiling is in. So one with just enough is, wherever it lies, when the ceiling is on such an edge, and none with less.
    No ceiling here is nearer than two voxels, for it can be one solid with the floor then, which has no air to be counted: a floor no more
    than a voxel under one stays ground for any agent, as `truth.stands` and `odd_bakes` have it."""
    for _ in range(30):
        (voxel, voxel32), size = tenths(rng.choice(("0.1", "0.12", "0.2", "0.25", "0.5", "1"))), M.from_decimal32(rng.choice(("0.3", "0.5")))
        high, low = F(rng.randint(100, 250), 100) if rng.random() < .5 else F(2), F(rng.choice((0, 0, 13, -27, 1000)), 10)
        lift = rng.choice((0, 0, voxel * rng.randint(1, 9), F(rng.randint(1, 200), 100)))
        floor, air = low + lift, max(high + rng.choice((0, 0, 0, voxel, voxel / 2, F(-1, 100), F(1, 100), F(rng.randint(-50, 50), 100))), 2 * voxel)
        tris = level(0.0, 0.0, 3.0, 3.0, f(low)) + level(6.0, 0.0, 9.0, 3.0, f(floor)) + level(6.0, 0.0, 9.0, 3.0, f(floor + air), up=False)
        mesh = model.bake_navmesh_from_geometry(tris, size, voxel32, agent_height=f(high), agent_radius=0.0, min_region_area=1, max_climb=0.0, rules=rules)
        got, edge = mesh.find_poly_at((7.5, 1.5)) is not None, low + (floor + air - low) // voxel * voxel
        says = f"a floor at {float(floor)} over one at {float(low)}, {float(air)} of air, an agent of {float(high)}, voxels of {float(voxel)}"
        t.add("a floor under a ceiling", wrong="" if got == truth.has_room(floor, edge, high) else f"it is {'' if got else 'no '}ground", says=says)
        t.add("... with too little room", wrong="it is ground" if got and not truth.has_room(floor, floor + air, high) else "", says=says)


# ── erosion, regions and the mesh of cells ──────────────────────────────────────────────────────────────────────────

def surfaces(rng, rules, n=11):
    """(a heightfield with a surface in most of its cells, {cell: exact height}, count, cell size, voxel's height)."""
    (size, size32), (high, high32) = tenths(rng.choice(SIZES)), tenths(rng.choice(("0.1", "0.2", "0.3")))
    w, d = rng.randint(1, n), rng.randint(1, n)
    far = rng.choice((0.0, 0.0, 100.0, -4096.0))
    hf = model.Heightfield((far, 0.0, -far), (far, 1.0, -far), size32, high32, rules)
    hf.width, hf.depth, hf.spans = w, d, [[] for _ in range(w * d)]
    kind, holes, heights = rng.randrange(4), rng.choice((0, 0, .05, .2)), {}
    step = F(rng.choice((1, 5, 9, 15)), 10)
    for x, z in product(range(w), range(d)):
        if rng.random() < holes:
            continue
        y = (0, step * (x > w // 2 and not (z == d // 2 and kind == 1)), F(3, 10) * ((x + z) % 7), step * rng.randint(0, 2) if rng.random() < .2 else 0)[kind]
        if kind == 1 and x == w // 2 + 1 and z < 2:
            y = step / 2                                        # a way up beside the cliff
        heights[x, z] = F(y) + rng.choice((0, 0, 0, F(1, 100), F(1, 2000))) * (kind == 3)
    base = F(rng.choice((0, 7, 1003)), 10)
    for (x, z), y in heights.items():
        heights[x, z] = y + base
        top = f(y + base) / high32
        hf.spans[z * w + x] = [model.Span(max(math.ceil(top - 1e-4) - 1, 0), max(math.ceil(top - 1e-4), 1), top, True)]
    return hf, heights, (w, d), size, high


@sweep(12)
def kept_clear(rng, rules, t):
    """What is left of the ground for an agent with a radius: the distance to the square of every cell that is off the grid, closed, or
    up or down a step he cannot climb."""
    for _ in range(46):
        hf, heights, count, size, _ = surfaces(rng, rules)
        radius = size * rng.choice((0, F(1, 2), 1, 2, 2, 3, 4)) if rng.random() < .6 else F(rng.randint(1, 30), 20)
        climb = F(rng.choice((0, 1, 5, 9, 15)), 10)
        free = rng.random() < .2
        if free:
            hf.erode_walkable(f(radius))
        else:
            hf.erode_walkable_climb(f(radius), f(climb))
        got = {(i % count[0], i // count[0]) for i, column in enumerate(hf.spans) if any(s.walkable for s in column)}
        want = truth.kept(heights, count, size, radius, None if free else climb)
        t.add("what erosion leaves", wrong="" if got == want else f"{sorted(got - want)[:4]} too many, {sorted(want - got)[:4]} missing",
              says=f"radius {float(radius)}, climb {'any' if free else float(climb)}, cells of {float(size)}, {count}, {drawn(heights, count)}")


def drawn(heights, count):
    levels = sorted(set(heights.values()))
    return "/".join("".join("#" if (x, z) not in heights else chr(97 + min(levels.index(heights[x, z]), 25)) for x in range(count[0])) for z in range(count[1]))


@sweep(12)
def cell_meshes(rng, rules, t):
    """The mesh of a heightfield's surfaces: whole cells, no step inside a polygon or along a part of a border, small islands dropped."""
    for _ in range(26):
        hf, heights, count, size, _ = surfaces(rng, rules, 9)
        climb, least = F(rng.choice((0, 1, 3, 9)), 10), rng.choice((0, 1, 2, 4, 8))
        mesh = hf.bake(f(climb), least)

        def linked(a, b):
            return truth.climbs(heights[a], heights[b], climb)
        ground = set().union(*(g for g in truth.regions(heights, linked) if len(g) >= least))
        t.judge("the mesh of cells", f"climb {float(climb)}, islands under {least}, cells of {float(size)}, {drawn(heights, count)} from {hf.origin}",
                judged_cells, mesh, ground, (hf.origin[0], hf.origin[2]), hf.cell_size, linked)


def judged_cells(mesh, ground, origin, size, linked=None):
    if any(p.id != k or p.neighbors != sorted(p.neighbors) for k, p in enumerate(mesh.polys)):
        raise Wrong("ids or neighbours are not in order")
    truth.judge_cell_mesh(ground, [p.vertices for p in mesh.polys], [p.neighbors for p in mesh.polys], origin, size, linked)
    return 0


# ── whole bakes ─────────────────────────────────────────────────────────────────────────────────────────────────────

def scene(rng):
    """(cell size, voxel's height, a number of cells' width as a decimal) for scenes that are measured in metres."""
    return M.from_decimal32(rng.choice(("0.2", "0.25", "0.3", "0.5"))), M.from_decimal32(rng.choice(("0.1", "0.2")))


@sweep(12)
def steps(rng, rules, t):
    """Stairs, up and down, with risers anywhere in a cell or on its side: they are climbed just when no riser is too high."""
    for _ in range(5):
        size, height = scene(rng)
        climb, x, y, tris = rng.choice((F(2, 10), F(5, 10), F(9, 10))), F(0), F(rng.choice((0, 13, 1000)), 10), []
        rises, wide = [], q(size) * 4 if rng.random() < .5 else F(11, 5)
        for k in range(rng.randint(2, 5)):
            deep = q(size) * rng.randint(3, 5) if rng.random() < .6 else F(rng.randint(100, 200), 100)
            tris += level(f(x), 0.0, f(x + deep), f(wide), f(y))
            x += deep
            rise = rng.choice((climb, climb, climb / 2, climb - F(1, 100), climb * F(-1), climb + F(1, 50) if rng.random() < .5 else climb))
            rises.append(rise)
            tris += upright(f(x), 0.0, f(x), f(wide), *map(f, sorted((y, y + rise))))
            y += rise
        tris += level(f(x), 0.0, f(x + 2), f(wide), f(y))
        mesh = model.bake_navmesh_from_geometry(tris, size, height, agent_height=1.0, agent_radius=0.0, min_region_area=1, max_climb=f(climb), rules=rules)
        a, b = (f(q(size) / 2), f(wide / 2)), (f(x + 1), f(wide / 2))
        want = all(abs(r) <= climb for r in rises)
        got = mesh.find_path(a, b)
        t.add("a stair", wrong="" if (got is not None) == want else f"{'a way' if got else 'no way'} over risers of {list(map(float, rises))} for a climb of {float(climb)}",
              says=f"cells of {size}, voxels of {height}, {tris}")


@sweep(12)
def rooms(rng, rules, t):
    """A floor with boxes, walls and slabs on it: how near the mesh comes to what an agent must keep away from, in metres, and that it leaves
    no more out than the cells explain."""
    for _ in range(3):
        size, height = scene(rng)
        wide, radius, climb, tall = 6.0, M.from_decimal32(rng.choice(("0", "0.3", "0.5", "0.6", "0.8"))), M.from_decimal32("0.9"), 1.8
        things, tris = [], level(0.0, 0.0, wide, wide, 0.0)
        for _ in range(rng.randint(1, 3)):
            x, z = (M.f32(rng.choice((rng.uniform(1, 4), q(size) * rng.randint(4, 12)))) for _ in range(2))
            u, v = (M.f32(c + rng.choice((rng.uniform(.1, 1.5), .5))) for c in (x, z))
            kind = rng.choice(("box", "low", "wall", "slab", "high"))
            if kind == "wall":
                tris += upright(x, z, u, z if rng.random() < .5 else v, 0.0, 4.5)    # too high to step over, also from the top of a slab
                things.append([(x, z), (u, tris[-1][1][2])])
            elif kind in ("slab", "high"):                      # one can pass below the one and not below the other
                y = 1.2 if kind == "slab" else 2.6
                tris += block(x, z, u, v, y, y + .5, bottom=True)
            else:                                               # no box is climbed by way of a low one
                tris += block(x, z, u, v, 0.0, 1.7 if kind == "box" else .6)
            if kind in ("box", "slab"):
                things.append([(x, z), (u, z), (u, v), (x, v)])
        rng.shuffle(tris)
        mesh = model.bake_navmesh_from_geometry(tris, size, height, agent_height=tall, agent_radius=radius, min_region_area=1, max_climb=climb, rules=rules)
        says = f"{things} radius {radius}, cells of {size}, voxels of {height}, {tris}"
        solid = [list(map(point, s)) for s in things]
        for p in mesh.polys:
            corners = list(map(point, p.vertices))
            on_top = all_on(corners, [s for s in solid if len(s) == 4], q(size))
            for body in solid:
                if on_top and len(body) == 4:                   # all tops are 1.7 high, and one walks from one to the next
                    continue
                near = float(plane.polygon_gap2(corners, body)) ** .5
                t.add("how near a mesh comes", wrong="" if near >= radius * .999 else f"{near:.4g} from {[tuple(map(float, v)) for v in body]}", says=says)
        for _ in range(12):                                     # ground farther off than the cells can explain
            p = M.f32(rng.uniform(0, wide)), M.f32(rng.uniform(0, wide))
            far = q(radius) + 3 * q(size)
            if all(far <= c <= wide - far for c in map(q, p)) and all(plane.point_gap2(point(p), s) >= far ** 2 for s in solid):
                t.add("open ground is kept", wrong="" if mesh.find_poly_at(p) is not None else "it is not", says=f"{p} {says}")


def all_on(corners, boxes, size):
    """Whether each cell of a rectangle touches a box, whose top is then what the cell has for ground."""
    across = [[lo + (k + F(1, 2)) * size for k in range(round((hi - lo) / size))] for lo, hi in zip(corners[0], corners[2])]
    return all(any(all(b[0][k] - size / 2 < m[k] < b[2][k] + size / 2 for k in (0, 1)) for b in boxes) for m in product(*across))


@sweep(6)
def slopes(rng, rules, t):
    """Ramps: of just 45°, of any angle, seen from below; at any size. One over the limit by less than STEEPER may be taken or not."""
    for _ in range(60):
        run = M.f32(rng.uniform(1, 30)) if rng.random() < .6 else M.f32(rng.randint(1, 600) / 32)
        rise = run if rng.random() < .5 else M.f32(run * rng.uniform(.2, 3))
        unit = rng.choice((1.0, 1.0, 2.0 ** -14, 2.0 ** 33))
        turn = rng.randrange(4)
        flat = [(0.0, 0.0, 0.0), (0.0, 0.0, 3.0), (run, rise, 0.0)]
        for _ in range(turn):
            flat = [(z, y, -x) for x, y, z in flat]
        tri = [tuple(c * unit for c in v) for v in flat]
        if rng.random() < .15:
            tri = tri[::-1]
        limit = M.f32(rng.choice((math.pi / 4, math.pi / 4, math.pi / 4, 1.0, .5, math.pi / 2, 2.0, 6.0, 0.0, -.5, NAN, INF)))
        n = model.normal(tri, rules)
        got = n is not None and model.walkable(n, limit, rules)
        wants = {limit == limit and (truth.facing(tri) > 0 if limit == INF else truth.walkable_slope(tri, q(limit) + more)) for more in (0, STEEPER * (limit >= 0))}
        if len(wants) == 1:
            t.add("a slope", wrong="" if got in wants else f"{got}, not {not got}", says=f"{tri} for {limit}")


@sweep(6)
def drawn_ramps(rng, rules, t):
    """Ramps whose corners are decimals, within 1,000 of the middle of the world and at least 2 long: what is no steeper than the limit as it was
    drawn is taken, though its f32s may be steeper by a hair; and what is steeper by more than that is not."""
    for _ in range(60):
        unit, far = rng.choice((10, 20, 100)), rng.choice((9, 90, 900))
        run = rng.randint(2 * unit, 8 * unit)
        rise = run if rng.random() < .5 else rng.randint(1, 3 * run)
        x, y, z = (rng.randint(-far * unit, far * unit) for _ in range(3))
        drawn = [(x, y, z), (x, y, z + 3 * unit), (x + run, y + rise, z)]
        for _ in range(rng.randrange(4)):
            drawn = [(c, b, -a) for a, b, c in drawn]
        drawn = [tuple(F(c, unit) for c in v) for v in drawn]
        tri, just = [tuple(map(f, v)) for v in drawn], f(math.atan(rise / run))
        n, says = model.normal(tri, rules), f"{[tuple(map(float, v)) for v in drawn]}, a rise of {rise / unit} over {run / unit}"
        t.add("a slope just as steep as the limit", wrong="" if model.walkable(n, just, rules) else "it is refused", says=says)
        limit = f(rng.choice((math.pi / 4, .5, 1.0, just + 1e-3, just - 1e-3, just - 1.1e-4)))
        wants = {truth.walkable_slope(drawn, q(limit) + more) for more in (-STEEPER, 2 * STEEPER)}
        if len(wants) == 1:
            t.add("a slope and another limit", wrong="" if model.walkable(n, limit, rules) in wants else f"not {wants.pop()}", says=f"{says}, for {limit}")


# ── colliders ───────────────────────────────────────────────────────────────────────────────────────────────────────

def some_collider(rng, wide, on=None):
    """A collider somewhere in a square `wide` across; `on`: with its corners on whole cells of this size."""
    def at():
        return tuple(on * rng.randint(0, int(wide / on)) if on else F(rng.randint(-10, int(wide * 100) + 10), 100) for _ in range(2))
    a, b = at(), at()
    kind = rng.randrange(4)
    if kind == 0:
        return "circle", a, on * rng.randint(0, 2) if on else F(rng.randint(0, 150), 100)
    if on and kind in (1, 2) and rng.random() < .5:             # along a line of the grid, without a width
        b = (b[0], a[1]) if rng.random() < .5 else (a[0], b[1])
    if kind == 1:
        return "box", tuple(map(min, a, b)), tuple(map(max, a, b))
    if kind == 2:                                               # a thin wall
        return ("poly", [a, b]) if rng.random() < .5 or on else ("box", a, (a[0] + F(1, 20), a[1] + 2))
    c = at()
    poly = [a, b, c] if plane.orient(a, b, c) > 0 else [a, c, b]
    return ("poly", poly) if plane.orient(*poly) else ("circle", a, F(1, 5))


def hair_wall(rng, low, size, n):
    """A wall across some cells, all but on a line of the grid: a segment, a box or a wedge that is as thin as what rounding may do, or not
    quite; its ends as far as two hairs from the line, so that it may cross it aslant."""
    def at(along, off):
        p = low[k] + along * size, low[1 - k] + (line + off * 1e-4) * size
        return p if k == 0 else p[::-1]
    k, line, off = rng.randrange(2), rng.randint(1, n), lambda: rng.uniform(-2, 2)
    a, b = (rng.choice((rng.uniform(-1, n + 1), float(rng.randint(0, n)))) for _ in range(2))
    p, r = at(a, y := off()), at(b, rng.choice((y, off())))
    kind = rng.randrange(3)
    if kind == 1:
        return "box", tuple(map(min, p, r)), tuple(map(max, p, r))
    return "poly", [p, r] if kind == 0 else [p, r, at(b, off())]


def given(shape):
    """A collider as the port is given it."""
    kind, *of = shape
    if kind == "poly":
        return kind, [tuple(map(f, v)) for v in of[0]]
    return (kind, tuple(map(f, of[0])), f(of[1])) if kind == "circle" else (kind, tuple(map(f, of[0])), tuple(map(f, of[1])))


@sweep(4)
def reaches(rng, rules, t):
    """One collider and one cell, with a radius that all but brings them together."""
    if not rules.whole_squares:
        return
    for _ in range(300):
        size, low = M.from_decimal32(rng.choice(SIZES)), tuple(M.f32(rng.choice((0, 100)) + rng.uniform(-1, 1)) for _ in "xy")
        kind, *of = some_collider(rng, 6)
        shape = given((kind, [tuple(q(o) + q(size) * c for o, c in zip(low, v)) for v in of[0]]) if kind == "poly" else
                      (kind, tuple(q(o) + q(size) * c for o, c in zip(low, of[0])), 0 if kind == "circle" else tuple(q(o) + q(size) * c for o, c in zip(low, of[1]))))
        cell = rng.randint(0, 6), rng.randint(0, 6)
        body = [shape[1]] if kind == "circle" else shape[1] if kind == "poly" else [shape[1], (shape[2][0], shape[1][1]), shape[2], (shape[1][0], shape[2][1])]
        gap = float(plane.polygon_gap2(truth.square(cell, low, size, F(-1, 10 ** 4)), [v for k, v in enumerate(map(point, body)) if k == 0 or v != point(body[k - 1])])) ** .5
        pad = M.f32(gap * (1 + rng.choice((-1, 1)) * rng.choice((1e-6, 1e-4, 1e-3, .1))))
        wants = {truth.blocks(shape, pad, truth.square(cell, low, size, F(-1, 10 ** 4) * (1 + F(k, 10 ** 6)))) for k in (-1, 1)}
        seen = model._seen_from(low, shape, pad, rules)
        off = model.SNAP * size if rules.snapped else 0.0
        got = seen is not None and model._reaches(seen, *(tuple((c + k) * size + s * off for c in cell) for k, s in ((0, 1), (1, -1))), rules)
        if len(wants) == 1:
            t.add("a collider at a cell", wrong="" if got in wants else f"{got}", says=f"{shape} radius {pad}, cell {cell} of {size} from {low}")


@sweep(12)
def clear_ground(rng, rules, t):
    """Cells clear of colliders and inside a boundary: against the exact shapes, and against the decimals that the f32s stand for."""
    for _ in range(9):
        text = rng.choice(("0.1", "0.15", "0.2", "0.25", "0.3", "0.5", "0.7", "0.00001"))
        size, size32 = tenths(text)
        n = rng.randint(5, 13)
        if rng.random() < .5:                                   # everything on whole cells: what touches a cell is not in it
            wide, radius = size * n, size * rng.choice((0, 0, 1, 2))
            outline = [(F(0), F(0)), (wide, F(0)), (wide, wide), (F(0), wide)]
            if rng.random() < .4:
                half = size * (n // 2)
                outline = [(F(0), F(0)), (wide, F(0)), (wide, half), (half, half), (half, wide), (F(0), wide)]
            shapes = [some_collider(rng, wide, size) for _ in range(rng.choice((0, 1, 2)))]
            given_to = [tuple(map(f, v)) for v in outline]
            _, want = truth.clear_cells(outline, shapes, size, radius)
            least = most = want - truth.walled(want, shapes, (0, 0), size, radius)
        else:
            make = rng.choice((star, staircase, comb, spiral))
            points = make(rng, rng.randint(5, 9), 1) if make is star else make(rng, 2)
            reach = max(abs(c) for v in points for c in v)
            unit = 1 if size > F(1, 100) else F(1, 40000)       # what colliders and radii are measured in
            far = rng.choice((0, 0, 100)) * int(unit)
            given_to = [tuple(M.f32(far + c / reach * float(size) * n / 2) for c in v) for v in points]
            if not plane.is_simple(list(map(point, given_to))):
                continue
            radius = F(rng.choice((0, 0, 10, 25, 50, -30)), 100) * unit
            shapes = []
            for _ in range(rng.choice((0, 1, 2, 3))):
                kind, *of = some_collider(rng, float(size / unit) * n)
                move = F(far) - size * n / 2
                shapes.append((kind, [tuple(c * unit + move for c in v) for v in of[0]]) if kind == "poly" else
                              (kind, tuple(c * unit + move for c in of[0]), of[1] * unit if kind == "circle" else tuple(c * unit + move for c in of[1])))
            if rng.random() < .4:
                shapes += [hair_wall(rng, low := [min(c) for c in zip(*given_to)], size32, round((max(v[0] for v in given_to) - low[0]) / size32)) for _ in range(rng.choice((1, 1, 2)))]
                radius = rng.choice((0, 0, radius, size / 30000))
            as_given = [given(s) for s in shapes]
            _, least = truth.clear_cells(given_to, as_given, size32, f(radius))
            _, most = truth.clear_cells(given_to, as_given, size32, f(radius), -SNAP)
            least -= truth.walled(most, as_given, [min(c) for c in zip(*given_to)], size32, f(radius), 2 * SNAP)
        colliders = [given(s) for s in shapes]
        found = model.clear_cells(given_to, colliders, size32, f(radius), rules)
        w = found[0] if found else 1
        got = {(i % w, i // w) for i, on in enumerate(found[2] if found else ()) if on}
        says = f"{given_to} {colliders} radius {f(radius)}, cells of {text}"
        t.add("clear cells", wrong="" if least <= got <= most else f"{sorted(got - most)[:4]} too many, {sorted(least - got)[:4]} missing", says=says)
        through = truth.walked_through(got, colliders, [min(c) for c in zip(*given_to)], size32, f(radius))
        t.add("no way through a wall", wrong=f"one from {through[0]} to {through[1]}" if through else "", says=says)
        few = rng.choice((1, 1, 3, 8))
        mesh = model.navmesh_from_colliders(given_to, colliders, size32, f(radius), few, rules)
        ground = set().union(*(g for g in truth.regions(got) if len(g) >= few))
        t.judge("the mesh round colliders", says, judged_cells, mesh, ground, tuple(min(v[k] for v in given_to) for k in (0, 1)), size32)


# ── voxels ──────────────────────────────────────────────────────────────────────────────────────────────────────────

COSTS = {"unit": (1.0,), "mixed": (.25, .5, 1.0, 3.0), "roads": (.01, 1.0, 1.0), "walls": (1.0, 1.0, .5, INF), "free": (0.0, 1.0, 1.0), "any": None,
         "vast": (1.0, 1.0, 2e38)}


def volume(rng, rules, most=6):
    v = voxel.NavVolume(*(rng.randint(1, most) for _ in range(3)), 1.0, rules)
    kind, solid = rng.choice(list(COSTS)), rng.choice((0, .15, .35))
    for i in range(len(v.open)):
        v.set_navigable(v.cell(i), rng.random() >= solid)
        if kind != "unit":
            v.set_cost(v.cell(i), M.f32(rng.uniform(.1, 10)) if COSTS[kind] is None else M.f32(rng.choice(COSTS[kind])))
    return v


@sweep(12)
def volumes(rng, rules, t):
    """The cheapest way over 26 neighbours, past costs of every kind; and that a volume read from a file takes the same way."""
    for _ in range(12):
        v = volume(rng, rules)
        for _ in range(rng.choice((0, 0, 4, 60))):              # costs that fall and rise again
            v.set_cost(tuple(rng.randint(-1, s) for s in v.size), rng.choice((.05, 1.0, 1.0, 2.0, -3.0, NAN)))
        if rng.random() < .4:                                   # one that was cheap for a while
            i = rng.randrange(len(v.open))
            was = v.costs[i]
            for cost in (rng.choice((0.0, .05, .5)), was):
                v.set_cost(v.cell(i), cost)
        t.add("the least cost in step", wrong="" if v.least == min(1.0, *v.costs) or not rules.least_in_step else f"{v.least}", says=f"{v.costs}")
        exact = cells.Grid(v.size, v.open, v.costs)
        for _ in range(4):
            a, b = (tuple(rng.randint(-1, s) if rng.random() < .05 else rng.randrange(s) for s in v.size) for _ in range(2))
            says = f"{a} → {b} in {v.size}, closed {[i for i, o in enumerate(v.open) if not o]}, {'' if exact.unit_costs else v.costs}"
            path = v.find_path(a, b)
            t.judge("a way through a volume", says, exact.judge, path, a, b)
            again = voxel.NavVolume.loaded(v.size, v.cell_size, v.open, v.costs, rules).find_path(a, b)
            t.add("the same way after loading", wrong="" if again == path else f"{again}, not {path}", says=says)


@sweep(6)
def voxel_places(rng, rules, t):
    """The voxel of a position and the middle of a voxel; distances between voxels, to the ends of an i32."""
    for _ in range(260):
        size = M.from_decimal32(rng.choice(SIZES))
        v = voxel.NavVolume(1, 1, 1, size, rules)
        k = [rng.choice((rng.randint(-9, 99), rng.randint(-2 ** 31, 2 ** 31 - 1), rng.randint(-10 ** 6, 10 ** 7))) for _ in range(3)]
        p = tuple(next_to(M.f32(c * size), rng.randint(-1, 1)) for c in k)
        if rng.random() < .2:
            size, _, x = last_before(rng)
            if M.f32(x) == x:
                v, p = voxel.NavVolume(1, 1, 1, size, rules), (x, p[1], x)
        want = tuple(max(-2 ** 31, min(2 ** 31 - 1, c)) for c in cells.cell_of(p, size))
        got = v.world_to_voxel(p)
        t.add("the voxel of a position", wrong="" if got == want else f"{got}, not {want}", says=f"{p} by {size}")
        got, want = v.voxel_to_world(k), [(2 * c + 1) * q(size) / 2 for c in k]
        t.close("the middle of a voxel", max(map(past_half, got, want)), max(map(abs, want)) * q(HAIR), f"{got}", f"{k} by {size}")
        a, b = ([rng.choice((rng.randint(-20, 20), rng.randint(-2 ** 31, 2 ** 31 - 1))) for _ in range(3)] for _ in range(2))
        d = sorted(abs(x - y) for x, y in zip(a, b))
        got = voxel.chebyshev_distance(a, b, rules)
        t.add("Chebyshev distance", wrong="" if got == d[2] else f"{got}, not {d[2]}", says=f"{a} {b}")
        s = cells.Steps(max(sum(d), 1))
        want = s.ratio((d[2] - d[1]) * s.one + (d[1] - d[0]) * s.two + d[0] * s.three)
        got = voxel.distance_3d(a, b, rules)
        t.close("the distance over 26 neighbours", abs(q(got) - want), want * q(HAIR), f"{got}, not {float(want)}", f"{a} {b}")


# ── what the audit found, and odd input ─────────────────────────────────────────────────────────────────────────────

@sweep(1)
def odd_bakes(rng, rules, t):
    """The audit's scenes H1 to H12, K1 to K6 and V1 to V5, and input that is no number."""
    def says(what, got, want):
        t.add(what.split(":")[0], wrong="" if got == want else f"{got}, not {want}", says=what)

    def baked(tris, a=None, b=None, **given_):
        given_ = {"cell_size": 1.0, "cell_height": .2, "agent_height": 1.0, "agent_radius": 0.0, "min_region_area": 1, "max_climb": .9, **given_}
        mesh = model.bake_navmesh_from_geometry(tris, rules=rules, **given_)
        return len(mesh.polys) if a is None else mesh.find_poly_at(a) is not None if b is None else mesh.find_path(a, b) is not None
    floor, there = level(0.0, 0.0, 10.0, 10.0, 0.0), ((2.0, 5.0), (8.0, 5.0))
    for x in (3.0, 4.5, 6.0, f(3.1), f(4.6)):
        up = level(0.0, 0.0, x, 10.0, 0.0) + level(x, 0.0, 10.0, 10.0, f(.6)) + upright(x, 0.0, x, 10.0, 0.0, f(.6))
        says(f"H1: a step of 0.6 at {x}", baked(up, *there, cell_size=.3, agent_height=2.0, agent_radius=.6, min_region_area=8), True)
        up = level(0.0, 0.0, x, 10.0, 0.0) + level(x, 0.0, 10.0, 10.0, f(1.2)) + upright(x, 0.0, x, 10.0, 0.0, f(1.2))
        says(f"H1: a step of 1.2 at {x}", baked(up, *there, cell_size=.3), False)
    for y in (0.0, f(.07), f(.13)):
        for rise, can in ((.99, False), (.81, True), (.9, True), (.91, False)):
            up = level(0.0, 0.0, 5.0, 10.0, y) + level(5.0, 0.0, 10.0, 10.0, f(y + rise)) + upright(5.0, 0.0, 5.0, 10.0, y, f(y + rise))
            says(f"H3: a step of {rise} from {y}", baked(up, *there), can)
    curb = floor + upright(f(4.4), 0.0, f(4.4), 10.0, 0.0, .5)
    says("a curb: lower than the climb", baked(curb, *there), True)
    says("a curb: higher than the climb", baked(curb, *there, max_climb=f(.4)), False)
    says("a climb without end: over a wall, and not on one that stands alone", [baked(floor + upright(5.0, 0.0, 5.0, 10.0, 0.0, 3.0), *there, max_climb=INF), baked(upright(5.0, 0.0, 5.0, 10.0, 0.0, 3.0), max_climb=INF)], [True, 0])
    says("a wall: from side to side", baked(floor + upright(5.0, 0.0, 5.0, 10.0, 0.0, 3.0), *there), False)
    says("a wall: on the border of two cells it is in both", [baked(floor + upright(5.0, 0.0, 5.0, 10.0, 0.0, 3.0), p) for p in ((4.5, 5.0), (5.5, 5.0), (3.5, 5.0))],
         [False, False, True])
    attic = [[(0.0, 0.0, 0.0), (10.0, 10.0, 0.0), (0.0, 0.0, 10.0)], [(10.0, 10.0, 0.0), (10.0, 10.0, 10.0), (0.0, 0.0, 10.0)]]
    says("H1: where a sloping ceiling meets the floor", baked(floor + attic, (f(.45), 5.0), cell_size=.5), False)
    says("H1: further in", baked(floor + attic, (5.0, 5.0), cell_size=.5), True)
    says("a sheet no more than a voxel above a floor", [baked(floor + level(0.0, 0.0, 10.0, 10.0, f(y), up=False), agent_height=2.0) for y in (.01, .1, .2, .21, .5)], [1, 1, 1, 0, 0])
    says("H5: no slope", [baked(floor, max_slope=s) for s in (NAN, -.1)], [0, 0])
    wall = floor + upright(5.0, 0.0, 5.0, 10.0, 0.0, 3.0)
    says("H5: a wall under π/2", [baked(wall, (5.5, 5.0), max_slope=s) for s in (f(math.pi / 2), 2.0)], [False, False])
    says("H5: a ceiling alone", [baked(level(0.0, 0.0, 9.0, 9.0, 3.0, up=False), max_slope=s) for s in (NAN, 2.0, .5)], [0, 0, 0])
    def climbed(x, y, u, v, **given_):
        x, y, u, v = map(f, (x, y, u, v))
        ramp = [[(x, y, 0.0), (x, y, 3.0), (u, v, 3.0)], [(x, y, 0.0), (u, v, 3.0), (u, v, 0.0)]]
        return baked(level(x - 3.0, 0.0, x, 3.0, y) + ramp + level(u, 0.0, u + 3.0, 3.0, v), (x - 1.5, 1.5), (u + 1.5, 1.5), cell_size=f(.3), **given_)
    says("H4: ramps of 45° in tenths and hundredths", [climbed(*r) for r in ((1.0, 1.4, 3.0, 3.4), (1.0, 1.4, 3.1, 3.5), (1.0, 1.4, 3.3, 3.7), (-7.3, .7, -5.1, 2.9), (785.4, 9.4, 787.6, 11.6), (-560.97, 510.58, -558.96, 512.59))], [True] * 6)
    says("H4: steeper ones, and a lower limit", [climbed(1.0, 1.4, 3.0, 3.41), climbed(1.0, 1.4, 3.0, 3.4, max_slope=f(.7853)), climbed(1.0, 1.4, 3.0, 3.4, max_slope=0.0)], [False] * 3)
    small = f(3.4e-4)
    says("H6: a floor of 3.4e-4", baked(level(0.0, 0.0, small, small, 0.0), cell_size=f(small / 10), cell_height=small, agent_height=0.0), 1)
    says("H6: a floor of 5e9", baked(level(0.0, 0.0, 5e9, 5e9, 0.0), cell_size=5e8, cell_height=1e8), 1)
    high = level(0.0, 0.0, 5.0, 10.0, 700.0) + level(5.0, 0.0, 10.0, 10.0, 900.0) + upright(5.0, 0.0, 5.0, 10.0, 700.0, 900.0) + level(0.0, 0.0, 1.0, 1.0, 0.0)
    says("H7: floors at 700 and 900", baked(high, (2.0, 5.0), (8.0, 5.0), cell_height=f(.01)), False)
    hf = model.Heightfield((0.0, 0.0, 0.0), (1.0, 900.0, 1.0), 1.0, f(.01), rules)
    hf.rasterize(level(0.0, 0.0, 1.0, 1.0, 700.005) + level(0.0, 0.0, 1.0, 1.0, 900.005))
    says("H7: their voxels", [(s.min, s.max) for s in hf.spans[0]], [(70000, 70001), (90000, 90001)])
    lost = [[(0.0, 0.0, 0.0), (1.0, -INF, 0.0), (1.0, 0.0, 1.0)], [(INF, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, 1.0)], [(NAN, 0.0, 0.0)] * 3]
    whole = baked(floor + block(4.5, 4.5, 6.5, 6.5, 0.0, 1.5))
    for some in (lost[:1], lost[1:2], lost[2:], lost, [[(1e30, 0.0, 0.0)] * 3]):
        says("H8: a triangle that does not count", baked(floor + block(4.5, 4.5, 6.5, 6.5, 0.0, 1.5) + some), whole)
    hf = model.Heightfield((0.0, 0.0, 0.0), (1.0, 9.0, 1.0), 1.0, f(.12), rules)
    for some in ([(1, 2), (3, 4)], [(1, 2), (2, 4)], [(3, 5), (0, 1), (7, 9), (4, 8)]):
        column = []
        for lo, hi in some:
            model.add_span(column, lo, hi, float(hi), rules)
        says("H10: spans", [(s.min, s.max) for s in column], truth.joined(some))
    for text, n in (("0.6", 5), ("0.36", 3), ("0.72", 6), ("1.2", 10)):
        hf.spans = [[model.Span(0, 1, 1.0, True), model.Span(1 + n, 2 + n, 2.0 + n, True)]]
        hf.filter_clearance(M.from_decimal32(text))
        says(f"H9: {n} voxels of 0.12 for {text}", hf.spans[0][0].walkable, True)
        hf.spans = [[model.Span(0, 1, 1.0, True), model.Span(n, 2 + n, 2.0 + n, True)]]
        hf.filter_clearance(M.from_decimal32(text))
        says(f"H9: {n - 1} voxels of 0.12 for {text}", hf.spans[0][0].walkable, False)
    for tall, voxel in product((2.0, 1.8), (.1, .2, .5, 1.0)):
        up = math.ceil(F(str(tall)) / F(str(voxel))) * voxel    # the first voxel's edge with enough air under it
        scenes_ = [floor + level(0.0, 0.0, 10.0, 10.0, f(y), up=False) for y in (up, up - .01)]
        says(f"H3: just enough air, and less, for {tall} in voxels of {voxel}", [baked(s, cell_height=f(voxel), agent_height=f(tall)) for s in scenes_], [1, 0])
    for name, given_, want in (("a floor that goes on beneath", {}, [True, False, False]), ("no floor beneath", {"beneath": False}, [True] * 3), ("a sheet between the two", {"sheet": 1.0}, [True] * 3)):
        ways = [baked(deck(f(y), **given_), (2.0, 3.0), (22.0, 3.0), agent_height=2.0) for y in (1.9, 2.0, 2.1)]
        says(f"H3: the way over a deck of 1.9, 2.0 and 2.1, for an agent of 2.0: {name}", ways, want)
    hf.spans = [[model.Span(3, 4, 4.0), model.Span(0, 1, 1.0)]]
    hf.mark_walkable(0.0)
    says("H11: every span, whatever the slope", [(s.min, s.walkable) for s in hf.spans[0]], [(0, True), (3, True)])
    for extent, size, want in ((1000.0, f(1e-6), (1, 1)), (10.0, 0.0, (1, 1)), (10.0, NAN, (1, 1)), (INF, 1.0, (1, 1)), (3e38, 1e-38, (1, 1)), (10.0, 1.0, (10, 10))):
        made = model.Heightfield((0.0, 0.0, 0.0), (extent, 1.0, extent), size, 1.0, rules)
        says(f"H12: {extent} in cells of {size}", (made.width, made.depth), want)
    says("H12: a floor of too many cells", [baked(level(a, a, a + 1000.0, a + 1000.0, 0.0), cell_size=f(1e-6)) for a in (0.0, 1000.0, -2000.0)] if rules.grid_limited else [0] * 3, [0] * 3)
    pieces = ((0.0, 7.0, .7, 10), (7.0, 14.0, .7, 10), (0.0, 9.0, .9, 10), (0.0, 45.0, .45, 100), (-240.0, -235.2, .3, 16), (0.0, 7.001, .7, 11), (0.0, 1e-9, 1.0, 1))
    made = [model.Heightfield((f(lo), 0.0, f(lo)), (f(hi), 1.0, f(hi)), f(size), 1.0, rules) for lo, hi, size, _ in pieces]
    says("H9: the cells of a piece of a world", [(m.width, m.depth) for m in made], [(n, n) for *_, n in pieces])
    hf = model.Heightfield((0.0, 0.0, 0.0), (1.0, 9.0, 1.0), 1.0, f(.2), rules)
    under = f(f(f(.7) - f(.4)) - f(.3))                         # nothing, as f32s reckon it, or 3·10⁻⁸ less
    seen = [[(x, lo, hi) for x, _, lo, hi, _ in hf.cells_of(level(0.0, 0.0, 1.0, 1.0, y)[0])] for y in (0.0, under, f(-1e-5), f(-1e-4))]
    says("H9: a floor at the lowest corner, but for a hair", seen, [[(0, 0, 1)]] * 3 + [[]])
    says("H12: one long row", [model.fits(n, 1, rules) for n in (2 ** 40, 2 ** 31, 2 ** 31 - 1)], [False, False, True])
    made = [model.Heightfield((0.0, 0.0, 0.0), (9.0, 9.0, 9.0), a, b, rules) for a, b in ((INF, 1.0), (.5, NAN), (.5, INF), (.5, 2.0))]
    says("no size of a cell or a voxel: 1", [(m.cell_size, m.cell_height, m.width) for m in made], [(1.0, 1.0, 1), (.5, 1.0, 1), (.5, 1.0, 1), (.5, 2.0, 18)])
    hf = model.Heightfield((0.0, 0.0, 0.0), (4.0, 1.0, 4.0), 1.0, 1.0, rules)
    hf.rasterize_indexed([(0.0, 0.0, 0.0), (0.0, 0.0, 4.0), (4.0, 0.0, 0.0)], [0, 1, 2, 0, 1, 3, 0, 1])
    says("indices: out of range, or no whole triangle", sum(map(bool, hf.spans)), 10)
    says("one surface a cell: the lowest", baked(floor + level(0.0, 0.0, 10.0, 10.0, 3.0)), 1)
    says("nothing to bake", [baked([]), baked(lost)], [0, 0])
    says("no radius", baked(floor, agent_radius=NAN), 1)
    says("a radius without end", baked(floor, agent_radius=INF), 0)
    colliders(rules, says)
    boxes(rules, says)


def colliders(rules, says):
    area = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)]

    def shut(*shapes, size=.5, pad=0.0, outline=area):
        found = model.clear_cells(outline, list(shapes), size, pad, rules)
        return found and found[0] * found[1] - sum(found[2])
    says("K1: a circle in a corner", shut(("circle", (.5, .5), f(.2))), 4)
    wall = ("box", (-1.0, f(10.05)), (21.0, f(10.45)))
    says("K1: a wall of 0.4", shut(wall), 40)
    mesh = model.navmesh_from_colliders(area, [wall], rules=rules)
    says("K1: the way through it", mesh.find_path((10.0, 1.0), (10.0, 19.0)), None)
    says("K1: a wall of 0.1 and a radius of 0.15", shut(("box", (-1.0, f(10.2)), (21.0, f(10.3))), pad=f(.15)), 40)
    across = "poly", [(0.0, 10.0), (20.0, 10.0)]
    for name, walls, want in (("two corners", [across], 80), ("a box without a width", [("box", (10.0, -INF), (10.0, INF))], 80), ("a box of 0.00009", [("box", (0.0, f(9.99996)), (20.0, f(10.00005)))], 80),
                              ("aslant by a hair", [("poly", [(0.0, 10.0), (20.0, f(10.00005))])], 80), ("a wedge, which gets into a row in the end", [("poly", [(0.0, 10.0), (20.0, 10.0), (20.0, f(10.0009))])], 42),
                              ("a wedge of a hair", [("poly", [(20.0, 10.0), (0.0, 10.0), (20.0, f(10.00004))])], 80), ("a wedge with its tip on it", [("poly", [(0.0, f(10.0009)), (20.0, 10.0), (0.0, f(9.9991))])], 80),
                              ("such a wedge the other way round", [("poly", [(0.0, f(9.9991)), (20.0, 10.0), (0.0, f(10.0009))])], 80), ("one with ends", [("poly", [(5.0, 10.0), (15.0, 10.0)])], 40), ("two that cross", [across, ("box", (10.0, 0.0), (10.0, 20.0))], 156),
                              ("along the boundary", [("poly", [(0.0, 0.0), (20.0, 0.0)]), ("box", (20.0, 0.0), (20.0, 20.0))], 0), ("along a box", [("box", (0.0, 10.0), (20.0, 12.0)), across], 160), ("beside another, on the next line", [across, ("poly", [(0.0, 10.5), (20.0, 10.5)])], 120),
                              ("posts", [("poly", [(5.25, 10.0)] * 2), ("poly", [(10.0, 5.25)]), ("box", (5.0, 5.0), (5.0, 5.0)), ("circle", (5.25, 5.0), 0.0)], 0), ("less than a cell long", [("poly", [(f(5.2), 10.0), (f(5.3), 10.0)])], 2)):
        says(f"a wall on a line of the grid: {name}", [shut(*some) for some in (walls, walls[::-1])], [want] * 2)
        if want >= 80:
            says(f"no way through it: {name}", model.navmesh_from_colliders(area, walls, rules=rules).find_path((5.0, 1.0), (15.0, 19.0)), None)
    says("a wall on a line of the grid: for an agent of hardly a radius", shut(across, pad=f(1e-5)), 80)
    says("K2: a triangle", 280 - shut(outline=[(0.0, 0.0), (10.0, 0.0), (0.0, 7.0)]), 140 - 16)
    says("K2: 10.3 wide", (21 * 20) - shut(outline=[(0.0, 0.0), (f(10.3), 0.0), (f(10.3), 10.0), (0.0, 10.0)]), 400)
    square, same = ("box", (8.0, 8.0), (12.0, 12.0)), ("poly", [(8.0, 8.0), (12.0, 8.0), (12.0, 12.0), (8.0, 12.0)])
    says("K3: a box is as its polygon", [shut(square, size=.25, pad=r) == shut(same, size=.25, pad=r) for r in (0.0, 1.0, 2.0)], [True] * 3)
    says("K4: a radius of −3 for a circle of 1", [shut(("circle", (10.0, 10.0), 1.0), pad=p) for p in (-3.0, -2.0)], [0, 0])
    says("K4: and for a box", shut(square, pad=-3.0), 0)
    tiny, side = f(3e-4), f(1e-3)
    small, ground = ("poly", [(tiny, tiny), (2 * tiny, tiny), (2 * tiny, 2 * tiny), (tiny, 2 * tiny)]), [(0.0, 0.0), (side, 0.0), (side, side), (0.0, side)]
    _, want = truth.clear_cells(ground, [small], f(1e-4), f(1.3e-4), -SNAP)
    found = model.clear_cells(ground, [small], f(1e-4), f(1.3e-4), rules)
    says("K5: a polygon of 3e-4 with a radius of 1.3e-4", sum(found[2]), len(want))
    says("a grid line: 0.1 across 10", shut(size=f(.1), outline=[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]), 0)
    says("no number: a radius, a boundary", [shut(square, pad=NAN), shut(square, outline=[(0.0, 0.0), (NAN, 0.0), (9.0, 9.0), (0.0, 9.0)]),
                                             shut(square, outline=[(0.0, 0.0), (INF, 0.0), (9.0, 9.0), (0.0, 9.0)])], [None] * 3)
    says("no number: a collider", [shut(s) for s in (("circle", (NAN, 1.0), 1.0), ("box", (0.0, NAN), (9.0, 9.0)), ("poly", [(1.0, 1.0), (NAN, 2.0), (1.0, 9.0)]))], [0, 0, 0])
    says("without end: a box", shut(("box", (-INF, 5.0), (INF, INF))), 40 * 30)
    says("without end: a polygon", [shut(("poly", [(1.0, 1.0), (x, 2.0), (1.0, 9.0)]), pad=p) for x in (INF, -INF) for p in (0.0, 1.0)], [0] * 4)
    says("without end: a circle, a radius, both", [shut(("circle", (c, 1.0), r), pad=p) for c, r, p in ((INF, 1.0, 0.0), (1.0, INF, 0.0), (1.0, 1.0, INF), (INF, INF, 0.0))], [0, 1600, 1600, 0])
    says("a boundary that turns back on itself", shut(outline=[(0.0, 0.0), (10.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0), (0.0, 0.0)]), 0)
    says("no cells", [shut(size=s) for s in (0.0, -1.0, NAN, INF, f(1e-30))], [None] * 5)
    says("fewer than three corners", [shut(outline=some) for some in (area[:2], area[::2], [])], [None] * 3)
    says("a box with its corners the wrong way round", [shut(("box", a, b), pad=p) for a, b in (((8.0, 12.0), (12.0, 8.0)), ((12.0, 8.0), (8.0, 12.0))) for p in (0.0, 9.0)], [0] * 4)


def boxes(rules, says):
    v = voxel.NavVolume(3, 3, 3, f(.1), rules)
    says("V2: no number", v.world_to_voxel((NAN, 0.0, 0.0)), None)
    says("V2: far away", v.world_to_voxel((1e30, -1e30, 0.0)), (2 ** 31 - 1, -2 ** 31, 0))
    says("V4: from end to end", voxel.chebyshev_distance((-2 * 10 ** 9, 0, 0), (2 * 10 ** 9, 0, 0), rules), 4 * 10 ** 9)
    old = voxel.NavVolume.loaded((3, 1, 1), 1.0, [True] * 3, [1.0, -2.0, 1.0], rules)
    says("V5: a cost below 0 from a file", old.costs, [1.0, 0.0, 1.0])
    dear = voxel.NavVolume.loaded((2, 1, 1), 1.0, [True] * 2, [3.0, 3.0], rules)
    seen = [dear.least]
    for cost in (.5, 3.0) if rules.least_in_step else ():
        dear.set_cost((0, 0, 0), cost)
        seen.append(dear.least)
    says("the least cost is never over 1", seen, [1.0, .5, 1.0][:len(seen)])
    says("a cell size without end", voxel.NavVolume(1, 1, 1, INF, rules).cell_size, M.from_bits32(0x7F7FFFFF))
    says("too many cells: none", [voxel.NavVolume(*s, 1.0, rules).size for s in ((2 ** 31 + 1, 0, 1), (2 ** 21, 2 ** 21, 2 ** 21), (2 ** 63, 2, 2), (0, 2 ** 31, 2 ** 31))],
         [(0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 2 ** 31, 2 ** 31)])
    says("a cell size from a file", voxel.NavVolume.loaded((1, 1, 1), 2.0 ** -40, [True], [1.0], rules).cell_size, 2.0 ** -40)
    says("no cell size", [voxel.NavVolume(1, 1, 1, s, rules).cell_size for s in (NAN, 0.0, -1.0)], [2.0 ** -23] * 3)
    v.set_cost((1, 1, 1), NAN)
    v.set_cost((0, 1, 1), -4.0)
    says("costs: NaN, below 0, outside", [v.cost((1, 1, 1)), v.cost((0, 1, 1)), v.cost((3, 0, 0))], [1.0, 0.0, INF])


needs("whole_squares", "clear_ground odd_bakes")
needs("round_corners_kept", "reaches odd_bakes")
needs("snapped", "clear_ground kept_clear whole_triangles odd_bakes")
needs("walls_between", "clear_ground odd_bakes")
needs("grid_limited", "odd_bakes")
needs("low_steps", "steps odd_bakes")
needs("square_gaps", "kept_clear rooms")
needs("exact_tops", "steps odd_bakes")
needs("exact_room", "columns headroom odd_bakes")
needs("slope_checked", "slopes odd_bakes")
needs("slope_snapped", "drawn_ramps odd_bakes")
needs("wide_integers", "odd_bakes voxel_places")
needs("own_bounds", "odd_bakes")
needs("touching_only", "columns odd_bakes")
needs("columns_in_order", "columns")
needs("least_in_step", "volumes")
needs("radius_checked", "odd_bakes")
needs("finite_only", "odd_bakes")
needs("nan_refused", "odd_bakes")
needs("cost_checked", "odd_bakes")
needs("zero_tests", "odd_bakes")
needs("whole_cells", "voxel_places")
needs("f64", "slopes voxel_places volumes odd_bakes")
