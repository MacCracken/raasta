"""The golden module `grid_search`: A* and its variants, jump point search, line of sight, Theta* and Lazy Theta*, connected components,
the search inside a rectangle, and flow fields (grid.rs).

The values are the model's (model/grid.py), which `sweep.py --only grid/` holds to the truth: `least_paths`, `larger_maps`, `long_walks`,
`far_goals`, `far_ties`, `degenerate`, `rectangles` for `RectSearch`, `least_paths` and `long_walks` for flow fields, and `sight`, `any_angle`, `weighted_legs` and `straight_ways` for the any-angle searches. Maps where every cell costs 1 and steps may be diagonal are few among those of the other
searches, and jump points need them, so they have maps of their own. A row starts with its map: the sides; the cells row by row, `#` closed and `.` open; the
costs row by row, `.` for 1 and else a letter, or no text at all where every cell costs 1; how many letters there are, and the cost of
each from `a` on; and whether steps may be diagonal. The ends of the path follow, and what else the search is given.

A path is a text, `x,y;x,y;…`, so that one of any length fits a token. Components are a text too, an id for each cell, `-` for a closed one.
So is a flow field: a digit for each cell, (dy + 1)·3 + dx + 1 of its arrow (dx, dy), which is 4 where it has none.
"""
import math
import random

import golden as G
import mpfr_ref as M
from model import grid as model
from model.rules import EPSILON, F32_MAX, PORT

from .grid import drawn

NAN, INF = math.nan, math.inf
LOW, HIGH = -2 ** 31, 2 ** 31 - 1
WEIGHTS = [1.0, 1.5, 2.0, 3.0, 100.0, .5, 0.0, -1.0, NAN, INF, -INF, M.f32(1e38), F32_MAX, M.from_bits32(0x3F800001), M.from_bits32(0x3F7FFFFF)]


def map_tokens(g):
    others = sorted({c for c in g.costs if c != 1.0})
    letter = {c: chr(97 + k) for k, c in enumerate(others)}
    assert len(others) <= 26
    text = "".join(letter.get(c, ".") for c in g.costs) if others else ""
    return [G.i(g.width), G.i(g.height), drawn(g), G.s(text), G.v(len(others)), *map(G.h, others), G.i(g.allow_diagonal)]


def path_token(path):
    return G.NONE if path is None else G.s(";".join(f"{x},{y}" for x, y in path))


def cells(*points):
    return [G.i(c) for p in points for c in p]


# ── maps ────────────────────────────────────────────────────────────────────────────────────────────────────────────

def of_rows(*rows, costs=None, diagonal=True):
    """A map as it is drawn; `costs` gives what each letter of it costs."""
    g = model.NavGrid(len(rows[0]) if rows else 0, len(rows))
    g.allow_diagonal = diagonal
    for y, row in enumerate(rows):
        for x, c in enumerate(row):
            g.set_walkable(x, y, c != "#")
            if c not in "#.":
                g.set_cost(x, y, M.f32(costs[c]))
    return g


def open_map(w, h, diagonal=True):
    g = model.NavGrid(w, h)
    g.allow_diagonal = diagonal
    return g


def maze(size, step, short):
    """The benches' walls: from the left, then from the right, each leaving a way round its end."""
    g = open_map(size, size)
    for y in range(0, size, step):
        g.fill_rect(0, y, size - short - 1, y, False)
    for y in range(step // 2, size, step):
        g.fill_rect(short, y, size - 1, y, False)
    return g


def rooms(rng, w, h):
    g = open_map(w, h, rng.random() < .8)
    for _ in range(rng.randint(2, 9)):
        x, y, a, b = rng.randrange(w), rng.randrange(h), rng.randint(0, w // 2), rng.randint(0, 2)
        g.fill_rect(x, y, x + (a if rng.random() < .5 else b), y + (b if rng.random() < .5 else a), rng.random() < .3)
    if rng.random() < .6:
        few = [M.f32(rng.uniform(.3, 6)) for _ in range(3)] + [1.0, 1.0, 1.0]
        for x in range(w):
            for y in range(h):
                g.set_cost(x, y, rng.choice(few))
    return g


def cases(rng):
    """(map, start, goal): what each branch of a search turns on, then random maps of every kind of cost."""
    from sweeps.grid import COSTS, ground, some_cell
    line, lone = open_map(700, 1), open_map(1, 1)
    out = [(line, (0, 0), (699, 0)), (line, (699, 0), (3, 0)), (open_map(1, 70), (0, 69), (0, 0)), (lone, (0, 0), (0, 0)), (lone, (0, 0), (1, 0))]
    out += [(open_map(w, h), a, b) for w, h in ((0, 0), (0, 3), (3, 0)) for a, b in (((0, 0), (0, 0)), ((0, 0), (1, 1)))]
    for n in (10, 50):                                          # the open benches
        out.append((open_map(n, n), (0, 0), (n - 1, n - 1)))
    out += [(maze(50, 4, 2), (0, 1), (49, 49)), (maze(50, 4, 2), (0, 0), (49, 49))]
    parted = open_map(50, 50)
    parted.fill_rect(25, 0, 25, 49, False)
    out.append((parted, (0, 0), (49, 49)))
    corner = of_rows(".#", "..")                                # a corner is not cut, on any side of it
    out += [(corner, a, b) for a, b in (((0, 0), (1, 1)), ((1, 1), (0, 0)))]
    out += [(of_rows(*rows), a, b) for rows in ((".#", "#."), ("#.", ".#")) for a in ((0, 0), (1, 0)) for b in ((1, 1), (0, 1))]
    for diagonal in (True, False):
        out.append((open_map(5, 4, diagonal), (4, 0), (0, 3)))
        road = of_rows("rrrrr", ".....", ".....", costs={"r": .1}, diagonal=diagonal)
        out += [(road, (0, 1), (4, 1)), (road, (4, 2), (0, 2))]
        wall = of_rows("..w..", "..w..", "..w..", costs={"w": INF}, diagonal=diagonal)      # a wall of cost, and cells inside it
        out += [(wall, (0, 0), (4, 2)), (wall, (2, 0), (4, 2)), (wall, (0, 0), (2, 1)), (wall, (2, 0), (2, 2)), (wall, (2, 1), (2, 1))]
    out.append((of_rows("...", "a#.", costs={"a": 3}), (0, 1), (2, 0)))                     # 1.1.0's two finds on the search from both ends
    out.append((of_rows("....#.", "..#...", "......", "#.##.."), (5, 0), (0, 1)))
    out.append((of_rows(".v.v.", costs={"v": 2e38}), (0, 0), (4, 0)))                       # past an f32, and as small as a cost gets
    out.append((of_rows("..d..", "..#..", "..#..", costs={"d": 2e7}), (0, 2), (4, 2)))
    out.append((of_rows("aba", "bab", "aba", costs={"a": EPSILON, "b": 3 * EPSILON}), (0, 0), (2, 2)))
    for k in range(190):
        g = ground(rng, PORT, rng.choice((4, 8, 11)), [c for c in COSTS if c != "any"])
        if k % 6 == 5:
            few = [M.f32(rng.uniform(.1, 10)) for _ in range(20)]
            g.set_cost_rect(0, 0, g.width, g.height, 1.0)
            for i in range(len(g.costs)):
                g.set_cost(*g.cell(i), rng.choice(few))
        out.append((g, some_cell(rng, g), some_cell(rng, g)))
    for _ in range(24):
        g = rooms(rng, rng.randint(12, 34), rng.randint(12, 34))
        out += [(g, some_cell(rng, g, 0), some_cell(rng, g, 0)) for _ in range(2)]
    return out


# ── rows ────────────────────────────────────────────────────────────────────────────────────────────────────────────

def searches(m, rng, found):
    far = [(LOW, LOW), (HIGH, HIGH), (LOW, HIGH), (HIGH, 0), (0, LOW), (10 ** 8, 7), (-1, 3)]
    weights = [w for w in WEIGHTS for _ in "ab"]                # each on two maps at least
    seen = set()
    for k, (g, a, b) in enumerate(found):
        told = map_tokens(g)
        for name in ("find_path", "find_path_fringe", "find_path_bidirectional", "find_path_partial"):
            m.row(f"NavGrid::{name}", "S", told + cells(a, b), [path_token(getattr(g, name)(a, b))])
        if k % 4 == 0:
            goal = far[k // 4 % len(far)]
            m.row("NavGrid::find_path_partial", "S", told + cells(a, goal), [path_token(g.find_path_partial(a, goal))])
        w = weights[k % len(weights)]
        m.row("NavGrid::find_path_weighted", "S", told + cells(a, b) + [G.h(w)], [path_token(g.find_path_weighted(a, b, w))])
        if tuple(told) not in seen:
            seen.add(tuple(told))
            ids = ",".join("-" if i is None else str(i) for i in g.connected_components())
            m.row("NavGrid::connected_components", "A", told, [G.s(ids)], "1.x joins infinite costs" if INF in g.costs else "")
    # Two ways tie but for the last bit of the estimate, which is the weight times (the distance times the least cost).
    fine = of_rows("bbbb", "bb#a", "aaba", costs={"a": .1, "b": .2})
    m.row("NavGrid::find_path_weighted", "S", map_tokens(fine) + cells((3, 0), (0, 2)) + [G.h(3.0)], [path_token(fine.find_path_weighted((3, 0), (0, 2), 3.0))])


def rectangles(m, rng, found):
    """`RectSearch::run`: its source, its target or None, its corners and whether it runs backwards; then the cells that are asked for.
    Whether it reached what it was to, and for each of those cells its cost and its path."""
    small = [f for f in found if 0 < f[0].width * f[0].height <= 400]
    for k in range(420):
        g, a, b = small[k % len(small)]
        w, h = g.width, g.height
        low = (rng.randint(-2, w // 2), rng.randint(-2, h // 2)) if k % 9 else (rng.randint(-3, w + 1), rng.randint(-3, h + 1))
        high = (low[0] + rng.choice((0, 2, 5, 9, 40)), low[1] + rng.choice((0, 2, 5, 9, 40))) if k % 17 else (low[0] - 1, low[1] + 2)
        inside = [(x, y) for x, y in g.rect(*low, *high) if g.walkable(x, y)]
        if inside and k % 5:
            a, b = rng.choice(inside), rng.choice(inside)
        target, back = None if k % 3 == 0 else b, k % 2 == 1
        if k % 23 == 0:
            low, high = (LOW, LOW), (HIGH, HIGH)
        s = model.RectSearch(g, a, target, low, high, back)
        asked = [b, a, *(rng.sample(inside, min(2, len(inside)))), (w, 0), (-1, h - 1)]
        out = [G.i(s.reached)]
        for c in asked:
            cost = s.cost_to(c)
            out += [G.NONE if cost is None else G.f(cost), path_token(s.path_to(c))]
        m.row("RectSearch::run", "S", map_tokens(g) + cells(a) + ([G.NONE, G.NONE] if target is None else cells(target)) + cells(low, high)
              + [G.i(back)] + cells(*asked), out)


def unit_map(rng, k):
    """Every cell costs 1 and steps may be diagonal: a few large walls, or closed cells here and there, or both."""
    w, h = (rng.randint(1, 9), rng.randint(1, 9)) if k % 2 else (rng.randint(8, 32), rng.randint(8, 32))
    g = open_map(w, h)
    if k % 3:
        for _ in range(rng.randint(1, 7)):
            x, y, a, b = rng.randrange(w), rng.randrange(h), rng.randint(0, w - 1), rng.randint(0, 2)
            g.fill_rect(x, y, x + (a if rng.random() < .5 else b), y + (b if rng.random() < .5 else a), rng.random() < .25)
    if k % 3 != 1:
        few = rng.choice((.04, .1, .2, .3))
        for i in range(w * h):
            if rng.random() < few:
                g.set_walkable(*g.cell(i), False)
    return g


def jumps(m, rng, found):
    from sweeps.grid import some_cell
    more = [(maze(50, 4, 2), (0, 1), (49, 49)), (open_map(60, 60), (0, 0), (59, 59)), (open_map(60, 60), (30, 59), (29, 0))]
    ring = of_rows(".....", ".###.", ".#.#.", ".###.", ".....")               # one closed ring, from each side of it
    more += [(ring, a, b) for a, b in (((0, 2), (4, 2)), ((4, 2), (0, 2)), ((2, 0), (2, 4)), ((2, 4), (2, 0)), ((2, 2), (0, 0)), ((0, 0), (2, 2)))]
    pillar = of_rows("...", ".#.", "...")                                        # a forced step to either side, each way along an edge
    more += [(pillar, a, b) for a in ((0, 0), (1, 0), (2, 0), (0, 1), (2, 1), (0, 2), (1, 2), (2, 2)) for b in ((0, 0), (2, 0), (1, 2), (2, 2), (2, 1))]
    for k in range(260):
        g = unit_map(rng, k)
        more += [(g, some_cell(rng, g, .02), some_cell(rng, g, .02)) for _ in range(2)]
    for g, a, b in found + more:
        m.row("NavGrid::find_path_jps", "S", map_tokens(g) + cells(a, b), [path_token(g.find_path_jps(a, b))])


def sights(m, rng):
    """`has_line_of_sight` from one cell to each of its map's, 1 or 0 for each, row by row; and to and from cells off the map."""
    from sweeps.grid import some_cell
    maps = [open_map(700, 1), open_map(1, 70), open_map(1, 1), of_rows(".#", "#."), of_rows("#.", ".#"), of_rows("...", ".#."), maze(20, 4, 2)]
    long = open_map(130, 40)
    for _ in range(90):
        long.set_walkable(rng.randrange(130), rng.randrange(40), False)
    maps += [long] * 4 + [unit_map(rng, k) for k in range(230)]
    for g in maps:
        a = some_cell(rng, g, 0)
        m.row("NavGrid::has_line_of_sight, every cell", "A", map_tokens(g) + cells(a),
              [G.s("".join(str(int(g.has_line_of_sight(a, g.cell(i)))) for i in range(g.width * g.height)))])
    g = of_rows("...", "...")
    for a, b in (((0, 0), (3, 1)), ((3, 1), (0, 0)), ((-1, 0), (2, 0)), ((0, 0), (0, 2)), ((0, -1), (0, 0)), ((LOW, LOW), (HIGH, HIGH)), ((3, 3), (3, 3))):
        m.row("NavGrid::has_line_of_sight", "A", map_tokens(g) + cells(a, b), [G.i(g.has_line_of_sight(a, b))])


def legs(m, rng, found):
    """`line_cost` between a cell and others, whatever lies between: what a leg of Theta* costs, before it is rounded."""
    maps = [g for g, _, _ in found if 1 < g.width * g.height <= 1200]
    for k in range(260):
        g = maps[k * 7 % len(maps)]
        n = g.width * g.height
        a = g.cell(rng.randrange(n))
        ends = [c for c in (g.cell(rng.randrange(n)) for _ in range(9)) if c != a][:6]
        if ends:
            m.row("NavGrid::line_cost", "S", map_tokens(g) + cells(a, *ends), [G.f(g._line_cost(a, b)) for b in ends])


def any_angles(m, rng, found):
    from sweeps.grid import some_cell
    more = [(maze(50, 4, 2), (0, 1), (49, 49)), (open_map(50, 50), (0, 0), (49, 49)), (open_map(40, 23), (39, 1), (3, 22))]
    for k in range(200):
        g = unit_map(rng, k)
        more.append((g, some_cell(rng, g, .02), some_cell(rng, g, .02)))
    for g, a, b in found + more:
        for name in ("find_path_theta", "find_path_lazy_theta"):
            m.row(f"NavGrid::{name}", "S", map_tokens(g) + cells(a, b), [path_token(getattr(g, name)(a, b))])


def one_legs(m, rng):
    """Goals in sight over ground as cheap as any: a leg along a row or a diagonal costs what the steps do, and it takes the leg, however
    either sum is rounded. Beside one dear cell in a corner, where every cell costs the same but not 1, and along rows of any costs."""
    maps = []
    for n, price, far in ((12, 1.0, (4, 5, 11)), (40, 1.0, (25, 27, 39)), (20, 3.0, (4, 13, 19)), (20, M.f32(.1), (7, 19))):
        g = open_map(n, n)
        g.set_cost_rect(0, 0, n - 1, n - 1, price)
        g.set_cost(n - 1, 0, 5.0)
        maps += [(g, (0, 0), (k, k)) for k in far] + [(g, (0, n - 1), (n - 2, n - 2)), (g, (n - 2, 1), (0, n - 1))]
    for k in range(24):
        n = rng.randint(9, 40)
        g = open_map(*((n, 1) if k % 2 else (1, n)))
        few = [M.f32(rng.uniform(.1, 10)) for _ in range(rng.choice((1, 4, 12)))]
        for i in range(n):
            g.set_cost(*g.cell(i), rng.choice(few))
        maps += [(g, g.cell(0), g.cell(n - 1)), (g, g.cell(n - 1), g.cell(rng.randrange(n - 1)))]
    # Closed cells beside the way: the goal is in sight, and the path is not always the leg to it. Then dear ground, where a cell is reached
    # from the one beside the leg's start, and what it cost says nothing of the leg.
    for rows, a, b in (((".....", "....#", ".....", "..#..", *5 * (".....",)), (0, 8), (2, 0)),
                       ((".#.......", *5 * (".........",), "....#....", *3 * (".........",), "....#...."), (4, 9), (6, 2)),
                       (("i#ii", ".#ii", "#i.."), (1, 2), (3, 0)), ((".#i.", "ii.i", "iiii", "i.ii"), (0, 3), (1, 1)),
                       (("bbee", "ebe#", ".beb"), (3, 0), (2, 2)), (("cc.", "..#", ".cc", "c##"), (2, 0), (2, 2))):
        maps.append((of_rows(*rows, costs={"b": 2.0, "c": 3.0, "e": 5.0, "i": 9.0}), a, b))
    for g, a, b in maps:
        for name in ("find_path_theta", "find_path_lazy_theta"):
            m.row(f"NavGrid::{name}", "S", map_tokens(g) + cells(a, b), [path_token(getattr(g, name)(a, b))])


def turned(rows, points, k):
    """A map as it is drawn, and cells of it, turned or mirrored in one of eight ways."""
    w, h = len(rows[0]), len(rows)
    if k & 1:
        rows, points = rows[::-1], [(x, h - 1 - y) for x, y in points]
    if k & 2:
        rows, points = [row[::-1] for row in rows], [(w - 1 - x, y) for x, y in points]
    if k & 4:
        rows, points = ["".join(column) for column in zip(*rows)], [(y, x) for x, y in points]
    return rows, points


def far_off(m, rng):
    """Partial paths to goals off the grid, on each side of it, near and as far as a cell can be, over costs that differ by some 10⁻⁷ or
    not at all: ones that vanish beside the estimate of so long a way."""
    more = []
    for k in range(8):                                          # the goal beyond each corner, and either way to that corner the dearer
        g, x, y = open_map(2, 2, False), k & 1, k >> 1 & 1
        g.set_cost(*((x, 1 - y) if k & 4 else (1 - x, y)), M.f32(1.0000004))
        more.append((g, (1 - x, 1 - y), ((LOW, HIGH)[x], (LOW, HIGH)[y])))
    for k in range(120):
        g = open_map(rng.randint(1, 7), rng.randint(1, 7), rng.random() < .5)
        few = [1.0] if k % 4 == 0 else [M.f32(1 + j * 2.0 ** -23) for j in range(rng.choice((2, 4, 9)))]
        for i in range(len(g.costs)):
            g.set_cost(*g.cell(i), rng.choice(few))
            g.set_walkable(*g.cell(i), rng.random() > (0, .2)[k % 3 == 0])
        off = rng.choice((1, 2, 5, 9, 10 ** 6, HIGH - 9, HIGH - 9))
        goal = [rng.choice((-off, n - 1 + off)) for n in (g.width, g.height)]
        if k % 5 < 2:                                           # beside the grid, and not past a corner of it
            goal[k % 5] = rng.randrange((g.width, g.height)[k % 5])
        elif k % 5 == 2:                                        # farther along one axis than along the other
            goal[k % 2] = rng.choice((-3, (g.width, g.height)[k % 2] + 4))
        more.append((g, g.cell(rng.randrange(len(g.costs))), tuple(goal)))
    for k in range(8):                                          # the goal past one side alone, each side twice
        for rows, a, goal in (((".a.", "..."), (0, 0), (1, HIGH)), (("...", "a.."), (0, 0), (1, HIGH)),   # one way there costs more
                              (("...a", "...."), (3, 1), (2, LOW + 2)),
                              ((".......", ".######", ".######", ".######"), (3, 0), (6, HIGH)),         # the nearest cell is not below it
                              (("a..", ".#."), (1, 0), (1, HIGH))):                                      # two are, and one is cheaper to reach
            rows, (a, goal) = turned(rows, (a, goal), k)
            more.append((of_rows(*rows, costs={"a": 1 + 2.0 ** -23}, diagonal="#" in "".join(rows)), a, goal))
    for g, a, goal in more:
        m.row("NavGrid::find_path_partial", "S", map_tokens(g) + cells(a, goal), [path_token(g.find_path_partial(a, goal))])


def flows(m, rng, found):
    """Each map with the goal it has, then with others: closed cells, cells off the map and cells of infinite cost among them."""
    from sweeps.grid import some_cell
    more = [(open_map(20, 20), (19, 19)), (open_map(50, 50), (49, 49)), (maze(50, 4, 2), (49, 49)), (open_map(5, 5), (2, 2)), (open_map(5, 5, False), (2, 2))]
    more += [(open_map(4, 4), c) for c in ((-1, 0), (0, -1), (4, 0), (0, 4), (LOW, LOW), (HIGH, HIGH))]
    road = of_rows("#####", "#.hh#", "#...#", "#####", costs={"h": 9}, diagonal=False)
    more += [(road, (x, y)) for x in range(5) for y in range(4)]
    more += [(unit_map(rng, k), None) for k in range(120)]
    for g, goal in [(g, b) for g, _, b in found] + more + [(g, None) for g, _, _ in found if INF in g.costs]:
        goal = goal or some_cell(rng, g, .04)
        field = "".join(str((dy + 1) * 3 + dx + 1) for dx, dy in g.flow_field(goal))
        m.row("NavGrid::flow_field", "S", map_tokens(g) + cells(goal), [G.s(field)])


def emit():
    m = G.Module("grid_search")
    rng = random.Random(1968)
    found = cases(rng)
    searches(m, rng, found)
    rectangles(m, rng, found)
    jumps(m, random.Random(2011), found)
    rng = random.Random(2010)
    sights(m, rng)
    legs(m, rng, found)
    any_angles(m, rng, found)
    one_legs(m, random.Random(2013))
    far_off(m, random.Random(2014))
    flows(m, random.Random(2012), found)
    return m
