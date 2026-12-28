"""The golden module `dstar`: D* Lite (dstar.rs), a search that is kept while its grid changes and its start moves.

The values are the model's (model/dstar.py), which `sweep.py --only grid/` holds to the truth: `replans`, `lazy_replans`, `fine_costs`,
`doors`, `far_changes`, `cheap_spells`, `arrivals` and `long_walks`. A row is a map as `grid_search` writes it, the start and the goal, and then what is done, each a name and its
arguments: `open` and `cost` change a cell and tell the search, `rect_cost` a row of them, `diagonal` changes the grid's own mind about diagonal steps and nothing
else, `start` moves the start, `full` and `lazy` compute, `flip` opens a cell or closes it some number of times and computes lazily after each, `step` and `path` ask.

`full` and `lazy` answer with the cost of the way from the start, or None, how many entries the queue has left, and whether the search has
given up: so what it did is pinned and not only what came of it. A step is a cell or None.
"""
import random

import golden as G
import mpfr_ref as M
from model.dstar import DStarLite
from model.rules import EPSILON, F32_MAX

from .grid_search import INF, cases, cells, map_tokens, maze, of_rows, open_map, path_token

MOST = 124                                                      # tokens a side: tests/parity_core.cyr has room for 128


def told(s, lazy):
    s.compute_path(lazy)
    g = s.g[s.start]
    return [G.NONE if g == INF else G.f(g), G.v(0 if s.absorbed else len(s.heap)), G.i(s.absorbed)]


def opened(s, x, y, on):
    s.grid.set_walkable(x, y, bool(on))
    s.update_cell((x, y))


def priced(s, x, y, cost):
    s.grid.set_cost(x, y, cost)
    s.update_cell((x, y))


def row_priced(s, y, x0, x1, cost):
    """Every cell first, and then the search is told: it sees the last grid each time, as 1.1.0's documentation allows."""
    for x in range(x0, x1 + 1):
        s.grid.set_cost(x, y, cost)
    for x in range(x0, x1 + 1):
        s.update_cell((x, y))


def flipped(s, x, y, times):
    for _ in range(times):
        opened(s, x, y, not s.grid.walkable(x, y))
        s.compute_path(True)


def turned(s, on):
    s.grid.allow_diagonal = bool(on)


def step_token(cell):
    return [G.NONE] if cell is None else cells(cell)


ACTS = {
    "open": ("iii", opened), "cost": ("iih", priced), "rect_cost": ("iiih", row_priced), "diagonal": ("i", turned), "flip": ("iii", flipped),
    "start": ("ii", lambda s, x, y: s.set_start((x, y))), "full": ("", lambda s: told(s, False)), "lazy": ("", lambda s: told(s, True)),
    "step": ("", lambda s: step_token(s.next_step())), "path": ("", lambda s: [path_token(s.path())]),
}


class Script:
    """What is done with one search, written down as it is done, so that a later act can follow from an earlier answer."""

    def __init__(self, g, a, b):
        self.told, self.out = map_tokens(g) + cells(a, b), []
        self.search, self.goal = DStarLite(g, a, b), b

    def act(self, name, *args):
        kinds, do = ACTS[name]
        tokens = [G.s(name), *(G.h(a) if k == "h" else G.i(a) for k, a in zip(kinds, args, strict=True))]
        assert len(self.told) + len(tokens) <= 128 and len(self.out) <= 120
        self.told += tokens
        self.out += do(self.search, *args) or []
        return self

    def acts(self, *script):
        for name, *args in script:
            self.act(name, *args)
        return self

    def full(self):
        return len(self.told) > MOST - 20

    def row(self, m, note="", capped=False):
        assert self.search.capped == capped
        m.row("DStarLite", "T", self.told, self.out, note)


BOTH = (("full",), ("path",), ("step",))


def fixed(m):
    """What 1.1.0's tests and documentation say, the audit's maps, and each branch from both sides."""
    ten = lambda: open_map(10, 10)  # noqa: E731
    walls = [("open", 5, y, 0) for y in range(1, 10)]
    for g, a, b, script in (
            (ten(), (0, 0), (9, 9), [*BOTH, ("open", 5, 5, 0), *BOTH, ("open", 5, 5, 1), *BOTH]),
            (ten(), (0, 0), (9, 9), [*BOTH, *walls, *BOTH, ("open", 5, 0, 0), *BOTH, ("open", 5, 9, 1), *BOTH]),
            (ten(), (5, 5), (5, 5), [*BOTH, ("open", 5, 5, 0), *BOTH, ("open", 5, 5, 1), ("lazy",), ("step",), ("path",)]),
            (ten(), (0, 0), (9, 9), [("step",), ("path",), ("full",), ("start", 2, 2), ("path",), ("step",), *BOTH, ("start", -1, 0), ("start", 10, 0), ("start", 0, 10), *BOTH]),
            (of_rows(".....#...."), (0, 0), (9, 0), [*BOTH, ("open", 5, 0, 1), *BOTH, ("open", 0, 0, 0), *BOTH, ("open", 0, 0, 1), ("open", 9, 0, 0), *BOTH, ("open", 9, 0, 1), *BOTH]),
            (open_map(1, 1), (0, 0), (0, 0), [("path",), ("step",), *BOTH]), (open_map(300, 1), (0, 0), (299, 0), [*BOTH, ("cost", 7, 0, 3.0), ("lazy",), ("step",), ("path",)]),
            (open_map(5, 3, False), (0, 1), (4, 1), [("lazy",), ("path",), ("rect_cost", 0, 0, 4, M.f32(.1)), ("lazy",), ("path",), ("step",), *BOTH]),
            (of_rows("rrrr.", ".....", ".....", costs={"r": .1}, diagonal=False), (0, 1), (4, 1), [("lazy",), ("path",), ("step",)]),
            (of_rows("#..#.", "..#..", ".....", ".....", "##..."), (0, 1), (4, 4), [("lazy",), ("start", 1, 2), ("open", 4, 3, 0), ("lazy",), ("step",), ("path",)]),
            (of_rows("..w..", "..w..", "..w..", costs={"w": INF}), (0, 0), (4, 2), [*BOTH, ("cost", 2, 1, 5.0), *BOTH, ("cost", 2, 1, INF), *BOTH, ("start", 2, 1), *BOTH]),
            (of_rows(".v.v.", costs={"v": 2e38}), (0, 0), (4, 0), [*BOTH, ("cost", 1, 0, 1.0), ("cost", 3, 0, 1.0), *BOTH]),
            (of_rows("..d..", "..#..", "..#..", costs={"d": 2e7}), (0, 2), (4, 2), [*BOTH, ("cost", 2, 0, 2.0), *BOTH]),
            (of_rows("aba", "bab", "aba", costs={"a": EPSILON, "b": 3 * EPSILON}), (0, 0), (2, 2), [*BOTH, ("cost", 1, 1, 2 * EPSILON), *BOTH]),
            (maze(20, 4, 2), (0, 1), (19, 19), [("lazy",), ("step",), *BOTH, ("open", 18, 0, 0), ("open", 19, 2, 1), *BOTH])):
        Script(g, a, b).acts(*script).row(m)
    for w, h in ((1, 9), (9, 1), (2, 2)):                       # the edges of a map, on every side
        for d in (True, False):
            Script(open_map(w, h, d), (0, 0), (w - 1, h - 1)).acts(*BOTH, ("start", w - 1, h - 1), *BOTH, ("open", w // 2, h // 2, 0), *BOTH).row(m)
    for d in (True, False):                                     # the grid's mind changes, and the search's does not
        Script(open_map(6, 6, d), (0, 0), (5, 5)).acts(("diagonal", int(not d)), *BOTH, ("open", 2, 2, 0), *BOTH).row(m, "1.x keeps the steps of `new` too")


def given_up(m):
    """Costs so far apart that a step adds nothing to a sum: the search says so, and the grid's A* answers (E14)."""
    for cost in (F32_MAX, 1e30, 2.0 ** 54, 2.0 ** 52, 1e12):
        for d in (True, False):
            g = of_rows("..#....", "..d....", "..#....", "..#....", costs={"d": cost}, diagonal=d)
            s = Script(g, (0, 3), (6, 0)).acts(*BOTH, ("diagonal", int(not d)), ("path",), ("step",), ("start", 1, 1), ("lazy",), ("step",))
            s.acts(("open", 3, 1, 0), *BOTH, ("open", 3, 1, 1), ("cost", 2, 1, 1.0), *BOTH, ("start", 6, 0), *BOTH, ("open", 6, 0, 0), ("path",), ("step",))
            s.row(m, "1.x loops, or finds none")
    # It is told of the door by a change, and not by a search.
    Script(of_rows("..#..", ".....", "..#.."), (0, 0), (4, 2)).acts(*BOTH, ("cost", 2, 1, M.f32(1e30)), *BOTH).row(m)


def doors(m, rng):
    """Doors in a wall that shut and open again, on maps where the cells that then lose their way to the goal are many: each is settled once
    or twice, and the search never gives up. Ground of one cost, and ground where a tenth of the cells and the doors, or the goal, cost far
    more. A goal past 2⁴¹ times the cheapest step is one too many: rounding turns the order of the keys there."""
    for k in range(16):
        side, dear = (32, 40, 48, 64)[k % 4], (1.0, 1.0, 1e9, 1e12)[k // 4]
        g, wall = open_map(side, side, k != 5), rng.randint(side // 4, 3 * side // 4)
        for i in range(len(g.open)):
            g.set_cost(*g.cell(i), M.f32(dear) if dear > 1 and rng.random() < .1 else 1.0)
        g.fill_rect(wall, 0, wall, side - 1, False)
        ways = [(wall, rng.randrange(side)) for _ in range(2 if k % 5 == 4 else 1)]
        for c in ways:
            g.set_walkable(*c, True)
            g.set_cost(*c, M.f32(dear))
        a, b = (rng.randrange(wall), rng.randrange(side)), (rng.randrange(wall + 1, side), rng.randrange(side))
        way = "lazy" if k % 3 == 1 else "full"
        s = Script(g, a, b).acts((way,), ("path",))
        for on in (0, 1):
            s.acts(*(("open", *c, on) for c in ways[:1 if on == 0 and k % 2 else 2]), (way,), ("step",), ("path",))
        assert not s.search.absorbed
        s.row(m)
    # The sums over .949827 round down the most just before the limit, and those over .51 just past it, where the search comes to its cap.
    for low, times in ((.949827, 2e12), (.51, 2e12), (.51, 5e12)):
        g = open_map(40, 40)
        for i in range(len(g.open)):
            g.set_cost(*g.cell(i), M.f32(low))
        g.fill_rect(20, 0, 20, 39, False)
        g.set_walkable(20, 11, True)
        g.set_cost(33, 30, M.f32(low * times))
        s = Script(g, (4, 25), (33, 30)).acts(("full",), ("path",), ("open", 20, 11, 0), ("full",), ("step",), ("open", 20, 11, 1), ("full",), ("step",), ("path",))
        assert s.search.absorbed == (times > 4e12)
        s.row(m, capped=times > 4e12)


def far_changes(m):
    """Cells that open and close where an agent does not come, time after time, with an early stop after each: what waits in the queue stays
    within two entries a cell and some, and the search goes on as if nothing had been left out of it."""
    for g, a, b, far, times in ((open_map(24, 5), (1, 2), (4, 2), (20, 2), 400), (open_map(9, 9), (0, 0), (2, 0), (7, 7), 251), (open_map(30, 1), (3, 0), (0, 0), (20, 0), 200),
                                (open_map(8, 8, False), (3, 3), (3, 1), (7, 6), 500), (of_rows("abcb..b", "....a.c", "cbab...", ".aa...b", costs={"a": .5, "b": 2.0, "c": 7.0}), (0, 1), (0, 0), (5, 2), 260)):
        s = Script(g, a, b).acts(("full",), ("flip", *far, times), ("lazy",), ("path",), ("flip", *far, 7), ("lazy",), ("start", *far), ("lazy",), ("path",))
        s.acts(("start", *a), ("flip", *far, times), ("lazy",), ("step",), *BOTH).row(m, "1.x keeps every entry")
    for a, b, corner, beside, far in (((8, 8), (6, 8), (0, 0), ((0, 1), (1, 0)), (3, 3)), ((0, 0), (2, 0), (8, 8), ((8, 7), (7, 8)), (5, 5))):
        s = Script(open_map(9, 9), a, b).acts(("full",), *(("open", *c, 0) for c in beside), ("lazy",), ("flip", *far, 251), ("lazy",))
        s.acts(("start", *corner), ("lazy",), ("step",), *BOTH).row(m, "the first cell and the last are among those that wait")


def cheap_spells(m, rng):
    """Ground that is cheaper than all other for a while, and then costs again what it did. How many entries an early stop leaves tells how far it
    has gone, and by which least cost; and a queue that is made anew at the next fall loses those of settled cells."""
    ask, low, note = (("lazy",), ("step",), ("path",)), M.f32(.1), "1.x keeps the least cost it has seen"
    wall = [[("open", 20, y, on) for y in range(17, 23)] for on in (0, 1)]
    for d in (True, False):                                     # while the search is in use, and once more
        s = Script(open_map(40, 40, d), (16, 20), (24, 20)).acts(("lazy",), ("cost", 3, 3, .5), ("lazy",), ("cost", 3, 3, 1.0), ("lazy",), *wall[0], *ask)
        s.acts(("cost", 3, 3, low), ("lazy",), ("cost", 3, 3, 1.0), *wall[1], *ask).row(m, note)
    for price in (.5, 0.0):                                     # when it is made, on ground that is cheap to its end otherwise
        g = open_map(48, 32)
        g.set_cost(45, 2, price)
        Script(g, (20, 9), (27, 25)).acts(("cost", 45, 2, 1.0), *ask, *(("open", x, 17, 0) for x in range(20, 28)), *ask, *BOTH).row(m, note)
    # A road that cheapens the way itself, under an agent on its way.
    Script(open_map(32, 24), (6, 12), (25, 12)).acts(("lazy",), ("rect_cost", 5, 0, 31, low), *ask, ("start", 9, 9), ("lazy",), ("rect_cost", 5, 0, 31, 1.0), *ask,
                                                     ("start", 12, 12), ("open", 16, 12, 0), ("open", 16, 11, 0), ("open", 16, 13, 0), *ask).row(m, note)
    # A closed cell that is cheap takes nothing out of order, so the queue is empty when its cost has risen. The next fall finds entries of the far cell, made since.
    for way in ("lazy", "full"):
        s = Script(open_map(24, 9), (1, 4), (5, 4)).acts(("open", 12, 0, 0), ("cost", 12, 0, .5), ("full",), ("cost", 12, 0, 1.0), (way,))
        s.acts(("flip", 22, 4, 8), ("lazy",), ("cost", 12, 0, .5), *ask, ("open", 3, 4, 0), *ask, ("start", 22, 8), *BOTH).row(m, note)
    # Cheap ground comes and goes where the start stays settled: nothing is looked for then, and nothing made anew.
    s = Script(open_map(24, 9), (1, 4), (5, 4)).acts(("full",), ("flip", 22, 4, 8), ("cost", 22, 0, .75), ("lazy",), ("cost", 22, 0, 1.0), ("lazy",), ("flip", 20, 2, 6))
    s.acts(("cost", 22, 0, .75), ("lazy",), ("cost", 22, 0, 1.0), ("open", 3, 4, 0), *ask).row(m, note)
    for k in range(24):
        side = rng.choice((12, 20, 30))
        g, dear = open_map(side, side, k % 4 != 3), M.f32(rng.choice((1.0, 1.0, 3.0)))
        for i in range(len(g.open)):
            g.set_walkable(*g.cell(i), rng.random() >= .1)
            g.set_cost(*g.cell(i), dear if rng.random() < .3 else 1.0)
        a, b, c = ((rng.randrange(side), rng.randrange(side)) for _ in range(3))
        g.set_walkable(*b, True)
        s, usual = Script(g, a, b).acts(("lazy",)), g.cost(*c)
        while not s.full():
            s.act("cost", *c, usual if g.cost(*c) < 1 else M.f32(rng.choice((.5, .9, .01))))
            for _ in range(rng.choice((0, 1, 2))):
                way = s.search.path() or ()
                at = rng.choice(way[1:-1]) if len(way) > 2 else (rng.randrange(side), rng.randrange(side))
                s.act("open", *at, int(not g.walkable(*at)))
            if rng.random() < .3:
                s.act("start", *(s.search.next_step() or a))
            s.act("full" if rng.random() < .1 else "lazy").act("step")
        s.act("path").row(m, note)


def walks(m, rng, found):
    """An agent on its way, a step at a time or in leaps, while cells near its path open, close and change their cost."""
    from sweeps.grid import some_cell
    small = [(g, a, b) for g, a, b in found if 0 < g.width * g.height <= 400 and g.index(*a) is not None and g.index(*b) is not None]
    for k in range(420):
        g, a, b = small[k * 5 % len(small)]
        s = Script(copied(g), a, b)
        g, ways = s.search.grid, ("full", "lazy") if k % 3 == 0 else ("lazy",) if k % 3 == 1 else ("full",)
        few = [c for c in g.costs[:4]] + [1.0, .25, 3.0, INF if k % 5 == 0 else 2.0]
        while not s.full():
            s.act(rng.choice(ways)).act("step")
            to = s.search.next_step()
            if rng.random() < .5:
                s.act("path")
            if to and rng.random() < .7:
                s.act("start", *to)
            elif rng.random() < .3:
                s.act("start", *some_cell(rng, g, .05))
            way = s.search.path() or ()
            for _ in range(rng.choice((0, 1, 1, 2, 3))):
                c = rng.choice(way[1:-1]) if len(way) > 2 and rng.random() < .6 else some_cell(rng, g, .05)
                if s.full():
                    break
                s.act(*(("open", *c, int(not g.walkable(*c))) if rng.random() < .55 else ("cost", *c, M.f32(rng.choice(few)))))
        s.act("full").act("path").row(m)


def copied(g):
    out = open_map(g.width, g.height, g.allow_diagonal)
    out.open = list(g.open)
    for i, c in enumerate(g.costs):
        out.set_cost(*g.cell(i), c)
    return out


def emit():
    m = G.Module("dstar")
    fixed(m)
    given_up(m)
    doors(m, random.Random(1974))
    far_changes(m)
    cheap_spells(m, random.Random(1984))
    rng = random.Random(2002)
    walks(m, rng, cases(random.Random(1959)))
    return m
