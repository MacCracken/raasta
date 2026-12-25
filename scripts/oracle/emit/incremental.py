"""The golden module `incremental`: a search that is spread over frames (incremental.rs), and the JSON of its status.

The values are the model's (model/paths.py), which `sweep.py --only grid/shared_frames` holds to the truth. A row is a map as `grid_search`
writes it, the start and the goal, and then what is done, each a name and its arguments: `open`, `cost` and `diagonal` change the map,
`step` goes on with a budget, `over` does so over an open map of other sides, and `path` and `result` ask, the last for the map with
another cell size. An end that is closed or off the map gives None, and nothing is done.

`step` and `over` answer with the status, how many cells were expanded so far, and how many entries the open list has: so what a budget is
spent on is pinned and not only what comes of it. A result is its status, its length and its points.
"""
import random

import golden as G
import mpfr_ref as M
from model import grid as model
from model.paths import IncrementalGridPath

from . import json as JSON
from .dstar import copied
from .grid_search import INF, cases, cells, map_tokens, maze, of_rows, open_map, path_token

MOST = 124                                                      # tokens a side: tests/parity_core.cyr has room for 128
VARIANTS = {"in progress": "InProgress", "found": "Found", "not found": "NotFound"}


def stands(q):
    return [G.e("IncrementalStatus", VARIANTS[q.status]), G.v(q.expanded), G.v(len(q.search.heap))]


def step(q, g, budget):
    q.step(g, budget)
    return stands(q)


def result(q, g, size):
    other = model.NavGrid(g.width, g.height, size)
    status, points, length = q.to_path_result(other)
    return [G.e("PathStatus", status), G.h(length), G.v(len(points)), *(G.h(c) for p in points for c in p)]


ACTS = {
    "open": ("iii", lambda q, g, x, y, on: g.set_walkable(x, y, bool(on))), "cost": ("iih", lambda q, g, *a: g.set_cost(*a)),
    "diagonal": ("i", lambda q, g, on: setattr(g, "allow_diagonal", bool(on))), "step": ("i", step),
    "over": ("iii", lambda q, g, n, w, h: step(q, model.NavGrid(w, h), n)), "path": ("", lambda q, g: [path_token(q.path())]), "result": ("h", result),
}


class Script:
    """What is done with one record, written down as it is done, so that a later act can follow from an earlier answer."""
    name, acts_of = "IncrementalGridPath", ACTS

    def __init__(self, g, a, b):
        self.grid, self.told, self.out = g, map_tokens(g) + cells(a, b), []
        self.record = IncrementalGridPath(g, a, b) if g.walkable(*a) and g.walkable(*b) else None
        if self.record is None:
            self.out.append(G.NONE)

    def act(self, name, *args):
        kinds, do = self.acts_of[name]
        tokens = [G.s(name), *(G.h(a) if k == "h" else G.i(a) for k, a in zip(kinds, args, strict=True))]
        self.told += tokens
        self.out += do(self.record, self.grid, *args) or []
        assert len(self.told) <= 128 and len(self.out) <= 128
        return self

    def acts(self, *script):
        for name, *args in script:
            self.act(name, *args)
        return self

    def full(self, room=16):
        return max(len(self.told), len(self.out)) > MOST - room

    def row(self, m, note=""):
        m.row(self.name, "T", self.told, self.out, note)


ASK = (("path",), ("result", 1.0))


def fixed(m):
    """What 1.1.0's tests say, each branch from both sides, and what a change of the map does to a search that is under way."""
    ten = lambda: open_map(10, 10)  # noqa: E731
    parted, dents, lane = ten(), open_map(15, 15), lambda: of_rows(".....", ".###.", ".....")  # noqa: E731
    parted.fill_rect(5, 0, 5, 9, False)
    dents.fill_rect(5, 3, 5, 5, False)
    road = of_rows("rrrrr", ".....", ".....", costs={"r": .1}, diagonal=False)
    third = M.f32(.3)
    for g, a, b, script in (
            (ten(), (0, 0), (9, 9), [("step", 0), ("path",), ("step", 5), *ASK, ("step", 1000), *ASK, ("step", 0), ("step", 7), ("result", third)]),
            (ten(), (0, 0), (9, 9), [("step", 9), ("step", 1), ("path",)]), (ten(), (0, 0), (9, 9), [("step", 2 ** 32 - 1), ("path",)]),
            (open_map(20, 20), (0, 0), (19, 19), [("step", 10)] * 12 + [("path",)]), (open_map(50, 50), (0, 0), (49, 49), [("step", 1), ("result", 1.0)]),
            (parted, (0, 0), (9, 9), [("step", 49), ("step", 1), *ASK]), (parted, (0, 0), (9, 9), [("step", 50), ("step", 1), *ASK]), (parted, (0, 0), (9, 9), [("step", 10000), *ASK]),
            (ten(), (5, 5), (5, 5), [("step", 1), *ASK]), (ten(), (5, 5), (5, 5), [("open", 5, 5, 0), ("step", 1), *ASK]), (dents, (0, 0), (14, 14), [("step", 10 ** 5), *ASK]),
            (road, (0, 1), (4, 1), [("step", 1000), *ASK]), (open_map(1, 1), (0, 0), (0, 0), [("result", 2.0), ("step", 1), ("result", 2.0)]),
            # over other sides, by the width, the height and the number of cells; and what has ended stays
            (open_map(2, 1), (0, 0), (1, 0), [("over", 10, 2, 2), ("path",), ("step", 10)]), (open_map(2, 3), (0, 0), (1, 2), [("over", 10, 3, 2), ("step", 5)]),
            (open_map(2, 3), (0, 0), (1, 2), [("over", 10, 2, 4), ("path",)]), (open_map(2, 3), (0, 0), (1, 2), [("over", 0, 9, 9), ("step", 1), ("over", 10, 2, 3), ("path",)]),
            (open_map(2, 3), (0, 0), (1, 2), [("step", 99), ("over", 10, 9, 9), ("path",), ("result", 1.0)]),
            # the way closes behind the search: at its start, in the middle, at its end, by a corner, by a cost, by the steps that are allowed
            (lane(), (0, 1), (4, 1), [("step", 6), ("open", 2, 0, 0), ("step", 1000), *ASK]), (lane(), (0, 1), (4, 1), [("step", 6), ("open", 0, 1, 0), ("step", 1000), *ASK]),
            (lane(), (0, 1), (4, 1), [("step", 6), ("open", 4, 1, 0), ("step", 1000), *ASK]), (lane(), (0, 1), (4, 1), [("step", 9), ("open", 0, 1, 0), ("open", 0, 1, 1), ("step", 1), ("step", 99), ("path",)]),
            (lane(), (0, 1), (4, 1), [("step", 6), ("cost", 2, 0, INF), ("step", 1000), *ASK]), (lane(), (0, 1), (4, 1), [("step", 6), ("cost", 0, 1, INF), ("step", 1000), ("path",)]),
            (lane(), (0, 1), (4, 1), [("step", 6), ("cost", 2, 0, 9.0), ("step", 1000), ("path",)]), (lane(), (0, 1), (4, 1), [("step", 6), ("open", 2, 0, 0), ("open", 2, 2, 0), ("step", 1000), ("path",)]),
            (open_map(6, 6), (0, 0), (5, 5), [("step", 4), ("open", 1, 2, 0), ("step", 1000), ("path",)]), (open_map(6, 6), (0, 0), (5, 5), [("step", 4), ("open", 2, 1, 0), ("step", 1000), ("path",)]),
            (open_map(6, 6), (0, 0), (5, 5), [("step", 4), ("diagonal", 0), ("step", 2), ("step", 1000), ("path",)]), (open_map(6, 6), (5, 5), (0, 0), [("step", 4), ("diagonal", 0), ("step", 9), ("step", 1000), ("path",)]),
            (open_map(6, 6), (0, 5), (5, 0), [("step", 4), ("open", 2, 3, 0), ("step", 3), ("step", 3), ("step", 1000), ("path",)]),
            # it closes after the path is found: the answer stays
            (ten(), (0, 0), (9, 9), [("step", 1000), ("open", 4, 4, 0), ("step", 9), ("path",), ("result", .5)]),
            # what costs 2·10³⁸ or the least there is
            (of_rows(".v.v.", costs={"v": 2e38}), (0, 0), (4, 0), [("step", 2), ("step", 99), ("path",)]), (of_rows("..w..", "..w..", costs={"w": INF}), (0, 0), (4, 1), [("step", 3), ("step", 99), ("path",)])):
        Script(copied(g), a, b).acts(*script).row(m)
    shut = ten()
    shut.set_walkable(0, 0, False)
    for g, a, b in ((shut, (0, 0), (9, 9)), (shut, (9, 9), (0, 0)), (ten(), (-1, 0), (3, 3)), (ten(), (3, 3), (3, 10)), (ten(), (10, 0), (0, 0)), (open_map(0, 0), (0, 0), (0, 0))):
        Script(g, a, b).row(m)


def frames(m, rng, found):
    """Searches of every kind of map, a few cells at a time, while cells open, close and change their cost: near the way there is, and behind the search."""
    from sweeps.grid import some_cell
    small = [(g, a, b) for g, a, b in found if g.width * g.height <= 400 and g.walkable(*a) and g.walkable(*b)]
    for k in range(320):
        g, a, b = small[k * 7 % len(small)]
        s = Script(copied(g), a, b)
        g, q, sure = s.grid, s.record, k % 4 == 0                       # one in four stays as it is
        few = [*g.costs[:4], 1.0, .25, 3.0, INF]
        while not s.full(22) and q.status == "in progress":
            s.act("step", rng.choice((0, 1, 2, 3, 5, 8, 20, 60)) if not s.full(40) else 10 ** 6)
            for _ in range(0 if sure else rng.choice((0, 0, 1, 2))):
                behind = [g.cell(i) for i, c in enumerate(q.search.closed) if c]
                way = g.find_path(a, b) or behind
                c = rng.choice(way or [a]) if rng.random() < .5 else rng.choice(behind or [a]) if rng.random() < .6 else some_cell(rng, g)
                if rng.random() < .1:
                    s.act("diagonal", int(not g.allow_diagonal))
                elif rng.random() < .6:
                    s.act("open", *c, int(not g.walkable(*c)))
                else:
                    s.act("cost", *c, M.f32(rng.choice(few)))
        s.act("path").row(m)


def emit():
    m = G.Module("incremental")
    fixed(m)
    frames(m, random.Random(2009), cases(random.Random(1968)))
    rng, docs = random.Random(77), JSON.enum_docs("IncrementalStatus")
    for doc in docs + JSON.mutations(docs, rng, 60):
        JSON.read_row(m, "IncrementalStatus", doc)
    return m
