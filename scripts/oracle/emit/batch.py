"""The golden module `batch`: path requests that wait their turn and share a budget (batch.rs), and the JSON of a queued one.

The values are the model's (model/paths.py), which `sweep.py --only grid/requests` holds to the truth. A row is a map as `grid_search` writes
it, how many requests may be active, or None for a batcher of `new`, the id of the first request, and then what is done, each a name and
its arguments: `open`, `cost` and `diagonal` change the map, `ask` makes a request, `cancel` and `clear` forget them, and `frame` spends a budget.

`ask` answers with the id, or None. `frame` answers with how many requests it completes, for each the id, the status, the length and the path's cells
as a text or None, and then with those that are left: the active ones in order, each `id:cells expanded`, and the ids of those that wait.
"""
import random

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model.paths import PathBatcher, path_length

from . import json as JSON
from .dstar import copied
from .grid_search import INF, cases, map_tokens, of_rows, open_map, path_token
from .incremental import ACTS as CHANGES, Script

LAST = 2 ** 32 - 1


def ask(b, g, *args):
    *ends, priority = args
    name = b.enqueue(tuple(ends[:2]), tuple(ends[2:]), priority, g)
    return [G.NONE if name is None else G.i(name)]


def frame(b, g, budget):
    done = b.process(g, budget)
    out = [G.v(len(done))]
    for name, path in done:
        points = [g.grid_to_world(c) for c in path or ()]
        out += [G.i(name), G.e("PathStatus", "Found" if path else "NotFound"), G.h(path_length(points)), path_token(path)]
    return out + [G.s(",".join(f"{name}:{q.expanded}" for _, name, q in b.active)), G.s(",".join(str(name) for _, name, *_ in b.queued))]


ACTS = {
    **{k: CHANGES[k] for k in ("open", "cost", "diagonal")}, "ask": ("iiiii", ask), "cancel": ("i", lambda b, g, name: [G.i(b.cancel(name))]),
    "clear": ("", lambda b, g: b.clear()), "frame": ("i", frame),
}


class Batch(Script):
    name, acts_of = "PathBatcher", ACTS

    def __init__(self, g, most=None, first=0):
        self.grid, self.out = g, []
        self.told = map_tokens(g) + [G.NONE if most is None else G.i(most), G.i(first)]
        self.record = PathBatcher(*(() if most is None else (most,)), next_id=first)


def fixed(m):
    """What 1.1.0's tests say, the order of requests and shares, and each branch from both sides."""
    ten, line = lambda: open_map(10, 10), lambda: open_map(8, 1)  # noqa: E731
    parted = ten()
    parted.fill_rect(5, 0, 5, 9, False)
    fan = [("ask", 0, 0, 9, i, i) for i in range(5)]
    even = [("ask", 0, 0, 7, 0, 3) for _ in range(6)]
    for g, most, first, script in (
            (open_map(20, 20), None, 0, [("ask", 0, 0, 19, 19, 0), ("frame", 10000), ("frame", 1)]), (ten(), 1, 0, [("ask", 0, 0, 9, 0, 10), ("ask", 0, 0, 0, 9, 0), ("frame", 10000), ("frame", 10000)]),
            (open_map(50, 50), None, 0, [("ask", 0, 0, 49, 49, 0)] + [("frame", 10)] * 6), (ten(), None, 0, [("ask", 0, 0, 9, 9, 0), ("cancel", 0), ("cancel", 0), ("cancel", 1), ("frame", 9)]),
            (parted, None, 0, [("ask", 0, 0, 9, 9, 0), ("frame", 10 ** 5)]), (ten(), None, 0, [*fan, ("frame", 1000), ("frame", 1000)]), (ten(), None, 0, [*fan, *[("frame", 11)] * 7]),
            (ten(), None, 0, [("ask", 0, 0, 9, 9, 0), ("ask", 1, 1, 8, 8, 1), ("clear",), ("frame", 50), ("ask", 0, 0, 1, 0, 0), ("frame", 50)]),
            (ten(), 1, 0, [("ask", 0, 0, 9, 9, 0), ("frame", 3), ("ask", 1, 1, 8, 8, 0), ("clear",), ("frame", 3), ("ask", 1, 1, 8, 8, 0), ("frame", 99)]),
            (open_map(50, 50), 2, 0, [("ask", 0, 0, 49, i, i) for i in range(5)] + [("frame", 1)]), (ten(), None, 0, [("ask", 0, 0, 9, 9, 0), ("open", 9, 9, 0), ("frame", 1000)]),
            (ten(), 1, 0, [("ask", 0, 0, 9, 0, 0), ("ask", 0, 9, 9, 9, 1), ("open", 0, 9, 0), ("frame", 1000), ("frame", 1000)]),
            (ten(), None, LAST, [("ask", 0, 0, 3, 3, 0), ("ask", 0, 0, 3, 0, 0), ("ask", 0, 0, 0, 3, 0), ("frame", 0), ("frame", 9)]),
            # first come, first served, over the end of the ids too; and one that is more urgent goes first, but does not push out one that is active
            (line(), 1, 0, [*even, *[("frame", 9)] * 6]), (line(), 1, LAST - 2, [*even, *[("frame", 9)] * 6]), (line(), 2, 5, [*even, ("ask", 0, 0, 7, 0, 2), ("frame", 4), ("ask", 7, 0, 0, 0, 1), *[("frame", 40)] * 4]),
            (line(), 0, 0, [("ask", 0, 0, 7, 0, 1), ("ask", 7, 0, 0, 0, 1), ("frame", 3), ("frame", 9)]), (line(), 1000, 0, [*even, ("frame", 5), ("frame", 6), ("frame", 7), ("frame", 80)]),
            (line(), None, 0, [("ask", 0, 0, 7, 0, LAST), ("ask", 1, 0, 7, 0, 0), ("ask", 2, 0, 7, 0, LAST - 1), ("ask", 3, 0, 7, 0, 2 ** 31), ("frame", 2), ("frame", 99)]),
            # one that ends is taken out from between the others, and what it had is not given to them
            (line(), 4, 0, [("ask", 0, 0, 7, 0, 0), ("ask", 5, 0, 6, 0, 0), ("ask", 0, 0, 6, 0, 0), ("ask", 7, 0, 6, 0, 0), ("ask", 0, 0, 5, 0, 0), *[("frame", 8)] * 5]),
            (line(), 3, 0, [("ask", 0, 0, 7, 0, 0), ("ask", 1, 0, 7, 0, 0), ("ask", 2, 0, 7, 0, 0), ("ask", 3, 0, 7, 0, 0), ("frame", 3), ("cancel", 1), ("frame", 3), ("cancel", 3), ("frame", 30)]),
            (line(), 1, 0, [("ask", 0, 0, 7, 0, 0), ("ask", 1, 0, 7, 0, 0), ("ask", 2, 0, 7, 0, 0), ("ask", 3, 0, 7, 0, 0), ("cancel", 1), ("cancel", 3), ("frame", 30), ("frame", 30), ("frame", 30)]),
            # ends that are closed or off the map, one after another, and all that wait at once
            (line(), 1, 7, [("ask", -1, 0, 3, 0, 0), ("ask", 0, 0, 8, 0, 0), ("ask", 0, 1, 3, 0, 0), ("ask", 0, 0, 0, 0, 9), ("frame", 1)]),
            (line(), 1, 0, [("ask", 0, 0, 3, 0, 0), ("ask", 0, 0, 3, 0, 1), ("ask", 1, 0, 3, 0, 2), ("ask", 0, 0, 2, 0, 1), ("open", 0, 0, 0), ("frame", 0), ("open", 0, 0, 1), ("frame", 9)]),
            # the map changes under the ones that are active
            (of_rows(".....", ".###.", "....."), 2, 0, [("ask", 0, 1, 4, 1, 0), ("ask", 4, 1, 0, 1, 0), ("frame", 12), ("open", 2, 0, 0), ("frame", 9), ("frame", 90), ("frame", 90)]),
            (of_rows("..w..", "..w..", costs={"w": 3}), 2, 0, [("ask", 0, 0, 4, 1, 0), ("ask", 4, 0, 0, 1, 0), ("frame", 6), ("cost", 2, 0, INF), ("cost", 2, 1, INF), ("frame", 90)])):
        Batch(copied(g), most, first).acts(*script).row(m)


def frames(m, rng, found):
    """Requests of a few urgencies, made, cancelled and served over many frames, while the map changes now and then."""
    from sweeps.grid import some_cell
    small = [g for g, _, _ in found if 0 < g.width * g.height <= 150 and any(g.open)]
    for k in range(260):
        g = copied(small[k * 3 % len(small)])
        s, asked = Batch(g, rng.choice((None, 0, 1, 2, 3, 6)), rng.choice((0, 0, 1000, LAST - 2))), []
        while not s.full(44):
            for _ in range(rng.choice((0, 1, 2, 3)) if len(asked) < 9 else 0):
                s.act("ask", *some_cell(rng, g, .02), *some_cell(rng, g, .02), rng.choice((0, 0, 1, 7)))
                asked.append(s.record.next - 1)
            if asked and rng.random() < .15:
                s.act("cancel", rng.choice(asked) % 2 ** 32)
            if k % 2 and rng.random() < .3:
                c = some_cell(rng, g)
                s.act(*(("open", *c, int(not g.walkable(*c))) if rng.random() < .7 else ("cost", *c, M.f32(rng.choice((.5, 2.0, 7.0, INF))))))
            if len(s.record.active) + len(s.record.queued) > 7:
                break
            s.act("frame", rng.choice((0, 1, 2, 5, 9, 20, 50)))
        if len(s.out) + 4 * (len(s.record.active) + len(s.record.queued)) + 3 <= 124:
            s.act("frame", 10 ** 6)
        s.row(m)


def emit():
    m = G.Module("batch")
    fixed(m)
    frames(m, random.Random(2010), cases(random.Random(1970)))
    rng = random.Random(78)
    number = lambda: M.f32(rng.uniform(-9, 9))  # noqa: E731
    docs = JSON.struct_docs("QueuedRequest", [J.sample("QueuedRequest", rng, number) for _ in range(12)])
    ends = '"start":{"x":0,"y":-2147483648},"goal":{"x":2147483647,"y":1}'
    for n in ("0", "4294967295", "4294967296", "-0", "-1", "1.0", "4294967295.0", "1e1", "18446744073709551615", "9223372036854775808", "[1]", '"1"', '{"0":1}'):
        docs += [f'{{"id":{n},{ends},"priority":1}}'.encode(), f'{{"id":1,{ends},"priority":{n}}}'.encode()]
    for c in ('{"x":1}', '{"y":1,"x":2}', '{"x":2147483648,"y":0}', '{"x":0,"y":-2147483649}', "[3,4]", "[3]", "[3,4,5]", '{"x":1,"x":1,"y":2}', '{"x":1,"y":2,"z":3}', "null", '{"x":1.0,"y":2}'):
        docs += [f'{{"id":7,"start":{c},"goal":[1,2],"priority":3}}'.encode(), f'[7,[1,2],{c},3]'.encode()]
    for doc in docs + JSON.mutations(docs[:12], rng, 150):
        JSON.read_row(m, "QueuedRequest", doc)
    return m
