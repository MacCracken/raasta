"""The golden module `hpa`: clusters, their entrances, the graph over them, and the paths it gives (hpa.rs), and the JSON of its two types.

The values are the model's (model/hpa.py), which `sweep.py --only grid/clusters` and `grid/stale_clusters` hold to the truth. A row is a map
as `grid_search` writes it and the size of a cluster, of which clusters and graph are built; and then what is done, each a name and its
arguments: `open`, `cost` and `diagonal` change the map, `clusters` builds both anew with a size, and `graph` the graph alone.

`of` and `bounds` ask where a cell and a cluster lie, and `path` for a path. `entrances` gives how many clusters there are each way and the
entrances as a text, `cx,cy>cx,cy:x,y/x,y;x,y/x,y|…`. `graph` gives how many nodes and edges there are, and every node as a text,
`x,y@cx,cy=<cost of the step over the border>`, each with the ways from it, ` b=<cost>=x,y;x,y…`, b being the other node: a cost is the
number with its f64's bits, so that what the graph holds is pinned and not only what comes of it.
"""
import random
import struct

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model.hpa import AbstractGraph, GridClusters

from . import json as JSON
from .dstar import copied
from .grid_search import INF, cases, cells, map_tokens, maze, of_rows, open_map, path_token
from .incremental import ACTS as CHANGES, Script

U32, I32 = 2 ** 32 - 1, 2 ** 31 - 1


class Built:
    """The clusters of a map and the graph over them."""

    def __init__(self, g, size):
        self.clusters = GridClusters(g, size)
        self.graph = AbstractGraph(g, self.clusters)


def bits(x):
    return struct.unpack("<q", struct.pack("<d", x))[0]


def pairs(points):
    return ";".join(f"{x},{y}" for x, y in points)


def entrances(b, g):
    c = b.clusters
    text = "|".join(f"{p[0]},{p[1]}>{q[0]},{q[1]}:" + ";".join(f"{a[0]},{a[1]}/{z[0]},{z[1]}" for a, z in run) for run, p, q in c.entrances)
    return [G.i(c.wide), G.i(c.high), G.s(text)]


def graph(b, g):
    h, out = b.graph, []
    for i in range(h.node_count()):
        (x, y), (cx, cy), found = h.node_position(i), h.node_cluster(i), dict(h.edges[i])
        out.append(f"{x},{y}@{cx},{cy}={bits(found.pop(i ^ 1))}" + "".join(f" {j}={bits(c)}={pairs(h.paths[i, j])}" for j, c in sorted(found.items())))
    return [G.v(h.node_count()), G.v(h.edge_count()), G.s("|".join(out))]


def rebuilt(b, g, size):
    b.__init__(g, size)


def regraphed(b, g):
    b.graph = AbstractGraph(g, b.clusters)
    return graph(b, g)


ACTS = {
    **{k: CHANGES[k] for k in ("open", "cost", "diagonal")}, "clusters": ("i", rebuilt), "graph": ("", regraphed), "entrances": ("", entrances),
    "of": ("ii", lambda b, g, *c: cells(b.clusters.cluster_of(c))), "bounds": ("ii", lambda b, g, *c: cells(*b.clusters.cluster_bounds(c, g))),
    "path": ("iiii", lambda b, g, *c: [path_token(b.graph.find_path(g, b.clusters, c[:2], c[2:]))]),
}


class Hierarchy(Script):
    name, acts_of = "AbstractGraph", ACTS

    def __init__(self, g, size):
        self.grid, self.told, self.out, self.record = g, map_tokens(g) + [G.i(size)], [], Built(g, size)


ALL = (("entrances",), ("graph",))


def both(a, b):
    return ("path", *a, *b), ("path", *b, *a)


def fixed(m):
    """What 1.1.0's tests say, each branch from both sides, and maps that change after the build."""
    twenty, walled, parted = open_map(20, 20), open_map(20, 20), open_map(20, 20)
    walled.fill_rect(10, 0, 10, 18, False)
    parted.fill_rect(10, 0, 10, 19, False)
    lane = lambda: of_rows("........", "........", "........", "........")  # noqa: E731
    dear = of_rows("...dd...", "...dd...", "...dd...", "........", costs={"d": 1000})
    shut = of_rows("...ii...", "...ii...", "...i....", "...ii...", costs={"i": INF})
    ends = both((0, 0), (19, 19))
    for g, size, script in (
            (twenty, 10, [*ALL, *ends, ("of", 0, 0), ("of", 9, 10), ("of", 19, 19), ("of", 20, 5), ("bounds", 0, 0), ("bounds", 1, 1), ("bounds", 2, 0), ("path", 3, 3, 3, 3), ("path", 1, 1, 8, 7)]),
            (walled, 5, [*ALL, *ends, ("path", 9, 0, 11, 0), ("path", 9, 5, 12, 5)]), (parted, 5, [("entrances",), *ends, ("path", 0, 0, 9, 19)]),
            (open_map(20, 20, False), 7, [*ALL, *ends, ("path", 6, 6, 7, 7)]), (open_map(9, 7), 4, [*ALL, *both((0, 0), (8, 6)), ("bounds", 2, 1), ("of", 8, 6)]),
            (open_map(6, 5), 1, [*ALL, *both((0, 0), (5, 4))]), (open_map(6, 5), 6, [*ALL, *both((0, 0), (5, 4))]), (open_map(6, 5), 5, [*ALL, *both((0, 0), (5, 4))]),
            # no clusters, one, and what lies past the map
            (open_map(6, 5), 0, [*ALL, ("path", 0, 0, 5, 4), ("path", 1, 1, 1, 1), ("of", 3, 4), ("of", -1, 4), ("bounds", 0, 0), ("bounds", 3, U32)]),
            (open_map(6, 5), U32, [*ALL, ("path", 0, 0, 5, 4), ("of", 5, 4), ("of", -1, -2), ("bounds", 0, 0), ("bounds", 1, 0), ("bounds", 0, U32)]),
            (open_map(6, 5), 2, [("of", -1, 3), ("of", 3, -2 ** 31), ("of", I32, 0), ("bounds", U32, 0), ("bounds", 2 ** 30, 2 ** 30 - 1), ("bounds", 2, 2), ("bounds", 3, 3), ("bounds", 0, 3)]),
            *((open_map(w, h), 4, [*ALL, ("path", 0, 0, 0, 0), ("path", 0, 0, 1, 0), ("of", 5, 4), ("bounds", 0, 0), ("bounds", 1, 0), ("bounds", U32, U32)]) for w, h in ((0, 0), (3, 0), (0, 3), (I32, 0), (I32 + 1, 0), (0, I32 + 1))),
            (open_map(1, 1), 4, [*ALL, ("path", 0, 0, 0, 0), ("path", 0, 0, 1, 0)]), (open_map(1, 9), 4, [*ALL, *both((0, 0), (0, 8))]), (open_map(9, 1), 4, [*ALL, *both((0, 0), (8, 0))]),
            # where a border is crossed: the cheapest pair, of equals the one nearest the middle, and an infinite cost ends an entrance
            (dear, 4, [*ALL, *both((0, 0), (7, 0)), ("path", 3, 0, 4, 0)]), (shut, 4, [*ALL, *both((0, 0), (7, 3)), ("path", 3, 0, 7, 0), ("path", 0, 0, 3, 0)]),
            (of_rows("....", "....", "abba", "abba", "....", "....", costs={"a": 2, "b": 3}), 3, [*ALL, *both((0, 0), (3, 5))]),
            (of_rows("a.", "a.", ".a", ".a", costs={"a": 2}), 1, [*ALL, *both((0, 0), (1, 3))]), (of_rows("........", costs={}), 2, ALL),
            (of_rows("aaaaaa", "aaaaaa", "aaaaaa", "aaaaaa", costs={"a": 3}), 3, [*ALL, *both((0, 0), (5, 3))]), (of_rows("aaaaa", "aabaa", "aaaaa", "aabaa", costs={"a": .25, "b": 4}), 3, [*ALL, *both((0, 0), (4, 3)), ("path", 2, 0, 2, 3)]),
            (of_rows("......", ".####.", ".#..#.", ".#..#.", ".####.", "......"), 3, [*ALL, ("path", 0, 0, 5, 5), ("path", 0, 0, 2, 2), ("path", 2, 2, 3, 3), ("path", 2, 2, 0, 0)]),
            # both ends in one cluster, with no way inside it
            (of_rows("..#...", "..#...", "..#...", "......"), 3, [*ALL, *both((0, 0), (4, 0)), ("path", 1, 1, 1, 2)]), (of_rows(".#....", ".#....", ".#....", "......"), 3, [("graph",), *both((0, 0), (2, 0))]),
            # the map changes: a piece is mended in its cluster, over the map, or is not to be mended
            (open_map(12, 4), 4, [("path", 0, 1, 11, 1), ("open", 5, 2, 0), ("path", 0, 1, 11, 1), ("open", 6, 1, 0), ("path", 0, 1, 11, 1), ("open", 6, 2, 0), ("open", 6, 3, 0), ("path", 0, 1, 11, 1), ("open", 6, 0, 0), ("path", 0, 1, 11, 1), ("open", 6, 0, 1), ("graph",), ("path", 0, 1, 11, 1)]),
            (open_map(12, 8), 4, [("open", 6, 0, 0), ("open", 6, 1, 0), ("open", 6, 2, 0), ("open", 6, 3, 0), *both((0, 1), (11, 1)), ("path", 5, 1, 7, 1)]), (lane(), 4, [("open", 3, 2, 0), *both((0, 0), (7, 0)), ("open", 3, 2, 1), ("open", 4, 2, 0), *both((0, 0), (7, 0))]),
            (lane(), 4, [("open", 3, 0, 0), ("open", 3, 1, 0), ("open", 3, 3, 0), ("open", 4, 2, 0), *both((0, 0), (7, 0))]), (lane(), 4, [("cost", 4, 2, INF), *both((0, 0), (7, 0)), ("cost", 3, 2, INF), *both((0, 0), (7, 0))]),
            (open_map(12, 12), 4, [("path", 0, 0, 11, 11), ("diagonal", 0), ("path", 0, 0, 11, 11), ("graph",), ("path", 0, 0, 11, 11)]), (open_map(12, 12, False), 4, [("path", 0, 0, 11, 11), ("diagonal", 1), ("path", 0, 0, 11, 11), ("graph",), ("path", 0, 0, 11, 11)]),
            (of_rows("...#....", "...#....", "...#....", "...#...."), 4, [("path", 0, 0, 7, 0), ("open", 3, 1, 1), ("path", 0, 0, 7, 0), ("open", 0, 0, 0), ("path", 0, 0, 7, 0), ("open", 0, 0, 1), ("clusters", 4), *ALL, ("path", 0, 0, 7, 0), ("clusters", 3), *ALL, ("path", 0, 0, 7, 0)]),
            (lane(), 4, [("cost", 3, 2, 9.0), ("path", 0, 0, 7, 0), ("graph",), ("path", 0, 0, 7, 0), ("open", 3, 1, 0), ("graph",), ("cost", 3, 0, INF), ("cost", 3, 1, INF), ("cost", 3, 2, INF), ("cost", 3, 3, INF), ("graph",), ("path", 0, 0, 7, 0)]),
            (open_map(12, 4), 4, [("path", 0, 0, 11, 3), ("open", 7, 2, 0), ("path", 0, 0, 11, 3), ("path", 11, 3, 0, 0), ("open", 4, 2, 0), ("path", 0, 0, 11, 3), ("path", 11, 3, 0, 0)]),
            # what costs 2·10³⁸, and the least there is
            (of_rows(".v.v.v", ".v.v.v", costs={"v": 2e38}), 2, [*ALL, *both((0, 0), (5, 1))]), (of_rows("t.t.t.", ".t.t.t", costs={"t": 2 ** -149}), 2, [*ALL, *both((0, 0), (5, 1))])):
        Hierarchy(copied(g), size).acts(*script).row(m)
    bench = Hierarchy(maze(100, 20, 10), 16)
    for i in range(6):
        bench.act("path", (i * 7 + 1) % 90 + 1, (i * 13 + 1) % 19 + 1, (i * 11 + 3) % 90 + 1, 99 - (i * 3) % 9)
    bench.row(m)


def built(m, rng, found):
    """Every kind of map in clusters of a few sizes: what is built, and paths between any two cells, most of them in other clusters."""
    from sweeps.grid import some_cell
    small = [g for g, _, _ in found if 0 < g.width * g.height <= 400 and any(g.open)]
    for k in range(260):
        g = copied(small[k * 3 % len(small)])
        s = Hierarchy(g, rng.choice((1, 2, 3, 3, 4, 5, 8)))
        if g.width * g.height <= 150:
            s.acts(*ALL)
        for _ in range(8):
            s.act("path", *some_cell(rng, g, .02), *some_cell(rng, g, .02))
        s.row(m)


def changed(m, rng, found):
    """The map changes after the build: near the way that was given, along the borders, and anywhere. Now and then the graph is made again."""
    from sweeps.grid import some_cell
    small = [g for g, _, _ in found if 30 < g.width * g.height <= 400 and sum(g.open) > 20]
    for k in range(300):
        g = copied(small[k * 5 % len(small)])
        size = rng.choice((2, 3, 4, 4, 5, 6))
        s, inside = Hierarchy(g, size), [g.cell(i) for i, on in enumerate(g.open) if on]
        a, b = rng.choice(inside), rng.choice(inside)
        while not s.full(30):
            s.act("path", *a, *b)
            way = s.record.graph.find_path(g, s.record.clusters, a, b) or inside
            for _ in range(rng.choice((1, 1, 2, 3))):
                near = [c for c in way[1:-1] if any(x % size in (0, size - 1) for x in c)] or way
                c = rng.choice(near if rng.random() < .5 else way) if rng.random() < .8 else some_cell(rng, g, 0)
                if rng.random() < .06:
                    s.act("diagonal", int(not g.allow_diagonal))
                elif rng.random() < .7:
                    s.act("open", *c, int(not g.walkable(*c)))
                else:
                    s.act("cost", *c, M.f32(rng.choice((.5, 1.0, 6.0, INF, INF))))
            if rng.random() < .06:
                s.act(*rng.choice((("graph",), ("clusters", size))))
            if rng.random() < .3:
                a, b = rng.choice(inside), rng.choice(inside)
        s.act("path", *a, *b).act("path", *b, *a).row(m)


def documents(m, rng):
    number = lambda: M.f32(rng.uniform(-9, 9))  # noqa: E731
    docs = {ty: JSON.struct_docs(ty, [J.sample(ty, rng, number) for _ in range(9)]) for ty in ("ClusterId", "Entrance")}
    for n in ("0", "4294967295", "4294967296", "-0", "-1", "1.0", "1e1", "18446744073709551616", "[1]", '"1"'):
        docs["ClusterId"] += [f'{{"cx":{n},"cy":1}}'.encode(), f"[1,{n}]".encode()]
    rest = '"cluster_a":{"cx":0,"cy":0},"cluster_b":[1,0]'
    for c in ("[]", "[[]]", "[[[1,2]]]", "[[[1,2],[3,4]]]", "[[[1,2],[3,4],[5,6]]]", '[{"0":[1,2],"1":[3,4]}]', "[[[1,2],[3,4]],[[5,6],[7,8]]]", "[[[1,2],[3,4]],null]", "[[[1,2],null]]", "[[null,[1,2]]]",
              '[[{"y":2,"x":1},[3,4]]]', "[[[1,2],[3,2147483648]]]", "[[[-2147483649,2],[3,4]]]", "[[[1,2],[3,4.0]]]", "{}", "[[1,2,3,4]]", "[[[1,2],[3]]]"):
        docs["Entrance"].append(f'{{"cells":{c},{rest}}}'.encode())
    for ty, own in docs.items():
        for doc in own + JSON.mutations(own[:9], rng, 110):
            JSON.read_row(m, ty, doc)


def emit():
    m = G.Module("hpa")
    fixed(m)
    found = cases(random.Random(1971))
    built(m, random.Random(2011), found)
    changed(m, random.Random(2012), found)
    documents(m, random.Random(79))
    return m
