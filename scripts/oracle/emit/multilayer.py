"""The golden module `multilayer`: meshes in layers that come and go, the connections between them, paths over all of it, and their documents
(multilayer.rs).

The answers are the model's (model/multilayer.py), which `sweep.py --only layer_paths` and `odd_families` hold to the truth. A mesh is what a script
makes of an empty one: a text of steps with blanks between them. `L7:` and the bytes of a mesh, as in `mesh`, put in the layer 7, and `R7` takes it out;
`C0/1>7/0:3f800000:1` adds a connection from the polygon 1 of the layer 0, its cost, and whether it leads back too; `D` and a document put another mesh in
the place of this one. `G7` looks at a layer, and `P0,7:` asks for ways from the one layer to the other between pairs of points, 32 digits each. Behind
each step stands what it gave.
"""
import random

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model.multilayer import MultiLayerNavMesh
from sweeps import families as S
from sweeps.mesh import spot

from . import json as JSON
from .mesh import LAST, hexed, made, token
from .tiled import copied, rooms, value
from .triangulate import HUGE, INF, LEAST, NAN, f32s, square


def written(house):
    """The document: the layers by their numbers, as the port writes them."""
    connections = [[list(a), list(b), c, bool(both)] for a, b, c, both in house.connections]
    return J.text("MultiLayerNavMesh", [[(k, value(house.layers[k])) for k in sorted(house.layers)], connections])[0]


def script(m, steps, note=""):
    """A mesh in layers, and what each step gives. A step is its letter and what it takes."""
    house, text, gave = MultiLayerNavMesh(), [], []
    for what, *more in steps:
        if what == "L":
            house.add_layer(more[0], copied(more[1]))
            text.append(f"L{more[0]}:{token(more[1])[2:]}")
            gave.append(str(len(house.layers)))
        elif what == "R":
            text.append(f"R{more[0]}")
            gave.append(str(int(house.remove_layer(more[0]))))
        elif what == "C":
            a, b, cost, both = more
            cost = M.f32(cost)
            text.append(f"C{a[0]}/{a[1]}>{b[0]}/{b[1]}:{M.bits32(cost):08x}:{int(both)}")
            gave.append(str(len(house.connections)) if house.add_connection(a, b, cost, both) else "!")
        elif what == "D":
            layers, connections = more[0]
            house = MultiLayerNavMesh()
            for k, mesh in layers:
                house.add_layer(k, copied(mesh))
            house.connections = [(a, b, M.f32(c), both) for a, b, c, both in connections]
            doc = J.text("MultiLayerNavMesh", [[(k, value(mesh)) for k, mesh in layers], [[list(a), list(b), M.f32(c), bool(both)] for a, b, c, both in connections]])[0]
            text.append("D" + doc)
            gave.append(f"{len(house.layers)}/{len(house.connections)}")
        elif what == "G":
            text.append(f"G{more[0]}")
            gave.append(str(len(house.layers[more[0]].polys)) if more[0] in house.layers else "-")
        else:
            k, n, pairs = more
            pairs = [tuple(f32s(p)) for p in pairs]
            text.append(f"P{k},{n}:" + hexed([p for pair in pairs for p in pair]))
            ways = [house.find_path(k, a, n, b) for a, b in pairs]
            gave.append(";".join(">".join(f"{u[0]}/{u[1]}" for u in way) if way else "-" for way in ways))
    m.row("MultiLayerNavMesh", "S", [G.s(" ".join(text))], [G.s(" ".join(gave)), G.s(written(house))], note)


# ── meshes with one odd thing each ──────────────────────────────────────────────────────────────────────────────────

TWO = ((0, 0, 5, 5, (1,)), (5, 0, 10, 5, (0,)))


def named(m):
    flat, all_of = rooms(*TWO), [((1, 1), (9, 1)), ((9, 1), (1, 1)), ((5, 1), (1, 1)), ((5, 1), (5, 4)), ((1, 1), (2, 2))]
    odd = [((NAN, 1), (1, 1)), ((1, 1), (1, INF)), ((50, 1), (1, 1)), ((1, 1), (50, 1)), ((-0.0, -0.0), (1, 1)), ((HUGE, 1), (1, 1))]
    ask = lambda *some: [("P", a, b, all_of) for a, b in some or ((0, 0), (0, 1), (1, 0), (1, 1))]  # noqa: E731
    script(m, [*ask(), ("R", 0), ("G", 0), ("C", (0, 0), (1, 0), 1, True)], "no layer")
    script(m, [("L", 0, flat), ("G", 0), ("G", 1), ("P", 0, 0, all_of + odd), *ask(), ("L", 0, rooms((0, 0, 9, 9, ()))), ("G", 0), *ask(), ("R", 1), ("R", 0), ("R", 0), *ask()], "one layer")
    for both in (False, True):
        script(m, [("L", 0, flat), ("L", 1, flat), *ask(), ("C", (0, 1), (1, 0), 2, both), *ask(), ("P", 0, 1, odd), ("R", 1), *ask(), ("L", 1, flat), *ask()], "a stair")
        script(m, [("C", (0, 1), (1, 0), 2, both), ("L", 1, flat), ("L", 0, flat), *ask(), ("L", 1, rooms(*(r[:2] + (r[2] + 20, r[3]) + r[4:] for r in TWO))), *ask()], "a stair before its layers")
        for cost in (INF, NAN, -INF, -5, -0.0, 0, LEAST, HUGE, .01, 100):
            script(m, [("L", 0, flat), ("L", 7, flat), ("C", (0, 1), (7, 1), cost, both), ("C", (0, 0), (7, 0), 3, True), *ask((0, 7), (7, 0))], f"a stair of {cost}")
        for cost in (INF, NAN, -3, 0, .25):
            shut = rooms((0, 0, 5, 5, (1,), cost), (5, 0, 10, 5, (0,)))
            script(m, [("L", 0, flat), ("L", 7, shut), ("C", (0, 1), (7, 0), 1, both), *ask((0, 7), (7, 0), (7, 7)), ("C", (7, 0), (0, 0), 1, both), *ask((0, 7), (7, 0), (0, 0))], f"ground of {cost}")
    for name, ring in (("no corners", []), ("a point", [(3, 3)]), ("a line", [(0, 0), (4, 4)]), ("a corner that is nowhere", [(0, 0), (NAN, 0), (5, 5)]), ("a corner without end", [(0, 0), (INF, 0), (5, 5)])):
        torn = made((ring, [1]), (square(5, 0, 5, 5), [0]))
        script(m, [("L", 0, flat), ("L", 1, torn), ("L", 2, flat), ("C", (0, 0), (1, 0), 1, True), ("C", (1, 0), (2, 0), 1, True), *ask((0, 2), (2, 0), (0, 1)), ("C", (0, 1), (1, 1), 50, True), ("C", (1, 1), (2, 1), 50, True), *ask((0, 2), (2, 0), (0, 1))], f"{name} between")
    for ids in ((1, 0), (0, 0), (0, 5), (5, 1)):
        mesh = rooms(*TWO)
        for p, k in zip(mesh.polys, ids):
            p.id = k
        script(m, [("L", 0, mesh), ("L", 1, flat), ("C", (0, 0), (1, 0), 1, True), ("C", (0, 1), (1, 1), 1, True), ("C", (0, 5), (1, 1), 1, True), *ask()], f"ids {ids}")
    for a, b in (((0, 7), (1, 0)), ((0, 0), (1, 7)), ((0, 0), (9, 0)), ((9, 0), (0, 0)), ((0, 0), (0, 0)), ((0, 0), (0, 1)), ((LAST, LAST), (0, 0))):
        script(m, [("L", 0, flat), ("L", 1, flat), ("C", a, b, 1, True), *ask(), ("C", (0, 0), (1, 0), 5, True), *ask()], f"from {a} to {b}")
    script(m, [("L", LAST, flat), ("L", 0, flat), ("L", 2 ** 31, flat), ("C", (LAST, 0), (0, 0), 1, True), ("C", (2 ** 31, 1), (LAST, 1), 1, True), *ask((LAST, 0), (0, 2 ** 31), (2 ** 31, LAST), (LAST, LAST))], "the last layer there is")
    apart = rooms((0, 0, 5, 5, ()), (10, 0, 15, 5, ()))
    script(m, [("L", 0, apart), ("L", 1, rooms((0, 0, 15, 15, ()))), ("C", (0, 0), (1, 0), 1, True), ("C", (1, 0), (0, 1), 1, True), ("P", 0, 0, [((1, 1), (11, 1)), ((11, 1), (1, 1))])], "by way of another layer")
    dear = rooms((0, 0, 5, 5, (2,)), (10, 0, 15, 5, (2,)), (5, 0, 10, 5, (0, 1), 100))
    script(m, [("L", 0, dear), ("L", 1, rooms((0, 0, 15, 15, ()))), ("C", (0, 0), (1, 0), 1, True), ("C", (1, 0), (0, 1), 1, True), ("P", 0, 0, [((11, 1), (1, 1)), ((1, 1), (11, 1)), ((1, 1), (7, 1))]), ("P", 1, 0, [((1, 1), (7, 1)), ((1, 1), (1, 1))])], "a dear way on the layer, and a cheap one over another")
    far = rooms((210, 0, 220, 10, ()))
    script(m, [("L", 0, rooms((0, 0, 10, 10, (1,)), (10, 0, 20, 10, (0,)))), ("L", 1, far), ("C", (0, 0), (1, 0), 100, False), ("C", (0, 1), (1, 0), 1, False), ("P", 0, 1, [((5, 5), (215, 5))]), ("P", 1, 0, [((215, 5), (5, 5))])], "a stair that is cheaper than the ground")
    same = [("L", 0, rooms((0, 0, 1, 1, ()))), ("L", 1, rooms((0, 0, 1, 1, ()), (0, 1, 1, 2, ()), (0, 2, 1, 3, ()))), ("L", 2, rooms((0, 0, 1, 1, ())))]
    for order in ((0, 1, 2), (2, 1, 0), (1, 0, 2)):             # three ways that cost the same: the one by the polygon of the lowest number
        script(m, [*same, *(("C", (0, 0), (1, k), 1, True) for k in order), *(("C", (1, k), (2, 0), 1, True) for k in order), ("P", 0, 2, [((.5, .5), (.5, .5))]), ("P", 2, 0, [((.5, .5), (.5, .5))])], "stairs that cost the same")


# ── houses ──────────────────────────────────────────────────────────────────────────────────────────────────────────

def houses(m, rng):
    """As in the sweep `layer_paths`: plans of rooms over each other, and connections, some of them to nowhere, that come and go."""
    for case in range(260):
        house = S.storeys(rng, S.flat.PORT)
        names = list(house.layers)
        steps = [("L", k, house.layers[k]) for k in names] + [("C", *c) for c in house.connections]
        if case % 4 == 0:
            rng.shuffle(steps)
        world = {k: house.layers[k] for k in names}

        def ask():
            for _ in range(4):
                a, b = rng.choice(names), rng.choice(names)
                if a in world and b in world:
                    steps.append(("P", a, b, [(spot(rng, world[a]), spot(rng, world[b])) for _ in range(4)]))
        ask()
        for _ in range(rng.choice((0, 0, 1, 2))):
            k, what = rng.choice(names), rng.random()
            if what < .3:
                steps.append(("R", k))
                world.pop(k, None)
            elif what < .6:
                other = S.storeys(rng, S.flat.PORT)
                world[k] = next(iter(other.layers.values()))
                steps.append(("L", k, world[k]))
            else:
                steps += [("C", *c) for c in (((rng.choice(names), rng.randrange(6)), (rng.choice(names), rng.randrange(6)), rng.choice((0, 1, .5, 9)), rng.random() < .5) for _ in range(3))]
            ask()
        script(m, steps)
    for case in range(40):                                      # one stair well: many connections at one polygon
        n = rng.randint(2, 9)
        floor = rooms(*((k, 0, k + 1, 1, [j for j in (k - 1, k + 1) if 0 <= j < n]) for k in range(n)))
        steps = [("L", k, floor) for k in range(3)]
        for _ in range(rng.randint(1, 14)):
            steps.append(("C", (rng.randrange(3), rng.choice((0, 0, rng.randrange(n)))), (rng.randrange(3), rng.choice((0, 0, rng.randrange(n)))), rng.choice((1, 1, 1, .5, 2, 0)), rng.random() < .6))
        steps += [("P", a, b, [((rng.randint(0, 2 * n) / 2, .5), (rng.randint(0, 2 * n) / 2, .5)) for _ in range(3)]) for a in range(3) for b in range(3)]
        script(m, steps, "a stair well")
        layers, connections = [(s[1], s[2]) for s in steps if s[0] == "L"], [s[1:] for s in steps if s[0] == "C"]
        rng.shuffle(layers)
        script(m, [("D", (layers, connections)), *(s for s in steps if s[0] == "P")], "the same from a document")


def disorder(m, rng):
    """Documents whose layers stand there in any order, some more than once: of one number the last counts."""
    for case in range(24):
        n = 60 if case == 0 else rng.randint(2, 12)
        names = sorted(rng.sample(range(3 * n), n)) if case % 3 else [*range(n - 1), LAST]
        if case % 4 == 1:
            names.reverse()
        elif case % 4 != 3:
            rng.shuffle(names)
        for _ in range(rng.choice((0, 1, 2, 5))):
            names.insert(rng.randrange(len(names) + 1), rng.choice(names))
        layers = [(k, rooms(*((x, 0, x + 1, 1, [j for j in (x - 1, x + 1) if 0 <= j < 3], rng.choice((1, 1, .5, 2))) for x in range(rng.choice((2, 3)))))) for k in names]
        stairs = [((rng.choice(names), rng.randrange(3)), (rng.choice(names), rng.randrange(3)), rng.choice((1, .5, 2)), rng.random() < .6) for _ in range(2 * n)]
        ways = [("P", rng.choice(names), rng.choice(names), [((rng.randint(0, 6) / 2, .5), (rng.randint(0, 6) / 2, .5)) for _ in range(2)]) for _ in range(4)]
        script(m, [("D", (layers, stairs)), *(("G", k) for k in rng.sample(names, 2)), *ways, ("R", names[0]), ways[0]], "a document in no order")


# ── documents ───────────────────────────────────────────────────────────────────────────────────────────────────────

def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    some = [[0, 0], [LAST, LAST], [7, 3]]
    pairs = [[some[a], some[b], cost, both] for a, b, cost, both in ((0, 1, number(), True), (2, 2, INF, False), (1, 0, number(), False))]
    mesh = lambda n: [[[k, [[number(), number()] for _ in range(rng.choice((0, 3)))], [rng.randrange(9) for _ in range(rng.randrange(3))], rng.choice((number(), INF)), rng.randrange(3)] for k in range(n)]]  # noqa: E731
    houses_ = [[[(0, mesh(1)), (7, mesh(2))], pairs[:1]], [[], []], [[(LAST, mesh(0)), (3, mesh(1))][::-1], pairs]]
    for ty, values in (("LayeredPolyId", some), ("LayerConnection", pairs), ("MultiLayerNavMesh", houses_)):
        docs = JSON.struct_docs(ty, values)
        for doc in docs + JSON.mutations(docs[:3], rng, 90):
            JSON.read_row(m, ty, doc)
    empty = lambda *keys: '{"layers":{%s},"connections":[]}' % ",".join(f"{k}:{v}" for k, v in keys)  # noqa: E731
    keys = ('"0"', '"4294967295"', '"4294967296"', '"99999999999999999999"', '"00"', '"01"', '"-0"', '"-1"', '"+1"', '" 1"', '"1 "', '"1.0"', '"1e0"', '""', '"x"', '"1x"', '"\\u0031"', '"1\\u0032"', '"\\u002d1"', '"\\u003a"', '"/"', '":"', "1", "null", '"١"')
    more = [empty((k, "[[]]")) for k in keys]
    more += [empty(('"9"', "[[]]"), ('"10"', "[[]]"), ('"1"', "[[]]")), empty(('"1"', "[[[0,[],[],1,0]]]"), ('"1"', "[[]]")), empty(('"1"', "[[]]"), ('"2"', "[[]]"), ('"1"', "[[[0,[],[],1,0]]]")), empty(('"1"', "[]")), empty(('"1"', "null")), empty(('"1"', "[[7]]")), empty(('"1"', "[[]]"), ('"2"', "[7]"))]
    more += ['{"layers":[],"connections":[]}', '{"layers":[["0",[[]]]],"connections":[]}', '{"layers":{ "1" : [[]] , "0":[[]] },"connections":[]}', "[{},[]]", "[{}]", "[{},[],0]", '{"layers":{},"connections":[],"index":{"1":2}}', '{"layers":{},"connections":[7]}', '{"layers":{},"connections":[[[0,0],[0,0],1,1]]}', '{"layers":{},"connections":[[[0,0],[0,0],1,null]]}']
    for doc in more:
        JSON.read_row(m, "MultiLayerNavMesh", doc.encode())


def emit():
    m = G.Module("multilayer")
    named(m)
    houses(m, random.Random(3101))
    documents(m, random.Random(3102))
    disorder(m, random.Random(3103))
    return m
