"""The golden module `mesh`: polygons, what holds a point, the point nearest to one, rays and random points; baking; costs, factors and filters;
and a mesh's bytes and documents (mesh.rs). Its searches, erosion and carving join with their parts.

The answers are the model's (model/mesh.py, model/plane.py), which `sweep.py --only mesh/` holds to the truth: `spots`, `far_beside` and `scales` for
points and rays, `chances` for random points, `middles` for centroids, `outlines` for baking, `odd_inputs` for what is no polygon. The bytes are
model/navbytes.py's and the documents model/jsonread.py's, both written from 1.1.0's source.

A mesh is a text: its bytes as `to_bytes` writes them, two hexadecimal digits for each. Points are a text as in `triangulate`, 16 digits for
each; the answers to several questions about a mesh are one text, in which `-` stands for None.
"""
import math
import random
import struct
from itertools import product

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model import mesh as model
from model import navbytes as N
from model.plane import centroid, gap2, holds, nearest_on_polygon, next32

from sweeps import mesh as S

from . import json as JSON
from .triangulate import ELL, HUGE, INF, LEAST, NAN, REFUSED, f32s, gon, points_token, square

LAST = 2 ** 32 - 1


def hexed(points):
    return "".join(f"{M.bits32(c):08x}" for p in points for c in p)


def bytes_of(mesh, version=2):
    """The mesh as `to_bytes` writes it."""
    word = lambda x: x if isinstance(x, bytes) else struct.pack("<f", x)  # noqa: E731
    return N.write(b"RNAV", version, [(p.id, [tuple(map(word, v)) for v in p.vertices], p.neighbors, word(p.cost), p.layer) for p in mesh.polys])


def token(mesh):
    return G.s(bytes_of(mesh).hex())


def made(*polys):
    mesh = model.NavMesh()
    for k, (points, *more) in enumerate(polys):
        mesh.add_poly(model.NavPoly(k, f32s(points), *more))
    return mesh


# ── polygons ────────────────────────────────────────────────────────────────────────────────────────────────────────

def polygons(m, rng):
    """The middle of a polygon, and where points lie to it, a digit for each: 0 outside, 1 on its border, 2 inside. Of either winding, of any size
    and place, without area, and with bad corners."""
    from sweeps.mesh import any_mesh, spot
    rules, cases = model.PORT, [
        ("nothing", []), ("a point", [(3, 4)]), ("two", [(0, 0), (4, 2)]), ("a line", [(0, 0), (1, 1), (2, 2), (5, 5)]), ("one point thrice", [(7, 7)] * 3), ("a triangle", [(0, 0), (3, 0), (0, 3)]),
        ("clockwise", [(0, 0), (0, 3), (3, 0)]), ("a square", square(0, 0, 1, 1)), ("clockwise", square(0, 0, 1, 1)[::-1]), ("far away", square(1e6, -1e6, 1, 1)), ("at the end", square(16777210, 16777210, 6, 6)),
        ("a straight corner", [(0, 0), (1, 0), (2, 0), (2, 2), (0, 2)]), ("a corner twice", [(0, 0), (2, 0), (2, 0), (2, 2), (0, 2)]), ("not convex", ELL), ("a bow", [(0, 0), (2, 2), (2, 0), (0, 2)]), ("a star", [gon(5)[2 * k % 5] for k in range(5)]),
        ("the largest", [(-HUGE, -HUGE), (HUGE, -HUGE), (HUGE, HUGE), (-HUGE, HUGE)]), ("the least", square(0, 0, LEAST, LEAST)), ("zeros of both signs", [(-0.0, -0.0), (-0.0, -0.0)]), ("a zero below 0", [(-0.0, -0.0)]),
        ("a NaN", [(0, 0), (1, NAN), (1, 1)]), ("an infinity", [(0, 0), (INF, 0), (1, 1), (0, 1)]), ("the last corner", [*square(0, 0, 1, 1)[:3], (-INF, 1)]), ("sixty", gon(60, 10.0))]
    cases = [(name, f32s(points)) for name, points in cases] + [("", rng.choice(any_mesh(rng, rules).polys).vertices) for _ in range(120)]
    for name, points in cases:
        m.row("NavPoly::centroid", "A", [points_token(points)], [G.h(M.f32(c)) for c in centroid(points)], name)
        ask = [p for p in points if all(map(math.isfinite, p))][:6] + f32s([(0, 0), (.5, .5), (1, 1), (.25, 1), (-1, 0), (0, NAN), (INF, 0), (0, -INF), (HUGE, HUGE), (INF, INF)])
        if len(points) > 2 and all(math.isfinite(c) for p in points for c in p):
            one = made((points,))
            for _ in range(8):
                x, y = spot(rng, one, .1)
                ask += [(x, y), (x, M.from_bits32(M.bits32(y) + 1))] if abs(y) < HUGE else [(x, y)]
        m.row("NavPoly::contains_point", "S", [points_token(points), points_token(ask)], [G.s("".join(str(int(holds(points, p))) for p in ask))], name)


# ── a mesh's points ─────────────────────────────────────────────────────────────────────────────────────────────────

def points_text(points):
    return G.s(",".join("-" if p is None else hexed([p]) for p in points))


def points_token3(some):
    return G.s("".join(f"{M.bits32(c):08x}" for p in some for c in p))


def asked(m, mesh, points, rays, chances, note=""):
    """All that a mesh is asked about points."""
    t = token(mesh)
    m.row("NavMesh::find_poly_at", "S", [t, points_token(points)], [G.s(",".join("-" if (k := mesh.find_poly_at(p)) is None else str(k) for p in points))], note)
    m.row("NavMesh::closest_point", "A", [t, points_token(points)], [points_text([mesh.closest_point(p) for p in points])], note)
    m.row("NavMesh::raycast", "A", [t, points_token([p for r in rays for p in r])], [points_text([mesh.raycast(*r) for r in rays])], note)
    m.row("NavMesh::random_point", "A", [t, points_token3(chances)], [points_text([mesh.random_point(*r) for r in chances])], note)


EDGES = (0.0, -0.0, 1.0, 1 - 2.0 ** -24, .5, LEAST)
ODD = (NAN, INF, -INF, -1.0, 2.0, -LEAST, 1 + 2.0 ** -23)


def chance(rng, odd=0.0):
    return M.f32(rng.choice(ODD) if rng.random() < odd else rng.choice(EDGES) if rng.random() < .2 else rng.random() * (1 - 2 ** -24))


def ray(rng, mesh, p):
    if rng.random() < .4:                                       # straight at a corner
        v = rng.choice(rng.choice(mesh.polys).vertices)
        return p, tuple(M.f32(a - b) for a, b in zip(v, p))
    return p, tuple(M.f32(rng.choice((0, 1, -1, rng.uniform(-1, 1))) * rng.choice((1, 1, 1e-12, 1e20))) for _ in "xy")


def meshes(m, rng):
    from sweeps.mesh import any_mesh, spot
    here = f32s([(.5, .5), (5, 5), (-3, .25), (1, 1), (0, 0), (1.5, 1.0), (1e30, -1e30), (HUGE, HUGE), (NAN, 0), (0, INF), (-INF, NAN)])
    rays = [((-1.0, .5), (1.0, 0.0)), ((.5, .5), (0.0, 1.0)), ((.5, .5), (0.0, 0.0)), ((0.0, 0.0), (1.0, 0.0)), ((-1.0, 0.0), (1.0, 0.0)), ((3.0, 1.0), (-1.0, 0.0)), ((-1.0, .5), (NAN, 0.0)), ((INF, .5), (1.0, 0.0)), ((-1.0, .5), (INF, 0.0)),
            ((-1.0, .5), (-1.0, 0.0)), ((-1.0, .5), (LEAST, 0.0)), ((-1.0, .5), (HUGE, 0.0)), ((-1.0, -1.0), (1.0, 1.0)), ((.5, .5), (-0.0, 0.0))]
    fixed = [tuple(map(M.f32, r)) for r in ((.5, .5, .5), (0.0, 0.0, 0.0), (1.0, 1.0, 1.0), (.999, .7, .2), (.1, .2, .7), (.5, .3, .7))] + [tuple(.25 if k != j else x for j in range(3)) for k in range(3) for x in ODD]
    unit = square(0, 0, 1, 1)
    for name, mesh in (
            ("empty", made()), ("a square", made((unit,))), ("clockwise", made((unit[::-1],))), ("no corners", made(([],))), ("a point", made(([(2, 1)],))), ("two corners", made(([(0, 0), (2, 2)],))), ("no area", made(([(0, 0), (1, 1), (2, 2)],), ([(3, 3)] * 4,))),
            ("no corners, then a square", made(([],), (unit,))), ("no area around it", made(([(0, 0), (1, 1), (2, 2)],), (unit,), ([(0, 1), (0, 0)],), ([],))), ("two that overlap", made((square(0, 0, 2, 2),), (square(1, 0, 2, 2),))),
            ("two equally near", made((square(-2, 0, 1, 1),), (square(1, 0, 1, 1),))), ("the later one nearer", made((square(-3, 0, 1, 1),), (square(1, 0, 1, 1),))), ("a NaN first", made(([(0, 0), (1, NAN), (1, 1), (0, 1)],), (square(2, 0, 1, 1),))),
            ("an infinity last", made((square(2, 0, 1, 1),), ([(0, 0), (INF, 0), (1, 1), (0, 1)],))), ("nothing but a bad corner", made(([(0, 0), (1, 0), (1, -INF)],))), ("the largest", made(([(-HUGE, -HUGE), (HUGE, -HUGE), (HUGE, HUGE), (-HUGE, HUGE)],))),
            ("the least", made((square(0, 0, LEAST, LEAST),))), ("a needle", made(([(0, 0), (1000, 1e-7), (1000, 2e-7)],))), ("a corner twice", made(([(0, 0), (0, 0), (2, 0), (2, 2), (0, 2)],))), ("a large and a small one", made((square(0, 0, 1e-12, 1e-12),), (square(0, 0, 1e12, 1e12),), (square(2e12, 0, 1e-9, 1e-9),)))):
        asked(m, mesh, here, rays, fixed, name)
    odd = made((unit,), (unit,), (square(4, 4, 1, 1),))
    for k, p in enumerate(odd.polys):
        p.id = (7, 7, LAST)[k]
    asked(m, odd, here, rays, fixed, "ids that are no index")
    for k in range(190):
        mesh = any_mesh(rng, model.PORT)
        points = [spot(rng, mesh, .5) for _ in range(12)]
        for i in range(4):                                      # a hair beside a side
            v = rng.choice(mesh.polys).vertices
            j, w = rng.randrange(len(v)), rng.random()
            points[i] = tuple(M.f32(a + w * (b - a)) for a, b in zip(v[j], v[j - 1]))
        asked(m, mesh, points, [ray(rng, mesh, p) for p in points], [tuple(chance(rng, .02) for _ in range(3)) for _ in range(12)])
    for size in (1.0, 1e-5, 1e7):                               # a hair outside a long side, where the nearest f32 point is not on the mesh
        for _ in range(20):
            mesh = made(([(rng.uniform(-9, 9) * size, rng.uniform(-9, 9) * size) for _ in range(3)],))
            asked(m, mesh, [spot(rng, mesh, .8) for _ in range(16)], [], [tuple(chance(rng) for _ in range(3)) for _ in range(12)])


def hairs(m, rng):
    """A nearest point that rounds to one the triangle does not hold: each of the eight beside it is the answer sometimes, alone or as the first of
    two that are as near. Triangles a few f32 steps wide have them all, and coordinates of 0."""
    seen = {}
    for _ in range(100000):                                     # 10,000 or so are enough
        if len(seen) >= 8 and sum(tie for _, tie in seen) >= 6:
            break
        mesh = made(([(rng.uniform(-9, 9) * 1e-44, rng.uniform(-9, 9) * 1e-44) for _ in range(3)],))
        verts, p = mesh.polys[0].vertices, tuple(M.f32(rng.uniform(-12, 12) * 1e-44) for _ in "xy")
        at = nearest_on_polygon(p, verts)
        if holds(verts, p) or at is None or holds(verts, (r := tuple(map(M.f32, at)))):
            continue
        near = [(x, y) for y in (next32(r[1], False), r[1], next32(r[1], True)) for x in (next32(r[0], False), r[0], next32(r[0], True))]
        held = sorted((gap2(at, q, float), k) for k, q in enumerate(near) if holds(verts, q))
        if held and seen.setdefault(key := (held[0][1], len(held) > 1 and held[0][0] == held[1][0]), 0) < 3:
            seen[key] += 1
            m.row("NavMesh::closest_point", "A", [token(mesh), points_token([p])], [points_text([mesh.closest_point(p)])], f"beside {key[0]}{', of two' if key[1] else ''}")


# ── baking, and costs ───────────────────────────────────────────────────────────────────────────────────────────────

def baking(m, rng):
    from sweeps.mesh import comb, outline, spiral, staircase, star
    def bake(points, note=""):
        cut = model.triangulate(points)
        m.row("NavMesh::bake", "S", [points_token(points)], REFUSED if cut is None else [token(model.NavMesh.bake(points))], note)
    for name, points in (("a square", square(0, 0, 10, 10)), ("clockwise", square(0, 0, 10, 10)[::-1]), ("a triangle", [(0, 0), (3, 0), (0, 3)]), ("an L", [(0, 0), (6, 0), (6, 3), (3, 3), (3, 6), (0, 6)]), ("nothing", []), ("a point", [(1, 1)]), ("two", [(0, 0), (1, 1)]),
                         ("a line", [(0, 0), (1, 1), (2, 2)]), ("two squares at a corner", square(0, 0, 1, 1)[:3] + [(2, 1), (2, 2), (1, 2), (1, 1), (0, 1)]), ("a bow", [(0, 0), (2, 2), (2, 0), (0, 2)]), ("a NaN", [(0, 0), (1, NAN), (1, 1)]), ("twenty", gon(20, 10.0)),
                         ("a point there twice inside a side", [(0, 0), (2, 0), (2, 0), (4, 0), (4, 4), (2, 1), (0, 4)])):
        bake(f32s(points), name)
    for k in range(170):
        points = outline(rng)
        if k % 3 == 0:
            points = [p for p in points for _ in range(rng.choice((1, 1, 1, 2)))] + points[:rng.choice((0, 1))]
        bake(points)
    for _ in range(170):
        side = rng.choice((2, 3, 3, 4))
        bake([(float(rng.randint(0, side)), float(rng.randint(0, side))) for _ in range(rng.randint(3, 8))])
    for points in (star(rng, 90, 50), staircase(rng, 25), comb(rng, 20), spiral(rng, 40), [q for a, b in zip(gon(40, 100.0), gon(40, 101.0)[1:] + gon(40, 101.0)[:1]) for q in (a, b)]):
        bake(f32s(points), "large")


COSTLY = (1.0, 2.5, .5, 0.0, -0.0, -3.0, LEAST, 2.0 ** -23, 2.0 ** -24, M.f32(1e-7), 7.0, HUGE, INF, -INF, NAN)


def costs(m, rng):
    """The least cost, which a search's estimate goes by, however the costs come and change: from bytes any is possible."""
    for k in range(150):
        n = rng.choice((0, 1, 2, 3, 5))
        pool = rng.choice((COSTLY, (1.0, .5, .25, 2.0), (2.0, 3.0, INF)))
        mesh = made(*((square(i, 0, 1, 1), [], M.f32(rng.choice(pool)), rng.choice((0, 0, 3, LAST))) for i in range(n)))
        if k % 10 == 9 and n:
            mesh.polys[-1].id = rng.choice((n, 0, LAST))
        before, sets = token(mesh), []
        for _ in range(rng.randint(0, 7)):
            i, c = rng.choice((*range(n), n, LAST)), M.f32(rng.choice(pool))
            sets.append(f"{i}:{M.bits32(c):08x}")
            mesh.set_poly_cost(i, c)
        m.row("NavMesh::set_poly_cost", "S", [before, G.s(",".join(sets))], [token(mesh), G.h(mesh.min_cost)])


def factors(m, rng):
    """An agent's factors. One set again changes in place, the first of those that a document has twice; a NaN is refused."""
    for _ in range(90):
        held = [(rng.choice((0, 1, 2, 3, LAST)), M.f32(rng.choice(COSTLY[:-2]))) for _ in range(rng.choice((0, 0, 1, 4)))]
        before, sets = [list(e) for e in held], []
        for _ in range(rng.randint(0, 9)):
            i, c = rng.choice((0, 1, 2, 5, 9, LAST)), M.f32(rng.choice(COSTLY))
            sets.append(f"{i}:{M.bits32(c):08x}")
            if not math.isnan(c):
                at = next((e for e in before if e[0] == i), None)
                at.__setitem__(1, c) if at else before.append([i, c])
        doc = lambda v: G.s(J.text("AreaCostMultiplier", [v])[0])  # noqa: E731
        found = [next((c for j, c in before if j == i), 1.0) for i in range(10)]
        m.row("AreaCostMultiplier", "S", [doc(held), G.s(",".join(sets))], [doc(before), G.s("".join(f"{M.bits32(c):08x}" for c in found))])


def filters(m, rng):
    """Filters after a row of changes: `+3` excludes, `-3` takes that back, `=1,2` is an include-only list, `~` clears that and `!` everything."""
    ids = (0, 1, 2, 3, 5, LAST)
    for _ in range(150):
        exclude, only = ([rng.choice(ids) for _ in range(rng.choice((0, 0, 1, 4)))] for _ in "ab")
        before, text = [list(exclude), list(only)], []
        for _ in range(rng.randint(0, 9)):
            way, i = rng.choice("+++---==~!"), rng.choice(ids)
            if way == "+":
                exclude += [i] if i not in exclude else []
            elif way == "-":
                exclude = [e for e in exclude if e != i]
            elif way == "=":
                only = [rng.choice(ids) for _ in range(rng.choice((0, 1, 2, 3)))]
            else:
                only, exclude = [], exclude if way == "~" else []
            text.append(way + (str(i) if way in "+-" else ",".join(map(str, only)) if way == "=" else ""))
        doc = lambda v: G.s(J.text("NavQueryFilter", v)[0])  # noqa: E731
        m.row("NavQueryFilter", "S", [doc(before), G.s(" ".join(text))], [doc([exclude, only]), G.s("".join(str(int((not only or i in only) and i not in exclude)) for i in range(10)))])


# ── bytes and documents ─────────────────────────────────────────────────────────────────────────────────────────────

def random_mesh(rng, n, odd=True):
    """Any values that the types hold."""
    number = lambda: M.from_bits32(rng.getrandbits(32)) if odd and rng.random() < .3 else M.f32(rng.uniform(-9, 9))  # noqa: E731
    ids = lambda: rng.choice((0, 1, 7, LAST, rng.randint(0, LAST)))  # noqa: E731
    mesh = model.NavMesh()
    for k in range(n):
        mesh.add_poly(model.NavPoly(rng.choice((k, k, k, ids())), [(number(), number()) for _ in range(rng.choice((0, 1, 3, 4, 6)))], [ids() for _ in range(rng.choice((0, 1, 2, 5)))], rng.choice((1.0, number())), rng.choice((0, ids()))))
    return mesh


def files(m, rng):
    """Bytes read and written again: both versions, cut off at every place, with counts that promise too much, and with bytes changed."""
    def read(data, note=""):
        again = N.rewrite(data) if data[:4] == b"RNAV" else None        # RNV3 is another type's
        m.row("NavMesh::from_bytes", "A", [G.s(data.hex())], [G.err("Deserialize")] if again is None else [G.s(again.hex())], note)
    some = [random_mesh(rng, n) for n in (0, 1, 1, 2, 3, 3, 5, 9)]
    for mesh in some:
        for version in (2, 1):
            read(bytes_of(mesh, version), f"version {version}")
    data = bytes_of(some[3])
    nan = bytearray(bytes_of(made((square(0, 0, 1, 1),))))
    for k, bits in ((20, 0x7FA00001), (24, 0xFFC12345), (52, 0x7F800001), (56, 0xFFFFFFFF)):
        nan[k:k + 4] = struct.pack("<I", bits)
    read(bytes(nan), "NaNs with a payload")
    for version in (2, 1):
        whole = bytes_of(some[4], version)
        for n in range(len(whole)):
            read(whole[:n], "cut off")
        read(whole + b"\0", "more behind it")
        read(whole + whole, "twice")
        for at in range(8, len(whole), 4):                      # some of these words are counts
            for word in (LAST, 2 ** 31, 2 ** 29, 2 ** 28 + 1, len(whole)):
                read(whole[:at] + struct.pack("<I", word) + whole[at + 4:], "a word changed")
    for head in (b"", b"RNAV", b"RNAV\2\0\0", b"RNAV\2\0\0\0", b"RNAV\0\0\0\0\0\0\0\0", b"RNAV\3\0\0\0\0\0\0\0", b"RNAV\2\0\0\1\0\0\0\0", b"RNV3\1\0\0\0\0\0\0\0", b"RNAW\2\0\0\0\0\0\0\0", b"rnav\2\0\0\0\0\0\0\0", b"RNAV\2\0\0\0\0\0\0\0", b"\0" * 12):
        read(head, "a head")
    for size, count, word in ((20, 2, 1), (19, 1, 0), (20, 1, 0), (16, 1, 0)):      # as many bytes as so many polygons need at least, or not
        for version in (1, 2):
            read(b"RNAV" + struct.pack("<II", version, count) + b"\0" * size, "zeros")
    for _ in range(250):
        broken = bytearray(data)
        for _ in range(rng.choice((1, 1, 2, 4))):
            broken[rng.randrange(len(broken))] = rng.choice((0, 1, 2, 255, rng.randrange(256)))
        read(bytes(broken), "bytes changed")


def documents(m, rng):
    """Documents of the four types and of an id, what is none, and what a mesh with numbers that are not finite is written as."""
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    cost = lambda: rng.choice((number(), 1.0, INF))  # noqa: E731
    ids = lambda: rng.choice((0, 1, 7, LAST))  # noqa: E731
    polys = [[ids(), [[number(), number()] for _ in range(n)], [ids() for _ in range(k)], cost(), ids()] for n, k in ((3, 1), (0, 0), (4, 2), (1, 0), (5, 3))]
    values = {"NavPoly": polys, "NavMesh": [[[p]] for p in polys[:2]] + [[[]], [polys], [polys[::-1]]], "AreaCostMultiplier": [[[[ids(), cost()] for _ in range(n)]] for n in (2, 0, 1, 5)],
              "NavQueryFilter": [[[ids() for _ in range(n)], [ids() for _ in range(k)]] for n, k in ((2, 1), (0, 0), (0, 3), (4, 0))]}
    poly = '{"id":%s,"vertices":%s,"neighbors":%s,"cost":%s,"layer":%s}'
    more = {"NavPoly": [poly % v for v in ((0, "[]", "[]", c, 0) for c in ("null", " null ", "nul", "NaN", "1e39", "-1e39", "1e400", "-0", "-5", "[null]", '"null"', "false"))]
            + [poly % v for v in ((-1, "[]", "[]", 1, 0), ("1.0", "[]", "[]", 1, 0), (2 ** 32, "[]", "[]", 1, 0), (LAST, "[]", "[]", 1, LAST), (0, "[]", "[]", 1, 2 ** 32), (0, "[]", "[]", 1, -1), (0, "[]", f"[{2 ** 32}]", 1, 0), (0, "[]", "[1,-1]", 1, 0), (0, "[]", "[1.5]", 1, 0),
                                  (0, "[]", '["1"]', 1, 0), (0, "[]", "[[1]]", 1, 0), (0, "[]", "[1,null]", 1, 0), (0, "[]", "{}", 1, 0), (0, "[]", f"[{2 ** 64}]", 1, 0), (0, "[[1,2],[3]]", "[]", 1, 0), (0, "[[1,2],[3,4,5]]", "[]", 1, 0), (0, "[[1,null]]", "[]", 1, 0), (0, "[1,2]", "[]", 1, 0),
                                  (0, '[{"x":1,"y":2}]', "[]", 1, 0), (0, "[[1e39,-1e39]]", "[]", 1, 0))],
            "NavMesh": ["{\"polys\":[%s]}" % x for x in (poly % (0, "[]", "[]", "null", 0), "null", "{}", "[]", "[0,[],[],1,0]", "[0,[],[],1]", "[0,[],[],1,0,0]", "[0,[],[],1,0],[1,[],[],2,0]", "0", ",")] + ['{"polys":{}}', '{"polys":null}', '{"polys":[],"min_cost":1}', "[[]]", "[[],1]", "[]"],
            "AreaCostMultiplier": ["{\"multipliers\":%s}" % x for x in ("[[0,null]]", "[[0,1],[0,2]]", "[[0]]", "[[0,1,2]]", "[0,1]", "[[-1,1]]", "[[4294967296,1]]", "[[0.0,1]]", "[[0,1e400]]", "[[0,1e39]]", "[[0,-2]]", '[{"0":1}]', "[null]", "[[null,1]]", "[[0,true]]", "{}")] + ["[[[1,2]]]"],
            "NavQueryFilter": ['{"exclude":%s,"include_only":%s}' % x for x in (("[0,0]", "[1,1]"), ("[-1]", "[]"), ("[]", "[4294967296]"), ("[1.0]", "[]"), ("null", "[]"), ("[]", "[null]"), ("[[0]]", "[]"))] + ["[[1],[2]]"]}
    for ty, some in values.items():
        docs = JSON.struct_docs(ty, some) if ty != "AreaCostMultiplier" and ty != "NavMesh" else [J.text(ty, v)[0].encode() for v in some]
        docs += [d.encode() for d in more[ty]]
        for doc in docs + JSON.mutations(docs[:len(some)], rng, 140):
            JSON.read_row(m, ty, doc)
    for text in ("0", "42", str(LAST), str(2 ** 32), "-1", "-0", "1.0", "[1]", "null", '"1"', '{"0":1}', "1e2"):
        JSON.read_row(m, "NavPolyId", text.encode())
    for mesh in [made((square(0, 0, 1, 1), [1], c), (square(1, 0, 1, 1), [0], 2.0, 5)) for c in COSTLY] + [random_mesh(rng, n) for n in (0, 1, 1, 2, 2, 3, 6)]:
        value = [[p.id, [list(v) for v in p.vertices], p.neighbors, p.cost, p.layer] for p in mesh.polys]
        m.row("serde_json::to_string<NavMesh>", "A", [token(mesh)], [G.s(J.text("NavMesh", [value])[0])])


def at_zero(m, rng):
    """Random points beside a side at zero, where the next f32 number is nearer than what f64 is off by."""
    for _ in range(40):
        mesh = model.NavMesh()
        mesh.add_poly(model.NavPoly(0, S.at_zero(rng)))
        m.row("NavMesh::random_point", "A", [token(mesh), points_token3(chances := list(S.on_a_side(rng, 1024)))], [points_text([mesh.random_point(*r) for r in chances])], "a side at zero")


def at_minus_zero(m):
    mesh = model.NavMesh()
    mesh.add_poly(model.NavPoly(0, [(-0.0, -0.0), (1.0, -1.0), (2.0, 1.0)]))
    chances = list(product((-0.0, 0.0, .5), repeat=3))
    m.row("NavMesh::random_point", "A", [token(mesh), points_token3(chances)], [points_text([mesh.random_point(*r) for r in chances])], "a corner at -0")


def emit():
    m = G.Module("mesh")
    polygons(m, random.Random(2201))
    meshes(m, random.Random(2202))
    baking(m, random.Random(2203))
    costs(m, random.Random(2204))
    factors(m, random.Random(2205))
    filters(m, random.Random(2206))
    files(m, random.Random(2207))
    documents(m, random.Random(2208))
    hairs(m, random.Random(2209))
    at_zero(m, random.Random(2210))
    at_minus_zero(m)
    return m
