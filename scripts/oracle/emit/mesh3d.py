"""The golden module `mesh3d`: polygons in space, what stands on them, the ground's height, random points, paths, and a mesh's bytes and documents
(mesh3d.rs).

The answers are the model's (model/mesh3d.py), which `sweep.py --only families/` holds to the truth: `in_space`, `space_paths`, `space_middles`,
`space_chances`, `folded` and `odd_families`. The bytes are model/navbytes.py's and the documents model/jsonread.py's. As in `mesh`, a mesh is a text, its bytes as
`to_bytes` writes them. Points are 24 hexadecimal digits each, and the answers to several questions one text, in which `-` stands for None.
"""
import math
import random
import struct
from itertools import product

import golden as G
import mpfr_ref as M
from model import jsontext as J
from model import mesh3d as solid
from model import navbytes as N
from model.mesh import NavPoly
from model.rules import PORT
from sweeps import families as S
from sweeps import mesh as Z
from sweeps.mesh import COSTS

from . import json as JSON
from .mesh import COSTLY, LAST, chance, hexed
from .mesh_search import paths_text
from .triangulate import HUGE, INF, LEAST, NAN

SLOPES = (0.0, 0.0, 1.0, -1.0, .5)


def f32s(points):
    return [tuple(map(M.f32, p)) for p in points]


def bytes_of(mesh):
    word = lambda x: struct.pack("<f", x)  # noqa: E731
    return N.write(b"RNV3", 1, [(p.id, [tuple(map(word, v)) for v in p.vertices], p.neighbors, word(p.cost), 0) for p in mesh.polys])


def token(mesh):
    return G.s(bytes_of(mesh).hex())


def points(some):
    return G.s(hexed(some))


def made(*polys):
    mesh = solid.NavMesh3D()
    for k, (ring, *more) in enumerate(polys):
        mesh.add_poly(NavPoly(k, f32s(ring), *more))
    return mesh


def slab(x0, z0, x1, z1, y=0.0, slope=0.0):
    return [(x, y + slope * (x - x0), z) for x, z in ((x0, z0), (x0, z1), (x1, z1), (x1, z0))]


# ── polygons ────────────────────────────────────────────────────────────────────────────────────────────────────────

def polygon(m, ring, ask, note=""):
    ring, ask = f32s(ring), f32s(ask)
    m.row("NavPoly3D::centroid", "A", [points(ring)], [G.h(M.f32(c)) for c in solid.centroid(ring)], note)
    m.row("NavPoly3D::normal", "A", [points(ring)], [G.h(M.f32(c)) for c in solid.normal(ring)], note)
    m.row("NavPoly3D::contains_point_projected", "S", [points(ring), points(ask)], [G.s("".join(str(int(solid.foot(ring, p))) for p in ask))], note)


def polygons(m, rng):
    far = [(0, 0, 0), (.5, .5, .5), (1, 1, 1), (0, 9, 0), (-1, 0, 2), (HUGE, 0, 0), (HUGE, HUGE, -HUGE), (NAN, 0, 0), (0, INF, 0), (0, 0, -INF)]
    bent = [(0.0, 3.0, 3.0481178760528564), (3.0, 4.5, 3.0481178760528564), (3.0, 4.5, 2.0), (1.7165616750717163, 3.858280897140503, 2.0), (0.0, 3.0, 2.0)]
    needle = [(5.724587917327881, 5.724587917327881, 0.6033843159675598), (7.641849994659424, 7.845730781555176, 0.39950358867645264), (7.760960578918457, 7.977507591247559, 0.3868374824523926)]
    for note, ring in (("nothing", []), ("a point", [(3, 4, 5)]), ("two", [(0, 0, 0), (4, 2, 1)]), ("a line", [(0, 0, 0), (1, 1, 1), (2, 2, 2)]), ("one point thrice", [(7, 7, 7)] * 3), ("level", slab(0, 0, 1, 1)), ("the other way", slab(0, 0, 1, 1)[::-1]),
                       ("a ramp", slab(0, 0, 10, 10, 0, 1)), ("a wall", [(0, 0, 0), (0, 5, 0), (0, 5, 5), (0, 0, 5)]), ("a wall along x", [(0, 0, 0), (5, 0, 0), (5, 5, 0), (0, 5, 0)]), ("a corner in a side first", [(0, 0, 0), (1, 0, 0), (2, 0, 0), (2, 0, 2), (0, 0, 2)]),
                       ("a corner twice", [(0, 0, 0), (0, 0, 0), (0, 0, 4), (4, 4, 4), (4, 4, 4), (4, 4, 0)]), ("not quite flat", [(0, 0, 0), (0, 0, 4), (4, 1, 4), (4, 0, 0)]), ("folded over", [(0, 0, 0), (0, 0, 4), (4, 0, 4), (4, 0, 0), (2, 0, 6)]),
                       ("far away", slab(1e6, -1e6, 1e6 + 1, 1 - 1e6, 1e6, .5)), ("the largest", slab(-HUGE, -HUGE, HUGE, HUGE)), ("the largest, upright", [(0, -HUGE, -HUGE), (0, HUGE, -HUGE), (0, HUGE, HUGE), (0, -HUGE, HUGE)]), ("the least", slab(0, 0, LEAST, LEAST)),
                       ("zeros of both signs", [(-0.0, -0.0, -0.0)] * 3), ("a zero below 0", [(-0.0, -0.0, -0.0)]), ("its middle at a zero", [(-1, -0.0, -1), (-1, -0.0, 1), (1, -0.0, 1), (1, -0.0, -1)]), ("a NaN", [(0, 0, 0), (0, NAN, 1), (1, 0, 1)]), ("an infinity", [(0, 0, 0), (0, 0, 1), (INF, 0, 1)]), ("an infinity on a slope", [(0, 0, 0), (1, 2, 3), (INF, 5, 6)]), ("an infinity across", [(1, HUGE, 0), (-1, 2, 1), (-1, 1, INF)]),
                       ("bent", bent), ("a needle", needle), ("by thirds", [(a / 3, b / 3, c / 3) for a, b, c in ((1, 5, 2), (2, 10, 4), (4, 20, 8))])):
        polygon(m, ring, [p for p in ring if all(map(math.isfinite, p))][:6] + far + [(8, 11, 5), (9.5, 10.5, 5), (10, 10.5, 5), (1.4502311944961548, 3.7251155376434326, 2.0), (0.2679264545440674, -0.3123320937156677, 1.183642864227295)], note)
    for case in range(150):                                     # what the sweeps ask of: ground of every kind, needles, corners of any scale
        ring = rng.choice(rng.choice((S.lifted(rng, PORT).polys,))).vertices if case % 3 else rng.choice(S.slivers(rng)) if case % 2 else [tuple(M.f32(rng.uniform(-9, 9) * rng.choice((1, 1, 1e3))) for _ in range(3)) for _ in range(rng.choice((3, 3, 5)))]
        ask = []
        for _ in range(24):                                     # on a side, on the line of one, beside it, and then any way off the plane
            k, w = rng.randrange(len(ring)), rng.choice((0.0, 1.0, .5, rng.random(), rng.uniform(-1, 2)))
            p, n = [a + w * (b - a) for a, b in zip(ring[k], ring[k - 1])], solid.normal(ring)
            size, up = max(max(c) - min(c) for c in zip(*ring)) or 1.0, rng.choice((0, 0, 1, -1, rng.uniform(-9, 9)))
            ask.append(tuple(c + up * size * d + rng.choice((0, 0, 0, size * rng.uniform(-.3, .3), size * 1e-7)) for c, d in zip(p, n)))
        polygon(m, ring, ask)
    for _ in range(80):                                         # a foot exactly on a slanted side, in whole numbers
        a, u, w = ([rng.randint(-2000, 2000) for _ in range(3)] for _ in range(3))
        n = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0])
        polygon(m, [a, [x + 4 * y for x, y in zip(a, u)], [x + 4 * y for x, y in zip(a, w)]], [[x + j * y + s * z for x, y, z in zip(a, u, n)] for j in range(-1, 6) for s in (0, 1, -1)])


# ── a mesh's points ─────────────────────────────────────────────────────────────────────────────────────────────────

def text(some):
    return G.s(",".join("-" if p is None else str(p) if isinstance(p, int) else hexed([p if isinstance(p, tuple) else (p,)]) for p in some))


def asked(m, mesh, ask, chances, note=""):
    t, ask = token(mesh), f32s(ask)
    m.row("NavMesh3D::find_poly_at", "S", [t, points(ask)], [text([mesh.find_poly_at(p) for p in ask])], note)
    m.row("NavMesh3D::snap_to_surface", "A", [t, points(ask)], [text([mesh.snap_to_surface(p) for p in ask])], note)
    m.row("NavMesh3D::sample_height", "A", [t, points([(p[0], p[2]) for p in ask])], [text([mesh.sample_height(p[0], p[2]) for p in ask])], note)
    m.row("NavMesh3D::random_point", "A", [t, points(chances)], [text([mesh.random_point(*r) for r in chances])], note)


def ways(m, mesh, pairs, note=""):
    pairs = [tuple(f32s(p)) for p in pairs]
    m.row("NavMesh3D::find_path", "S", [token(mesh), points([p for pair in pairs for p in pair])], [paths_text([mesh.find_path(a, b) for a, b in pairs])], note)


def named():
    """Meshes with one odd thing each."""
    tower = [(slab(0, 0, 10, 10, 5), []), (slab(0, 0, 10, 10), []), (slab(0, 0, 10, 10), [])]
    roof = [(slab(0, 0, 4, 4, 0, 1), [1]), (slab(4, 0, 8, 4, 4, -1), [0]), (slab(0, 0, 8, 4), [])]
    row = lambda *costs: [(slab(2 * k, 0, 2 * k + 2, 2), [j for j in (k - 1, k + 1) if 0 <= j < len(costs)], M.f32(c)) for k, c in enumerate(costs)]  # noqa: E731
    out = [("empty", made()), ("floors", made(*tower)), ("a roof over a floor", made(*roof)), ("a wall", made(([(0, 0, 0), (0, 5, 0), (0, 5, 5), (0, 0, 5)], []))), ("a corner twice", made(([(0, 0, 0), (0, 0, 0), (0, 0, 4), (4, 4, 4), (4, 4, 4), (4, 4, 0)], []))),
           ("no area", made(([(0, 0, 0), (1, 1, 1), (2, 2, 2)], []), ([(3, 3, 3)] * 4, []))), ("the largest", made((slab(-HUGE, -HUGE, HUGE, HUGE), []))), ("the least", made((slab(0, 0, LEAST, LEAST), []))), ("a hair off a side", made(([(-1, 0, -1), (3, 0, 3), (3, 0, -1)], [])))]
    for costs in ((1, 1, 1), (1, INF, 1), (1, NAN, 1), (1, -5, 1), (0, 0, 0), (INF, 1, 1), (1, 1, INF), (INF, INF, INF), (.5, 1, 1), (1, .25, 1), (LEAST, LEAST, LEAST), (HUGE, HUGE, HUGE)):
        out.append((f"costs {costs}", made(*row(*costs))))
    for name, ring in (("no corners", []), ("a point", [(3, 0, 1)]), ("a line", [(2, 0, 0), (4, 0, 2)]), ("a corner that is nowhere", [(2, 0, 0), (2, NAN, 2), (4, 0, 2)]), ("a corner without end", [(2, 0, 0), (2, 0, 2), (INF, 0, 2)]), ("a first corner without end", [(-INF, 0, 0), (2, 0, 2), (4, 0, 2)])):
        torn = row(1, 1, 1)
        torn[1] = (ring, [0, 2])
        out.append((f"{name} between", made(*torn)))
    for ids in ((10, 11, 12), (5, 1, 2), (0, 0, 0), (2, 1, 0), (0, 1, 7), (0, 7, 2)):
        mesh = made(*row(1, 1, 1))
        for p, k in zip(mesh.polys, ids):
            p.id = k
        out.append((f"ids {ids}", mesh))
    for wide, up in ((1e6, 0.0), (1.0, 1e6), (1.0, 1.0)):       # level to the last place of the largest number: of the ground, or of the point
        for lift in (.2, 4.7e-7, 5e-7, 2.4e-7):
            out.append((f"a step of {lift}, {wide} wide", made((slab(0, 0, 1, 1), [1]), (slab(1, 0, 1 + wide, 1, lift), [0]))))
    return out


def meshes(m, rng):
    here = [(1, 0, 1), (1, 9, 1), (1, -9, 1), (5, 0, 5), (5, 4.8, 5), (5, 2.5, 5), (5, -9, 5), (4, 4, 2), (4, 4.0000005, 2), (4, 90, 2), (0, 0, 0), (2, 0, 1), (3, 0, 1), (5, 0, 1), (4, 1, 1), (0, 9, 2), (1, 2, 2), (-3, -1, 5), (1e-30, 0, 2e-30), (1e-30, 0, 1e-30), (2e-30, 5, 1e-30), (1, 1e6, .5), (1, 0, .5), (1, 1, .5),
            (HUGE, 0, 0), (0, HUGE, 0), (HUGE, HUGE, HUGE), (NAN, 0, 1), (1, NAN, 1), (1, INF, 1), (1, 0, -INF), (-0.0, -0.0, -0.0)]
    fixed = [tuple(map(M.f32, r)) for r in ((.5, .5, .5), (0, 0, 0), (1, 1, 1), (.999, .7, .2), (.1, .2, .7), (.5, .3, .7), (NAN, .5, .25), (5, .5, .25), (-1, .5, .25), (.5, 7, .25), (.5, NAN, .25), (.5, -1, .25), (.5, .5, 5), (.5, .5, -5), (INF, INF, INF), (-INF, -INF, NAN))]
    for note, mesh in named():
        asked(m, mesh, here, fixed, note)
        some = [p for p in here if abs(p[0]) < 1e30 or p[0] != p[0]]
        ways(m, mesh, [(a, b) for a in some[:3] + some[7:16] for b in some[7:16] + some[-9:]], note)
    for case in range(170):
        mesh = S.lifted(rng, PORT)
        costs = COSTS[rng.choice(list(COSTS))]
        for p in mesh.polys:
            p.cost = M.f32(rng.choice(costs))
            rng.shuffle(p.neighbors)
            if rng.random() < .03:
                p.neighbors.append(rng.choice((p.id, 99, LAST)))
        mesh.min_cost = min(p.cost for p in mesh.polys)
        if rng.random() < .06:
            rng.choice(mesh.polys).id = rng.choice((99, 0))
        ask = [S.stand(rng, mesh, .3) for _ in range(14)]
        asked(m, mesh, ask, [tuple(chance(rng, .03) for _ in range(3)) for _ in range(14)])
        pairs = [(S.stand(rng, mesh), S.stand(rng, mesh)) for _ in range(9)]
        ways(m, mesh, [(mesh.snap_to_surface(a) or a if rng.random() < .3 else a, b) for a, b in pairs])
    for _ in range(40):                                         # needles far out, whose own f32 points may be none's
        mesh = made(*((r, []) for r in S.slivers(rng)))
        asked(m, mesh, [S.stand(rng, mesh, .1) for _ in range(8)], [tuple(chance(rng) for _ in range(3)) for _ in range(20)], "slivers")
    for _ in range(40):                                         # triangles a few f32 steps wide, whose random points often round to beside them
        mesh = made(*(([[rng.uniform(-9, 9) * 1e-44 for _ in range(3)] for _ in range(3)], []) for _ in range(rng.choice((1, 2)))))
        asked(m, mesh, [], [tuple(chance(rng) for _ in range(3)) for _ in range(24)], "a few steps wide")


def folded(m, rng):
    """Polygons that are folded back on themselves, by themselves and beside others: nothing is on them, and they get no random point. One that is
    folded in part gets as many as its area along the normal is worth."""
    quad = [(1000000.0, 0, 0), (1000005.06, 0, 5), (1000010.0, 0, 10), (1000005.04, 0, 5)]
    spike = [(0, 0, 0), (0, 0, 1), (9, 0, 1), (1, 0, 1), (1, 0, 0)]
    for k in range(24):
        ring, note = (quad, "a thin quad far out") if k == 0 else (spike, "a spike") if k < 4 else (S.there_and_back(rng), "folded up")
        far = [tuple(c + rng.uniform(-90, 90) for c in ring[0]) for _ in range(4)]
        if k > 3 or k == 0:
            polygon(m, ring, ring + far, note)
        x, y, z = ring[0]
        beside = slab(x + 20, z, x + 20 + rng.choice((1, 3, 9)), z + 1, y)
        for mesh in (made((ring, [])), made((ring, []), (beside, [])), made((beside, []), (ring, []))):
            asked(m, mesh, ring + far, [(M.f32((j + .5) / 16), M.f32(rng.random()), M.f32(rng.random())) for j in range(16)], note)


def at_zero(m, rng):
    """Random points beside a side at zero, where the next f32 number is nearer than what f64 is off by."""
    for _ in range(40):
        rise, axis = rng.choice((0.0, .5, -1.0, 2.0)), rng.randrange(2)
        mesh = made(([(x, M.f32(rise * (x, z)[axis]), z) for x, z in Z.at_zero(rng)], []))
        asked(m, mesh, [], list(Z.on_a_side(rng, 64)), "a side at zero")
    asked(m, made(([(-0.0, -0.0, -0.0), (1, -1, 2), (-2, 1, -1)], [])), [], list(product((-0.0, 0.0, .5), repeat=3)), "a corner at -0")


def ties(m, rng):
    """Two ways round whose costs are all but equal, as in the sweep `space_middles`; and boards, on which many paths cost the same."""
    for _ in range(24):
        far, step = rng.choice(((0, 2.0 ** -8), (1e4, 2.0 ** -10), (1e6, .0625), (8e6, .5)))
        tri = lambda x, y, z: [tuple(M.f32(s * far + 8 * step * (c + d + rng.randint(-4, 4) / 8)) for s, c, d in zip((1, -1, 1), (x, y, z), e)) for e in ((-1, 0, -1), (0, 0, 1), (1, 0, -1))]  # noqa: E731
        first, last = tri(0, 0, 0), tri(8, 0, 0)

        def cost(v):
            c = [solid.middle(s) for s in (first, v, last)]
            return solid.between(c[0], c[1], float) + solid.between(c[1], c[2], float)
        found = sorted((cost(v), s, v) for s in (4, -4) for v in (tri(4, 0, s) for _ in range(300)))
        _, over, under = min((r[0] - p[0], p[2], r[2]) for p, r in zip(found, found[1:]) if p[1] != r[1] and p[0] != r[0])
        mesh = made(*((v, beside) for v, beside in ((first, [1, 2]), (over, [0, 3]), (under, [0, 3]), (last, [1, 2]))))
        a, b = (tuple(sum(c) / 3 for c in zip(*v)) for v in (first, last))
        ways(m, mesh, [(a, b), (b, a)], "two ways that all but cost the same")
    for case in range(40):
        w, h, lift = rng.randint(2, 6), rng.randint(2, 6), rng.choice(SLOPES)
        mesh = solid.NavMesh3D()
        for k in range(w * h):
            x, z = k % w, k // w
            beside = [j for j, on in ((k - 1, x > 0), (k + 1, x < w - 1), (k - w, z > 0), (k + w, z < h - 1)) if on]
            rng.shuffle(beside)
            mesh.add_poly(NavPoly(k, f32s(slab(x, z, x + 1, z + 1, lift * x, lift)), beside, M.f32(rng.choice((1, 1, 1, 2, INF)) if case % 2 else 1)))
        ask = lambda: (rng.randint(0, 2 * w) / 2, rng.choice((0, 0, 3)), rng.randint(0, 2 * h) / 2)  # noqa: E731
        ways(m, mesh, [(ask(), ask()) for _ in range(12)], "a board")


# ── bytes and documents ─────────────────────────────────────────────────────────────────────────────────────────────

def random_mesh(rng, n, odd=True):
    number = lambda: M.from_bits32(rng.getrandbits(32)) if odd and rng.random() < .3 else M.f32(rng.uniform(-9, 9))  # noqa: E731
    ids = lambda: rng.choice((0, 1, 7, LAST, rng.randint(0, LAST)))  # noqa: E731
    mesh = solid.NavMesh3D()
    for k in range(n):
        mesh.add_poly(NavPoly(rng.choice((k, k, k, ids())), [(number(), number(), number()) for _ in range(rng.choice((0, 1, 3, 4, 6)))], [ids() for _ in range(rng.choice((0, 1, 2, 5)))], rng.choice((1.0, number()))))
    return mesh


def files(m, rng):
    """Bytes read and written again: whole, cut off at every place, with counts that promise too much, and with bytes changed."""
    def read(data, note=""):
        again = N.rewrite(data) if data[:4] == b"RNV3" else None
        m.row("NavMesh3D::from_bytes", "A", [G.s(data.hex())], [G.err("Deserialize")] if again is None else [G.s(again.hex())], note)
    some = [random_mesh(rng, n) for n in (0, 1, 1, 2, 3, 3, 5, 9)]
    for mesh in some:
        read(bytes_of(mesh))
    nan = bytearray(bytes_of(made((slab(0, 0, 1, 1), []))))
    for k, bits in ((20, 0x7FA00001), (24, 0xFFC12345), (64, 0x7F800001), (72, 0xFFFFFFFF)):
        nan[k:k + 4] = struct.pack("<I", bits)
    read(bytes(nan), "NaNs with a payload")
    whole = bytes_of(some[4])
    for n in range(len(whole)):
        read(whole[:n], "cut off")
    read(whole + b"\0", "more behind it")
    read(whole + whole, "twice")
    for at in range(8, len(whole), 4):
        for word in (LAST, 2 ** 31, 2 ** 29, 2 ** 28 + 1, len(whole)):
            read(whole[:at] + struct.pack("<I", word) + whole[at + 4:], "a word changed")
    for head in (b"", b"RNV3", b"RNV3\1\0\0", b"RNV3\1\0\0\0", b"RNV3\0\0\0\0\0\0\0\0", b"RNV3\2\0\0\0\0\0\0\0", b"RNV3\1\0\0\1\0\0\0\0", b"RNAV\1\0\0\0\0\0\0\0", b"RNV4\1\0\0\0\0\0\0\0", b"rnv3\1\0\0\0\0\0\0\0", b"RNV3\1\0\0\0\0\0\0\0", b"\0" * 12):
        read(head, "a head")
    for size, count in ((16, 1), (15, 1), (16, 2), (32, 2), (12, 1)):
        read(b"RNV3" + struct.pack("<II", 1, count) + b"\0" * size, "zeros")
    data = bytes_of(some[3])
    for _ in range(220):
        broken = bytearray(data)
        for _ in range(rng.choice((1, 1, 2, 4))):
            broken[rng.randrange(len(broken))] = rng.choice((0, 1, 2, 255, rng.randrange(256)))
        read(bytes(broken), "bytes changed")


def documents(m, rng):
    number = lambda: M.f32(rng.choice((rng.uniform(-9, 9), .5, 1.0, -0.0, 10.0 ** rng.uniform(-9, 9))))  # noqa: E731
    ids = lambda: rng.choice((0, 1, 7, LAST))  # noqa: E731
    polys = [[ids(), [[number() for _ in "xyz"] for _ in range(n)], [ids() for _ in range(k)], rng.choice((number(), 1.0, INF))] for n, k in ((3, 1), (0, 0), (4, 2), (1, 0), (5, 3))]
    poly = '{"id":%s,"vertices":%s,"neighbors":%s,"cost":%s}'
    docs = JSON.struct_docs("NavPoly3D", polys)
    more = [poly % v for v in ((0, "[]", "[]", c) for c in ("null", "nul", "1e39", "-1e39", "1e400", "-0", "-5", "[null]", '"null"', "false"))] + [poly % v for v in (
        (-1, "[]", "[]", 1), ("1.0", "[]", "[]", 1), (2 ** 32, "[]", "[]", 1), (LAST, "[]", "[]", 1), (0, "[]", f"[{2 ** 32}]", 1), (0, "[]", "[1,-1]", 1), (0, "[[1,2,3],[4,5]]", "[]", 1), (0, "[[1,2,3],[4,5,6,7]]", "[]", 1), (0, "[[1,2,null]]", "[]", 1), (0, "[1,2,3]", "[]", 1),
        (0, '[{"x":1,"y":2,"z":3}]', "[]", 1), (0, "[[1e39,-1e39,1]]", "[]", 1), (0, "[[1,2,1e400]]", "[]", 1))] + ["[0,[],[],1]", "[0,[],[]]", "[0,[],[],1,0]", '{"id":0,"vertices":[],"neighbors":[],"cost":1,"layer":3}']
    for doc in docs + [d.encode() for d in more] + JSON.mutations(docs[:len(polys)], rng, 140):
        JSON.read_row(m, "NavPoly3D", doc)
    docs = [J.text("NavMesh3D", v)[0].encode() for v in [[[p]] for p in polys[:2]] + [[[]], [polys], [polys[::-1]]]]
    more = ["{\"polys\":[%s]}" % x for x in (poly % (0, "[]", "[]", "null"), "null", "{}", "[]", "[0,[],[],1]", "[0,[],[]]", "[0,[],[],1],[1,[],[],2]", "0", ",")] + ['{"polys":{}}', '{"polys":null}', '{"polys":[],"min_cost":1}', "[[]]", "[[],1]", "[]"]
    for doc in docs + [d.encode() for d in more] + JSON.mutations(docs, rng, 140):
        JSON.read_row(m, "NavMesh3D", doc)
    for mesh in [made((slab(0, 0, 1, 1), [1], c), (slab(1, 0, 2, 1), [0], 2.0)) for c in COSTLY] + [random_mesh(rng, n) for n in (0, 1, 1, 2, 2, 3, 6)]:
        value = [[p.id, [list(v) for v in p.vertices], p.neighbors, p.cost] for p in mesh.polys]
        m.row("serde_json::to_string<NavMesh3D>", "A", [token(mesh)], [G.s(J.text("NavMesh3D", [value])[0])])


def emit():
    m = G.Module("mesh3d")
    polygons(m, random.Random(2901))
    meshes(m, random.Random(2902))
    at_zero(m, random.Random(2906))
    ties(m, random.Random(2903))
    files(m, random.Random(2904))
    documents(m, random.Random(2905))
    folded(m, random.Random(2907))
    return m
