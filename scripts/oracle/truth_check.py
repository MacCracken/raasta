"""Checks every reference solver of the truth gate against a second method (port plan §3.1).

    python3 -I -B scripts/oracle/truth_check.py               # every check, about half a minute on 16 cores; exit 1 on a failure
    python3 -I -B scripts/oracle/truth_check.py --only orca    # the checks whose names hold this
    python3 -I -B scripts/oracle/truth_check.py --self-test    # each planted fault must fail the check named beside it

The second method shares no code with the solver beyond the exact numbers, which `numbers` checks first. Where one exists it is a
proof: multipliers for ORCA, a separating direction for a distance. Otherwise it is a slower method (every path, every pair)
or bounds from both sides. Seeds are fixed, so a failure repeats.
"""
import argparse
import heapq
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
import time
import traceback
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from decimal import Decimal, localcontext
from fractions import Fraction as F
from itertools import product
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import mpfr_ref as M  # noqa: E402
from truth import bake, bridge, draw, exact, grid, mesh, motion, orca, outline, plane, space, walk  # noqa: E402
from truth import real as R  # noqa: E402
from truth.exact import Roots, Steps, Wrong, root  # noqa: E402

CHECKS = {}


def check(parts):
    """A check run in `parts` pieces, each with its own seed. It returns the number of cases and raises on a failure."""
    def add(fn):
        CHECKS[fn.__name__] = (fn, parts)
        return fn
    return add


def refuses(fn, *args, by=Wrong):
    """Whether a judge refuses an answer; `by` ArithmeticError, whether a solver refuses to stand by its own."""
    try:
        fn(*args)
    except by:
        return True
    return False


def f32(rng, lo, hi):
    return M.f32(rng.uniform(lo, hi))


# ── exact numbers ───────────────────────────────────────────────────────────────────────────────────────────────────

def dec(x):
    x = F(x) if not isinstance(x, R.Real) else R.ratio(x)
    return Decimal(x.numerator) / Decimal(x.denominator)


def close(a, b, digits=60):
    return abs(a - b) <= Decimal(10) ** -digits * (1 + abs(b))


@check(2)
def numbers(rng):
    """Roots against 200 decimal digits, equal sums written differently, and Steps against Roots on the closest pairs there are."""
    with localcontext() as c:
        c.prec = 200
        n = 0
        for _ in range(1500):
            sums = []
            for _ in range(2):
                terms = [(F(rng.randint(-9, 9), rng.randint(1, 9)), F(rng.randint(1, 60), rng.choice((1, 2, 3, 4, 9)))) for _ in range(4)]
                value = sum((dec(k) * dec(r).sqrt() for k, r in terms), Decimal(0))
                sums.append((sum((root(r) * k for k, r in terms), exact.ZERO), value))
            (a, x), (b, y) = sums
            want = 0 if abs(x - y) < Decimal(10) ** -150 else 1 if x > y else -1
            assert (a - b).sign() == want and (a < b, a == b, a > b) == (want < 0, want == 0, want > 0), (a, b)
            assert math.isclose(float(a), float(x), rel_tol=1e-15, abs_tol=1e-300), (float(a), x)
            n += 1
        for k in range(1, 200):                                 # √(k²m) = k√m, and a sum taken apart again is 0
            m = rng.randint(2, 10 ** 12)
            assert root(k * k * m) == root(m) * k and not (root(k * k * m) - root(m) * k).terms
            # The same sum in other words, whose parts are rounded differently.
            terms = [(F(rng.randint(1, 9), rng.randint(1, 9)), rng.randint(2, 99), rng.randint(3, 99)) for _ in range(3)]
            one, two = (sum((root(r * j ** e) * (c / j ** (e // 2)) for c, r, j in terms), exact.ZERO) for e in (0, 2))
            assert one == two and not one < two and not one > two, terms
            assert (root(F(m, 7)) + root(k) - root(k) - root(F(4 * m, 28))).sign() == 0
        # Three roots that all but cancel. The parts are rounded down one by one, so only the error's bound tells the sign.
        fine = Decimal(10) ** 60
        for _ in range(100):
            k1, k2 = rng.randint(1, 10 ** 6), rng.randint(1, 10 ** 6)
            c = F(int((k1 * dec(2).sqrt() + k2 * dec(3).sqrt()) / dec(5).sqrt() * fine), 10 ** 60)
            x = root(2) * k1 + root(3) * k2
            for less, want in ((c, 1), (c + F(1, 10 ** 60), -1)):
                y = root(5) * less
                assert (x - y).sign() == want and (x > y) == (want > 0) and (y < x) == (want > 0), (k1, k2, want)
        # The convergents p/q of √2 give the smallest differences p − q√2 that whole numbers have.
        p, d = 1, 1
        for _ in range(40):
            p, d = p + 2 * d, p + d
            s = Steps(4 * (p + d))
            assert (p * s.one > d * s.two) == (p * p > 2 * d * d) and p * s.one != d * s.two
            assert abs(s.ratio(p * s.one - d * s.two)) < F(1, d)
        for _ in range(3000):
            most = 10 ** rng.randint(1, 9)
            s, a, b = Steps(3 * most), *(tuple(rng.randint(-most, most) for _ in range(3)) for _ in range(2))
            if rng.random() < .3:
                b = tuple(x + rng.randint(-1, 1) for x in a)
            key = [sum(x * u for x, u in zip(v, (s.one, s.two, s.three))) for v in (a, b)]
            real = (root(1) * (a[0] - b[0]) + root(2) * (a[1] - b[1]) + root(3) * (a[2] - b[2])).sign()
            assert (key[0] > key[1]) - (key[0] < key[1]) == real, (a, b)
            n += 1
    return n


def taylor(x, odd):
    """sin (odd) or cos of a Decimal, by its series."""
    term, out, k = (x, x, 1) if odd else (Decimal(1), Decimal(1), 0)
    while abs(term) > Decimal(10) ** -120:
        term *= -x * x / ((k + 1) * (k + 2))
        out, k = out + term, k + 2
    return out


@check(1)
def reals(rng):
    """Real against decimal arithmetic, sin and cos against their series, π against Machin's formula, and exact conversion."""
    n = 0
    with localcontext() as c, R.wide_range():
        c.prec = 140
        for _ in range(3000):
            a, b = (F(M.f32(rng.uniform(-1, 1) * 10 ** rng.randint(-20, 20))) or F(1) for _ in range(2))
            x, y = R.Real(a), R.Real(b)
            for got, want in ((x + y, dec(a) + dec(b)), (x - y, dec(a) - dec(b)), (x * y, dec(a) * dec(b)), (x / y, dec(a) / dec(b)),
                              (R.sqrt(abs(x)), abs(dec(a)).sqrt()), (R.hypot(x, y), (dec(a) ** 2 + dec(b) ** 2).sqrt())):
                assert close(dec(got), want, 70), (a, b)
            assert R.ratio(x) == a and (x < y, x == y, x > y) == (a < b, a == b, a > b)
            n += 1
        for _ in range(200):
            x = F(M.f32(rng.uniform(-7, 7)))
            assert close(dec(R.sin(R.Real(x))), taylor(dec(x), True)) and close(dec(R.cos(R.Real(x))), taylor(dec(x), False)), x
            t = R.atan2(R.sin(R.Real(x)), R.cos(R.Real(x)))
            assert close(dec(R.sin(t)), taylor(dec(x), True))
            n += 1

        def arctan_of_inverse(k):
            return sum((Decimal((-1) ** i) / ((2 * i + 1) * Decimal(k) ** (2 * i + 1)) for i in range(100)), Decimal(0))
        assert close(dec(R.pi()), 16 * arctan_of_inverse(5) - 4 * arctan_of_inverse(239), 70)
        for bad in (lambda: R.Real(1) / 0, lambda: R.sqrt(R.Real(-1)), lambda: R.Real(math.nan)):
            try:
                bad()
            except ArithmeticError:
                continue
            raise AssertionError("a Real without a value was carried along")
    return n


# ── grids ───────────────────────────────────────────────────────────────────────────────────────────────────────────

def above(x, y):
    """Whether a + b√2 + c√3 > 0 for x − y, by squaring until only whole numbers are left."""
    a, b, c = (p - q for p, q in zip(x, y))

    def two(a, b):                                              # the sign of a + b√2
        if a >= 0 and b >= 0:
            return 1 if a or b else 0
        if a <= 0 and b <= 0:
            return -1
        s = a * a - 2 * b * b
        return (1 if s > 0 else -1) * (1 if a > 0 else -1)
    left, right = two(a, b), -c                                 # a + b√2 against right·√3
    if left <= 0 <= right:
        return False
    if left >= 0 >= right:
        return bool(left or right)
    s = two(a * a + 2 * b * b - 3 * c * c, 2 * a * b)
    return s > 0 if left > 0 else s < 0


def steps_of(size, is_open, costs, diagonal):
    """{cell: [(cell, axes)]} by the rule in words: every cell of the box between two neighbours is open."""
    cells = set(c for c in product(*map(range, size))
                if is_open[sum(v * math.prod(size[:k]) for k, v in enumerate(c))])
    out = {c: [] for c in cells}
    for a in cells:
        for b in cells:
            far = [abs(x - y) for x, y in zip(a, b)]
            if max(far) == 1 and (diagonal or sum(far) == 1):
                box = product(*(range(min(x, y), max(x, y) + 1) for x, y in zip(a, b)))
                if cells.issuperset(box):
                    out[a].append((b, sum(far)))
    return out


def random_map(rng, size, walls=.3):
    n = math.prod(size)
    kind = rng.randrange(4)
    costs = None if kind == 0 else [rng.choice(((1.0,), (.25, .5, 1.0, 3.0), (.1, 1.0, 5.0, math.inf))[kind - 1]) for _ in range(n)]
    if costs and kind == 3:
        costs = [M.f32(c) for c in costs]
    return [rng.random() > walls for _ in range(n)], costs, rng.random() < .8


@check(8)
def grid_costs(rng):
    """Dijkstra against every simple path on tiny maps, and against relaxation of every step until nothing changes on larger
    ones, both with whole numbers compared by squaring; and the least cost to a goal against the least cost from each cell."""
    n = 0
    for round_ in range(60):
        small = round_ % 2 == 0
        size = rng.choice(((3, 3), (4, 2), (2, 2, 2)) if small else ((7, 6), (5, 9), (3, 2, 2), (4, 3, 3), (12, 2)))
        is_open, costs, diagonal = random_map(rng, size)
        diagonal = diagonal or len(size) == 3
        g = grid.Grid(size, is_open, costs, diagonal)
        steps = steps_of(size, is_open, costs, diagonal)
        if not steps:
            continue
        unit = F(1, 10 ** 9)
        weight = {c: 1 if costs is None else costs[g.index(c)] for c in steps}
        scale = math.lcm(*(F(w).denominator for w in weight.values() if w != math.inf), 1)
        weight = {c: None if w == math.inf else int(F(w) * scale) for c, w in weight.items()}
        start = rng.choice(sorted(steps))
        best = {start: (0, 0, 0)}

        def better(cost, b):
            return weight[b] is not None and (b not in best or above(best[b], cost))

        def then(cost, axes, b):
            return tuple(c + (weight[b] or 0) * (k == axes - 1) for k, c in enumerate(cost))
        if small:
            def walk(a, cost, seen):
                for b, axes in steps[a]:
                    if b not in seen and weight[b] is not None:
                        c = then(cost, axes, b)
                        if better(c, b):
                            best[b] = c
                        walk(b, c, seen | {b})
            walk(start, (0, 0, 0), {start})
        else:
            todo = {start}
            while todo:
                a = todo.pop()
                for b, axes in steps[a]:
                    c = then(best[a], axes, b)
                    if better(c, b):
                        best[b] = c
                        todo.add(b)
        got = {g.cell(i): k for i, k in g.costs_from(start).items()}
        assert set(got) == set(best), (size, start)
        for c, (a, b, d) in best.items():
            want = F(a, scale) + F(b, scale) * F(math.isqrt(2 * 10 ** 60), 10 ** 30) + F(d, scale) * F(math.isqrt(3 * 10 ** 60), 10 ** 30)
            assert abs(g.steps.ratio(got[c]) - want) <= unit * (1 + want), (size, start, c)
            assert got[c] == (a * g.steps.one + b * g.steps.two + d * g.steps.three) * g.steps.d // scale, (size, start, c)
            n += 1
        for c in best:
            assert g.costs_to(c)[g.index(start)] == got[c]
    return n


@check(4)
def grid_judges(rng):
    """The judges take a cheapest path, and refuse a cut corner, a jump, a wall, a wrong end and a false `None`; a flow field is
    taken and then refused with one arrow turned; reachability is a union of sets."""
    n = 0
    for _ in range(150):
        size = (rng.randint(3, 7), rng.randint(3, 7))
        is_open, costs, diagonal = random_map(rng, size)
        g = grid.Grid(size, is_open, costs, diagonal)
        steps = steps_of(size, is_open, costs, diagonal)
        if len(steps) < 2:
            continue
        a, b = rng.sample(sorted(steps), 2)
        path, at = [a], a
        while at != b and (nxt := g.first_steps(at, b)):
            at = rng.choice(sorted(nxt))
            path.append(at)
        if at == b:
            assert g.judge(path, a, b) == 0 and refuses(g.judge, None, a, b) and refuses(g.judge, path[:-1], a, b)
            back = [path[0], path[1], path[0], *path[1:]] if g.cost[g.index(path[0])] is not None else None
            if back:
                assert g.judge(back, a, b) > 0                  # a detour costs more, and by how much is exact
                cost = g.steps.unit[dict((c, k) for c, k in steps[path[0]])[path[1]]]
                assert g.cost_of(back) - g.cost_of(path) == cost * (g.cost[g.index(path[0])] + g.cost[g.index(path[1])])
        else:
            assert g.judge(None, a, b) == 0
        if not any(b == c for c, _ in steps[a]):
            assert refuses(g.judge, [a, b], a, b)               # a jump, a cut corner or a diagonal where there is none
        # A flow field built from the first steps, then with one arrow turned to a step that is none of them.
        field = []
        for i in range(g.n):
            c = g.cell(i)
            nxt = g.first_steps(c, b) if c != b else ()
            field.append(tuple(x - y for x, y in zip(rng.choice(sorted(nxt)), c)) if nxt else (0, 0))
        assert g.judge_flow(b, field) == 0
        i = rng.randrange(g.n)
        c, wrong = g.cell(i), rng.choice([d for d in product((-1, 0, 1), repeat=2)])
        if tuple(x + y for x, y in zip(c, wrong)) not in (g.first_steps(c, b) if c != b else ()) and wrong != field[i]:
            field[i] = wrong
            assert refuses(g.judge_flow, b, field) or g.judge_flow(b, field) > 0
            if c != b and not refuses(g.judge_flow, b, field):  # by how much it is worse, in exact costs
                then = tuple(x + y for x, y in zip(c, wrong))
                worse = g.least(then, b) + g.cost_of([c, then]) - g.least(c, b)
                assert g.judge_flow(b, field) == F(worse, g.least(c, b))
        # Reachability by joining sets, and by walks there and back.
        home = {c: c for c in steps}

        def top(c):
            while home[c] != c:
                c = home[c]
            return c
        for c in steps:
            for d, _ in steps[c]:
                if g.cost[g.index(c)] is not None and g.cost[g.index(d)] is not None:
                    home[top(c)] = top(d)
        to, back = g.costs_from(a), g.costs_to(a)
        assert all((top(c) == top(a)) == (g.index(c) in to and g.index(c) in back) for c in steps)
        names = {t: k for k, t in enumerate(sorted({top(c) for c in steps}))}
        ids = [names[top(g.cell(i))] if g.cell(i) in home else -1 for i in range(g.n)]
        g.judge_components(ids, -1)
        c = g.index(a)
        assert refuses(g.judge_components, [*ids[:c], len(names) + 1 if ids.count(ids[c]) > 1 else -1, *ids[c + 1:]], -1)
        # The nearest reachable cell, by the length of an open walk of unit cost.
        goal = (rng.randint(-9, 15), rng.randint(-9, 15))
        reach = [g.cell(i) for i in g.costs_from(a)]

        def walk(c):
            x, y = sorted(abs(p - q) for p, q in zip(c, goal))
            return (y - x, x, 0) if diagonal else (x + y, 0, 0)
        least = [c for c in reach if not any(above(walk(c), walk(d)) for d in reach)]
        assert g.closest_reachable(a, goal) == set(least), (a, goal)
        ways = []                                               # to one of those cells, and to one that is not
        for ends in (least, [c for c in reach if c not in least]):
            if ends:
                path, end = [a], rng.choice(ends)
                while path[-1] != end:
                    path.append(min(g.first_steps(path[-1], end)))
                ways.append(path)
        assert g.judge_partial(ways[0], a, goal) == 0 and refuses(g.judge_partial, None, a, goal)
        assert len(ways) == 1 or refuses(g.judge_partial, ways[1], a, goal), (a, goal)
        for c in product(range(size[0]), range(size[1])):
            if c not in steps:
                assert g.judge_partial(None, c, goal) == 0 and refuses(g.judge_partial, [c], c, goal)
                break
        near = g.nearest_open(goal)
        assert near and all(math.dist(c, goal) >= math.dist(next(iter(near)), goal) - 1e-9 for c in steps)
        assert all(abs(math.dist(c, goal) - math.dist(next(iter(near)), goal)) < 1e-9 for c in near)
        n += 1
    return n


def crossed(a, b):
    """The cells a segment between two centres runs through, and the two beside each corner it meets, from its crossings with the
    grid's lines, one after the other."""
    (ax, ay), (bx, by) = ((c + F(1, 2) for c in p) for p in (a, b))
    dx, dy = bx - ax, by - ay
    cuts = {F(0), F(1)}
    for at, d, lo, hi in ((ax, dx, a[0], b[0]), (ay, dy, a[1], b[1])):
        if d:
            cuts |= {(k - at) / d for k in range(min(lo, hi) + 1, max(lo, hi) + 1)}
    cuts, out = sorted(cuts), set()
    for t, u in zip(cuts, cuts[1:]):
        m = (t + u) / 2
        out.add((math.floor(ax + m * dx), math.floor(ay + m * dy)))
    for t in cuts[1:-1]:
        x, y = ax + t * dx, ay + t * dy
        if x.denominator == 1 and y.denominator == 1:
            out |= {(int(x) - i, int(y) - j) for i in (0, 1) for j in (0, 1)}
    return out or {a}


def ordered_shares(a, b):
    """[(cell, share)] from a to b, by walking the segment's crossings of the grid's lines in order."""
    cuts = {F(0), F(1)}
    for u, v in zip(a, b):
        cuts |= {(k - F(1, 2)) / abs(v - u) for k in range(1, abs(v - u) + 1)}
    cuts = sorted(cuts)
    return [(tuple(math.floor(u + F(1, 2) + (s + t) / 2 * (v - u)) for u, v in zip(a, b)), t - s) for s, t in zip(cuts, cuts[1:])] or [(a, F(1))]


@check(4)
def grid_sight(rng):
    """Sight against the cells a line crosses, for every pair of cells; any-angle lengths against all pairs joined through every
    third cell in turn."""
    n = 0
    for _ in range(14):
        w, h = rng.randint(3, 7), rng.randint(3, 7)
        is_open = [rng.random() > .2 for _ in range(w * h)]
        g = grid.Grid((w, h), is_open)
        cells = [c for c in product(range(w), range(h))]
        for a in cells:
            for b in cells:
                assert g.sees(a, b) == all(g.walkable(c) for c in crossed(a, b)), (a, b)
                n += 1
    for _ in range(6):
        g = grid.Grid((4, 5), [rng.random() > .3 for _ in range(20)])
        cells = [g.cell(i) for i in range(20) if g.open[i]]
        far = {(a, b): math.dist(a, b) if all(g.walkable(c) for c in crossed(a, b)) else math.inf for a in cells for b in cells}
        for m in cells:
            for a in cells:
                for b in cells:
                    far[a, b] = min(far[a, b], far[a, m] + far[m, b])
        for a, b in product(cells[:4], cells):
            got = g.shortest_any_angle(a, b)
            assert (got is None) == (far[a, b] == math.inf) and (got is None or abs(float(got) - far[a, b]) < 1e-12), (a, b)
            n += 1
        assert refuses(g.length_of, [cells[0], (9, 9)])
    for _ in range(8):                                          # the cost of the ground under a leg, from its cuts in order
        w, h = rng.randint(2, 7), rng.randint(2, 7)
        g = grid.Grid((w, h), [True] * (w * h), [rng.choice((.25, 1.0, 3.0, math.inf)) for _ in range(w * h)])
        for a, b in [(g.cell(rng.randrange(w * h)), g.cell(rng.randrange(w * h))) for _ in range(20)]:
            shares = dict(ordered_shares(a, b))
            costs = {c: g.cost[g.index(c)] for c in shares}
            if any(v is None and c != a for c, v in costs.items()):
                assert refuses(g.length_of, [a, b]), (a, b)
            else:
                assert abs(float(g.length_of([a, b])) - math.dist(a, b)) < 1e-12
                if costs[a] is not None:
                    want = math.dist(a, b) * float(sum(s * F(costs[c], g.steps.d) for c, s in shares.items()))
                    assert abs(float(g.weight_of([a, b])) - want) < 1e-12, (a, b)
            n += 1
    return n


@check(1)
def grid_places(rng):
    """The cell of a position by comparing with its borders; circles by whole numbers of the size's last place."""
    n = 0
    for _ in range(4000):
        size = M.f32(rng.choice((.1, .3, .7, 1, .25, 1e-3, 37.5)))
        k = rng.randint(-10 ** 4, 10 ** 4)
        x = M.f32(k * size) if rng.random() < .7 else f32(rng, -1e3, 1e3)
        for v in (x, M.from_bits32(M.bits32(x) + 1) if x else x):
            c, = grid.cell_of((v,), size)
            assert c * F(size) <= F(v) < (c + 1) * F(size), (v, size)
            mid, = grid.centre_of((c,), size)
            assert grid.cell_of((mid,), size) == (c,)
            n += 1
    for _ in range(150):
        size, r = M.f32(rng.choice((.1, .5, 1, 2))), M.f32(rng.choice((-.1, 0, .5, 1, 1.5, 2.2)))
        c = (M.f32(rng.choice((.55, .5, 1, 2.25))), M.f32(rng.choice((.55, 1.5, 3))))
        one = math.lcm(*(F(v).denominator for v in (size, r, *c))) * 2
        s, big, cx, cy = (int(F(v) * one) for v in (size, r, *c))
        want = {(x, y) for x in range(8) for y in range(7)
                if big >= 0 and (x * s + s // 2 - cx) ** 2 + (y * s + s // 2 - cy) ** 2 <= big * big}
        assert grid.cells_in_circle(8, 7, size, c, r) == want
        n += 1
    return n


# ── polygons ────────────────────────────────────────────────────────────────────────────────────────────────────────

def star(rng, n, size):
    """A simple polygon round the origin, counter-clockwise, of f32 vertices."""
    while True:
        turns = sorted(rng.random() for _ in range(n))
        if max(b - a for a, b in zip(turns, [*turns[1:], turns[0] + 1])) < .45:
            return [exact.point((M.f32(size * r * math.cos(t * math.tau)), M.f32(size * r * math.sin(t * math.tau))))
                    for t in turns for r in [rng.uniform(.3, 1)]]


def staircase(rng, n):
    """A simple polygon with right angles and collinear vertices, of whole coordinates."""
    xs, low = [0], []
    for _ in range(n):
        xs.append(xs[-1] + rng.randint(1, 3))
        low.append(rng.randint(-3, 0))
    out = []
    for x, y, u in zip(xs, low, xs[1:]):
        out += [(x, y), (u, y)]
    out += [(xs[-1], 4), (xs[1], 4), (xs[0], 4)]
    return [exact.point(p) for k, p in enumerate(out) if p != out[k - 1]]


def ears(poly):
    """A triangulation, by cutting any ear that holds no other vertex."""
    left, out = list(range(len(poly))), []
    while len(left) > 3:
        for k in range(len(left)):
            a, b, c = (poly[left[(k + d) % len(left)]] for d in (-1, 0, 1))
            if cross2(a, b, c) > 0 and not any(all(cross2(u, v, poly[i]) >= 0 for u, v in ((a, b), (b, c), (c, a)))
                                               for i in left if poly[i] not in (a, b, c)):
                out.append([a, b, c])
                del left[k]
                break
        else:
            return None
    last = [poly[i] for i in left]
    return [*out, last] if cross2(*last) > 0 else None


def cross2(a, b, c):
    """Twice a triangle's area, by the three products of the determinant, not moved to a vertex."""
    return a[0] * b[1] - a[1] * b[0] + b[0] * c[1] - b[1] * c[0] + c[0] * a[1] - c[1] * a[0]


def shoelace(poly):
    return sum(a[0] * b[1] - a[1] * b[0] for a, b in zip(poly, [*poly[1:], poly[0]]))


def winding(poly, p):
    """How often a polygon goes round p, by the angle seen from p; for points well off its border."""
    turn = 0.0
    for a, b in zip(poly, [*poly[1:], poly[0]]):
        ux, uy, vx, vy = (float(c) for c in (a[0] - p[0], a[1] - p[1], b[0] - p[0], b[1] - p[1]))
        turn += math.atan2(ux * vy - uy * vx, ux * vx + uy * vy)
    return round(turn / math.tau)


@check(8)
def polygons(rng):
    """The judge takes a triangulation made by cutting ears and refuses it with a triangle gone, twice there, turned round or
    pulled out of place; every point of the plane lies in as many triangles as the outline goes round it."""
    n = 0
    while n < 45:
        poly = star(rng, rng.randint(4, 11), rng.choice((.01, 1, 100))) if n % 2 else staircase(rng, rng.randint(1, 4))
        parts = ears(poly)
        if parts is None:
            continue
        n += 1
        plane.judge_parts(poly, parts)
        assert plane.area2(poly) == shoelace(poly) == sum(cross2(*t) for t in parts)
        cx, cy = plane.centroid(poly)
        assert all(3 * c * shoelace(poly) == sum(cross2(*t) * sum(v[k] for v in t) for t in parts) for k, c in enumerate((cx, cy)))
        k = rng.randrange(len(parts))
        t = parts[k]
        rest = parts[:k] + parts[k + 1:]
        off = tuple(c + 5 * (max(c for v in poly for c in v)) for c in t[0])
        for bad in (rest, [*parts, t], [*rest, t[::-1]], [*rest, [off, t[1], t[2]]], [*rest, [t[0], t[1], t[1]]]):
            assert refuses(plane.judge_parts, poly, bad), (poly, k)
        size = max(abs(c) for v in poly for c in v)
        for _ in range(25):
            p = tuple(F(rng.uniform(-1.1, 1.1)) * size for _ in range(2))
            within = [plane.contains(t, p) for t in parts]
            strict = sum(all(cross2(a, b, p) > 0 for a, b in zip(t, [*t[1:], t[0]])) for t in parts)
            place = plane.place(poly, p)
            assert (place >= 0) == any(within) and (place > 0) >= bool(strict), (poly, p)
            assert strict <= 1 and winding(poly, p) == (place > 0)
        for a, b in zip(poly, [*poly[1:], poly[0]]):
            assert plane.place(poly, a) == 0 and plane.place(poly, tuple((x + y) / 2 for x, y in zip(a, b))) == 0
        half = [exact.point(v) for v in ((0, 0), (k + 1, 0), (k + 1, 1), (0, 1))]
        assert refuses(plane.judge_parts, half, [half[:3], half[:3]])       # twice one half, whose area is that of the whole
        plane.judge_parts(half, [half[:3], [half[0], *half[2:]]])
        # A quad of two triangles is convex exactly when both its diagonals run inside it.
        q4 = star(rng, 4, 1)
        convex = all(cross2(a, b, c) > 0 for a, b, c in zip(q4, q4[1:] + q4[:1], q4[2:] + q4[:2]))
        assert plane.is_convex(q4) == convex and not plane.is_convex(q4[::-1])
    return n


def meets(a, b, c, d):
    """Where the segment a, b meets c, d: the parts of it, by solving a + s(b − a) = c + t(d − c)."""
    ux, uy, vx, vy, wx, wy = b[0] - a[0], b[1] - a[1], d[0] - c[0], d[1] - c[1], c[0] - a[0], c[1] - a[1]
    det = uy * vx - ux * vy
    if det:
        s, t = F(wy * vx - wx * vy) / det, F(ux * wy - uy * wx) / det
        return [s] if 0 <= s <= 1 and 0 <= t <= 1 else []
    if ux * wy != uy * wx:
        return []
    size = ux * ux + uy * uy
    lo, hi = sorted(F((p[0] - a[0]) * ux + (p[1] - a[1]) * uy) / size for p in (c, d))
    lo, hi = max(lo, F(0)), min(hi, F(1))
    return [] if lo > hi else [lo] if lo == hi else [lo, hi]


@check(2)
def simple_outlines(rng):
    """Whether an outline is simple, by what every two of its sides have in common: the vertex between them, or nothing."""
    n = simple = 0
    while n < 1500:
        if rng.random() < .2:
            poly = staircase(rng, rng.randint(1, 4)) if rng.random() < .5 else star(rng, rng.randint(4, 9), 1)
            assert plane.is_simple(poly) and plane.is_simple(poly[::-1]), poly
        else:
            poly = [exact.point((rng.randint(0, 4), rng.randint(0, 4))) for _ in range(rng.randint(3, 7))]
        sides, want = list(zip(poly, [*poly[1:], poly[0]])), True
        if any(a == b for a, b in sides):
            want = False
        for i, j in ((i, j) for i in range(len(sides)) for j in range(len(sides)) if want and i != j):
            shared = [s for s, k in ((F(1), i + 1), (F(0), i - 1)) if k % len(sides) == j]
            want = meets(*sides[i], *sides[j]) == shared
        assert plane.is_simple(poly) == want, poly
        n, simple = n + 1, simple + want
    assert 200 < simple < 1300
    return n


def hull(points):
    """The convex hull, counter-clockwise, without collinear vertices."""
    points = sorted(set(points))
    out = []
    for run in (points, points[::-1]):
        half = []
        for p in run:
            while len(half) > 1 and cross2(half[-2], half[-1], p) <= 0:
                half.pop()
            half.append(p)
        out += half[:-1]
    return out


def small(rng, n, reach=6):
    """A convex polygon of whole coordinates, or None."""
    h = hull([exact.point((rng.randint(-reach, reach), rng.randint(-reach, reach))) for _ in range(n)])
    return h if len(h) > 2 else None


def common_area(p, r):
    """Twice the area two convex polygons share, by cutting one with every edge of the other."""
    for a, b in zip(r, [*r[1:], r[0]]):
        cut = []
        for u, v in zip(p, [*p[1:], p[0]]):
            s, t = cross2(a, b, u), cross2(a, b, v)
            if s >= 0:
                cut.append(u)
            if s * t < 0:
                cut.append(tuple(x + (y - x) * s / (s - t) for x, y in zip(u, v)))
        p = cut
        if len(p) < 3:
            return F(0)
    return shoelace(p)


def split_gap2(p, r):
    """The square of the distance of two convex sets of points, by the directions that hold them apart: for any direction d, the
    distance is at least (least d·r − greatest d·p)/|d|, and for the best one it is that. None when none holds them apart."""
    best = None
    ways = [(b[1] - a[1], a[0] - b[0]) for s in (p, r) for a, b in zip(s, [*s[1:], s[0]])] + [
        (b[0] - a[0], b[1] - a[1]) for a in p for b in r]
    for d in [w for x, y in ways if x or y for w in ((x, y), (-x, -y))]:
        gap = min(d[0] * v[0] + d[1] * v[1] for v in r) - max(d[0] * v[0] + d[1] * v[1] for v in p)
        if gap >= 0:
            g = F(gap * gap) / (d[0] ** 2 + d[1] ** 2)
            best = g if best is None or g > best else best
    return best


@check(6)
def distances(rng):
    """Overlap by the area in common; distances by the best direction that separates; the nearest point by its right angle; a ray
    by the first edge a segment of its length meets."""
    n = 0
    while n < 160:
        p, r = small(rng, rng.randint(3, 7)), small(rng, rng.randint(3, 7))
        if not p or not r:
            continue
        n += 1
        shift = exact.point((rng.randint(-12, 12), rng.randint(-12, 12)))
        r = [tuple(a + b for a, b in zip(v, shift)) for v in r]
        assert plane.apart(p, r) == (common_area(p, r) == 0) == (not plane.sunk(p, r, 0)), (p, r)
        a, b, near = (rng.randint(1, 9), rng.randint(1, 9)), (rng.randint(-9, 9), rng.randint(-9, 9)), F(rng.randint(0, 12), 4)
        c = tuple(x + rng.randint(1, 9) for x in b)                         # two boxes: how far one must move to be off the other
        deep = min(min(x - y, z) for x, y, z in zip(a, b, c))
        one, two = ([exact.point(v) for v in ((lo[0], lo[1]), (hi[0], lo[1]), hi, (lo[0], hi[1]))] for lo, hi in (((0, 0), a), (b, c)))
        assert plane.sunk(one, two, near) == plane.sunk(two, one, near) == (deep > near), (one, two, near)
        for a, b in ((p, r), (p, r[:2]), (p, r[:1]), (p[:2], r[:2])):
            assert plane.polygon_gap2(a, b) == plane.polygon_gap2(b, a) == (split_gap2(a, b) or 0), (a, b)
        c, some = r[0], [[tuple(a + rng.randint(-20, 20) * k for k, a in zip((0, 1)[::rng.choice((1, -1))], v)) for v in r[:2]] for _ in range(4)]
        assert plane.point_gap2(c, p) == (split_gap2([c], p) or 0)
        assert plane.least_gap2(p, some) == min(split_gap2(p, s) or 0 for s in some), (p, some)
        assert plane.least_gap2([shift], some) == min(split_gap2([shift], s) or 0 for s in some), (shift, some)
        g, spots = plane.nearest_points([p, r], shift)
        for s in spots:
            assert plane.gap2(s, shift) == g and (g == 0 or any(
                plane.on_segment(s, a, b) and (s in (a, b) or (b[0] - a[0]) * (s[0] - shift[0]) + (b[1] - a[1]) * (s[1] - shift[1]) == 0)
                for q4 in (p, r) for a, b in zip(q4, [*q4[1:], q4[0]])))
        assert g == min(split_gap2([shift], p) or 0, split_gap2([shift], r) or 0)
        # A disc and a box block a polygon when they share an area with it.
        lo, hi = shift, tuple(c + rng.randint(0, 5) for c in shift)
        box = [lo, (hi[0], lo[1]), hi, (lo[0], hi[1])]
        flat = lo[0] == hi[0] or lo[1] == hi[1]
        assert plane.box_blocks(p, lo, hi) == plane.box_blocks(p[::-1], lo, hi) == (not flat and common_area(p, box) > 0)
        reach = rng.randint(0, 6)
        assert plane.disc_blocks(p, c, reach) == (reach > 0 and (split_gap2([c], p) or 0) < reach * reach)
        # The part of a segment inside a polygon has a length exactly when a point of it, at one of many places, is inside.
        a, b = r[0], r[1]
        inside = any(all(cross2(u, v, tuple(x + (y - x) * F(k, 97) for x, y in zip(a, b))) > 0 for u, v in zip(p, [*p[1:], p[0]]))
                     for k in range(98))
        assert plane.runs_inside(p, a, b) >= inside
        if not inside and plane.runs_inside(p, a, b):
            cut = [tuple(x + (y - x) * F(k, 9973) for x, y in zip(a, b)) for k in range(0, 9974)]
            assert any(all(cross2(u, v, c) > 0 for u, v in zip(p, [*p[1:], p[0]])) for c in cut), (p, a, b)
        d = (rng.randint(-4, 4), rng.randint(-4, 4))
        if any(d):
            t = plane.ray_hit([p, r], shift, d)
            end = tuple(a + b for a, b in zip(shift, d))
            every = [(u, v) for s in (p, r) for u, v in zip(s, [*s[1:], s[0]])]
            along = [e for e in every if cross2(shift, end, e[0]) == cross2(shift, end, e[1]) == 0]
            every = [e for e in every if e not in along] + [(v, v) for e in along for v in e if v != shift]

            def meets(lo, hi):
                a, b = (tuple(o + k * x for o, x in zip(shift, d)) for k in (lo, hi))
                return any(split_gap2([a, b], [u, v]) in (None, 0) for u, v in every)
            least = F(1, 10 ** 9)
            if t is None:
                assert not meets(least, F(10 ** 4))
            else:
                assert t > 0 and meets(t, t) and (t <= 2 * least or not meets(least, t - least))
    return n


@check(4)
def neighbours(rng):
    """Borders and walls of the squares and split squares of a random plan, against its cells; and the known erosion of a square,
    and of a room with a corridor (the audit's M1)."""
    n = 0
    for _ in range(12):
        w, h = rng.randint(2, 5), rng.randint(2, 4)
        cells = [c for c in product(range(w), range(h)) if rng.random() < .75]
        polys, owner = [], {}
        for x, y in cells:                                      # runs of up to two cells, so that borders have a corner between
            if (x, y) in owner:
                continue
            long = (x + 1, y) in cells and (x + 1, y) not in owner and rng.random() < .6
            owner.update({(x + d, y): len(polys) for d in range(1 + long)})
            polys.append([exact.point(v) for v in ((x, y), (x + 1 + long, y), (x + 1 + long, y + 1), (x, y + 1))])
        want = [set() for _ in polys]
        edges = 0
        for (x, y), k in owner.items():
            for c in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)):
                if c not in owner:
                    edges += 1
                elif owner[c] != k:
                    want[k].add(owner[c])
        plane.judge_neighbours(polys, [sorted(s) for s in want])
        for k, s in enumerate(want):
            if s:
                assert refuses(plane.judge_neighbours, polys, [sorted(t)[1:] if j == k else sorted(t) for j, t in enumerate(want)])
            i = rng.randrange(len(polys))
            b = plane.border(polys[k], polys[i])
            assert (b is not None) == (i in s) or i == k
            if i != k and b:                                    # as long as the cells' sides along it, in each one's direction
                sides = sum(owner.get(c) == i for (x, y), m in owner.items() if m == k
                            for c in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)))
                assert plane.gap2(*b) == sides ** 2 and plane.border(polys[i], polys[k]) == b[::-1]
                left, right = mesh.portal(polys[k], polys[i])
                mid = [sum(c) / 4 for c in zip(*polys[k])]
                assert cross2(mid, right, left) > 0             # left is on the left, seen from inside
        found = plane.walls(polys)
        assert sum(exact.distance(a, b) for a, b in found) == edges if found else not edges
        for a, b in found:
            m = tuple((x + y) / 2 for x, y in zip(a, b))
            assert sum(plane.contains(p, m) for p in polys) == 1
        shut = {frozenset((k, j)) for k, s in enumerate(want) for j in s if rng.random() < .4}
        more = sum(c in owner and frozenset((k, owner[c])) in shut
                   for (x, y), k in owner.items() for c in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)))
        found = plane.walls(polys, lambda j, k: frozenset((j, k)) not in shut)
        assert sum((exact.distance(a, b) for a, b in found), exact.ZERO) == edges + more       # a shut door is a wall on either side
        n += 1
    box = [exact.point(v) for v in ((0, 0), (10, 0), (10, 10), (0, 10))]
    for r in (F(1, 4), F(1), F(9, 2)):
        inner = [exact.point(v) for v in ((r, r), (10 - r, r), (10 - r, 10 - r), (r, 10 - r))]
        assert plane.judge_erosion([box], [inner], r) == 1
        assert refuses(plane.judge_erosion, [box], [inner], r + F(1, 1000)) and refuses(plane.judge_erosion, [box], [box], r)
        p = [(F(rng.randint(0, 1000), 100), F(rng.randint(0, 1000), 100)) for _ in range(300)]
        assert plane.lost_ground([box], [inner], r, p) == []
        kept = sum(r <= min(x, y, 10 - x, 10 - y) for x, y in p)
        assert len(plane.lost_ground([box], [], r, p)) == kept
        off = F(rng.randint(1, 20), 100)                        # by what it is allowed
        assert plane.judge_erosion([box], [inner], r + off, off) == (r / (r + off)) ** 2
        assert refuses(plane.judge_erosion, [box], [inner], r + off, off * F(99, 100))
        p = [(r - off, F(5))]
        assert plane.lost_ground([box], [inner], r - off, p, off) == [] and plane.lost_ground([box], [inner], r - off, p, off * F(99, 100)) == [0]
    hall = [exact.point(v) for v in ((10, 4), (20, 4), (20, 6), (10, 6))]
    inner = [exact.point(v) for v in ((1, 1), (10, 1), (10, 9), (1, 9))]        # what 1.1.0 leaves of the room's right wall
    assert refuses(plane.judge_erosion, [box, hall], [inner], F(1))
    return n


# ── navmeshes ───────────────────────────────────────────────────────────────────────────────────────────────────────

@check(4)
def mesh_costs(rng):
    """Graphs of a few polygons against every simple path with 256-bit lengths; and one ground of squares searched as one mesh, as
    tiles and as layers joined at no cost beyond their distance."""
    n = 0
    for _ in range(25):
        k = rng.randint(3, 7)
        polys = []
        while len(polys) < k:
            p = small(rng, 5, 9)
            if p:
                polys.append(mesh.Poly(p, [], F(M.f32(rng.choice((.1, 1, 1, 3)))), 0))
        polys = [p._replace(neighbors=[j for j in range(k) if j != i and rng.random() < .4]) for i, p in enumerate(polys)]
        links = [mesh.Link(exact.point((1, 2)), exact.point((3, 4)), rng.randrange(k), rng.randrange(k), F(rng.choice((0, 2))),
                           rng.random() < .5, rng.random() < .8) for _ in range(2)]
        shut, factor = rng.randrange(k), [rng.choice((1, 2)) for _ in range(k)]
        g = mesh.mesh_graph(polys, lambda i: factor[i], lambda i: i != shut, links)
        with R.wide_range():
            def middle(i):
                t = [(shoelace(t), [sum(c) / 3 for c in zip(*t)]) for t in ears(polys[i].verts)]
                return tuple(R.Real(sum(a * c[m] for a, c in t) / sum(a for a, _ in t)) for m in (0, 1))

            def far(a, b):
                return R.hypot(a[0] - b[0], a[1] - b[1])

            def each(i):
                """[(polygon, cost)]: every way out of polygon i."""
                for j in polys[i].neighbors:
                    yield j, far(middle(i), middle(j)) * polys[j].cost * factor[j]
                for s in links:
                    for a, b, u, v in ((s.start_poly, s.end_poly, s.start, s.end),
                                       (s.end_poly, s.start_poly, s.end, s.start))[:1 + s.both]:
                        if s.enabled and a == i:
                            yield b, (far(middle(a), u) * polys[a].cost * factor[a] + s.cost + far(v, middle(b)) * polys[b].cost * factor[b])
            ways = {i: [(j, c) for j, c in each(i) if j != shut] for i in range(k) if i != shut}
            for a in ways:
                best = {a: R.Real(0)}

                def walk(i, cost, seen):
                    for j, c in ways[i]:
                        if j not in seen:
                            if j not in best or cost + c < best[j]:
                                best[j] = cost + c
                            walk(j, cost + c, seen | {j})
                walk(a, R.Real(0), {a})
                got = g.costs_from(a)
                assert set(got) == set(best), (a, set(got), set(best))
                assert all(abs(float(got[j]) - float(best[j])) <= 1e-13 * (1 + float(best[j])) for j in best)
                n += 1
        assert shut not in g.out and g.costs_from(shut) == {}
    for _ in range(4):
        w, h, size = 6, 4, 2
        cost = {c: rng.choice((F(1), F(1), F(2), F(5), math.inf)) for c in product(range(w), range(h)) if rng.random() < .85}
        ids = {c: k for k, c in enumerate(sorted(cost))}

        def build(cells, at=(0, 0)):
            number = {c: k for k, c in enumerate(sorted(cells))}
            return [mesh.Poly([exact.point((x - at[0] + a, y - at[1] + b)) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))],
                              [number[d] for d in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)) if d in number], cost[x, y])
                    for x, y in sorted(cells)], number
        one = mesh.mesh_graph(build(cost)[0])
        groups = {t: [c for c in cost if (c[0] // size, c[1] // size) == t] for t in {(x // size, y // size) for x, y in cost}}
        made = {t: build(cells, (t[0] * size, t[1] * size)) for t, cells in groups.items()}
        tiles = mesh.tiled_graph({t: m[0] for t, m in made.items()}, size)
        half = [[c for c in cost if (c[0] < 3) == left] for left in (True, False)]
        parts = [build(cells) for cells in half]
        across = [y for y in range(h) if (2, y) in cost and (3, y) in cost]
        joins = [((0, parts[0][1][2, y]), (1, parts[1][1][3, y]), min(cost[3, y], F(7)), False) for y in across]
        joins += [(b, a, min(cost[2, y], F(7)), False) for (a, b, _, _), y in zip(joins, across)]      # closed squares stay closed
        layers = mesh.layered_graph({0: parts[0][0], 1: parts[1][0]}, joins)
        a = rng.choice(sorted(cost))
        want = {c: one.costs_from(ids[a]).get(ids[c]) for c in cost}
        t = (a[0] // size, a[1] // size)
        by_tile, by_layer = tiles.costs_from((t, made[t][1][a])), layers.costs_from((int(a[0] >= 3), parts[a[0] >= 3][1][a]))
        for c in cost:
            u = (c[0] // size, c[1] // size)
            for other in (by_tile.get((u, made[u][1][c])), by_layer.get((int(c[0] >= 3), parts[c[0] >= 3][1][c]))):
                assert (other is None) == (want[c] is None) and (other is None or other == want[c]), (a, c)
                n += 1
        # Where a partial path may end, by the distance to each square reached.
        goal = exact.point((rng.randint(-3, 9), rng.randint(-3, 7)))
        reach = {c for c in cost if want[c] is not None}

        def away(c):
            return sum(max(c[k] - goal[k], goal[k] - c[k] - 1, 0) ** 2 for k in (0, 1))
        assert mesh.nearest_polygons(one, build(cost)[0], ids[a], goal) == {ids[c] for c in reach if away(c) == min(map(away, reach))}
    return n


@check(6)
def mesh_ends(rng):
    """Paths between points of a plan of squares, on their corners and sides too, against every simple path from every square that
    holds the one point to every square that holds the other; squares closed by their cost or by the agent's factor can only be left, and a
    cost or a factor below 0 is 0. Partial paths against all of them."""
    n = 0
    for _ in range(14):
        cells = [c for c in product(range(4), range(3)) if rng.random() < .85]
        rng.shuffle(cells)
        cost = {c: rng.choice((F(1), F(1), F(1, 4), F(3), F(-2), F(-2), math.inf)) for c in cells}
        ids = {c: k for k, c in enumerate(cells)}
        beside = {(x, y): [d for d in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)) if d in ids] for x, y in cells}
        polys = [mesh.Poly([exact.point((x + a, y + b)) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))], [ids[d] for d in beside[x, y]], cost[x, y])
                 for x, y in cells]
        shut, factor = {c for c in cells if rng.random() < .1}, {c: rng.choice((F(1), F(2), F(1, 2), F(-3), F(-3), math.inf)) for c in cells}
        for plain in (True, False):
            a, b = ((F(rng.randint(-1, 17), 4), F(rng.randint(-1, 13), 4)) for _ in range(2))
            open_ = [c for c in cells if plain or c not in shut]
            how = {} if plain else {"allowed": lambda i: cells[i] not in shut, "multiplier": lambda i: factor[cells[i]]}

            def closed(c):
                return cost[c] == math.inf or not plain and factor[c] == math.inf

            def of(p):
                own = [c for c in open_ if all(c[k] <= p[k] <= c[k] + 1 for k in (0, 1))]
                return [c for c in own if not closed(c)] or own

            def each(c):
                return 0 if closed(c) or cost[c] < 0 or not plain and factor[c] < 0 else cost[c] * (1 if plain else factor[c])

            def far(p, r):
                return R.hypot(R.Real(p[0] - r[0]), R.Real(p[1] - r[1]))

            def mid(c):
                return c[0] + F(1, 2), c[1] + F(1, 2)
            first, last = of(a), of(b)
            assert sorted(ids[c] for c in first) == sorted(mesh.holding(polys, a, **how))
            with R.wide_range():
                ways = []

                def walk(way, paid):
                    ways.append((way, paid))
                    for d in beside[way[-1]]:
                        if d not in way and d in open_ and not closed(d):
                            walk([*way, d], paid + R.Real(each(d)))         # the middles of two squares lie 1 apart
                for c in first:
                    walk([c], far(a, mid(c)) * each(c))
                whole = [(way, paid + far(b, mid(way[-1])) * each(way[-1])) for way, paid in ways if way[-1] in last]

                def judged(fn, some, least, **more):
                    """Of the paths: the cheapest is 0 off, any other by what it costs more."""
                    for way, paid in [min(some, key=lambda w: w[1]), *rng.sample(some, min(4, len(some)))]:
                        got, want = fn([ids[c] for c in way], polys, a, b, **more), float((paid - least) / least) if least > 0 else 0.0
                        assert math.isclose(got, want, abs_tol=1e-12, rel_tol=1e-9) or least == 0, (way, got, want)
                both = set(first) & set(last)
                if both:
                    assert all(mesh.judge_between([ids[c]], polys, a, b, **how) == 0 for c in both)
                    assert all(refuses(mesh.judge_between, [ids[c] for c in way], polys, a, b) for way, _ in ways[:20] if len(way) > 1 and plain)
                    assert not plain or refuses(mesh.judge_between, None, polys, a, b)
                elif whole:
                    judged(mesh.judge_between, whole, min(p for _, p in whole), **how)
                    if plain:
                        assert refuses(mesh.judge_between, None, polys, a, b)
                        short = [ids[c] for c in whole[0][0]]
                        assert refuses(mesh.judge_between, short[:-1] or [len(polys)], polys, a, b) or cells[short[-2]] in last
                elif plain:
                    assert mesh.judge_between(None, polys, a, b) == 0
                    assert all(refuses(mesh.judge_between, [ids[c] for c in way], polys, a, b) for way, _ in ways[:20])
                if plain:
                    if not first:
                        assert mesh.judge_partial(None, polys, a, b) == 0 and refuses(mesh.judge_partial, [0], polys, a, b)
                    elif both or whole:
                        some = [([c], R.Real(0)) for c in both] or whole
                        judged(mesh.judge_partial, some, min(p for _, p in some))
                    else:
                        def away(c):
                            return sum(max(c[k] - b[k], b[k] - c[k] - 1, 0) ** 2 for k in (0, 1))
                        near = min(away(w[-1]) for w, _ in ways)
                        some = [(w, p) for w, p in ways if away(w[-1]) == near]
                        judged(mesh.judge_partial, some, min(p for _, p in some))
                        assert refuses(mesh.judge_partial, None, polys, a, b)
                        assert all(refuses(mesh.judge_partial, [ids[c] for c in w], polys, a, b) for w, _ in ways[:30] if away(w[-1]) != near)
            n += 1
    return n


@check(6)
def near_first(rng):
    """Paths over tiles and over layers, against every simple path over the same squares: where one tile or layer has both points, the
    cheapest that stays in it, if there is one, and otherwise the cheapest of all."""
    n = 0
    for _ in range(12):
        cells = [c for c in product(range(4), range(3)) if rng.random() < .9]
        cost = {c: rng.choice((F(1), F(1), F(1, 4), F(3), math.inf)) for c in cells}
        beside = {(x, y): [d for d in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)) if d in cost] for x, y in cells}
        for layered in (False, True):
            def part(c):
                return int(c[0] > 1) if layered else (c[0] // 2, c[1] // 2)
            shut = {frozenset((c, d)) for c in cells for d in beside[c] if part(c) == part(d) and rng.random() < .25}
            ways_of = {c: [d for d in beside[c] if frozenset((c, d)) not in shut] for c in cells}
            groups = {k: sorted(c for c in cells if part(c) == k) for k in {part(c) for c in cells}}
            number = {c: (k, i) for k, own in groups.items() for i, c in enumerate(own)}
            polys = {k: [mesh.Poly([exact.point((x + a - (0 if layered else 2 * k[0]), y + b - (0 if layered else 2 * k[1])))
                                    for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))], [number[d][1] for d in ways_of[x, y] if part(d) == k], cost[x, y])
                         for x, y in own] for k, own in groups.items()}
            joins = [(number[c], number[d], min(cost[d], F(7)), False) for c in cells for d in ways_of[c] if part(c) != part(d)]
            a, b = ((F(rng.randint(-1, 17), 4), F(rng.randint(-1, 13), 4)) for _ in range(2))
            if rng.random() < .4:
                b = tuple(min(max(c + F(rng.randint(-4, 4), 4), 0), 4) for c in a)
            where = [rng.choice((0, 1, int(p[0] > 2))) for p in (a, b)]

            def judged(way):
                path = way and [number[c] for c in way]
                return mesh.judge_layered(path, polys, joins, where[0], a, where[1], b) if layered else mesh.judge_tiled(path, polys, 2, a, b)

            def of(p, k):
                own = [c for c in cells if all(c[m] <= p[m] <= c[m] + 1 for m in (0, 1)) and (not layered or part(c) == k)]
                return [c for c in own if cost[c] != math.inf] or own

            def walk(p, c):
                return R.Real(0) if cost[c] == math.inf else R.hypot(p[0] - c[0] - F(1, 2), p[1] - c[1] - F(1, 2)) * cost[c]
            first, last = of(a, where[0]), of(b, where[1])
            with R.wide_range():
                ways = []

                def go(way, paid):
                    if way[-1] in last:
                        ways.append((way, paid + walk(b, way[-1])))
                    for d in ways_of[way[-1]]:
                        if d not in way and cost[d] != math.inf:
                            go([*way, d], paid + R.Real(cost[d]))
                for c in first:
                    go([c], walk(a, c))
                shared = {part(c) for c in first} & {part(c) for c in last}
                here = [w for w in ways if len({part(c) for c in w[0]}) == 1 and part(w[0][0]) in shared]
                right, both = here or ways, set(first) & set(last)
                if both:
                    right = [([c], R.Real(0)) for c in both]
                if not right:
                    assert judged(None) == 0
                    assert not cells or refuses(judged, cells[:1])
                    n += 1
                    continue
                least = min(paid for _, paid in right)
                for way, paid in [min(right, key=lambda w: w[1]), *rng.sample(right, min(5, len(right)))]:
                    assert math.isclose(judged(way), float((paid - least) / least) if least > 0 else 0.0, abs_tol=1e-12, rel_tol=1e-9), way
                assert refuses(judged, None)
                assert all(refuses(judged, way) for way, _ in ways[:40] if way not in [w for w, _ in right]), (a, b)
            n += 1
    # Ground that reaches over the border of its tile, or stops short of it.
    def box(x0, x1):
        return mesh.Poly([exact.point(v) for v in ((x0, 0), (x1, 0), (x1, 2), (x0, 2))], [])
    for left, right, want in ((F(21, 10), 0, [((1, 0), 0)]), (F(21, 10), F(1, 10), [((0, 0), 0)]), (2, 0, [((1, 0), 0)]), (F(19, 10), F(1, 10), [])):
        tiles = {(0, 0): [box(0, left)], (1, 0): [box(right, 2)]}
        assert mesh.tiles_holding(tiles, 2, (F(41, 20), F(1))) == want, (left, right)
    assert mesh.tiles_holding({(0, 0): [box(0, 2)], (1, 0): [box(0, 2)]}, 2, (F(2), F(1))) == [((1, 0), 0), ((0, 0), 0)]
    corner = {(0, 1): [box(0, F(21, 10))], (1, 0): [mesh.Poly([exact.point(v) for v in ((0, 0), (2, 0), (2, F(21, 10)), (0, F(21, 10)))], [])], (1, 1): []}
    assert mesh.tiles_holding(corner, 2, (F(41, 20), F(41, 20))) == [((0, 1), 0), ((1, 0), 0)]
    return n + 6


def sleeve(rng, n, reach, apart=False):
    """(start, portals, goal): triangles one after the other, each beyond the last portal. `apart`: none of them overlaps another."""
    while True:
        left, right = exact.point((0, rng.randint(1, reach))), exact.point((0, -rng.randint(1, reach)))
        start = exact.point((-rng.randint(1, reach), rng.randint(-reach, reach)))
        portals, tris = [(left, right)], [[start, right, left]]
        while len(portals) <= n:
            mid = [(a + b) / 2 for a, b in zip(left, right)]
            p = exact.point(tuple(round(c) + rng.randint(-reach, reach) for c in mid))
            t = [left, right, p]
            if cross2(right, left, p) >= 0 or (apart and any(common_area(t, o) for o in tris)):
                if apart and rng.random() < .05:
                    break
                continue
            tris.append(t)
            if len(portals) == n:
                return start, portals, p
            left, right = (p, right) if rng.random() < .5 else (left, p)
            portals.append((left, right))


def doors(rng, n):
    """(start, portals, goal): doors in one wall, beside each other, which the way goes through to and fro. The ends may lie on its line."""
    out, at = [], (0, 0)
    while len(out) < n:
        low = rng.randint(0, 20)
        high = low + rng.randint(1, 6)
        if out and low < at[1] and high > at[0]:
            continue
        at = low, high
        out.append(tuple(exact.point((x, 0)) for x in (at if len(out) % 2 else at[::-1])))
    start = exact.point((rng.randint(0, 20), rng.randint(0, 3)))
    while (goal := exact.point((rng.randint(0, 20), rng.randint(0, 3) * (-1) ** n))) == start:
        pass
    return start, out, goal


def strait(rng, n, reach, apart=True):
    """The same with parallel portals one behind the other, whose ends both move: they never overlap. They stand at the angle of a triangle of
    3, 4 and 5, so that no point that `ringed` puts on a circle lies on a portal's line, where it would be through without going there."""
    def put(x, y):
        return F(3 * x - 4 * y, 5), F(4 * x + 3 * y, 5)
    x, low, gates = 0, 0, []
    for k in range(n + 2):
        x, low = x + rng.randint(1, reach), low + rng.randint(-reach, reach)
        gates.append((put(x, low + (rng.randint(1, reach) if 0 < k <= n else 0)), put(x, low)))
    return gates[0][0], gates[1:-1], gates[-1][0]


def no_shorter(points, portals):
    """A length no path through the portals can be shorter than. For any vectors y0, y1, … no longer than 1, a path x0, x1, … has
    the length Σ|x(k+1) − xk| ≥ Σ yk·(x(k+1) − xk) = y(last)·goal − y0·start + Σ (y(k−1) − yk)·xk, and each term of the last sum is
    least at an end of its portal. With the y along the legs of the shortest path, the bound is its length."""
    n = len(portals)

    def unit(a, b):
        size = math.dist(a, b)
        return ((b[0] - a[0]) / size, (b[1] - a[1]) / size)
    legs = [None if points[k] == points[k + 1] else unit(points[k], points[k + 1]) for k in range(n + 1)]

    def bound(y):
        total = sum(c * d for c, d in zip(y[-1], points[-1])) - sum(c * d for c, d in zip(y[0], points[0]))
        for k, ends in enumerate(portals):
            d = (y[k][0] - y[k + 1][0], y[k][1] - y[k + 1][1])
            total += min(d[0] * p[0] + d[1] * p[1] for p in ends)
        return total
    # Where the path stands still on several portals, it may turn at any of them: at the one that gives the best bound.
    known = [k for k, y in enumerate(legs) if y]
    y = [legs[min(known, key=lambda m: abs(m - k))] for k in range(n + 1)]
    for a, b in zip(known, known[1:]):
        ways = [y[:a + 1] + [legs[a]] * m + [legs[b]] * (b - a - 1 - m) + y[b:] for m in range(b - a)]
        y = max(ways, key=bound)
    return bound(y)


@check(6)
def strings(rng):
    """The shortest string is a path through its portals, and as long as a bound that no such path can be below."""
    n = 0
    gates = [(exact.point((x, 1)), exact.point((x, -1))) for x in (1, 2)]
    ends = exact.point((0, 0)), exact.point((3, 0))
    assert mesh.passes(*ends, gates) and not mesh.passes(*ends, gates[::-1]) and mesh.passes(*ends[::-1], gates[::-1])
    for k in range(80):
        start, portals, goal = sleeve(rng, rng.randint(1, 12), rng.choice((3, 8, 30))) if k < 60 else doors(rng, rng.randint(1, 7))
        length, corners = mesh.shortest_string(start, portals, goal)
        path = [start, *(portals[k][0 if side > 0 else 1] for k, side in corners), goal]
        assert mesh.judge_string(path, start, portals, goal) == length
        assert refuses(mesh.judge_string, [start, start], start, portals, goal)
        at, leg, points = F(0), 0, [start]                      # where it crosses each portal
        for a, b in portals:
            while (t := mesh.passing(path[leg], path[leg + 1], a, b)) is None or t[1] < at:
                leg, at = leg + 1, F(0)
            at = max(at, t[0])
            points.append(tuple(u + at * (v - u) for u, v in zip(path[leg], path[leg + 1])))
        points = [tuple(map(float, p)) for p in [*points, goal]]
        least = no_shorter(points, [[tuple(map(float, p)) for p in ab] for ab in portals])
        assert abs(least - float(length)) <= 1e-11 * (1 + float(length)), (start, portals, goal, least, float(length))
        n += 1
    return n


@check(2)
def taut_walls(rng):
    """The string along a wall on its left, told from the wall's corners alone, against the exact one through portals that go out from them."""
    n = bent = 0
    for _ in range(60):
        x, y, corners = 0, 0, []
        for _ in range(rng.randint(1, 8)):                      # whole numbers, never back and never down
            corners.append((x, y))
            u, v = rng.choice([(p, r) for p in range(5) for r in range(5) if p or r])
            x, y = x + u, y + v
        out = [(F(a), F(b)) for a, b in corners]
        portals = [(p, (p[0] + 40, p[1] - 40)) for p in out]    # each out to the right of the wall
        start, goal = (F(-rng.randint(1, 9)), F(rng.randint(-9, 0))), (F(x), F(y + rng.randint(0, 9)))
        best, bends = mesh.shortest_string(start, portals, goal)
        assert all(side == 1 for _, side in bends), bends
        got = mesh.taut([tuple(map(float, p)) for p in (start, *out, goal)])
        assert abs(got - float(best)) < 1e-9, (start, corners, goal, got, float(best))
        n, bent = n + 1, bent + (len(bends) > 1)
    assert bent > 20, (n, bent)
    return n


@check(4)
def hairs_off(rng):
    """Whether a path comes near portals in turn, against a walk along it in small steps, which looks at one place after another."""
    def gap(x, y, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = min(max(((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy), 0.0), 1.0) if dx or dy else 0.0
        return math.hypot(x - a[0] - t * dx, y - a[1] - t * dy)
    said, step = {}, 1 / 200
    for _ in range(400):
        spot = lambda: (float(rng.randint(0, 6)), float(rng.randint(0, 6)))  # noqa: E731
        path = [spot() for _ in range(rng.randint(1, 4))]
        portals, off = [rng.choice(((spot(), spot()), (spot(),) * 2)) for _ in range(rng.randint(0, 3))], rng.choice((.1, .7, 1.3))
        legs = list(zip(path, path[1:])) or [(path[0],) * 2]
        walk = [(a[0] + k * step * (b[0] - a[0]), a[1] + k * step * (b[1] - a[1])) for a, b in legs for k in range(201)]

        def comes(off):
            at = 0
            for a, b in portals:
                at = next((k for k in range(at, len(walk)) if gap(*walk[k], a, b) <= off), None)
                if at is None:
                    return False
            return True
        got, room = mesh.comes_within(path, portals, off), 5 * step     # no leg is longer than 9, so half a step is less than that
        assert got or not comes(off - 1e-9), (path, portals, off)
        assert not got or comes(off + room), (path, portals, off)
        said[got] = said.get(got, 0) + 1
    assert min(said.values()) > 50 and len(said) == 2, said
    return sum(said.values())


@check(16)
def rounded(rng):
    """The string round corners of some radius, between two others: the shortest path between points on circles a little larger
    than the corners, and the same on circles a little smaller, each found by trying every leg that crosses portals in order."""
    n = 0
    while n < 2:
        start, portals, goal = sleeve(rng, rng.randint(1, 4), 9, apart=True)
        radius = F(rng.choice((1, 2, 3)), rng.choice((2, 4)))
        ends = {p for ab in portals for p in ab}
        if mesh.pinches(portals, radius) or any(plane.gap2(p, e) < radius ** 2 for p in (start, goal) for e in ends):
            assert refuses(mesh.rounded_path, start, portals, goal, radius)
            continue
        length, line = mesh.rounded_path(start, portals, goal, radius)
        if not mesh.pinches(portals, radius * F(1001, 1000)):   # else there is no room for a line outside the arcs
            assert mesh.clearance2(line, ends) >= radius ** 2 * (1 - F(1, 10 ** 28))
        assert float(sum((exact.distance(a, b) for a, b in zip(line, line[1:])), exact.ZERO)) <= float(length) * (1 + 5e-4)
        assert float(length) >= float(mesh.shortest_string(start, portals, goal)[0]) - 1e-12
        if mesh.pinches(portals, radius * F(21, 20)):           # too little room for the points round the larger circles
            continue
        lower, upper = (ringed(start, portals, goal, float(radius), k) for k in (-1, 1))
        assert lower - 1e-9 <= float(length) <= upper + 1e-9 and upper - lower < .02 * upper, \
            (lower, float(length), upper, start, portals, goal)
        n += 1
    return n


@check(8)
def false_strings(rng):
    """The proof of a rounded string by itself: it takes the shortest and refuses others as taut, which wind round a corner once too
    often or go round behind the start or the goal; and it refuses to bend round a corner that is not on the border of its ground."""
    start, goal = exact.point((-2, -3)), exact.point((-4, 6))
    portals = [tuple(map(exact.point, ab)) for ab in (((0, 7), (0, -5)), ((0, 7), (7, 10)))]
    where = {(portals[0][0], 1): 0, (portals[0][1], -1): 0, (portals[1][1], -1): 1}
    corners = [(float(x), float(y), side, 1) for (x, y), side in where]
    first, last = ((float(x), float(y), 0, 0) for x, y in (start, goal))
    radius = F(rng.randint(1, 24), 16)

    def prove(*order):
        with R.wide_range():                                    # of the sleeve that stands in these names by then
            return mesh._proved([first, *(corners[k] for k in order), last], corners, start, portals, goal, radius, where)
    assert float(prove(0)[0]) == float(mesh.rounded_path(start, portals, goal, radius)[0])
    for order in ((2,), (2, 0), (2, 1), (1, 0), (2, 1, 0), (0, 1, 0)):
        assert refuses(prove, *order, by=ArithmeticError), (radius, order)
    # A sleeve that turns back over its own beginning, where the end of its last portal stands in the way like a pole.
    start, goal = exact.point((-10, 0)), exact.point((-6, -4))
    pole = F(rng.randint(-3, 3), 10)
    portals = [tuple(map(exact.point, ab)) for ab in (((0, 5), (0, -5)), ((0, 5), (8, 8)), ((0, 5), (0, 12)), ((-4, 5), (-9, 10)))]
    portals.append((exact.point((-4, pole)), exact.point((-9, pole))))
    assert refuses(mesh.rounded_path, start, portals, goal, F(3, 4), by=ArithmeticError)
    mesh.rounded_path(start, portals[:-1], goal, F(3, 4))       # without it nothing is in the way
    # Any order of a few corners, on any sleeve: whatever the proof takes has the length of the solver's answer.
    n = lap = 0
    while lap < 4:
        start, portals, goal = sleeve(rng, rng.randint(1, 4), 9, apart=lap % 2 == 0)
        radius = F(rng.randint(1, 12), 8)
        try:
            length = float(mesh.rounded_path(start, portals, goal, radius)[0])
        except Wrong:
            continue                                            # too narrow for the radius
        except ArithmeticError:
            length = None                                       # it overlaps itself where the string bends: then no order may pass
        lap += 1
        where = {}
        for a, b in portals:
            where.setdefault((a, 1), len(where))
            where.setdefault((b, -1), len(where))
        corners = [(float(x), float(y), side, 1) for (x, y), side in where]
        first, last = ((float(x), float(y), 0, 0) for x, y in (start, goal))
        orders = [o for m in range(4) for o in product(range(len(corners)), repeat=m) if all(a != b for a, b in zip(o, o[1:]))]
        for order in rng.sample(orders, min(len(orders), 90)):
            try:
                got = float(prove(*order)[0])
            except ArithmeticError:
                got = length
            assert got == length or length and math.isclose(got, length, rel_tol=1e-14), \
                (start, portals, goal, radius, order, got, length)
            n += 1
    return n


@check(12)
def berths(rng):
    """How much room the narrowest place of a sleeve leaves: a path among points on circles a little smaller comes through, and none
    does with circles a little larger. Neither the start nor the goal is nearer to a point of a wall that it sees within the cells, and
    where one of them is what counts, such a point is that near. Every other sleeve has a wall on either side of its cells."""
    # A start beside the end of a portal, √2 away; a goal beside a wall, 3/√2 away; and one behind a wall, which is nearer to it than the
    # wall's end, at √5, but is not seen from there.
    for start, *ends, goal, room2 in (((-1, 2), (0, 3), (0, -9), (9, 0), 2), ((5, -2), (13, 9), (13, 1), (17, 13), (17, 6), (18, 11), F(9, 2)), ((6, 4), (10, 14), (10, 8), (18, 22), (18, 13), (19, 11), 5)):
        portals = [*zip(map(exact.point, ends[::2]), map(exact.point, ends[1::2]))]
        assert mesh.berth2(exact.point(start), portals, exact.point(goal), 100) == room2
        assert mesh.berth2(exact.point(goal), [(b, a) for a, b in portals[::-1]], exact.point(start), 100) == room2
    n = 0
    while n < 6:
        start, portals, goal = (strait if n % 2 else sleeve)(rng, rng.randint(1, 4), 9, apart=True)
        room = math.sqrt(mesh.berth2(start, portals, goal, 100))
        assert mesh.berth2(start, portals, goal, F(room) / 2) == (F(room) / 2) ** 2
        ends = {p for ab in portals for p in ab}
        walls = [*((p, p) for p in ends), *((a, b) for _, _, a, b in mesh.sides(portals))]
        if any(plane.gap2(p, plane.nearest_on_segment(p, *w)) < F(.999 * room) ** 2 for p in (start, goal) for w in walls):
            continue                                            # it stands behind a wall, which `ringed` minds and a sleeve does not
        assert ringed(start, portals, goal, .97 * room, 1, walls=walls) < math.inf, (start, portals, goal, room)
        joined = [(start, start), *portals, (goal, goal)]
        cells = [plane.ccw([*dict.fromkeys((a, b, d, c))]) for (a, b), (c, d) in zip(joined, joined[1:])]

        def inside(p, q):
            """Whether what lies between two points is in the cells."""
            return all(any(plane.contains(c, tuple(u + F(k, 9) * (v - u) for u, v in zip(p, q))) for c in cells if len(c) > 2) for k in range(1, 9))
        spots = [tuple(u + F(k, 24) * (v - u) for u, v in zip(a, b)) for a, b in walls for k in range(25 if a != b else 1)]
        least = min(math.sqrt(plane.gap2(p, q)) for p in (start, goal) for q in [*spots, start] if q != start and inside(p, q))
        assert room <= least * (1 + 1e-9), (start, portals, goal, room, least)
        near = least < 1.04 * room
        assert near or ringed(start, portals, goal, 1.03 * room, -1, walls=walls) == math.inf, (start, portals, goal, room)
        n += 1
    return n


@check(12)
def among(rng):
    """The string of an agent through some of the rooms of a plan, among the walls of them all, between the same two paths. Some rooms are
    two joined, and there a wall can end halfway along the side of the corridor."""
    n = fits = held = 0
    while n < 5 or not fits or held < 2:
        w, h = rng.randint(2, 4), rng.randint(2, 4)
        cells, boxes = [c for c in product(range(w), range(h)) if rng.random() < .85], []
        while cells:
            x, y = cells.pop(0)
            far = next((c for c in rng.sample([(x + 1, y), (x, y + 1)], 2) if c in cells and rng.random() < .4), (x, y))
            if far != (x, y):
                cells.remove(far)
            boxes.append((3 * x, 3 * y, 3 * far[0] + 3, 3 * far[1] + 3))
        if len(boxes) < 2:
            continue
        rooms = [[exact.point(v) for v in ((a, b), (c, b), (c, d), (a, d))] for a, b, c, d in boxes]

        def meet(p, q):
            across, up = (min(p[k + 2], q[k + 2]) - max(p[k], q[k]) for k in (0, 1))
            return min(across, up) == 0 < max(across, up)
        beside = {k: [j for j, q in enumerate(boxes) if meet(p, q)] for k, p in enumerate(boxes)}
        shut = {frozenset((k, j)) for k in beside for j in beside[k] if rng.random() < .25}
        walls = plane.walls(rooms, lambda j, k: frozenset((j, k)) not in shut)
        ends = {p for wall in walls for p in wall}
        for _ in range(30):
            way = [rng.randrange(len(rooms))]
            while len(way) < 4 and (on := [j for j in beside[way[-1]] if j not in way and frozenset((j, way[-1])) not in shut]):
                way.append(rng.choice(on))
            radius, parts = F(rng.randint(1, 13), 8), [rooms[k] for k in way]
            start, goal = (tuple(rooms[k][0][c] + F(rng.randint(0, 8 * (boxes[k][c + 2] - boxes[k][c])), 8) for c in (0, 1))
                           for k in (way[0], way[-1]))
            if start == goal or any(plane.least_gap2([p], walls) < radius ** 2 for p in (start, goal)):
                continue
            portals = [mesh.portal(a, b) for a, b in zip(parts, parts[1:])]
            lone = [p for p in ends if plane.gap2(p, plane.nearest_on_segment(p, start, goal)) < radius ** 2]
            lone = any(plane.contains(part, p) for p in lone if not any(p in ab for ab in portals) for part in parts)
            if lone or n - held < 4:
                break
        else:
            continue
        held += lone
        thin = plane.walls(parts, lambda j, k: abs(j - k) == 1)
        spots = [p for ab in portals for p in ab if not any(plane.on_segment(p, *wall) for wall in walls)]
        lower, upper = (ringed(start, portals, goal, float(radius), k, 24, walls, thin, spots, parts) for k in (-1, 1))
        n += 1
        if upper == math.inf:                                   # hardly room, or none
            assert lower < math.inf or refuses(mesh.string_among, start, portals, goal, radius, parts, walls, by=(Wrong, ArithmeticError))
            continue
        fits += 1
        length, line, _ = mesh.string_among(start, portals, goal, radius, parts, walls)
        assert lower - 1e-9 <= float(length) <= upper + 1e-9 and upper - lower < .05 * upper, (lower, float(length), upper, start, goal, radius, way)
        assert min(plane.polygon_gap2(leg, wall) for leg in zip(line, line[1:]) for wall in walls) >= radius ** 2 * (1 - F(1, 10 ** 9))
        ends, *some = ([[(-x, y) for x, y in s[::-1]] for s in shapes] for shapes in ([(start, goal)], portals, parts, walls))
        again, _, _ = mesh.string_among(ends[0][1], some[0], ends[0][0], radius, *some[1:])            # in a mirror
        assert abs(float(again) - float(length)) < 1e-12 * float(length), (length, again)
    return n


def ringed(start, portals, goal, radius, out, many=36, walls=None, thin=None, spots=(), ground=None):
    """The least length by way of `many` points round each corner: outside it, so that a leg may touch the circle but not cut it;
    or on it (`out` −1), where a leg may cut in as far as the chord between two of the points does. Corners are the ends of `walls`,
    which every leg keeps off, or else those of the portals. No leg crosses a `thin` line: the sides of the sleeve, or others. It may
    turn at `spots` as well. `ground` is where the points have to lie."""
    bend = math.cos(math.pi / many)
    ring = radius / bend if out > 0 else radius
    keep = (radius if out > 0 else radius * bend) * (1 - 1e-12)
    ends = [tuple(map(float, p)) for p in dict.fromkeys(p for ab in walls or portals for p in ab)]
    ports = [[tuple(map(float, p)) for p in ab] for ab in portals]
    chains = [(a[k], b[k]) for a, b in zip(ports, ports[1:]) for k in (0, 1) if a[k] != b[k]]
    if thin is not None:
        chains = [tuple(tuple(map(float, p)) for p in ab) for ab in thin]
    long = [tuple(tuple(map(float, p)) for p in ab) for ab in walls or () if ab[0] != ab[1]]
    dots = [tuple(map(float, p)) for p in (start, goal, *spots)]
    dots += [(x + ring * math.cos(math.tau * k / many), y + ring * math.sin(math.tau * k / many)) for x, y in ends for k in range(many)]
    dots = [p for p in dots if all(math.dist(p, e) >= keep for e in ends)]
    if ground:
        dots = dots[:2] + [p for p in dots[2:] if any(plane.contains(g, exact.point(p)) for g in ground)]

    def side(a, b, p):
        return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])

    def off(p, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = min(1, max(0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])

    def leg(u, v):
        """The portals' crossings along a leg, [t or None], and whether it can be walked forth and back: through a portal only the right
        way. None when the leg is barred."""
        dx, dy = v[0] - u[0], v[1] - u[1]
        full = dx * dx + dy * dy
        if not full:
            return None
        for x, y in ends:
            t = min(1, max(0, ((x - u[0]) * dx + (y - u[1]) * dy) / full))
            if (u[0] + t * dx - x) ** 2 + (u[1] + t * dy - y) ** 2 < keep * keep:
                return None
        for a, b in long:
            if min(off(u, a, b), off(v, a, b)) < keep or side(a, b, u) * side(a, b, v) < 0 and side(u, v, a) * side(u, v, b) < 0:
                return None
        for a, b in chains:                                     # the sides of the sleeve
            if side(a, b, u) * side(a, b, v) < 0 and side(u, v, a) * side(u, v, b) < 0:
                return None
        cut, ways = [], [True, True]
        for a, b in ports:
            s, t = side(a, b, u), side(a, b, v)
            cut.append(s / (s - t) if s * t <= 0 and s != t and side(u, v, a) * side(u, v, b) <= 0 else None)
            if s * t < 0 and cut[-1] is not None:
                ways[s < 0] = False
        return cut, ways
    legs = {}
    for i, u in enumerate(dots):
        for j, v in enumerate(dots[:i]):
            found = leg(u, v)
            if found:
                cut, (forth, back) = found
                if forth:
                    legs[i, j] = cut
                if back:
                    legs[j, i] = [None if t is None else 1 - t for t in cut]
    near = {}
    for (i, j), cut in legs.items():
        near.setdefault(i, []).append((j, cut, math.dist(dots[i], dots[j])))
    done, heap = set(), [(0.0, 0, 0)]
    while heap:
        g, i, k = heapq.heappop(heap)
        if (i, k) == (1, len(ports)):
            return g
        if (i, k) in done:
            continue
        done.add((i, k))
        for j, cut, size in near.get(i, ()):
            m, at = k, 0.0
            while m < len(ports) and cut[m] is not None and cut[m] >= at:
                at, m = cut[m], m + 1
            if (j, m) not in done:
                heapq.heappush(heap, (g + size, j, m))
    return math.inf


# ── ORCA ────────────────────────────────────────────────────────────────────────────────────────────────────────────

def ratios(v):
    return tuple(R.ratio(R.Real(c)) for c in v)


@check(4)
def orca_planes(rng):
    """The border against the obstacle's own definition, in rationals: whether a relative velocity brings the two agents within
    reach. Just inside the point found it does and just outside it does not, and nowhere nearer does the answer change."""
    n = 0
    hair = F(1, 10 ** 30)
    ring = [(F(math.cos(math.tau * k / 90)), F(math.sin(math.tau * k / 90))) for k in range(90)]
    for _ in range(70):
        near = rng.random() < .25
        pa = (f32(rng, -9, 9), f32(rng, -9, 9))
        pb = tuple(M.f32(c + rng.uniform(-1, 1) * (.4 if near else 6)) for c in pa)
        va, vb = ((f32(rng, -2, 2), f32(rng, -2, 2)) for _ in range(2))
        ra, rb, tau, dt = f32(rng, .3, 1), f32(rng, .3, 1), f32(rng, .5, 5), f32(rng, .02, 1)
        with R.wide_range():
            found = [(d, None if u is None else ratios(u), None if k is None else ratios(k))
                     for d, u, k in orca.borders(pa, va, ra, pb, vb, rb, tau, dt)]
        p, v = (tuple(F(b) - F(a) for a, b in zip(x, y)) for x, y in ((pa, pb), (vb, va)))
        size = F(ra) + F(rb)
        together = p[0] ** 2 + p[1] ** 2 <= size ** 2

        def hits(v):
            """Whether |t·v − p| ≤ size for a t up to the horizon; for agents that overlap, at the end of their own time."""
            if together:
                t = F(dt)
            else:
                full = v[0] ** 2 + v[1] ** 2
                t = min(F(tau), max(F(0), (p[0] * v[0] + p[1] * v[1]) / full)) if full else F(0)
            return (t * v[0] - p[0]) ** 2 + (t * v[1] - p[1]) ** 2 <= size ** 2
        d, u, k = found[0]
        far = F(float(d)) * (1 - F(1, 10 ** 6))
        for x, y in ring:
            assert hits((v[0] + far * x, v[1] + far * y)) == hits(v), (pa, va, ra, pb, vb, rb, tau, dt)
        assert abs(k[0] ** 2 + k[1] ** 2 - 1) < hair and abs(u[0] * k[1] - u[1] * k[0]) < hair
        x = (v[0] + u[0], v[1] + u[1])
        assert hits((x[0] - hair * k[0], x[1] - hair * k[1])) and not hits((x[0] + hair * k[0], x[1] + hair * k[1]))
        point, normal = orca.half_plane(pa, va, ra, pb, vb, rb, tau, dt)
        assert all(abs(R.ratio(c) - F(a) - b / 2) < hair for c, a, b in zip(point, va, u))
        back = orca.half_plane(pb, vb, rb, pa, va, ra, tau, dt)
        if len(found) == 1 or found[1][0] != d:                 # what each does for the other is the same, turned round
            assert all(abs(float(a) + float(b)) < 1e-15 for a, b in zip(normal, back[1]))
        n += 1
    return n


def planes_like(rng, kind):
    out, base = [], rng.uniform(0, math.tau)
    for _ in range(rng.randint(1, 7)):
        a = {"any": rng.uniform(0, math.tau), "near": base + rng.uniform(-1, 1) * 10 ** rng.uniform(-7, -2),
             "squeeze": base + math.pi * rng.randint(0, 1) + rng.choice((0, rng.uniform(-1e-5, 1e-5)))}[kind]
        size = rng.choice((1, 1, .3, 40))
        out.append(((f32(rng, -2, 2), f32(rng, -2, 2)), (M.f32(size * math.cos(a)), M.f32(size * math.sin(a)))))
    if kind == "squeeze" and rng.random() < .5:                 # two planes exactly against each other: many answers are as good
        n = out[0][1]
        out.append((tuple(M.f32(-c * rng.choice((.5, 1))) for c in out[0][0]), (-n[0], -n[1])))
    return out


@check(10)
def orca_speeds(rng):
    """The velocity by its proof from the multipliers, whatever the order of the planes; moved by a millionth, it has none. And no
    velocity of a thousand tried is better."""
    n = 0
    for _ in range(30):
        planes = planes_like(rng, rng.choice(("any", "any", "near", "squeeze")))
        want, limit = (f32(rng, -3, 3), f32(rng, -3, 3)), M.f32(rng.choice((.5, 1, 2, 2, 5)))
        v, over = orca.best_velocity(planes, want, limit)
        why = orca.proof(planes, want, limit, v, over)
        assert why is None, (planes, want, limit, v, over, why)
        other, over2 = orca.best_velocity(rng.sample(planes, len(planes)), want, limit)
        assert abs(over - over2) < R.tiny(100) and all(abs(a - b) < R.tiny(90) for a, b in zip(v, other)), (planes, want, limit)
        for turn in range(5):
            with R.wide_range():
                step = R.Real(F(1, 10 ** 6))
                moved = tuple(c + step * R.Real(math.cos(turn + k)) for c, k in zip(v, (0, -math.pi / 2)))
                assert orca.proof(planes, want, limit, moved, over), (planes, want, limit, turn)
        lines = [((nx / s, ny / s), (px * nx + py * ny) / s) for (px, py), (nx, ny) in planes for s in [math.hypot(nx, ny)]]
        x, y, o = float(v[0]), float(v[1]), float(over)
        near = math.dist((x, y), want)
        assert orca.judge_velocity(v, planes, want, limit) < 1e-30
        with R.wide_range():                                    # the best for planes that are a hair off is good enough, however far
            size = [R.hypot(*n) for _, n in planes]
            hair = [R.Real(rng.uniform(-1, 1) * 1e-9) for _ in planes]
            other = [(tuple(R.Real(c) + d * h / s for c, d in zip(p, n)), n) for (p, n), s, h in zip(planes, size, hair)]
        there, _ = orca.best_velocity(other, want, limit)
        assert orca.judge_velocity(there, planes, want, limit, F(2, 10 ** 9)) < 2.1e-9, (planes, want, limit)
        t = (x + .02, y - .02)                                  # what touches none of them is judged as before
        worse = max(0, math.hypot(*t) - limit, max(b - m[0] * t[0] - m[1] * t[1] for m, b in lines) - o, math.dist(t, want) - near)
        if all(abs(b - o - m[0] * t[0] - m[1] * t[1]) > 1e-4 for m, b in lines):
            assert abs(orca.judge_velocity(t, planes, want, limit, F(1, 10 ** 4)) - worse) < 1e-9, (planes, want, limit)
        for _ in range(1000):
            r, a = limit * math.sqrt(rng.random()), rng.uniform(0, math.tau)
            t = (r * math.cos(a), r * math.sin(a))
            worst = max(b - m[0] * t[0] - m[1] * t[1] for m, b in lines)
            if rng.random() < .01:                              # what it is worse by, a little faster than the limit too
                t = tuple(c * 1.2 for c in t)
                worse = max(0, math.hypot(*t) - limit, max(b - m[0] * t[0] - m[1] * t[1] for m, b in lines) - o, math.dist(t, want) - near)
                assert abs(orca.judge_velocity(t, planes, want, limit) - worse) < 1e-9, (planes, want, limit, t)
                continue
            if o > 0:                                           # no velocity breaks the planes by less
                assert worst >= o - 1e-12, (planes, want, limit, t)
            else:                                               # and none that keeps to them is nearer
                assert worst > 0 or math.dist(t, want) >= near - 1e-12, (planes, want, limit, t)
        n += 1
    assert orca.best_velocity([((0., 0.), (0., 0.))], (3., 4.), 10.)[0] == (3, 4)
    return n


# ── closed forms ────────────────────────────────────────────────────────────────────────────────────────────────────

@check(2)
def agent_ticks(rng):
    """An agent's tick, in decimal arithmetic: the route's next waypoint, the two pushes, their sum held to the force, the velocity held to
    the speed and to the waypoint. A limit that is not finite: no force, or none when anything pushes; but an infinite force is as great
    as a number can be."""
    n = 0
    with localcontext() as c:
        c.prec = 110

        def long(v):
            return sum(x * x for x in v).sqrt()

        def held(v, most):
            size = long(v)
            return [x * most / size for x in v] if size > most else v
        for _ in range(250):
            p, v = ((f32(rng, -3, 3), f32(rng, -3, 3)) for _ in range(2))
            route = [(f32(rng, -3, 3), f32(rng, -3, 3)) for _ in range(rng.randint(0, 4))]
            most, force, near, slow = f32(rng, .1, 5), f32(rng, .1, 5), f32(rng, 0, 3), rng.choice((0., f32(rng, .1, 5)))
            dt, start = rng.choice((0., f32(rng, .01, 1), f32(rng, .01, 1))), rng.randint(0, len(route))
            rocks = [((f32(rng, -5, 5), f32(rng, -5, 5)), f32(rng, .1, 1.5)) for _ in range(rng.choice((0, 1, 1, 2)))]
            if rng.random() < .1:
                v = (0., 0.)
            elif rng.random() < .2:
                v = tuple(M.f32(c * 1e-4) for c in v)
            speed, whole = (rng.choice((x, x, x, x, math.nan, math.inf, -math.inf)) for x in (most, force))
            if whole == math.inf:                               # no limit: as strong as a number can be
                force = M.from_bits32(0x7F7FFFFF)
            left = route[start:]
            while left and long([dec(a) - dec(b) for a, b in zip(left[0], p)]) < dec(near):
                left = left[1:]
            aimed, answers = motion.agent_tick(p, v, speed, whole, route, start, near, slow, rocks, dt)
            assert aimed == len(route) - len(left)
            n += 1
            if speed != most:
                assert [[float(x) for x in both] for both in answers[0]] == [[0, 0]] * 2 and len(answers) == 1
                continue
            wish, gap = [Decimal(0)] * 2, None
            if left:
                d = [dec(a) - dec(b) for a, b in zip(left[0], p)]
                gap = long(d)
                pace = dec(most) * (min(1, gap / dec(slow)) if len(left) == 1 and slow else 1)
                wish = [x / gap * pace for x in d]
            pushes = [(Decimal(0),) * 2] if not (rocks and any(v)) else [
                tuple(map(dec, x)) for x in motion.avoid(p, v, rocks, 2 * F(most), force)]     # closed_forms has tried these
            assert len(answers) == len(pushes)
            for (total, moves), push in zip(answers, pushes):
                want = [a + b for a, b in zip(wish, push)]
                if whole > 0:
                    want = held(want, dec(force))
                elif whole < 0 or any(push):
                    want = [Decimal(0)] * 2
                assert all(close(dec(a), b) for a, b in zip(total, want)), (p, v, route, rocks)
                want = held(want, dec(most))
                if gap is not None and dt:
                    want = held(want, gap / dec(dt))
                assert all(close(dec(a), b) for a, b in zip(moves, want)), (p, v, route, rocks)
    return n


def lies_along(got, aim, size):
    """Whether a result has the given size (which may be negative) along `aim`: by its square, and by the determinants."""
    got, size = [dec(c) for c in got], dec(size) if isinstance(size, F) else size
    dot = sum(a * b for a, b in zip(got, aim))
    full = sum(a * a for a in aim)
    return close(sum(c * c for c in got), size * size) and dot * size >= 0 and all(
        close(got[i] * aim[j], got[j] * aim[i], 55) for i in range(len(aim)) for j in range(i)) and full > 0


@check(4)
def closed_forms(rng):
    """Each closed form by what it must satisfy — its size, its direction, its sum — in decimal arithmetic."""
    n = 0
    with localcontext() as c:
        c.prec = 110

        def vec(size, m=2):
            return tuple(f32(rng, -size, size) for _ in range(m))

        def away(a, b):
            return [dec(x) - dec(y) for x, y in zip(a, b)]
        for _ in range(120):
            size = rng.choice((1, 100, 1e5))
            p, t, s, slow = vec(size), vec(size), f32(rng, .1, 9), f32(rng, .1, 2 * size)
            d = away(t, p)
            far = sum(x * x for x in d).sqrt()
            assert lies_along(motion.seek(p, t, s), d, F(s)) and lies_along(motion.flee(p, t, s), d, -F(s))
            got = motion.arrive(p, t, s, slow)
            assert lies_along(got, d, dec(s) * min(1, far / dec(slow)))
            p3, t3 = vec(size, 3), vec(size, 3)
            assert lies_along(motion.seek(p3, t3, s), away(t3, p3), F(s))
            v = vec(5)
            ahead = [dec(x) + dec(y) * far / dec(s) for x, y in zip(t, v)]
            aim = [x - dec(y) for x, y in zip(ahead, p)]
            assert lies_along(motion.pursuit(p, t, v, s), aim, F(s))
            assert lies_along(motion.pursuit(p, t, v, s, away=True), aim, -F(s))
            a, reach, r = f32(rng, -7, 7), f32(rng, .5, 5), f32(rng, .1, 3)
            speed = sum(dec(x) ** 2 for x in v).sqrt()
            aim = [dec(x) / speed * dec(reach) + trig * dec(r) for x, trig in zip(v, (taylor(dec(a), False), taylor(dec(a), True)))]
            assert lies_along(motion.wander(v, s, reach, r, a), aim, F(s))
            many = [tuple(M.f32(x + rng.uniform(-4, 4)) for x in p) for _ in range(rng.randint(1, 8))]
            mean = [sum(dec(m[k]) for m in many) / len(many) - dec(p[k]) for k in (0, 1)]
            assert lies_along(motion.cohesion(p, many, s), mean, F(s)) and lies_along(motion.alignment(p, many, s), mean, F(s))
            push = [Decimal(0), Decimal(0)]
            for m in many:
                full = sum(x * x for x in away(p, m)).sqrt()
                if 0 < full < 3:
                    push = [x + (3 - full) / 3 * (y / full) for x, y in zip(push, away(p, m))]
            full = sum(x * x for x in push).sqrt()
            got = motion.separation(p, many, 3., s)
            assert all(close(dec(x), dec(s) * y / max(full, 1)) for x, y in zip(got, push))

            weights = [(vec(4), rng.randint(0, 2), M.f32(rng.choice((0, .5, 1, 1e-8, 3)))) for _ in range(rng.randint(1, 5))]
            def blend(of):
                w = sum((dec(x) for _, _, x in of), Decimal(0))
                return [sum((dec(u[k]) * dec(x) for u, _, x in of), Decimal(0)) / w if w else Decimal(0) for k in (0, 1)]

            def held(b, most):
                full = sum(x * x for x in b).sqrt()
                return [x * min(1, dec(most) / full) if full else x for x in b]
            got = motion.blend_weighted([(u, x) for u, _, x in weights], s)
            assert all(close(dec(x), y) for x, y in zip(got, held(blend(weights), s)))
            groups = [[w for w in weights if w[1] == k] for k in range(3)]
            groups = [g for g in groups if g]
            least = f32(rng, 0, 3)
            pick = next((g for g in groups if sum(x * x for x in blend(g)).sqrt() > dec(least)), groups[-1])
            got = motion.blend_priority(weights, s, least)
            assert all(close(dec(x), y) for x, y in zip(got, held(blend(pick), s)))

            # An obstacle's ray, by the roots of the quadratic in the time to reach it.
            rocks = [(tuple(M.f32(x + rng.uniform(-6, 6)) for x in p), f32(rng, .1, 2)) for _ in range(rng.randint(0, 5))]
            look, hits = f32(rng, 1, 8), []
            for centre, r in rocks:
                g = away(p, centre)
                qa, qb = speed * speed, 2 * sum(dec(x) * y for x, y in zip(v, g))
                qc = sum(x * x for x in g) - dec(r) ** 2
                disc = qb * qb - 4 * qa * qc
                if qc <= 0:
                    hits.append((Decimal(0), centre))
                elif disc >= 0 and qb < 0:
                    hits.append(((-qb - disc.sqrt()) / (2 * qa) * speed, centre))
            hits = sorted(h for h in hits if h[0] <= dec(look))
            answers = motion.avoid(p, v, rocks, look, s)
            if not hits:
                assert [list(map(float, x)) for x in answers] == [[0, 0]]
            elif len(answers) == 1:
                g = away(hits[0][1], p)
                left = [-dec(v[1]), dec(v[0])]
                on_left = sum(x * y for x, y in zip(left, g)) >= 0
                assert lies_along(answers[0], left, dec(s) * (1 - hits[0][0] / dec(look)) * (-1 if on_left else 1)), (p, v, rocks)

            # A slot, by turning its offset as a complex number.
            f, index = vec(2), rng.randint(0, 40)
            gap, angle, columns = f32(rng, .5, 4), f32(rng, 0, 1.6), rng.randint(0, 5)
            rank, side = math.ceil(index / 2), 1 if index % 2 else -1
            digits = f"{max(index - 1, 0):b}"[::-1]
            turn = sum((Decimal(int(b)) / 2 ** (k + 1) for k, b in enumerate(digits)), Decimal(0)) * 2 * dec(pi_wide())
            wide = max(columns, 1)
            offsets = [vec(5) for _ in range(20)]
            for shape, (right, front) in (
                    (("line", gap), (side * rank * dec(gap), 0)),
                    (("wedge", gap, angle), (side * rank * dec(gap), -rank * dec(gap) * taylor(dec(angle), False))),
                    (("circle", gap), (taylor(turn, False) * dec(gap), taylor(turn, True) * dec(gap))),
                    (("grid", gap, columns), (((index - 1) % wide - Decimal(wide - 1) / 2) * dec(gap),
                                              -((index - 1) // wide + 1) * dec(gap))),
                    (("custom", offsets), tuple(map(dec, offsets[index - 1])) if 0 < index <= 20 else (0, 0))):
                right, front = (right, front) if index else (0, 0)
                full = sum(dec(x) ** 2 for x in f).sqrt()
                fx, fy = (dec(x) / full for x in f)
                want = (dec(p[0]) + fx * front + fy * right, dec(p[1]) + fy * front - fx * right)
                assert all(close(dec(x), y) for x, y in zip(motion.slot_position(shape, p, f, index), want)), (shape, index)

            route, start = [vec(3) for _ in range(5)], rng.randint(0, 5)
            here, near = vec(3), f32(rng, 0, 4)
            want = next((k for k in range(start, 5) if sum(x * x for x in away(route[k], here)).sqrt() >= dec(near)), 5)
            assert motion.next_waypoint(route, start, here, near) == want
            crowd, most = [vec(3) for _ in range(9)], rng.randint(0, 5)
            cell = [tuple(math.floor(dec(x) / 2) for x in m) for m in crowd]
            k = min(Decimal(1), Decimal(most) / cell.count(cell[0]))
            assert all(close(dec(x), dec(y) * k) for x, y in zip(motion.damped(v, crowd, 0, 2., float(most)), v))
            assert motion.decayed(3., 1.5) == 3 and motion.decayed(3., -1.) == 0 and motion.decayed(3., .5) == F(3, 2)
            n += 1
    still = (0., 0.)
    for got in (motion.seek(still, still, 1.), motion.pursuit(still, (1., 0.), still, 0.), motion.alignment(still, [], 1.),
                motion.blend_weighted([((1., 2.), 1.), ((3., 4.), -1.)], 5.), motion.avoid(still, still, [], 1., 1.)[0]):
        assert not any(map(float, got))
    # One neighbour at half the radius gives half the force, two that balance each other but for a hair a hair, and three on one side no
    # more than all of it.
    for many, size in (([(2.5, 0.)], 2), ([(1., 0.), (-1. - 2. ** -20, 0.)], F(4, 5 * 2 ** 20)), ([(1., 0.)] * 3, 4), ([(5., 0.)], 0), ([(2. ** -23, 0.)], 0)):
        got = motion.separation(still, many, 5., 4.)
        assert [float(c) for c in got] == [-float(size), 0], (many, [float(c) for c in got])
    return n


def pi_wide():
    with R.wide_range():
        return R.pi()


@check(2)
def bridges(rng):
    """The bridges' plain numbers in decimal arithmetic: a share by the square that it has to have, a wind by its size and the angle between, a
    slope by its degrees; and each line by its two ends and the middle between."""
    n = 0
    with localcontext() as c:
        c.prec = 110
        degree = dec(pi_wide()) / 180
        for _ in range(900):
            size = rng.choice((1, 50, 1e-20, 1e20))
            p, a = (tuple(f32(rng, -size, size) for _ in range(3)) for _ in range(2))
            reach = f32(rng, -.2 * size, 3 * size)
            got = dec(bridge.repulsion(p, a, reach))
            square = sum((dec(p[k]) - dec(a[k])) ** 2 for k in (0, 2))
            assert 0 <= got <= 1 and (got > 0) == (reach > 0 and square < dec(reach) ** 2), (p, a, reach)
            assert got == 0 or close(((1 - got) * dec(reach)) ** 2 / square, Decimal(1)), (p, a, reach)

            speed, turn, blows = f32(rng, 0, 15), f32(rng, -4, 4), f32(rng, -4, 4)
            way, wind = ([F(R.ratio(x)) for x in (R.cos(R.Real(F(angle))), R.sin(R.Real(F(angle))))] for angle in (turn, blows))
            got = dec(bridge.wind_cost([x * F(speed) for x in wind], way))
            against = -dec(speed) * taylor(dec(turn) - dec(blows), False)
            want = Decimal(2) if against > 10 else Decimal(".5") if against < -5 else 1 + against / 10
            assert close(got, want), (speed, turn, blows)

            slope = f32(rng, -1, 1)
            steep = abs(dec(slope)) / degree
            over = rng.choice((0, .01, .5))
            got = dec(bridge.slope_speed(slope, over))
            assert close(got, 1 - steep / 60 if steep <= 45 + dec(over) / degree else Decimal(0)), (slope, over)
            n += 3
    ends = [bridge.wind_cost((x, 7.), (1., 0.)) for x in (-1e30, -10., -5., 0., 2.5, 5., 1e30)]
    assert ends == [2, 2, F(3, 2), 1, F(3, 4), F(1, 2), F(1, 2)], ends
    away = (3., -7., 4.)
    assert [float(bridge.repulsion(away, (0., 9., 0.), r)) for r in (0., -1., 4., 5., 10., 20.)] == [0, 0, 0, 0, .5, .75]
    assert float(bridge.repulsion(away, away, 1.)) == 1 and float(bridge.repulsion(away, away, 0.)) == 0
    with R.wide_range():
        quarter = R.ratio(R.pi() / 4)
    for k, want in ((0, 1), (F(1, 2), .625), (1, .25), (F(8, 7), 1 - 6 / 7), (F(6, 5), 0), (-F(1, 2), .625), (-2, 0)):      # 8/7 is 0.112 more
        assert abs(float(bridge.slope_speed(quarter * k, F(1, 8))) - want) < 1e-15, k
    return n


def a_turn(rng):
    """A quaternion of length 1 but for rounding: none, about an axis of the world, or any."""
    q = rng.choice(([0, 0, 0, 1], [0, 1, 0, 1], [1, 0, 0, 1], [rng.gauss(0, 1) for _ in range(4)], [rng.gauss(0, 1) for _ in range(4)], [0, rng.gauss(0, 1), 0, rng.gauss(0, 1)]))
    full = math.sqrt(sum(c * c for c in q))
    return tuple(c / full for c in q)


@check(4)
def covered_ground(rng):
    """What a solid covers: every mixture of its points that is in the band is over it, and each of its corners is the middle of something of the
    solid; a turn by its matrix; and how far a capsule reaches, by looking all along it."""
    n = 0
    for _ in range(110):
        rot = a_turn(rng)
        v = tuple(rng.uniform(-3, 3) for _ in range(3))
        x, y, z, w = map(F, rot)
        rows = ((w * w + x * x - y * y - z * z, 2 * (x * y - w * z), 2 * (x * z + w * y)), (2 * (x * y + w * z), w * w - x * x + y * y - z * z, 2 * (y * z - w * x)),
                (2 * (x * z - w * y), 2 * (y * z + w * x), w * w - x * x - y * y + z * z))
        assert outline.turned(rot, v) == tuple(sum(a * F(b) for a, b in zip(row, v)) for row in rows)

        half = tuple(rng.choice((.5, 1., rng.uniform(.1, 3), 0.)) for _ in range(3))
        points, edges = outline.box_edges(half)
        assert len(edges) == 12
        if rng.random() < .5:
            points = [tuple(F(rng.uniform(-2, 2)) for _ in range(3)) for _ in range(rng.randint(1, 9))]
            edges = [(a, b) for a in range(len(points)) for b in range(a)]
        points = outline.placed(points, (0., 0., 0.), v, rot)
        low, high = sorted(rng.uniform(-3, 3) + v[1] for _ in range(2))
        low, high = rng.choice(((low, high), (low, high), (None, high), (low, None), (float(points[0][1]), None)))
        low, high = (h if h is None else F(h) for h in (low, high))
        got = outline.covered(points, edges, low, high)
        inside = [p for p in points if (low is None or p[1] >= low) and (high is None or p[1] <= high)]
        assert got or not inside and (low is None or high is None or max(p[1] for p in points) < low or min(p[1] for p in points) > high), (points, low, high)
        for _ in range(25):                                     # somewhere in the solid, moved along a line to the nearest height in the band
            some = [F(rng.random() ** 4) for _ in points]
            p, o = (tuple(sum(s * c[k] for s, c in zip(mix, points)) / sum(mix) for k in range(3)) for mix in (some, [F(rng.random()) for _ in points]))
            for h in (low, high):
                if h is not None and (p[1] - h) * (o[1] - h) < 0 and not (low is None or p[1] >= low) & (high is None or p[1] <= high):
                    t = (h - p[1]) / (o[1] - p[1])
                    p = tuple(a + t * (b - a) for a, b in zip(p, o))
            if (low is None or p[1] >= low) and (high is None or p[1] <= high):
                assert outline.beyond((p[0], p[2]), got) == 0, "a part of the solid is not covered"
                n += 1
        for c in got:                                           # it is over a line between two points, at a height in the band
            assert any(c == (a[0] + t * (b[0] - a[0]), a[2] + t * (b[2] - a[2])) for a in points for b in points
                       for t in [F(0), *((h - a[1]) / (b[1] - a[1]) for h in (low, high) if h is not None and a[1] != b[1] and 0 <= (h - a[1]) / (b[1] - a[1]) <= 1)]
                       if (low is None or a[1] + t * (b[1] - a[1]) >= low) and (high is None or a[1] + t * (b[1] - a[1]) <= high)), "a corner over nothing"
        if len(got) > 2:
            outline.convex(got)
            spun = got[1:] + got[:1]
            for bad in (got[:1] + got[:0:-1], got + got[:1], spun, [got[0], tuple((a + b) / 2 for a, b in zip(*got[:2])), *got[1:]], got * 2):
                assert refuses(outline.convex, bad), bad
            wide = [tuple(c + (c - m) * F(1, 50) for c, m in zip(p, [sum(q_[k] for q_ in got) / len(got) for k in (0, 1)])) for p in got]
            outline.same(got, got, wide, 0)
            hair = max(abs(a - b) for p in got for a, b in zip(p, got[0])) / 1000
            assert refuses(outline.same, wide, got, got, hair) and refuses(outline.same, got, wide, wide, hair)

        r, axis = rng.uniform(.1, 2), tuple(rng.choice((0., rng.uniform(-3, 3))) for _ in range(3))
        way, band = (rng.gauss(0, 1), rng.gauss(0, 1)), sorted(rng.uniform(-4, 4) for _ in range(2))
        band[rng.randrange(2)] = rng.choice((None, *band))
        lo, hi = band if None in band else sorted(band)
        far = outline.reach(way, axis, r, lo, hi)
        full = math.hypot(*way)
        looked = []
        for k in range(-3000, 3001):
            s = k / 3000
            d = max(0., (lo - s * axis[1]) if lo is not None else 0., (s * axis[1] - hi) if hi is not None else 0.)
            if d <= r:
                looked.append(s * (way[0] * axis[0] + way[1] * axis[2]) / full + math.sqrt(r * r - d * d))
        assert (far is None) == (not looked) or far is not None and not looked and abs(r - max(abs(axis[1]), 0)) < 9, (axis, r, lo, hi)
        if looked:
            assert -1e-12 < float(far) - max(looked) < .02 * (1 + r), (float(far), max(looked), way, axis, r, lo, hi)
            best = max(range(len(looked)), key=looked.__getitem__)
            if 0 < best < len(looked) - 1:                      # there the sum is smooth, and what looking misses goes with the square of a step
                assert float(far) - max(looked) < 1e-4 * (1 + 1 / r) * (1 + axis[1] ** 2) ** 2, (float(far), max(looked), way, axis, r, lo, hi)
        n += 1
    square = [(0, 0), (4, 0), (4, 4), (0, 4)]
    assert outline.around([(4, 4), (2, 0), (0, 4), (0, 1), (0, 0), (4, 0), (1, 1), (4, 3), (0, 0)]) == square and outline.around([(1, 1), (0, 0), (3, 3), (2, 2)]) == [(0, 0), (3, 3)]
    outline.convex(square)
    outline.convex([(0, 0), (1, 0)])
    star = [(0, 6), (10, 4), (2, 12), (4, 0), (9, 11)]          # five turns to the left, and twice round
    assert all(outline.cross(star[k - 2], star[k - 1], star[k]) > 0 for k in range(5)) and refuses(outline.convex, star) and refuses(outline.convex, [(1, 0), (0, 0)])
    assert outline.ball(2., 1., None, 1.) == 0 and outline.ball(2., 1., 0., .5) is None and outline.ball(0., 5., 3., None) == 16 and outline.ball(1., 2., 0., 1.) == 4
    return n


@check(2)
def gripped(rng):
    """The velocity that a body can have, by looking about on the disc of those that it can: none is nearer to the wish; and by drawings."""
    n = 0
    for _ in range(300):
        have, wish = (tuple(F(rng.randint(-900, 900), 64) for _ in "xz") for _ in "ab")
        most = F(rng.randint(0, 900), 32)
        got = tuple(R.ratio(c) for c in walk.nearest(have, wish, most))
        far = sum((g - h) ** 2 for g, h in zip(got, have))
        left = sum((g - w) ** 2 for g, w in zip(got, wish))
        assert far <= most ** 2 * (1 + F(1, 2 ** 90)) and (left == 0) == (sum((h - w) ** 2 for h, w in zip(have, wish)) <= most ** 2), (have, wish, most)
        for _ in range(40):                                     # a place on the edge of the disc, by a slope, or within it
            s, k = F(rng.randint(-400, 400), rng.randint(1, 90)), rng.choice((1, 1, F(rng.random())))
            at = tuple(h + k * most * c for h, c in zip(have, ((1 - s * s) / (1 + s * s), 2 * s / (1 + s * s))))
            assert sum((a - w) ** 2 for a, w in zip(at, wish)) >= left * (1 - F(1, 2 ** 90)), (have, wish, most, at)
            n += 1
    drawn = [tuple(map(float, walk.nearest(*of))) for of in (((1., 1.), (4., 5.), 2.5), ((1., 1.), (4., 5.), 5.), ((1., 1.), (4., 5.), 9.), ((1., 1.), (4., 5.), 0.), ((1., 1.), (4., 5.), None), ((2., 2.), (2., 2.), 0.))]
    assert drawn == [(2.5, 3.), (4., 5.), (4., 5.), (1., 1.), (4., 5.), (2., 2.)], drawn
    return n


def place_by_turns(outline, p):
    """Whether a point is in a convex outline or on it: a line turns about it from corner to corner in one sense, or it is on a side."""
    turns = [cross2(p, a, b) for a, b in zip(outline, [*outline[1:], outline[0]])]
    return all(s >= 0 for s in turns) or all(s <= 0 for s in turns)


@check(2)
def surfaces(rng):
    """Polygons in space: the foot is on the plane and straight below; inside by the signs of triple products, without any
    projection; heights by the plane's equation with 1.1.0's sum for the normal, which must agree with the cross products."""
    n = 0
    for _ in range(250):
        flat = small(rng, 6)
        if not flat:
            continue
        a, b, h = (F(rng.randint(-3, 3), rng.randint(1, 3)) for _ in range(3))
        poly = [(x, a * x + b * y + h, y) for x, y in flat]
        if rng.random() < .3:                                   # standing up: seen along another axis
            poly = [(v[1], v[0], v[2]) for v in poly]
        if rng.random() < .3:                                   # f32 vertices, which are not quite in one plane
            poly = [tuple(F(M.f32(float(c) / 3)) for c in v) for v in poly]
        nx = sum(((c[1] - d[1]) * (c[2] + d[2]) for c, d in zip(poly, [*poly[1:], poly[0]])), F(0))
        ny = sum(((c[2] - d[2]) * (c[0] + d[0]) for c, d in zip(poly, [*poly[1:], poly[0]])), F(0))
        nz = sum(((c[0] - d[0]) * (c[1] + d[1]) for c, d in zip(poly, [*poly[1:], poly[0]])), F(0))
        k = (nx, ny, nz)
        assert space.normal(poly) == k and any(k)
        p = tuple(F(rng.randint(-30, 30), 4) for _ in range(3))
        q3 = space.foot(poly, p)
        assert space.dot(space.minus(q3, poly[0]), k) == 0 and not any(space.cross(space.minus(p, q3), k))
        assert space.plane_gap2(poly, p) == space.dot(space.minus(p, q3), space.minus(p, q3))
        signs = [space.dot(space.cross(space.minus(d, c), space.minus(p, c)), k) for c, d in zip(poly, [*poly[1:], poly[0]])]
        assert space.holds(poly, p) == all(s >= 0 for s in signs), (poly, p)
        for _, y in space.heights([poly], p[0], p[2]):
            on = (p[0], y, p[2])
            assert space.dot(space.minus(on, poly[0]), k) == 0
            signs = [(d[2] - c[2]) * (p[0] - c[0]) - (d[0] - c[0]) * (p[2] - c[2]) for c, d in zip(poly, [*poly[1:], poly[0]])]
            assert all(s >= 0 for s in signs) or all(s <= 0 for s in signs)
        # The centroid by cutting ears off its outline on the ground; the nearest point by the angle to every corner, which is what
        # makes a point of a convex set the nearest; and what p is over by the outline's turns.
        level = [(v[0], v[2]) for v in poly]
        seen = [i for i, v in enumerate(poly) if cross2(level[i - 1], level[i], level[(i + 1) % len(poly)])]
        flat_ = len({space.dot(space.minus(v, poly[0]), k) for v in poly}) == 1
        if flat_ and shoelace(level):
            parts = [(shoelace(tri), [next(v for v in poly if (v[0], v[2]) == c) for c in tri]) for tri in ears(level if shoelace(level) > 0 else level[::-1])]
            want = tuple(sum(w * sum(v[m] for v in tri) for w, tri in parts) / (3 * sum(w for w, _ in parts)) for m in range(3))
            assert space.centroid(poly) == want and len(seen) > 2, (space.centroid(poly), want)
        if flat_:
            s = space.nearest(poly, p)
            assert space.holds(poly, s) and all(space.dot(space.minus(p, s), space.minus(v, s)) <= 0 for v in poly)
            assert space.over(poly, p) == (bool(shoelace(level)) and place_by_turns(level, (p[0], p[2])))
        n += 1
    # Two slopes that meet in a ridge, their corners rounded or not: a point on it is on both, one on a side on that side alone, one
    # above it on both although its foot is on neither. One above a valley has a foot on both, and the steeper is nearer.
    for up, size in product((1, -1), (F(1), F(3, 7), F(1000, 3), F(1, 10 ** 6))):
        def put(x, y, z):
            return tuple(F(M.f32(float(c * size))) for c in (x, y * up, z))
        slopes = [[put(-4, -2, 0), put(-4, -2, 4), put(0, 0, 4), put(0, 0, 0)], [put(0, 0, 0), put(0, 0, 4), put(4, -1, 4), put(4, -1, 0)],
                  [put(-4, -9, 0), put(-4, -9, 4), put(4, -9, 4), put(4, -9, 0)]]
        for x, y, want in ((0, 0, [0, 1]), (F(-1, 100), F(-1, 200), [0]), (F(1, 100), F(-1, 400), [1]), (0, up, [0, 1] if up > 0 else [0]), (3, F(-3, 4) - up, [1]),
                           (1, -9, [2]), (0, F(-89, 10), [2])):
            assert space.level_with(slopes, put(x, y, 1)) == want, (up, size, x, y, space.level_with(slopes, put(x, y, 1)))
            n += 1
        assert space.level_with(slopes, put(5, 0, 1)) == [] and space.standing_on(slopes, put(0, 0, 5)) == {}
        assert (space.holds(slopes[0], put(0, up, 1)), space.holds(slopes[1], put(0, up, 1))) == (up < 0,) * 2
    # A crease whose points an f32 cannot hold. Rounded, one is still over the crease when that runs along an axis, and then it is on
    # both slopes, though not in their planes. Otherwise it is on those that it is over. A little way up a slope it is on that alone.
    for _ in range(60):
        size = rng.choice((F(1, 1000), F(1), F(10 ** 5)))

        def put(*v):
            return tuple(F(M.f32(float(c * size))) for c in v)
        u, v, a, b = ([F(rng.randint(-99, 99), 70) + x for x in w] for w in ((0, 0, 0), (0, 0, 9), (-9, 9, 5), (9, 9, 5)))
        along = rng.random() < .5
        v[0], v[1] = u[0] if along else v[0], v[1] + F(rng.randint(-30, 30), 7)
        slopes, w = [[put(*u), put(*v), put(*a)], [put(*u), put(*b), put(*v)]], F(rng.randint(5, 95), 100)
        on = [x + w * (y - x) for x, y in zip(u, v)]
        got = space.level_with(slopes, put(*on))
        assert got == [0, 1] if along else got and {i for i in (0, 1) if space.over(slopes[i], put(*on))} <= set(got), (slopes, on)
        for i, top in enumerate((a, b)):
            assert space.level_with(slopes, put(*(x + (y - x) * F(1, 2000) for x, y in zip(on, top)))) == [i], (slopes, on)
        n += 1
    low, high = ([(F(x), F(y), F(z)) for x, z in ((0, 0), (4, 0), (4, 4), (0, 4))] for y in (0, 5))
    for y, want in ((1, 0), (4, 5), (F(5, 2), None)):
        p = (F(1), F(y), F(1))
        assert space.snapped([low, high], p) == ({want} if want is not None else {0, 5})
        assert space.polygons_at([low, high], p) == ({want // 5} if want is not None else {0, 1})
    return n


# ── baking ──────────────────────────────────────────────────────────────────────────────────────────────────────────

def cut_to(a, b, lo, hi):
    """The ends of the part of the edge a, b over a closed square, with their heights; [] when there is none."""
    t0, t1 = F(0), F(1)
    for k, m in ((0, 0), (2, 1)):
        d = b[k] - a[k]
        if d == 0:
            if not lo[m] <= a[k] <= hi[m]:
                return []
            continue
        s, t = sorted(((lo[m] - a[k]) / d, (hi[m] - a[k]) / d))
        t0, t1 = max(t0, s), min(t1, t)
    return [tuple(x + t * (y - x) for x, y in zip(a, b)) for t in (t0, t1)] if t0 <= t1 else []


@check(16)
def columns(rng):
    """A triangle over a cell: its extremes are at a corner of the cell under it, or at an end of the part of an edge over the cell;
    slopes by the angle itself; erosion by the distance of the squares."""
    n = 0
    lo, hi = (F(0), F(0)), (F(1), F(1))
    sq = bake.square((0, 0), (0, 0), 1)
    for _ in range(125):
        t = [tuple(F(rng.randint(-4, 6), rng.choice((1, 2))) for _ in range(3)) for _ in range(3)]
        flat = [(v[0], v[2]) for v in t]
        full = cross2(*flat)
        if not any(space.cross(space.minus(t[1], t[0]), space.minus(t[2], t[0]))):
            continue
        spots = [p for a, b in zip(t, t[1:] + t[:1]) for p in cut_to(a, b, lo, hi)]
        inner = 0
        if full:
            for c in sq:
                w = [cross2(a, b, c) / full for a, b in zip(flat, flat[1:] + flat[:1])]
                if min(w) >= 0:
                    spots.append((c[0], w[0] * t[2][1] + w[1] * t[0][1] + w[2] * t[1][1], c[1]))
            inner = common_area(flat if full > 0 else flat[::-1], sq) > 0
        got = bake.column(t, sq)
        assert (got is None) == (not spots), (t, got)
        if got:
            assert got[:2] == (min(p[1] for p in spots), max(p[1] for p in spots)), (t, got)
            assert (got[2] == "area") == bool(inner) and (got[2] != "wall" or full == 0)
            if full == 0:
                inside = any(0 < x < 1 and 0 < z < 1 for a, b in zip(t, t[1:] + t[:1]) for c in [cut_to(a, b, lo, hi)] if c
                             for x, z in [((c[0][0] + c[1][0]) / 2, (c[0][2] + c[1][2]) / 2)])
                assert (got[2] == "wall") == inside, (t, got)
        k = space.cross(space.minus(t[1], t[0]), space.minus(t[2], t[0]))
        limit = M.f32(rng.choice((math.pi / 4, .3, 1.2, math.pi / 2, 2.0, 0, 6.2, -.3)))
        with R.wide_range():
            angle = R.atan2(R.sqrt(R.Real(k[0] ** 2 + k[2] ** 2)), R.Real(k[1]))
            assert bake.walkable_slope(t, limit) == (k[1] > 0 and angle <= R.Real(limit)), (t, limit)
        n += 1
    ramp = [(0., 0., 0.), (0., 1., 1.), (1., 0., 0.)]
    limit = M.f32(math.pi / 4)                                  # a little above π/4; the f32 below it is less
    assert bake.walkable_slope(ramp, limit) and not bake.walkable_slope(ramp, M.from_bits32(M.bits32(limit) - 1))
    level = [(0., 0., 0.), (0., 0., 1.), (1., 0., 0.)]
    assert [bake.walkable_slope(t, a) for t in (level, level[::-1], ramp) for a in (0., -.3, 6.2)] == [True, False, True, False, False, False, False, False, True]
    for _ in range(10):
        size, r = M.f32(rng.choice((.3, .5, 1))), M.f32(rng.choice((0, .5, .6, 1, 1.1)))
        shut = {(rng.randrange(8), rng.randrange(8)) for _ in range(3)}
        ground = set(product(range(8), repeat=2)) - shut
        gap = {(a, b): plane.polygon_gap2(bake.square(a, (0, 0), size), bake.square(b, (0, 0), size)) for a in ground for b in shut}
        assert bake.eroded(ground, shut, size, r) == {a for a in ground if all(gap[a, b] >= F(r) ** 2 for b in shut)}
        n += 1
    assert bake.climbs(.9, 0., .9) and not bake.climbs(M.f32(.91), 0., M.f32(.9))
    assert bake.has_room(0., 2., 2.) and not bake.has_room(0., 1.9, 2.)
    return n


def corners(shape):
    """Those of a collider."""
    kind, *of = shape
    if kind == "box":
        (ax, ay), (bx, by) = of
        return [(ax, ay), (bx, ay), (bx, by), (ax, by)]
    return [tuple(v) for v in of[0]] if kind == "poly" else [tuple(of[0])]


@check(12)
def colliders(rng):
    """A collider blocks a square when no direction holds the two apart by the padding; and the whole judge of cell meshes, on
    rectangles laid here, which it must refuse with a corner moved, one gone or a neighbour missing."""
    n = 0
    for _ in range(84):
        sq = bake.square((rng.randint(-2, 2), rng.randint(-2, 2)), (0, 0), 1)
        pad = rng.choice((0., 0., .5, 1.))
        a = tuple(rng.randint(-6, 6) / 2 for _ in range(2))
        b = tuple(x + rng.randint(0, 4) / 2 for x in a)
        poly = hull([exact.point((rng.randint(-6, 6) / 2, rng.randint(-6, 6) / 2)) for _ in range(rng.randint(1, 5))])
        for shape, body, reach in ((("circle", a, .5), [a], F(1, 2) + F(pad)), (("circle", a, 0.), [a], F(pad)),
                                   (("box", a, b), hull([a, (b[0], a[1]), b, (a[0], b[1])]) or [a], F(pad)),
                                   (("poly", poly or [a]), poly or [a], F(pad))):
            body = [exact.point(v) for v in body]
            gap = split_gap2(sq, body)                          # None: no direction holds them apart, so they share inside
            assert bake.blocks(shape, pad, sq) == (gap is None or gap < reach ** 2), (shape, pad, sq)
        n += 1
    assert not bake.blocks(("circle", (0., 0.), 1.), -3., bake.square((0, 0), (0, 0), 1))
    for _ in range(9):                                          # walls between cells, by points on the sides: quarters, for ends on half cells
        shapes, unit = [], rng.choice((1, F(1, 10)))
        for _ in range(rng.randint(1, 3)):
            a = [F(rng.randint(-1, 11), 2) for _ in "xy"]
            b = [c + rng.choice((0, 0, F(1, 2), 1, 3)) for c in a]
            shapes.append(rng.choice((("box", a, b), ("poly", [a, b]), ("poly", [b, a]), ("poly", [a, (b[0], a[1]), b]), ("circle", a, 0))))
        scaled = [(k, [[c * unit for c in v] for v in of[0]]) if k == "poly" else (k, [c * unit for c in of[0]], 0 if k == "circle" else [c * unit for c in of[1]]) for k, *of in shapes]
        cells = {c for c in product(range(5), repeat=2) if not any(bake.blocks(s, 0, bake.square(c, (0, 0), 1)) for s in shapes)}
        want, crossed = set(), set()
        for x, y in cells:
            for c, side in (((x + 1, y), [(x + 1, y + F(k, 4)) for k in range(5)]), ((x, y + 1), [(x + F(k, 4), y + 1) for k in range(5)])):
                held = [[plane.contains(b, p) or any(plane.on_segment(p, u, v) for u, v in plane.edges(b)) for p in side] for b in map(corners, shapes) if len(set(b)) > 1] \
                    if c in cells else []
                if any(p and q for on in held for p, q in zip(on, on[1:])):
                    want |= {(x, y), c}
                if any(on[2] for on in held):                   # the middle of the side is on the way from cell to cell
                    crossed.add(((x, y), c))
        assert bake.walled(cells, scaled, (0, 0), unit, 0) == want, (shapes, cells)
        assert bake.walled(cells, scaled, (0, 0), unit, 0, F(1, 9)) >= want and not bake.walled(cells, scaled, (0, 0), unit, 1)
        assert (bake.walked_through(cells, scaled, (0, 0), unit, 0) is None) == (not crossed), (shapes, cells)
        assert bake.walked_through(cells - want, scaled, (0, 0), unit, 0) is None
        n += 1
    long = [("poly", [(0, 1), (9, 1)])]
    assert bake.walked_through({(0, 0), (1, 0)}, long, (0, 0), 1, F(1, 2)) is None and bake.walked_through({(0, 0), (1, 0)}, long, (0, 0), 1, F(3, 5)) == ((0, 0), (1, 0))
    for _ in range(4):
        outline = [tuple(map(float, v)) for v in (star(rng, 7, 6) if rng.random() < .5 else staircase(rng, 3))]
        (w, h), cells = bake.clear_cells(outline, [], .5, 0.)
        exact_outline = [exact.point(v) for v in outline]
        low = [min(c) for c in zip(*exact_outline)]
        for c in product(range(w), range(h)):
            sq = bake.square(c, low, .5)
            dots = [(sq[0][0] + F(i, 12), sq[0][1] + F(j, 12)) for i in range(7) for j in range(7)]
            out = any(plane.place(exact_outline, p) < 0 for p in dots)
            assert not (c in cells and out), c
            if c not in cells and not out:                      # then a corner of the outline must poke in between the dots
                assert any(plane.runs_inside(sq, a, b) for a, b in zip(exact_outline, [*exact_outline[1:], exact_outline[0]])) or \
                    plane.place(exact_outline, sq[0]) <= 0
        n += 1
    for _ in range(9):
        cells = {c for c in product(range(7), range(5)) if rng.random() < .7}
        origin, size = (f32(rng, -100, 100), f32(rng, -100, 100)), M.f32(rng.choice((.3, .5, .1)))
        left, boxes = set(cells), []
        for x, y in sorted(cells):                              # rectangles, grown to the right and then up
            if (x, y) in left:
                w = next(k for k in range(1, 9) if (x + k, y) not in left)
                h = next(k for k in range(1, 9) if any((x + i, y + k) not in left for i in range(w)))
                left -= {(x + i, y + j) for i in range(w) for j in range(h)}
                boxes.append((x, y, x + w, y + h))
        polys = [[tuple(M.round_exact32(F(o) + k * F(size)) for o, k in zip(origin, v)) for v in ((a, b), (c, b), (c, d), (a, d))]
                 for a, b, c, d in boxes]
        near = [[j for j, (e, f, g, h) in enumerate(boxes) if j != i and (
            (a in (g,) or c in (e,)) and max(b, f) < min(d, h) or (b in (h,) or d in (f,)) and max(a, e) < min(c, g))]
            for i, (a, b, c, d) in enumerate(boxes)]
        bake.judge_cell_mesh(cells, polys, near, origin, size)
        bake.judge_cell_mesh(cells, polys, near, origin, size, linked=lambda a, b: True)
        last = len(polys) - 1                                   # a polygon gone, and with it its place in the lists
        assert refuses(bake.judge_cell_mesh, cells, polys[:-1], [[j for j in m if j != last] for m in near[:-1]], origin, size)
        off = M.from_bits32(M.bits32(polys[0][2][0]) + 1)
        for bad in (([[polys[0][0], polys[0][1], (off, polys[0][2][1]), polys[0][3]], *polys[1:]], near), (polys[1:], near[1:]),
                    ([*polys, polys[0]], [*near, near[0]]), (polys, [near[0] + [len(polys)], *near[1:]])):
            assert refuses(bake.judge_cell_mesh, cells, *bad, origin, size), "a wrong mesh was taken"
        groups = bake.regions(cells)
        assert sorted(c for g in groups for c in g) == sorted(cells)
        for a in groups:
            for x, y in a:
                assert all(c in a or c not in cells for c in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)))
        g = grid.Grid((7, 5), [(i % 7, i // 7) in cells for i in range(35)], diagonal=False)
        assert len(groups) == len(set(g.components()) - {None})
        n += 1
    return n


@check(8)
def bakes(rng):
    """What a bake does with cells: squares of another size as plain boxes; heights in voxels as those of a triangle in voxels; solids as
    sets of voxels; erosion by closing the pairs of cells in reach; and meshes with steps, of single cells and of cells joined."""
    n = 0
    for _ in range(12):
        size, high, off = M.f32(rng.choice((.3, .5, 1))), M.f32(rng.choice((.1, .2, 1))), F(rng.randint(-30, 30), 100)
        o, cell = [f32(rng, -9, 9) for _ in range(3)], (rng.randint(0, 3), rng.randint(0, 3))
        a, _, c, _ = bake.square(cell, (o[0], o[2]), size, off)
        assert [c[k] - a[k] for k in (0, 1)] == [F(size) * (1 + 2 * off)] * 2
        assert [(c[k] + a[k]) / 2 for k in (0, 1)] == [F(x) + (k + F(1, 2)) * F(size) for x, k in zip((o[0], o[2]), cell)]
        t = [tuple(f32(rng, -9, 9) for _ in range(3)) for _ in range(3)]
        cells = [tuple((F(v[k]) - F(o[k])) / F(s) for k, s in enumerate((size, high, size))) for v in t]
        assert bake.over_cell(t, cell, o, size, high, off) == bake.column(cells, bake.square(cell, (0, 0), 1, off))
        up = plane.orient(*((exact.q(v[2]), exact.q(v[0])) for v in t))    # seen from above, z runs before x
        way = bake.facing(t)
        assert (way > 0) == (up > 0) and (way < 0) == (up < 0) and bake.facing(t[::-1]) == -way
        spans = [(lo, lo + rng.randint(1, 4)) for lo in (rng.randint(0, 25) for _ in range(rng.randint(1, 7)))]
        got, held = bake.joined(spans), {v for lo, hi in spans for v in range(lo, hi)}
        assert [v for lo, hi in got for v in range(lo, hi)] == sorted(held) and all(a[1] not in held for a in got), (spans, got)
        shape = rng.choice((("circle", (0., 0.), 2.), ("box", (-2., -1.), (2., 3.))))
        pad, sq = -rng.randint(0, 5) / 2, bake.square((rng.randint(-3, 3), rng.randint(-3, 3)), (0, 0), 1)
        less = ("circle", (0., 0.), 2. + pad) if shape[0] == "circle" else ("box", (-2. - pad, -1. - pad), (2. + pad, 3. + pad))
        assert bake.blocks(shape, pad, sq) == (pad >= -2 and bake.blocks(less, 0., sq)), (shape, pad, sq)
        three = ("poly", [(0., 0.), (2., 0.), (0., 2.)])
        assert bake.blocks(three, pad, sq) == bake.blocks(three, 0., sq)
        n += 5
    assert bake.facing([(0., 0., 0.), (0., 1., 0.), (0., 0., 1.)]) == 0 and bake.facing([(0., 0., 0.), (1., 1., 1.), (2., 2., 2.)]) is None
    # A floor; a riser of 3 voxels under a climb of 4 and of 2; a wall; a ceiling that comes down to the floor; what is steep; a slab.
    for pieces, climb, want in (([(1, "walk")], 0, True), ([(1, "walk"), (4, "steep")], 4, True), ([(1, "walk"), (4, "steep")], 2, False),
                                ([(1, "walk"), (4, "steep")], 3, True), ([(1, "walk"), (2, "steep")], 0, True), ([(1, "walk"), (15, "steep")], 4, False),
                                ([(1, "walk"), (4, "down")], 4, False), ([(1, "walk"), (4, "down"), (4, "steep")], 4, True),
                                ([(3, "steep")], 9, False), ([(1, "down"), (3, "walk")], 0, True), ([(1, "down")], 9, False)):
        assert bake.stands(pieces, climb) == want, (pieces, climb)
        assert bake.stands([(h + 5, way) for h, way in pieces[::-1]], climb) == want
        n += 1
    for _ in range(3):
        w, d = rng.randint(3, 8), rng.randint(3, 8)
        heights = {c: F(rng.choice((0, 0, 0, 1, 2)), 2) for c in product(range(w), range(d)) if rng.random() < .95}
        size, radius, climb = M.f32(rng.choice((.5, .3))), M.f32(rng.choice((0, .3, .5, .6, 1))), rng.choice((None, 0, .5))
        want, mid = set(), bake.square((0, 0), (0, 0), size)
        disc = [c for c in product(range(-6, 7), repeat=2) if plane.polygon_gap2(mid, bake.square(c, (0, 0), size)) < F(radius) ** 2]
        for a in heights:
            near = [(a[0] + x, a[1] + y) for x, y in disc]
            if any(b not in heights for b in near):
                continue
            step = [sum(1 << j for j, c in enumerate(near) if b == c or abs(b[0] - c[0]) + abs(b[1] - c[1]) == 1 and (
                climb is None or abs(heights[b] - heights[c]) <= F(climb))) for b in near]
            for k in range(len(near)):                          # Warshall, with the cells reached from each as a set of bits
                step = [r | step[k] if r >> k & 1 else r for r in step]
            if all(r == (1 << len(near)) - 1 for r in step):
                want.add(a)
        assert bake.kept(heights, (w, d), size, radius, climb) == want, (heights, size, radius, climb)
        n += 1
    for _ in range(5):
        heights = {c: rng.choice((0, 0, 0, 1)) for c in product(range(5), range(4)) if rng.random() < .8}
        names = {c: k for k, c in enumerate(sorted(heights))}

        def linked(a, b):
            return heights[a] == heights[b]

        def laid(boxes, near):
            polys = [[(a / 2, b / 2), (c / 2, b / 2), (c / 2, d / 2), (a / 2, d / 2)] for a, b, c, d in boxes]
            return heights.keys(), polys, near, (0., 0.), .5
        beside = {(a, b) for a, b in product(names, names) if abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1}
        single = [(x, y, x + 1, y + 1) for x, y in names]
        near = [[names[b] for b in names if (a, b) in beside and linked(a, b)] for a in names]
        bake.judge_cell_mesh(*laid(single, near), linked=linked)
        for a, b in sorted(beside):                             # two cells made one, which only cells of a height may be
            if a > b:
                continue
            others = [c for c in names if c not in (a, b)]
            place = {c: k for k, c in enumerate(others)} | {a: len(others), b: len(others)}
            lists = [set() for _ in range(len(others) + 1)]
            part = set()
            for c, e in beside:
                if place[c] != place[e]:
                    (lists[place[c]].add(place[e]) if linked(c, e) else part.add((place[c], place[e])))
            boxes = [single[names[c]] for c in others] + [(a[0], a[1], b[0] + 1, b[1] + 1)]
            mixed = any(k in lists[j] for j, k in part)
            job = laid(boxes, [sorted(m) for m in lists])
            if linked(a, b) and not mixed:
                bake.judge_cell_mesh(*job, linked=linked)
            else:
                assert refuses(bake.judge_cell_mesh, *job, linked), (heights, a, b)
            n += 1
    heights = {(0, 0): 0, (0, 1): 0, (1, 0): 0, (1, 1): 1}      # two columns, linked along half of their border
    job = heights.keys(), [[(0., 0.), (1., 0.), (1., 2.), (0., 2.)], [(1., 0.), (2., 0.), (2., 1.), (1., 1.)], [(1., 1.), (2., 1.), (2., 2.), (1., 2.)]]
    bake.judge_cell_mesh(*job, [[1], [0], []], (0., 0.), 1., lambda a, b: heights[a] == heights[b])
    heights[0, 1] = 1
    assert refuses(bake.judge_cell_mesh, *job, [[1, 2], [0], [0]], (0., 0.), 1., lambda a, b: heights[a] == heights[b])
    heights.update({(0, 1): 0, (1, 1): 0, (0, 2): 5, (1, 2): 0})
    tall = heights.keys(), [[(0., 0.), (1., 0.), (1., 2.), (0., 2.)], [(1., 0.), (2., 0.), (2., 3.), (1., 3.)], [(0., 2.), (1., 2.), (1., 3.), (0., 3.)]]
    bake.judge_cell_mesh(*tall, [[1], [0], []], (0., 0.), 1., lambda a, b: heights[a] == heights[b])
    assert refuses(bake.judge_cell_mesh, *tall, [[1], [0], []], (0., 0.), 1., lambda a, b: {a, b} != {(0, 1), (1, 1)} and heights[a] == heights[b])
    return n


# ── what the audits found ───────────────────────────────────────────────────────────────────────────────────────────

@check(1)
def audits(rng):
    """The exact answers the four audits of 2026-12-20 give, from programs of their own that are not kept: C in __float128, and
    Python. The ids are theirs."""
    def near(got, want, off=1e-6):
        got = [float(c) for c in got] if isinstance(got, (list, tuple)) else [float(got)]
        assert all(abs(a - b) <= off for a, b in zip(got, want, strict=True)), (got, want)

    def planes(*rows):
        return [((M.f32(a), M.f32(b)), (M.f32(c), M.f32(d))) for a, b, c, d in rows]
    # G1's map, G3, G5's door, G6, G7, G8, G9, G12, G15.
    g = grid.Grid((24, 24), [x != 3 or y == 12 for y in range(24) for x in range(24)])
    assert g.judge(None, (0, 0), (3, 0)) == 0 and refuses(g.judge, None, (0, 0), (9, 9))
    costs = [math.inf if (x, y) == (7, 4) else 1.0 for y in range(8) for x in range(16)]
    g = grid.Grid((16, 8), [True] * 128, costs)
    near(g.steps.ratio(g.least((0, 0), (15, 7))), [17.8995], 5e-5)
    g = grid.Grid((6, 9), [(x, y) != (1, 4) for y in range(9) for x in range(6)])
    near(g.length_of([(2, 8), (2, 1), (1, 0)]), [8.4142], 5e-5)
    near(g.shortest_any_angle((2, 8), (1, 0)), [8.0828], 5e-5)
    ring = grid.Grid((3, 3), [k != 4 for k in range(9)])
    assert ring.nearest_open((1, 1)) == {(1, 0), (0, 1), (2, 1), (1, 2)}
    assert grid.Grid((10, 10), [True] * 100).nearest_open((20, 20)) == {(9, 9)}
    tenth, seven = M.f32(.1), M.f32(.7)
    assert grid.cell_of((M.f32(-.3), M.f32(2.1)), tenth)[0] == -4 and grid.cell_of((M.f32(2.1),), seven) == (2,)
    assert grid.cells_in_circle(3, 3, 1., (.5, .5), tenth * -1) == set()
    hundred = grid.Grid((100, 100), [True] * 10000)
    assert hundred.closest_reachable((50, 50), (10 ** 8, 50)) == {(99, 50)}
    # M3, M8, M10, M11.
    room = [exact.point(v) for v in ((0, 0), (10, 0), (10, 10), (0, 10))]
    beside = [exact.point(v) for v in ((10, 0), (20, 0), (20, 10), (10, 10), (10, 5))]
    assert mesh.portal(room, beside) == ((10, 10), (10, 0)) and mesh.portal(beside, room) == ((10, 0), (10, 10))
    assert mesh.shortest_string(exact.point((1, 1)), [mesh.portal(room, beside)], exact.point((19, 1)))[0] == 18
    near(plane.centroid([exact.point(v) for v in ((0, 0), (10, 0), (10, 2), (10, 5), (10, 7), (10, 10), (0, 10))]), [5, 5])
    near(plane.centroid([exact.point(v) for v in ((0, 0), (10, 0), (6, 10), (4, 10))]), [5, 3.889], 5e-4)
    wide, slab = ([exact.point(v) for v in s] for s in (((0, 0), (100, 0), (100, 100), (0, 100)),
                                                        ((100, 0), (104, 0), (104, 4), (100, 4))))
    polys = [mesh.Poly(wide, [1]), mesh.Poly(slab, [0])]
    assert mesh.nearest_polygons(mesh.mesh_graph(polys), polys, 0, exact.point((101, 50))) == {0}
    ramp = space.points([(0, 0, 0), (0, 0, 10), (10, 10, 10), (10, 10, 0)])
    assert space.foot(ramp, (8, 11, 5)) == (F(19, 2), F(19, 2), 5) and space.holds(ramp, (8, 11, 5))
    # S1, S2, S4, S16, S6, S9, S18.
    near(orca.best_velocity(planes((0, 0, 0, 1), (1, -1e-6, 5e-6, 1)), (-1., -1.), 2.)[0], [-.999995, .000009])
    three = planes((-0.402561635, 0.371823698, 0.999766529, 0.0216070451), (-0.293127686, 0.346087962, 0.999766648, 0.0216024686),
                   (-0.598035812, -0.0261526871, -0.99976635, -0.0216149148))
    v, over = orca.best_velocity(three, (M.f32(1.85089421), M.f32(1.54508984)), 2.)
    near([*v, over], [-.39977, -1.95964, .1564], 5e-5)
    v, over = orca.best_velocity(planes((0, 0, 0, 0), (0, 6, 0, 1)), (0., 0.), 5.)
    near([*v, over], [0, 5, 1])
    three = planes((0.17344138, 0.585950971, -0.256269336, 0.966605425), (0.82062155, -1.24039757, -0.256302148, 0.966596723),
                   (0.403442293, -0.46978268, 0.256258339, -0.966608346))
    v, _ = orca.best_velocity(three, (M.f32(-2.13265014), M.f32(-2.39644384)), 2.)
    near(v, [-1.929, -.530], 5e-4)
    near(orca.best_velocity(planes((1e4, .5, 0, 1)), (M.f32(.8), 0.), 1.)[0], [.8, .5])
    assert [list(map(float, a)) for a in motion.avoid((0., 0.), (1., 0.), [((M.f32(-.9), M.f32(.9)), 1.)], 10., 5.)] == [[0, 0]]
    near(motion.avoid((0., 0.), (1., 0.), [((10.5, 0.), 1.)], 10., 5.)[0], [0, -.25])
    near(motion.avoid((0., 0.), (1., 0.), [((8., -1.), 6.), ((5., M.f32(.3)), .5)], 10., 5.)[0], [0, 5 * (1 - .2083920)], 1e-5)
    near(motion.blend_weighted([((3., 4.), M.f32(1e-8))], 10.), [3, 4])
    near(motion.blend_weighted([((4., 0.), M.f32(.001)), ((0., 4.), M.f32(-.002))], 99.), [-4, 8], 1e-5)
    fast = (M.f32(5.3), 0.)
    near(motion.alignment(fast, [fast] * 7, 5.), [0, 0])
    # K1's wall and its circle, K2's triangle.
    sq = bake.square((0, 0), (0, 0), .5)
    assert bake.blocks(("circle", (.5, .5), M.f32(.2)), 0., sq) and bake.blocks(("box", (-9., M.f32(.05)), (9., M.f32(.45))), 0., sq)
    count, cells = bake.clear_cells([(0., 0.), (10., 0.), (0., 7.)], [], .5, 0.)
    assert count == (20, 14) and len(cells) == 140 - 16
    return 34


@check(2)
def drawings(rng):
    """Squares by their middles and sides, arrows by their size and direction, clusters from their corners, and what joins two border by border."""
    n = 0
    with localcontext() as c:
        c.prec = 110
        for _ in range(400):
            cell, size = tuple(rng.randint(0, rng.choice((9, 2 ** 31))) for _ in "xy"), f32(rng, .01, 50)
            s, (left, low, right, high) = F(size), draw.square(cell, size)
            assert (left + right, low + high) == tuple((2 * k + 1) * s for k in cell) and right - left == high - low == s * 4 / 5
            step = tuple(rng.randint(-m, m) for m in rng.choices((0, 1, 9, 2 ** 31), k=2))
            if any(step):
                start, tip = draw.arrow(cell, size, step)
                assert all(2 * dec(a) == dec((2 * k + 1) * s) for a, k in zip(start, cell))
                assert lies_along(draw.heading(step), [dec(k) for k in step], F(1))
                assert all(close(dec(b) - dec(a), dec(d) * dec(s * 2 / 5)) for a, b, d in zip(start, tip, draw.heading(step)))
            n += 1
        for _ in range(150):
            w, h, size, s = rng.randint(0, 9), rng.randint(0, 9), rng.randint(1, 5), f32(rng, .01, 50)
            shut = {(rng.randrange(9), rng.randrange(9)) for _ in range(rng.choice((0, 9, 60)))}
            wide, high = -(-w // size) if h else 0, -(-h // size) if w else 0
            want = {(x, y): tuple(k * F(s) for k in (x * size, y * size, min(x * size + size, w), min(y * size + size, h))) for x in range(wide) for y in range(high)}
            assert draw.cluster_rects(w, h, s, size) == want
            joins = set()
            for x, y in want:
                right, below = (x + 1) * size, (y + 1) * size
                if any(right < w and k < h and not {(right - 1, k), (right, k)} & shut for k in range(y * size, below)):
                    joins.add(((x, y), (x + 1, y)))
                if any(below < h and k < w and not {(k, below - 1), (k, below)} & shut for k in range(x * size, right)):
                    joins.add(((x, y), (x, y + 1)))
            assert draw.joined_clusters(w, h, lambda x, y: (x, y) not in shut, size) == joins
            n += 1
    return n


# ── running ─────────────────────────────────────────────────────────────────────────────────────────────────────────

def run(job):
    name, part = job
    began = time.time()
    try:
        return name, CHECKS[name][0](random.Random(f"{name}/{part}")), time.time() - began, None
    except Exception:
        return name, 0, time.time() - began, f"{name}, part {part}\n{traceback.format_exc()}"


# (file, what is there, what is planted, the check that must fail)
FAULTS = (
    ("exact.py", "m = c2 + c * Fraction(s, r2)", "m = c2 + c * Fraction(s, r)", "numbers"),
    ("exact.py", "return n, 2 * len(self.terms)", "return n, 0", "numbers"),
    ("exact.py", "self.k = 4 * (4 * most).bit_length() + 65", "self.k = 24", "numbers"),
    ("real.py", "PREC = 256", "PREC = 113", "reals"),
    ("real.py", 'return _un("sin", a)', 'return _un("cos", a)', "reals"),
    ("real.py", "* Fraction(16) ** (e.value - len(digits))", "* Fraction(16) ** (e.value - len(text))", "reals"),
    ("grid.py", "entered = self.cost[i if back else j]", "entered = self.cost[j]", "grid_costs"),
    ("grid.py", "for p in partial):", "for p in list(partial)[-1:]):", "grid_costs"),
    ("grid.py", "clear = min(side) > 0 or max(side) < 0", "clear = min(side) >= 0 or max(side) <= 0", "grid_sight"),
    ("grid.py", "ends = sorted((c - u + Fraction(s, 2))", "ends = sorted((c - u + Fraction(s, 3))", "grid_sight"),
    ("grid.py", "is None and c != tuple(path[0]):", "is None and c not in (a, b):", "grid_sight"),
    ("grid.py", "return (dy - dx) * s.one + dx * s.two if self.diagonal", "return dy * s.one if self.diagonal", "grid_judges"),
    ("grid.py", "if out[j] is None and self.cost[j] is not None:", "if out[j] is None:", "grid_judges"),
    ("grid.py", "* self.cost[j] + to[j] - to[i], to[i])", "* self.cost[j] + to[j] - to[i], 2 * to[i])", "grid_judges"),
    ("grid.py", "if tuple(path[-1]) not in ends:", "if False:", "grid_judges"),
    ("grid.py", "return tuple(floor(q(x) / q(size)) for x in position)", "return tuple(floor(q(x) / q(size) + Fraction(1, 10 ** 6)) for x in position)", "grid_places"),
    ("grid.py", "<= r * r}", "< r * r}", "grid_places"),
    ("plane.py", "if covered != whole:", "if covered > whole:", "polygons"),
    ("plane.py", "            if not apart(part, parts[j]):", "            if False:", "polygons"),
    ("plane.py", "x, y = x + w * (o[0] + a[0] + b[0])", "x, y = x + abs(w) * (o[0] + a[0] + b[0])", "polygons"),
    ("plane.py", "if (s > 0) == (b[1] > a[1]):", "if s > 0:", "polygons"),
    ("plane.py", "return any(all(orient(a, b, v) <= 0 for v in two)", "return any(all(orient(a, b, v) < 0 for v in two)", "distances"),
    ("plane.py", "return min(min(point_gap2(v, r) for v in p), min(point_gap2(v, p) for v in r))", "return min(point_gap2(v, r) for v in p)", "distances"),
    ("plane.py", "if along > 0 and (best is None", "if along >= 0 and (best is None", "distances"),
    ("plane.py", "if least is not None and g >= least:", "if least is not None:", "distances"),
    ("plane.py", "max(min(a) - max(b), min(b) - max(a), 0) ** 2", "max(min(a) - min(b), min(b) - min(a), 0) ** 2", "distances"),
    ("plane.py", "return (lo, hi) if along(lo) < along(hi) else None", "return (lo, hi)", "neighbours"),
    ("plane.py", "key=along), max((s[1] for s in parts), key=along)", "key=along), min((s[1] for s in parts), key=along)", "audits"),
    ("plane.py", "                at = max(at, hi)", "                at = lo", "neighbours"),
    ("plane.py", "if g < max(Fraction(radius) - near, Fraction(0)) ** 2:", "if g < 0:", "neighbours"),
    ("plane.py", "and (joined is None or joined(j, k))", "", "neighbours"),
    ("plane.py", "s * s <= near * near * gap2(a, b)", "s * s <= near * gap2(a, b)", "distances"),
    ("plane.py", "near * near and point_gap2(p, new) <= near * near", "near and point_gap2(p, new) <= near", "neighbours"),
    ("mesh.py", "g.edge(i, j, distance(at[i], at[j]) * factor[j])", "g.edge(i, j, distance(at[i], at[j]) * factor[i])", "mesh_costs"),
    ("mesh.py", "walk = walk + distance(k.end, at[k.end_poly])", "walk = walk + distance(k.start, at[k.end_poly])", "mesh_costs"),
    ("mesh.py", "(tile, v), cost)", "(tile, v), cost * 2)", "mesh_costs"),
    ("mesh.py", "            if j in factor:", "            if j in factor and i in factor:", "mesh_ends"),
    ("mesh.py", "            if place(r.verts, p) > 0:\n                break", "            break", "mesh_ends"),
    ("mesh.py", "return [i for i in out if unit(polys, i, multiplier) != math.inf] or out", "return out", "mesh_ends"),
    ("mesh.py", "walk = ZERO if c == math.inf else distance(p, centroid(polys[i].verts)) * c", "walk = ZERO", "mesh_ends"),
    ("mesh.py", "math.prod(q(c) if c > 0 else 0 for c in own)", "max(math.prod(map(q, own)), 0)", "mesh_ends"),
    ("mesh.py", "if path is None or len(path) != 1 or path[0] not in both:", "if path is None or path[0] not in both:", "mesh_ends"),
    ("mesh.py", "if path[-1] not in near or path[0] not in first:", "if path[0] not in first:", "mesh_ends"),
    ("mesh.py", "best = min((costs[i] for i in near))", "best = max((costs[i] for i in near))", "mesh_ends"),
    ("plane.py", "< 0:\n            return False\n        if any(cross(a, b, *sides[j])", "< -99:\n            return False\n        if any(cross(a, b, *sides[j])", "simple_outlines"),
    ("plane.py", "for j in range(i + 2, n) if (j + 1) % n != i):", "for j in range(i + 3, n) if (j + 1) % n != i):", "simple_outlines"),
    ("mesh.py", "return None if s is None else (s[1], s[0])", "return s", "neighbours"),
    ("mesh.py", "passes(u, v, portals[i:j - 1])", "passes(u, v, portals[i + 1:j - 1])", "strings"),
    ("mesh.py", "if t is None or t[1] < at:\n            return False", "if t is None:\n            return False", "strings"),
    ("mesh.py", "g = best[i, si][0] + distance(u, v)\n                if (j, sj) not in best or g < best[j, sj][0]:",
     "g = best[i, si][0] + distance(u, v)\n                if (j, sj) not in best:", "strings"),
    ("mesh.py", "length = length + turn * r", "length = length + turn * r * 2", "rounded"),
    ("mesh.py", "s = (sb - sa) * r / size\n", "s = (sb + sa) * r / size\n", "rounded"),
    ("mesh.py", "*(g / 4 for g, *_ in _narrow(portals, radius))", "*(g for g, *_ in _narrow(portals, radius))", "berths"),
    ("mesh.py", "out += [gap2(p, q) for q, between in", "out += [4 * gap2(p, q) for q, between in", "berths"),
    ("mesh.py", "out += [gap2(q, near)] if passes(q, near, between) else []", "out += [4 * gap2(q, near)] if passes(q, near, between) else []", "berths"),
    ("mesh.py", "out += [gap2(q, near)] if passes(q, near, between) else []", "out += [gap2(q, near)]", "berths"),
    ("mesh.py", "more.append((w, 1 if side > 0 else -1))", "more.append((w, 1))", "among"),
    ("mesh.py", "free = {p for p in ends if not any(on_segment(p, *w) for w in walls)}", "free = ()", "among"),
    ("mesh.py", "        if not near:\n            break", "        break", "among"),
    ("mesh.py", "                if layers[v[0]][v[1]].cost != math.inf:\n", "                if True:\n", "mesh_costs"),
    ("mesh.py", "    if near and not both:", "    if False:", "near_first"),
    ("mesh.py", "            return _judged(path, g, *here, both)\n", "            pass\n", "near_first"),
    ("mesh.py", "for tile in [own, *sorted(t for t in tiles if t != own)]:", "for tile in [own]:", "near_first"),
    ("mesh.py", "                    if tile == own:\n", "                    if True:\n", "near_first"),
    ("mesh.py", "tuple(c - k * q(size) for c, k in zip(p, tile))", "tuple(c - k * q(size) + (k > 0) for c, k in zip(p, tile))", "near_first"),
    ("mesh.py", "distance(p, at(i)) * max(q(cost(i)), 0)", "distance(p, at(i))", "near_first"),
    ("orca.py", "if _dot(x, c) <= leg2:", "if True:", "orca_planes"),
    ("orca.py", "foot = t if s < 1 else _scaled(t, s)", "foot = _scaled(t, s)", "orca_planes"),
    ("orca.py", "+ b / 2 for a, b in zip(va, u)", "+ b for a, b in zip(va, u)", "orca_planes"),
    ("orca.py", "        spots += _on_circle((n, b), s)\n", "", "orca_speeds"),
    ("orca.py", "for (n1, b1), (n2, b2), (n3, b3) in combinations(lines, 3):", "for (n1, b1), (n2, b2), (n3, b3) in ():", "orca_speeds"),
    ("orca.py", "return min(fit, key=lambda v: _Key(_size(_sub(v, want)))), over", "return fit[-1], over", "orca_speeds"),
    ("orca.py", "        if size > 0:\n            n = _scaled(n, 1 / size)", "        if size > 0:\n            n = _scaled(n, 1)", "orca_speeds"),
    ("orca.py", "if not _in_cone(_sub(v, want), touched + pull, near):", "if False:", "orca_speeds"),
    ("mesh.py", "4 * Fraction(radius) ** 2", "Fraction(radius) ** 2", "rounded"),
    ("mesh.py", "for c in (a, b):\n        x, y =", "for c in (a,):\n        x, y =", "hairs_off"),
    ("mesh.py", "((dx, dy, 0.0, size), (-dy, dx, -off, off))", "((dx, dy, 0.0, size), (-dy, dx, 0.0, off))", "hairs_off"),
    ("mesh.py", "            leg, at = leg + 1, 0.0\n        if leg >=", "            leg, at = leg + 1, at\n        if leg >=", "hairs_off"),
    ("mesh.py", "        at = stop\n", "", "hairs_off"),
    ("mesh.py", "            kept.pop()\n", "            break\n", "taut_walls"),
    ("mesh.py", "while len(kept) > 1 and (kept[-1][0]", "if len(kept) > 1 and (kept[-1][0]", "taut_walls"),
    ("mesh.py", "if any(least(part, p) < 0 for p in piece):", "if False:", "false_strings"),
    ("mesh.py", "if not all(on_border(*bend) for bend in bends):", "if False:", "false_strings"),
    ("mesh.py", "if turn < 0:\n            raise", "if False:\n            raise", "false_strings"),
    ("motion.py", "return tuple(R.Real(c * q(speed) / slow) for c in d)", "return _towards(d, q(speed))", "closed_forms"),
    ("motion.py", " - R.Real(1 / reach)", "", "closed_forms"),
    ("motion.py", "if whole > 1 else p * q(force)", "if whole > 0 else p * q(force)", "closed_forms"),
    ("motion.py", "p * q(force) / whole if whole > 1", "p * q(force) if whole > 1", "closed_forms"),
    ("motion.py", "hits.append((t, -1 if across >= 0 else 1))", "hits.append((t, 1 if across >= 0 else -1))", "closed_forms"),
    ("motion.py", "out, half, n = out + half * (n & 1), half / 2, n >> 1", "out, half, n = out + half * (n & 1), half / 2, n >> 2", "closed_forms"),
    ("orca.py", "violation(lines, v) - over, ", "", "orca_speeds"),
    ("orca.py", "at if abs(at - b) <= q(unsure) else b", "b", "orca_speeds"),
    ("orca.py", "at if abs(at - b) <= q(unsure) else b", "at", "orca_speeds"),
    ("orca.py", "out = [_size(v) - max(q(limit), 0), ", "out = [", "orca_speeds"),
    ("motion.py", "if n > force:\n", "if n > most:\n", "agent_ticks"),
    ("motion.py", "if n * q(dt) > left:", "if False:", "agent_ticks"),
    ("motion.py", "if obstacles else [STILL]", "if obstacles and _len2(_vec(velocity)) > NEAR else [STILL]", "agent_ticks"),
    ("motion.py", "if below or _len2(push) > 0:", "if below:", "agent_ticks"),
    ("motion.py", "force = float(2 ** 128 - 2 ** 104)", "force = float(2 ** 128 - 2 ** 105)", "agent_ticks"),
    ("motion.py", "if below or _len2(push) > 0:", "if _len2(push) > 0:", "agent_ticks"),
    ("motion.py", "avoid(position, velocity, obstacles, 2 * most, force)", "avoid(position, velocity, obstacles, most, force)", "agent_ticks"),
    ("motion.py", "if current == len(route) - 1 else seek(", "if current == len(route) else seek(", "agent_ticks"),
    ("motion.py", "if t < 0 or _len2(out) > t * t:", "if t < 0 or _len2(out) < t * t:", "closed_forms"),
    ("space.py", "drop = max(range(3), key=lambda k: abs(n[k]))", "drop = min(range(3), key=lambda k: abs(n[k]))", "surfaces"),
    ("space.py", "for k, c in enumerate(foot(poly, v)) if k != drop)", "for k, c in enumerate(v) if k != drop)", "surfaces"),
    ("space.py", "w = dot(cross(minus(a, o), minus(b, o)), n)", "w = dot(cross(minus(a, o), minus(b, o)), n) ** 2", "surfaces"),
    ("space.py", "t = min(max(Fraction(dot(u, w), dot(u, u)), 0), 1)", "t = max(Fraction(dot(u, w), dot(u, u)), 0)", "surfaces"),
    ("space.py", "(holds(poly, p) or over(poly, p))", "holds(poly, p)", "surfaces"),
    ("space.py", "found[first] + LEVEL * max(size[i], size[first])", "found[first]", "surfaces"),
    ("space.py", "LEVEL = Fraction(1, 2 ** 21)", "LEVEL = Fraction(1, 2 ** 9)", "surfaces"),
    ("bake.py", "w = Fraction(s) / (s - t)", "w = Fraction(s) / (s + abs(t) + 1)", "columns"),
    ("bake.py", "    if n[1] <= 0 or limit < 0:\n        return False\n", "", "columns"),
    ("bake.py", "if n[1] <= 0 or limit < 0:", "if n[1] <= 0:", "columns"),
    ("bake.py", "* 2 >= R.pi():", "* 2 >= R.pi() * 3:", "columns"),
    ("bake.py", "max(abs(x - y) - 1, 0) ** 2", "abs(x - y) ** 2", "columns"),
    ("bake.py", "return polygon_gap2(sq, body) < reach * reach", "return polygon_gap2(sq, body) <= reach * reach", "colliders"),
    ("bake.py", "not any(runs_inside(sq, a, b) for a, b in edges(outline))", "True", "colliders"),
    ("bake.py", "if len(owner) != len(cells):", "if False:", "colliders"),
    ("bake.py", "if len(set(body)) > 1]", "]", "colliders"),
    ("bake.py", "else reach == 0 and _along(body, side) for", "else _along(body, side) for", "colliders"),
    ("bake.py", "out |= {(x, y), other}", "out |= {other}", "colliders"),
    ("bake.py", ") < reach * reach or gap == 0 for", ") < reach * reach for", "colliders"),
    ("bake.py", "if any((gap := polygon_gap2(way, body)) < reach * reach or", "if any((gap := polygon_gap2(way, body)) < 0 or", "colliders"),
    ("bake.py", "q(o) + (c + 1) * s + more)", "q(o) + (c + 1) * s)", "bakes"),
    ("bake.py", "less, pad = max(-pad, 0), max(pad, 0)", "less, pad = 0, max(pad, 0)", "bakes"),
    ("bake.py", "[point(v) for v in of[0]], max(pad, 0)", "[point(v) for v in of[0]], pad", "bakes"),
    ("bake.py", "(got[1] - q(origin[1])) / q(height), got[2])", "got[1] / q(height), got[2])", "bakes"),
    ("bake.py", "return n[1] if any(n) else None", "return -n[1] if any(n) else None", "bakes"),
    ("bake.py", "if out and lo <= out[-1][1]:", "if out and lo < out[-1][1]:", "bakes"),
    ("bake.py", "if out and lo <= out[-1][1]:", "if out and lo <= out[-1][1] + 1:", "bakes"),
    ("bake.py", " and any(h == top and way != \"down\" for h, way in pieces)", "", "bakes"),
    ("bake.py", "top - max(walk) <= 1 or ", "", "bakes"),
    ("bake.py", "(x, y), size) < q(radius) ** 2]", "(x, y), size) <= q(radius) ** 2]", "bakes"),
    ("bake.py", "climbs(heights[a], heights[b], climb))) == 1:", "climbs(heights[a], heights[b], climb))) >= 1:", "bakes"),
    ("bake.py", "        if j == k:\n", "        if False:\n", "bakes"),
    ("bake.py", "        if k in want[j]:\n", "        if False:\n", "bakes"),
    ("draw.py", "for part in (1, 9)", "for part in (1, 8)", "drawings"),
    ("draw.py", "(k + F(1, 2)) * s for k in cell", "k * s for k in cell", "drawings"),
    ("draw.py", "(s * F(2, 5))", "(s * F(1, 5))", "drawings"),
    ("draw.py", "R.Real(c) / n for c in step", "R.Real(abs(c)) / n for c in step", "drawings"),
    ("draw.py", "max(a[2], x)", "max(a[2], y)", "drawings"),
    ("draw.py", "(x1 + 1) * s", "x1 * s", "drawings"),
    ("draw.py", "for there in ((x + 1, y), (x, y + 1)):", "for there in ((x + 1, y),):", "drawings"),
    ("draw.py", "open_(x, y) and open_(*there)", "open_(x, y)", "drawings"),
    ("bridge.py", "return q(place[0]), q(place[2])", "return q(place[0]), q(place[1])", "bridges"),
    ("bridge.py", "if reach <= 0 or square", "if square", "bridges"),
    ("bridge.py", "square >= reach ** 2", "square > 2 * reach ** 2", "bridges"),
    ("bridge.py", "R.sqrt(R.Real(square))) / reach", "R.sqrt(R.Real(square))) / (reach + reach / 2 ** 200)", "bridges"),
    ("bridge.py", "if along <= -10:", "if along <= -20:", "bridges"),
    ("bridge.py", "if along >= 5:", "if along >= 10:", "bridges"),
    ("bridge.py", "return (10 - along) / 10", "return (10 + along) / 10", "bridges"),
    ("bridge.py", "R.Real(abs(q(slope)))", "R.Real(q(slope))", "bridges"),
    ("bridge.py", "+ R.Real(q(over))", "", "bridges"),
    ("bridge.py", "Fraction(3, 4)", "Fraction(2, 3)", "bridges"),
    ("outline.py", "(-r[0], -r[1], -r[2], r[3])", "(-r[0], -r[1], r[2], r[3])", "covered_ground"),
    ("outline.py", "(a ^ b).bit_count() == 1", "(a ^ b).bit_count() == 2", "covered_ground"),
    ("outline.py", "f = max(f, (h - a[1]) / rise)", "f = min(f, (h - a[1]) / rise)", "covered_ground"),
    ("outline.py", "t = min(t, (h - a[1]) / rise)", "pass", "covered_ground"),
    ("outline.py", "+ [(p, p) for p in points]", "", "covered_ground"),
    ("outline.py", "<= 0:\n                side.pop()", "< 0:\n                side.pop()", "covered_ground"),
    ("outline.py", "t = min(Fraction(1), max(Fraction(0),", "t = max(Fraction(1), max(Fraction(0),", "covered_ground"),
    ("outline.py", "or corners[0] != min(corners)", "", "covered_ground"),
    ("outline.py", "if n > 2 and around(corners) != corners:", "if False:", "covered_ground"),
    ("outline.py", "if beyond(p, got) > room * room:", "if False:", "covered_ground"),
    ("outline.py", "if beyond(p, outer) > room * room:", "if False:", "covered_ground"),
    ("outline.py", "edge = q(h) - r if below else q(h) + r", "edge = q(h)", "covered_ground"),
    ("outline.py", "return q(low) - y, -up", "return q(low) - y, up", "covered_ground"),
    ("outline.py", "return y - q(high), up", "return Fraction(0), Fraction(0)", "covered_ground"),
    ("outline.py", "size * R.Real(d * grows)", "R.Real(d * grows)", "covered_ground"),
    ("outline.py", "if d <= q(radius) else None", "if d < q(radius) else None", "covered_ground"),
    ("walk.py", "q(w) - q(h) for h, w", "q(w) for h, w", "gripped"),
    ("walk.py", "sum(c * c for c in away)", "max(c * c for c in away)", "gripped"),
    ("walk.py", "square <= q(most) ** 2", "square <= 2 * q(most) ** 2", "gripped"),
    ("walk.py", "R.Real(q(h)) + ", "R.Real(q(h)) - ", "gripped"),
    ("walk.py", "R.Real(c * q(most)) / size", "R.Real(c) / size", "gripped"),
)


def self_test(only, asked):
    """Plants each fault in a copy of the solvers and runs the check named beside it, which must fail. Returns the misses."""
    asked_for = [k for k, fault in enumerate(FAULTS) if only in fault[3]]

    def one(k):
        name, old, new, by = FAULTS[k]
        with tempfile.TemporaryDirectory(prefix="truth-") as d:
            root_ = Path(d) / "oracle"
            shutil.copytree(HERE, root_, ignore=shutil.ignore_patterns("__pycache__", "model"))
            path = root_ / "truth" / name
            text = path.read_text(encoding="utf-8")
            if text.count(old) != 1:
                return f"fault {k} ({name}): its text occurs {text.count(old)} times"
            path.write_text(text.replace(old, new), encoding="utf-8")
            out = subprocess.run([sys.executable, "-I", "-B", str(root_ / "truth_check.py"), "--only", by, "--jobs", "1"],
                                 capture_output=True, text=True, timeout=1800)
        said = [line for line in out.stdout.splitlines() if line.startswith("FAILED")]
        if out.returncode != 1 or not said:
            return f"fault {k} ({name}, {new.strip()[:60]!r}) passes {by}"
        print(f"caught by {by}: {name}: {new.strip().splitlines()[0][:70] if new.strip() else 'a line removed'}  ({said[0][8:90]})")
        return None
    with ThreadPoolExecutor(jobs_for(asked)) as pool:
        missed = [m for m in pool.map(one, asked_for) if m]
    for m in missed:
        print("MISSED", m)
    print(f"truth_check --self-test: {len(asked_for) - len(missed)} of {len(asked_for)} planted faults caught")
    return missed


def jobs_for(asked):
    return asked or max(1, min(12, (os.cpu_count() or 2) - 2))


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--only", default="")
    a.add_argument("--jobs", type=int)
    a.add_argument("--self-test", action="store_true")
    a = a.parse_args()
    if a.self_test:                                             # a check that fails anyway would catch every fault
        return 1 if run_all(a.only, a.jobs) or self_test(a.only, a.jobs) else 0
    return run_all(a.only, a.jobs)


def run_all(only, asked):
    began = time.time()
    jobs = [(name, part) for name, (_, parts) in CHECKS.items() if only in name for part in range(parts)]
    if not jobs:
        print(f"truth_check: no check is named like {only!r}")
        return 2
    cases, spent, failed = {}, {}, []
    with ProcessPoolExecutor(jobs_for(asked)) as pool:
        for name, n, seconds, error in pool.map(run, jobs):
            cases[name], spent[name] = cases.get(name, 0) + n, spent.get(name, 0) + seconds
            if error:
                failed.append(name)
                last = error.strip().splitlines()[-1]
                print(f"FAILED {name}: {last[:300]}", flush=True)
                if asked == 1:                                  # as the self-test runs it: one failure is enough
                    pool.shutdown(cancel_futures=True)
                    break
                if len(failed) <= 3:
                    print(error)
    for name, n in cases.items():
        print(f"{name:14} {n:7,} cases  {spent[name]:6.1f} s{'  FAILED' if name in failed else ''}")
    print(f"truth_check: {len(cases)} checks, {sum(cases.values()):,} cases, {len(failed)} parts failed; {time.time() - began:.0f} s")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
