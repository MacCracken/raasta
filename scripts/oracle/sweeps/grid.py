"""The sweeps of `grid`, `query`, `path`, `influence`, `dstar`, `incremental`, `hpa` and `batch`."""
import math
from fractions import Fraction as F

import mpfr_ref as M
from model import dstar, grid as model, hpa, paths
from model.rules import PORT
from truth import grid as truth
from truth.exact import Roots, Wrong, q, root

from . import BETTER, HAIR, INF, LIMIT, NAN, needs, sweep

# ── maps ────────────────────────────────────────────────────────────────────────────────────────────────────────────

COSTS = {
    "unit": (1.0,), "quarters": (.25, .5, 1.0, 3.0), "roads": (.1, 1.0, 1.0, 5.0), "walls": (.1, 1.0, 1.0, INF), "any": None,
    "tiny": (0.0, 1e-7, 1e-6, 2e-6), "doors": (1.0, 1.0, 2e7), "vast": (1.0, 1.0, 2e38, INF),
}


def ground(rng, rules, most=11, kinds=COSTS, walls=(0, .15, .3), diagonal=.8):
    """A random map as the model holds it."""
    g = model.NavGrid(rng.randint(1, most), rng.randint(1, most), 1.0, rules)
    g.allow_diagonal, kind, wall = rng.random() < diagonal, rng.choice(list(kinds)), rng.choice(walls)
    for y in range(g.height):
        for x in range(g.width):
            g.set_walkable(x, y, rng.random() >= wall)
            g.set_cost(x, y, M.f32(rng.uniform(.1, 10)) if COSTS[kind] is None else M.f32(rng.choice(COSTS[kind])))
    return g


def exactly(g, diagonal=None):
    return truth.Grid((g.width, g.height), g.open, g.costs if g.non_unit else None, g.allow_diagonal if diagonal is None else diagonal)


def some_cell(rng, g, off=.06):
    if rng.random() < off:
        return rng.randint(-3, g.width + 2), rng.randint(-3, g.height + 2)
    return rng.randrange(g.width), rng.randrange(g.height)


def drawn(g, a=None, b=None):
    """A map in one line, for an example: # closed, ∞ of infinite cost, a letter for each other cost that is not 1."""
    names = {c: chr(97 + k) for k, c in enumerate(sorted({c for c in g.costs if c not in (1.0, INF)})[:26])}
    rows = ["".join("#" if not g.open[i] else "∞" if g.costs[i] == INF else names.get(g.costs[i], "." if g.costs[i] == 1 else "?")
                    for i in range(y * g.width, (y + 1) * g.width)) for y in range(g.height)]
    costs = ", ".join(f"{n}={c:.9g}" for c, n in list(names.items())[:5])
    return f"{a}→{b} {'/'.join(rows)}{' ' + costs if costs else ''}{'' if g.allow_diagonal else ' no diagonals'}"


# ── paths of least cost ─────────────────────────────────────────────────────────────────────────────────────────────

@sweep(12)
def least_paths(rng, rules, t):
    """Every search that promises a least cost, on small maps of every kind of cost, from and to closed and absent cells too."""
    for _ in range(110):
        g = ground(rng, rules)
        for _ in range(rng.choice((0, 0, 3, 40))):              # costs that fall and rise again: the least one is kept in step
            x, y = some_cell(rng, g)
            g.set_cost_rect(x, y, x + rng.randint(-1, 3), y + rng.randint(-1, 3), rng.choice((*g.costs, 1.0, .05, -1.0, NAN)))
        exact, a, b = exactly(g), some_cell(rng, g), some_cell(rng, g)
        says = drawn(g, a, b)
        assert (g.min_cost, g.min_cells, g.non_unit) == g.cost_stats(), says
        for name in ("find_path", "find_path_jps", "find_path_fringe", "find_path_bidirectional"):
            t.judge(name, says, exact.judge, getattr(g, name)(a, b), a, b)
        t.judge("find_path_partial", says, exact.judge_partial, g.find_path_partial(a, b), a, b)
        far = tuple(rng.choice((c, 50, -10 ** 8, -2 ** 31, 2 ** 31 - 1)) for c in b)
        t.judge("find_path_partial to a far goal", drawn(g, a, far), exact.judge_partial, g.find_path_partial(a, far), a, far)
        t.judge("flow_field", says, exact.judge_flow, b, g.flow_field(b))
        w = rng.choice((1.0, 1.5, 3.0, 100.0, .5, -1.0, NAN, INF, 1e38))
        bound = 0 if not w > 1 else None if w == INF else q(w) - 1
        t.judge(f"find_path_weighted{'' if bound else ' by 1' if bound == 0 else ' by infinity'}", f"weight {w}: {says}", exact.judge,
                g.find_path_weighted(a, b, w), a, b, limit=None if bound is None else bound + LIMIT)
        t.judge("connected_components", says, lambda: exact.judge_components(g.connected_components(), None) or 0)
        if g.walkable(*a) and g.walkable(*b):
            query, status = paths.IncrementalGridPath(g, a, b), "in progress"
            while status == "in progress":
                status = query.step(g, rng.randint(0, 9))
            assert query.path() == g.find_path(a, b), says      # the frames change nothing
        assert rules != PORT or g.find_path_weighted(a, b, 1.0) == g.find_path(a, b)


@sweep(6)
def far_goals(rng, rules, t):
    """The partial path to a goal off the grid, by one cell or by 2³¹, over ground whose costs differ by some millionths: such a
    difference is lost where a cost is added to an estimate of that size, and the dearer of two ways closes a cell for good."""
    for _ in range(420):
        g = ground(rng, rules, 9, ("unit",), (0, 0, .2), .5)
        most = 1 + rng.choice((1e-6, 4e-6, 2e-5))
        for i in range(len(g.costs)):
            g.set_cost(*g.cell(i), M.f32(rng.uniform(1, most)))
        off, sides = rng.choice((1, 30, 10 ** 8, 10 ** 9, *[2 ** 31 - 9] * 4)), (g.width, g.height)
        a, far = some_cell(rng, g, 0), [rng.choice((-off, n - 1 + off)) for n in sides]
        k = rng.randrange(4)
        if k < 2:                                               # beside the grid, and not past a corner of it
            far[k] = rng.randrange(sides[k])
        far = tuple(far)
        t.judge("find_path_partial", drawn(g, a, far), exactly(g).judge_partial, g.find_path_partial(a, far), a, far)
        t.judge("the goal near the grid", drawn(g, a, far), as_near, g, far, g._drawn_in(far))


@sweep(6)
def far_ties(rng, rules, t):
    """Where a partial path to a goal past the middle of one side ends. The cell below the goal is closed, so the two beside it are as near,
    and of those the path has to lead to the one that A* closes first: over costs that differ by a few times 2⁻²³ or not at all, and mostly
    from the middle too, so that nothing but these costs tells the two apart."""
    for _ in range(150):
        g = ground(rng, rules, 7, ("unit",), (0, .15), .7)
        few = rng.choice((1, 2, 4, 9))
        for i in range(len(g.costs)):
            g.set_cost(*g.cell(i), M.f32(1 + rng.randrange(few) * 2.0 ** -23))
        sides, k, last = (g.width, g.height), rng.randrange(2), rng.random() < .5
        off, at = rng.choice((1, 30, 10 ** 8, *[2 ** 31 - 9] * 4)), [0, 0]
        at[k], at[1 - k] = rng.randrange(sides[k]), (sides[1 - k] - 1) * last
        g.set_walkable(*at, False)
        a, far = list(some_cell(rng, g, 0)), tuple(c if i == k else c + off if last else -off for i, c in enumerate(at))
        if rng.random() < .8:
            a[k] = at[k]
        a = tuple(a)
        exact, path = exactly(g), g.find_path_partial(a, far)
        t.judge("find_path_partial", drawn(g, a, far), exact.judge_partial, path, a, far)
        if path:
            t.judge("the first of the nearest cells", drawn(g, a, far), closed_first, exact, path, a, far)


def closed_first(exact, path, start, goal):
    """How much dearer it is to reach the end of a partial path than another cell as near the goal: cells as near have the same estimate, so
    A* closes the cheapest of them first."""
    costs = exact.costs_from(start)
    least = min(costs[exact.index(c)] for c in exact.closest_reachable(start, goal))
    more = costs[exact.index(path[-1])] - least
    return F(more, least) if least else INF if more else 0


def as_near(g, far, near):
    """The goal that a partial search takes in place of one off the grid: the ways to it, cut into steps along the longer axis and along the
    shorter, are shorter by as many of either from one cell as from another. And it is as near as that allows, on any grid of these sides."""
    ways = [[sorted(abs(a - b) for a, b in zip(g.cell(i), goal)) for goal in (far, near)] for i in range(g.width * g.height)]
    if len({(a[0] - b[0], a[1] - b[1]) for a, b in ways}) > 1:
        raise Wrong(f"{near} is nearer than {far} to one cell by more than to another")
    if max(b[1] for _, b in ways) > g.width + g.height - 2:
        raise Wrong(f"{near} is still far off")
    return 0


@sweep(6)
def larger_maps(rng, rules, t):
    """Unit maps with rooms and scattered walls, where jump points and the two-ended search have room to go wrong."""
    for _ in range(9):
        g = model.NavGrid(rng.randint(20, 60), rng.randint(20, 60), 1.0, rules)
        g.allow_diagonal = rng.random() < .85
        for _ in range(rng.randint(3, 14)):
            x, y, w, h = rng.randrange(g.width), rng.randrange(g.height), rng.randint(0, 25), rng.randint(0, 3)
            g.fill_rect(x, y, x + (w if rng.random() < .5 else h), y + (h if rng.random() < .5 else w), rng.random() < .25)
        for i in range(len(g.open)):
            g.open[i] = g.open[i] and rng.random() > .08
        exact = exactly(g)
        free = [i for i in range(exact.n) if g.open[i]]
        for a, b in [(g.cell(rng.choice(free)), g.cell(rng.choice(free))) for _ in range(2)]:
            for name in ("find_path", "find_path_jps", "find_path_fringe", "find_path_bidirectional"):
                t.judge(name, f"{g.width}×{g.height} {a}→{b}", exact.judge, getattr(g, name)(a, b), a, b)
            t.judge("flow_field", f"{g.width}×{g.height} →{b}", exact.judge_flow, b, g.flow_field(b))


def two_ways(rng, rules):
    """Two corridors between the same ends of a long map: one zigzags by d diagonal steps, the other goes down v cells, across and
    up again. Their costs, across + d(√2 − 1) and across + 2v, differ by 0.01 at the most. Returns the grid and the ends."""
    d, v = rng.choice(((140, 29), (338, 70), (338, 70), (676, 140), (816, 169)))
    across, tooth = d + rng.randint(300, 700), rng.randint(8, 30)
    g = model.NavGrid(across + 1, tooth + v + 2, 1.0, rules)
    g.open = [False] * len(g.open)
    x, home, left, flat = 0, tooth, d // 2, across - d
    while left:                                                 # level, up, level, down: two level cells leave no shorter cut
        up = min(rng.randint(8, tooth), left)
        run = 2 + rng.randint(0, max(0, min(60, flat - 4 * (left // 8 + 2))))
        g.fill_rect(x, home, x + run, home, True)
        x += run
        for k in range(up):
            for foot in (x + k, x + up + 2 + up - 1 - k):       # a diagonal step needs its square open
                g.fill_rect(foot, home - k - 1, foot + 1, home - k, True)
        g.fill_rect(x + up, home - up, x + up + 2, home - up, True)
        x, left, flat = x + 2 * up + 2, left - up, flat - run - 2
    g.fill_rect(x, home, across, home, True)
    for x0, y0, x1, y1 in ((0, home, 0, home + v), (0, home + v, across, home + v), (across, home, across, home + v)):
        g.fill_rect(x0, y0, x1, y1, True)
    zigzag = model.NavGrid(g.width, home + 1, 1.0)
    zigzag.open = g.open[:len(zigzag.open)]
    walk = zigzag.find_path((0, home), (across, home))
    assert flat >= 0 and sum(p[1] != s[1] for p, s in zip(walk, walk[1:])) == d and len(walk) == across + 1
    ends = (0, home), (across, home)
    return g, *(ends if rng.random() < .5 else ends[::-1])


@sweep(8)
def long_walks(rng, rules, t):
    """Sums of a thousand steps, where the better of two ways is shorter by less than a hundredth of a cell."""
    for _ in range(3):
        g, a, b = two_ways(rng, rules)
        exact, says = exactly(g), f"two corridors, {a}→{b}"
        for name in ("find_path", "find_path_jps", "find_path_fringe", "find_path_bidirectional"):
            t.judge(name, says, exact.judge, getattr(g, name)(a, b), a, b)
        t.judge("flow_field", says, exact.judge_flow, b, g.flow_field(b))
        search = dstar.DStarLite(g, a, b)
        search.compute_path()
        t.judge("D* Lite's path", says, exact.judge, search.path(), a, b)


def altered(rng, g):
    """Changes the map in one place. Returns whether that can open a way that was closed: a cell that opens or costs less than infinity
    again, or diagonal steps that are allowed again."""
    c, what = some_cell(rng, g, 0), rng.random()
    if what < .55:
        g.set_walkable(*c, not g.walkable(*c))
        return g.walkable(*c)
    if what < .95:
        shut = g.cost(*c) == INF
        g.set_cost(*c, rng.choice((INF, INF, .25, 1.0, 1.0, 4.0)))
        return shut and g.cost(*c) != INF
    g.allow_diagonal = not g.allow_diagonal
    return g.allow_diagonal


@sweep(6)
def shared_frames(rng, rules, t):
    """The search spread over frames, on a map that changes between them: a path that it finds can be walked on the map as it is, and it
    is the cheapest unless the map changed after the search began, or began again. It finds one unless something opened on its way."""
    for _ in range(260):
        g = ground(rng, rules, 9, ("unit", "quarters", "walls"), (0, .2))
        a, b = some_cell(rng, g, 0), some_cell(rng, g, 0)
        if not g.walkable(*a) or not g.walkable(*b):
            continue
        query, status, opened, changed, spent = paths.IncrementalGridPath(g, a, b), "in progress", False, False, 0
        often = rng.choice((0, .3, .7, 1.0))
        while status == "in progress":
            search, budget = query.search, rng.choice((0, 1, 2, 3, 5, 12))
            status = query.step(g, budget)
            t.add("steps within their budget", wrong="" if 0 <= query.expanded - spent <= budget else f"{query.expanded - spent} of {budget}")
            spent, changed = query.expanded, changed and query.search is search
            if status == "in progress":
                if budget and rng.random() < often:
                    opened, changed = altered(rng, g) or opened, True
        if status == "found" or not opened:
            t.judge("IncrementalGridPath", drawn(g, a, b), exactly(g).judge, query.path(), a, b, limit=None if changed else LIMIT)


# ── any-angle paths ─────────────────────────────────────────────────────────────────────────────────────────────────

ANY_ANGLE = ("find_path_theta", "find_path_lazy_theta")


def legs(exact, path, a, b, best):
    """An any-angle path must exist when a path does, join the ends in legs in sight, and enter no infinite cost."""
    if path is None or not exact.walkable(a) or not exact.walkable(b):
        return exact.judge(path, a, b)
    if (path[0], path[-1]) != (a, b) or len(set(path)) != len(path):
        raise Wrong("does not join the ends, or turns twice at one cell")
    length = exact.length_of(path)
    return 0 if best is None or a == b else F(*float(length).as_integer_ratio()) / F(*float(best).as_integer_ratio()) - 1


@sweep(8)
def any_angle(rng, rules, t):
    """Theta* and Lazy Theta*: legal legs on every kind of map; on unit maps, how much longer than the shortest any-angle path."""
    for _ in range(26):
        g = ground(rng, rules, 12, ("unit",), (.1, .2, .3), 1.0)
        exact, a, b = exactly(g), some_cell(rng, g), some_cell(rng, g)
        best, straight = exact.shortest_any_angle(a, b), a != b and exact.sees(a, b)
        for name in ANY_ANGLE:
            path = getattr(g, name)(a, b)
            t.judge(f"{name} on unit cost", drawn(g, a, b), legs, exact, path, a, b, best, limit=None)
            if straight:                                        # it is no promise either that the way there is the one leg
                more = sum(map(math.dist, path, path[1:])) / math.dist(a, b) - 1 if len(path) > 2 else 0
                t.add(f"{name}, the goal in sight", max(more, 0), None, says=drawn(g, a, b))
    for _ in range(60):
        g = ground(rng, rules, 9)
        exact, a, b = exactly(g), some_cell(rng, g), some_cell(rng, g)
        for name in ANY_ANGLE:
            path = getattr(g, name)(a, b)
            t.judge(name, drawn(g, a, b), legs, exact, path, a, b, None)


@sweep(6)
def weighted_legs(rng, rules, t):
    """On weighted ground a leg is taken "only when its summed line cost is no higher than the regular step". So no leg may cost
    more, over the ground it runs through, than a walk by grid steps between its ends; measured against the cheapest."""
    for _ in range(60):
        g = ground(rng, rules, 10, ("quarters", "roads", "any", "doors"), (0, .15), 1.0)
        exact, a, b = exactly(g), some_cell(rng, g, 0), some_cell(rng, g, 0)
        walk = g.find_path(a, b)
        if walk is None or a == b:
            continue
        # A step is charged the cell it enters; charging a walk's own ground instead adds half the difference of its end cells.
        least = exact.weight_of(walk)
        for name in ANY_ANGLE:
            path = getattr(g, name)(a, b)
            more = float(exact.weight_of(path)) / float(least) - 1
            t.add(name, max(more, 0), None, says=drawn(g, a, b))
            for p, s in zip(path, path[1:]):
                want = entered(exact, p, s)
                got = g._line_cost(p, s)
                t.add(f"{name}, a leg's own cost", abs(got / want - 1), says=f"{p}→{s} costs {want:.6g}, charged {got:.6g}: {drawn(g)}")
            t.add(f"{name}, cells where nothing turns", needless(exact, path), None, says=drawn(g, a, b))


def needless(exact, path):
    """How many cells of an any-angle path lie on the straight line between those beside them, though the one leg costs no more than
    the two. It is no promise that there are none: a search tries only the cell before as the start of a leg."""
    return sum((s[0] - p[0]) * (m[1] - p[1]) == (s[1] - p[1]) * (m[0] - p[0])
               and entered(exact, p, s) <= (entered(exact, p, m) + entered(exact, m, s)) * (1 + HAIR)
               for p, m, s in zip(path, path[1:], path[2:]))


@sweep(6)
def straight_ways(rng, rules, t):
    """The goal is in sight, and the straight leg to it the best way there is: over ground of the map's least cost, with walls and dearer
    ground outside the rectangle between the ends; or along a map of one row, whatever its cells cost. Then the ends are the path. The
    steps along a row or a diagonal cost what the leg does, so here it shows how the two are compared."""
    for k in range(60):
        n, kind = rng.randint(2, 40), rng.choice(("quarters", "roads", "any", "doors", "tiny"))
        if k % 3:
            g = model.NavGrid(rng.randint(1, 40), n, 1.0, rules)
            a, b = some_cell(rng, g, 0), some_cell(rng, g, 0)
            if k % 3 == 1:                                      # a diagonal, as far as it goes
                far = min(g.width - 1 - a[0], n - 1 - a[1])
                b = a[0] + far, a[1] + far
            (x0, x1), (y0, y1) = sorted((a[0], b[0])), sorted((a[1], b[1]))
            least, few = M.f32(rng.choice((1, 1, .1, .25, 3, rng.uniform(.1, 10)))), rng.choice((.02, .2, .5))
            for x, y in map(g.cell, range(g.width * n)):
                beyond = not (x0 <= x <= x1 and y0 <= y <= y1) and rng.random() < few
                g.set_cost(x, y, M.f32(least * rng.uniform(1, 9)) if beyond else least)
                g.set_walkable(x, y, not beyond or rng.random() < .5)
        else:
            g = model.NavGrid(*rng.choice(((n, 1), (1, n))), 1.0, rules)
            for i in range(n):
                g.set_cost(*g.cell(i), M.f32(rng.uniform(.1, 10)) if COSTS[kind] is None else M.f32(rng.choice(COSTS[kind])))
            a, b = some_cell(rng, g, 0), some_cell(rng, g, 0)
        if a == b:
            continue
        exact = exactly(g)
        for name in ANY_ANGLE:
            t.judge(f"{name}{' along a row' if k % 3 == 0 else ''}", drawn(g, a, b), one_leg, exact, getattr(g, name)(a, b), a, b)


def one_leg(exact, path, a, b):
    """The path is the leg between its ends, than which no other can be cheaper."""
    legs(exact, path, a, b, None)
    if exact.weight_of(path) < exact.weight_of((a, b)):
        raise AssertionError("cheaper than the straight leg: the case is wrong")
    if len(path) > 2:
        raise Wrong(f"{len(path) - 2} cells on the way, where the goal is in sight")
    return 0


def entered(exact, a, b):
    """The cost of a leg over the cells it runs through, the half cell at its start charged at its end's cost."""
    shares = exact.shares(a, b)
    half = shares.pop(a)
    total = sum(s * exact.cost[exact.index(c)] for c, s in shares.items()) + half * exact.cost[exact.index(b)]
    return math.dist(a, b) * float(total / exact.steps.d)


# ── replanning ──────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(12)
def replans(rng, rules, t):
    """D* Lite through a run of changes, with the start moving: every step and path against the map as it is, and the steps that were
    allowed when the search was made. A path is as good after an early stop: what it runs through is settled before the start is."""
    for _ in range(26):
        g = ground(rng, rules, 9)
        a, b = some_cell(rng, g, 0), some_cell(rng, g, 0)
        lazy, search = rng.random() < .6, dstar.DStarLite(g, a, b)
        for _ in range(7):
            g.allow_diagonal = rng.random() < .5
            search.compute_path(lazy)
            exact, says = exactly(g, search.diagonal), f"{'lazy' if lazy else 'full'}: {drawn(g, a, b)}"
            assert not search.capped, says
            t.judge("next_step", says, step_from, exact, a, b, search.next_step())
            t.judge("path, after an early stop" if lazy else "path", says, exact.judge, search.path(), a, b)
            to = search.next_step()
            if to and rng.random() < .5:
                a = to
                search.set_start(a)
            elif rng.random() < .2:
                a = some_cell(rng, g, 0)
                search.set_start(a)
            for _ in range(rng.choice((0, 1, 1, 2, 5))):
                c = some_cell(rng, g)
                if rng.random() < .6:
                    g.set_walkable(*c, not g.walkable(*c))
                    search.update_cell(c)
                elif rng.random() < .5:
                    g.set_cost(*c, rng.choice(g.costs + [.25, INF]))
                    search.update_cell(c)
                else:                                           # a road, cheaper than any ground before it
                    row = [(c[0], y) if rng.random() < .5 else (x, c[1]) for x, y in zip(range(g.width), range(g.height))]
                    for c in row:
                        g.set_cost(*c, M.f32(min(g.costs) / 4 if min(g.costs) > 1e-3 else .5))
                        search.update_cell(c)


def step_from(exact, a, b, then):
    to = exact.costs_to(b)
    if exact.index(a) not in to or a == b or not exact.walkable(a):
        if then != (a if a == b and exact.walkable(b) else None):
            raise Wrong(f"goes to {then}, where no step is right")
        return 0
    if then is None:
        raise Wrong("no step, where a path exists")
    return exact.judge_step(a, then, to)


@sweep(6)
def fine_costs(rng, rules, t):
    """D* Lite where every cost is near f32's epsilon, so that a change of one is smaller than any fixed margin."""
    for _ in range(50):
        g = ground(rng, rules, 8, ("tiny",), (0, .15))
        a, b = some_cell(rng, g, 0), some_cell(rng, g, 0)
        search = dstar.DStarLite(g, a, b)
        for _ in range(8):
            search.compute_path()
            t.judge("path", drawn(g, a, b), exactly(g).judge, search.path(), a, b)
            for _ in range(rng.randint(1, 3)):
                c = some_cell(rng, g, 0)
                g.set_cost(*c, M.f32(rng.uniform(1e-7, 2.4e-6)))
                search.update_cell(c)


@sweep(12)
def lazy_replans(rng, rules, t):
    """The early stop of D* Lite on unit ground, where ties of its keys are the rule. An agent walks some steps, and then a cell on its
    way closes, or a road appears somewhere that is cheaper than any ground before it: each time over what the stops before left undone.
    One goal in three costs so much that a step is no more than some units of the last place of the sum, and rounding can turn any order."""
    for _ in range(420):
        g = ground(rng, rules, 10, ("unit",), (.1, .25), 1.0)
        a, b = some_cell(rng, g, 0), some_cell(rng, g, 0)
        g.set_walkable(*a, True)
        g.set_walkable(*b, True)
        g.set_cost(*b, M.f32(rng.choice((1.0, 1.0, 9e14))))
        search = dstar.DStarLite(g, a, b)
        search.compute_path(True)
        for _ in range(3):
            for _ in range(rng.choice((0, 1, 2))):
                to = search.next_step()
                if to is None or to == b:
                    break
                a = to
                search.set_start(a)
                if rng.random() < .5:
                    search.compute_path(True)
            way = g.find_path(a, b) or ()
            if len(way) < 4:
                break
            if rng.random() < .3:
                x, y, price = rng.randrange(g.width), rng.randrange(g.height), M.f32(g.min_cost * rng.choice((.1, .5, .8)))
                for c in [(x, k) for k in range(g.height)] if rng.random() < .5 else [(k, y) for k in range(g.width)]:
                    g.set_cost(*c, price)
                    search.update_cell(c)
            else:
                c = rng.choice(way[2:-1])
                g.set_walkable(*c, False)
                search.update_cell(c)
            search.compute_path(True)
            t.judge("next_step", drawn(g, a, b), step_from, exactly(g), a, b, search.next_step())


@sweep(6)
def carried_off(rng, rules, t):
    """The early stop where the start is set down anywhere, once or twice, before a cell on its way closes: what was left undone is in
    order for another start, and has to be weighed against what is new. It takes wide and open maps for that to matter often."""
    for _ in range(45):
        g = ground(rng, rules, 24, ("unit",), (.05, .1), 1.0)
        a, b = some_cell(rng, g, 0), some_cell(rng, g, 0)
        g.set_walkable(*b, True)
        search = dstar.DStarLite(g, a, b)
        search.compute_path(True)
        for _ in range(4):
            for _ in range(rng.choice((1, 2))):
                a = some_cell(rng, g, 0)
                search.set_start(a)
            way = g.find_path(a, b) or ()
            if len(way) < 4:
                continue
            c = rng.choice(way[1:-1])
            g.set_walkable(*c, False)
            search.update_cell(c)
            search.compute_path(True)
            t.judge("path", drawn(g, a, b), exactly(g).judge, search.path(), a, b)


@sweep(4)
def arrivals(rng, rules, t):
    """An agent that asks D* Lite for one step at a time gets there, at the least cost, whatever the doors on its way cost."""
    for _ in range(16):
        w, h, door = rng.randint(6, 14), rng.randint(4, 14), rng.choice((3.0, 2e7, 1e12, 2.0 ** 52, 1e30, model.F32_MAX))
        g = model.NavGrid(w, h, 1.0, rules)
        for x in rng.sample(range(2, w - 1), rng.randint(1, 2)):
            g.fill_rect(x, 0, x, h - 1, False)
            y = rng.randrange(h)
            g.set_walkable(x, y, True)
            g.set_cost(x, y, M.f32(door))
        exact, a, b = exactly(g), (0, rng.randrange(h)), (w - 1, rng.randrange(h))
        says = f"doors of {door:.3g}: {drawn(g, a, b)}"
        search = dstar.DStarLite(g, a, b)
        g.allow_diagonal = rng.random() < .5                    # which changes nothing for a search that is made
        search.compute_path()
        assert not search.capped, says
        t.judge("path", says, exact.judge, search.path(), a, b)
        walk = [a]
        while walk[-1] != b and len(walk) < 4 * exact.n:
            search.set_start(walk[-1])
            search.compute_path(True)
            to = search.next_step()
            if to is None:
                break
            walk.append(to)
        t.judge("next_step, until the goal", says, exact.judge, walk if walk[-1] == b else None, a, b)


def settled(search):
    """What is wrong with how often a search settled its cells. Its authors prove that it is twice at the most, once dearer and once cheaper,
    for an estimate that is never too long and numbers that are exact; so a search that comes to its cap has gone wrong on the way."""
    most = max(search.times.values(), default=0)
    if most > 2 or search.capped or search.absorbed:
        return f"settles a cell {most} times{', and gives up' if search.capped or search.absorbed else ''}"
    return ""


@sweep(8)
def doors(rng, rules, t):
    """D* Lite over 32 to 128 cells a side, where doors in a wall shut and open again: whole and lazy, on ground of one cost, and where a tenth
    of the cells, all beyond the wall, or the goal costs far more. Much of the map loses its way to the goal at once then. A way costs up to
    2·10¹² times the cheapest step, which is as far as the order of the keys holds; .949827 is ground whose sums round down the most there."""
    for side in (32, 40, rng.choice((48, 64, 64, 128))):
        g = model.NavGrid(side, rng.randint(side // 2, side), 1.0, rules)
        low, times, clutter = M.f32(rng.choice((1.0, 1.0, .1, .949827))), rng.choice((1.0, 1.0, 1e3, 1e7, 1e9, 1e10, 1e11)), rng.choice((0, 0, .15))
        where, wall = rng.choice(("a tenth", "a tenth", "all beyond the wall", "the goal")), rng.randint(side // 4, 3 * side // 4)
        times = {"a tenth": times, "all beyond the wall": min(times, 1e12 / side), "the goal": 2e12}[where]
        g.allow_diagonal, dear = rng.random() < .8, M.f32(low * times)
        for i in range(len(g.open)):
            g.set_walkable(*g.cell(i), rng.random() >= clutter)
            g.set_cost(*g.cell(i), dear if (rng.random() < .1 if where == "a tenth" else where != "the goal" and i % side > wall) else low)
        g.fill_rect(wall, 0, wall, g.height - 1, False)
        ways = [(wall, rng.randrange(g.height)) for _ in range(rng.choice((1, 1, 2)))]
        for c in ways:
            g.set_walkable(*c, True)
            g.set_cost(*c, low if where == "the goal" else rng.choice((low, dear)))
        a, b = (rng.randrange(wall), rng.randrange(g.height)), (rng.randrange(wall + 1, side), rng.randrange(g.height))
        for c in (a, b):
            g.set_walkable(*c, True)
        if where == "the goal":
            g.set_cost(*b, dear)
        lazy, search = rng.random() < .4, dstar.DStarLite(g, a, b)
        kind = "lazy" if lazy else "whole"
        for turn in range(4):
            search.compute_path(lazy)
            says = f"{kind}, turn {turn}, {side}×{g.height} of {low:.9g}, {where} of {dear:.9g}, doors {ways}, {a}→{b}{'' if g.allow_diagonal else ' no diagonals'}"
            t.add(f"cells settled, {kind}", wrong=settled(search), says=says)
            t.judge(f"next_step, {kind}", says, step_from, exactly(g), a, b, search.next_step())
            for _ in range(rng.choice((0, 0, 3))):
                a = search.next_step() or a
                search.set_start(a)
            c = rng.choice(ways)
            g.set_walkable(*c, not g.walkable(*c))
            search.update_cell(c)


@sweep(4)
def far_changes(rng, rules, t):
    """An agent that asks D* Lite for a step at a time, while cells that it does not come to open and close many hundreds of times. The early
    stop leaves those undone. What waits in the queue is what the map calls for, however much has happened: a few entries a cell."""
    for _ in range(5):
        g = ground(rng, rules, 20, ("unit", "quarters"), (0, .1))
        n, b = len(g.open), some_cell(rng, g, 0)
        near = [c for c in map(g.cell, range(n)) if max(abs(c[0] - b[0]), abs(c[1] - b[1])) < 3]
        far = [c for c in map(g.cell, range(n)) if c not in near] or [b]
        a, most, says = rng.choice(near), 0, drawn(g, "near the goal", b)
        search = dstar.DStarLite(g, a, b)
        search.compute_path()
        those = rng.sample(far, min(len(far), rng.choice((1, 3, 12, 50))))
        for k in range(700):
            c = rng.choice(those)
            g.set_walkable(*c, not g.walkable(*c))
            search.update_cell(c)
            search.compute_path(True)
            most = max(most, len(search.heap))
            if k % 70 == 69:
                t.judge("next_step", drawn(g, a, b), step_from, exactly(g), a, b, search.next_step())
                a = rng.choice(near)
                search.set_start(a)
        t.add("entries in the queue", wrong="" if most <= 3 * n + 64 else f"{most} entries for {n} cells after 700 changes", says=says)
        search.compute_path()
        t.judge("path, whole at the end", drawn(g, a, b), exactly(g).judge, search.path(), a, b)


def out_of_the_way(search, before, exact, b):
    """A cell that the last computation settled though it lies too far from the start to matter: the least that is left to walk to it on this
    map, and what the way from it costs or did `before`, come to more than the best way from the start. "" when there is none, or no way."""
    to = {i: float(exact.steps.ratio(c)) for i, c in exact.costs_to(b).items()}
    most, least = to.get(search.start), min(1.0, *search.grid.costs)
    if most is None:
        return ""
    room = 1e-8 * (most + search.km)                            # the margin of the early stop, and rounding
    for i in search.times:
        far = sorted(abs(p - q) for p, q in zip(exact.cell(search.start), exact.cell(i)))
        there = .999 * least * (far[1] + (math.sqrt(2) - 1) * far[0]) + min(before[i], to.get(i, INF))
        if there > most + room:
            return f"settles {exact.cell(i)}, by way of which {there:.6g} are left at the least, and {most:.6g} are the best"
    return ""


@sweep(4)
def cheap_spells(rng, rules, t):
    """The early stop of D* Lite, where a cell or a road is cheaper than all other ground for a while and then costs again what it did, as cells
    open and close and the start moves. The steps and paths are best ones, and a spell of cheap ground makes later searches go no further
    than the map as it is then calls for."""
    for _ in range(25):
        g = ground(rng, rules, 24, ("unit", "quarters", "roads", "any"), (0, .1, .25))
        a, b, held = some_cell(rng, g, 0), some_cell(rng, g, 0), {}
        g.set_walkable(*b, True)
        search = dstar.DStarLite(g, a, b)
        search.compute_path(rng.random() < .8)
        for _ in range(9):
            r = rng.random()
            if held and r < .45:
                for c, cost in held.items():
                    g.set_cost(*c, cost)
                    search.update_cell(c)
                held = {}
            elif not held and r < .8:
                y, price = rng.randrange(g.height), M.f32(g.min_cost * rng.choice((.9, .5, .1, 1e-3, 0)))
                held = {c: g.cost(*c) for c in ([(x, y) for x in range(g.width)] if rng.random() < .4 else [some_cell(rng, g, 0)])}
                for c in held:
                    g.set_cost(*c, price)
                    search.update_cell(c)
            for _ in range(rng.choice((0, 1, 1, 3))):
                c = some_cell(rng, g, 0)
                if c != b and c not in held:
                    g.set_walkable(*c, not g.walkable(*c))
                    search.update_cell(c)
            for _ in range(rng.choice((0, 1, 2))):
                a = search.next_step() or a if rng.random() < .6 else some_cell(rng, g, 0)
                search.set_start(a)
            if rng.random() < .15:                              # it is left for the next turn
                continue
            lazy, before = rng.random() < .85, list(search.g)
            search.compute_path(lazy)
            exact, says = exactly(g, search.diagonal), f"{'lazy' if lazy else 'full'}: {drawn(g, a, b)}"
            t.judge("next_step", says, step_from, exact, a, b, search.next_step())
            t.judge("path", says, exact.judge, search.path(), a, b)
            t.add("cells settled", wrong=settled(search), says=says)
            if lazy:
                t.add("cells out of the way", wrong=out_of_the_way(search, before, exact, b), says=says)


# ── rectangles ──────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(6)
def rectangles(rng, rules, t):
    """The search inside a rectangle, which may reach past the grid, miss it or hold no cell: to one cell or to all, from the source or
    back to it. What it reaches, at what cost and by which way, against the least costs of ways that stay inside."""
    for _ in range(70):
        g = ground(rng, rules)
        exact = exactly(g)
        low = tuple(rng.choice((rng.randint(-2, n), rng.randint(-1, n // 2))) for n in (g.width, g.height))
        high = tuple(c + rng.choice((-1, 0, 2, 4, 6, 9, 30)) for c in low)

        def inside(c):
            return all(a <= x <= b for a, x, b in zip(low, c, high))
        for _ in range(4):
            a, b, back = some_cell(rng, g), some_cell(rng, g), rng.random() < .5
            free = [c for c in map(exact.cell, range(exact.n)) if inside(c) and exact.walkable(c)]
            if free and rng.random() < .8:
                a, b = rng.choice(free), rng.choice(free)
            ends = (b, a) if back else (a, b)
            says = f"{low} to {high}{', backwards' if back else ''}: {drawn(g, *ends)}"
            least = (exact.costs_to if back else exact.costs_from)(a, inside) if inside(a) else {}
            for target in (b, None):
                s = model.RectSearch(g, a, target, low, high, back)
                want = bool(least) if target is None else inside(b) and exact.index(b) in least
                t.add("reached", wrong="" if s.reached == want else f"{s.reached}", says=says)
                cells = [b] if target else [b, a, *(exact.cell(i) for i in rng.sample(range(exact.n), min(exact.n, 5))), (-1, 0), (g.width, 0)]
                for c in cells:
                    best = least.get(exact.index(c)) if inside(c) and exact.index(c) is not None else None
                    got, path = s.cost_to(c), s.path_to(c)
                    if best is None or target and not want:
                        t.add("a cell out of reach", wrong="" if best is not None or got is None and path is None else f"{c} costs {got}", says=says)
                        continue
                    if got is None or path is None:
                        t.add("a cell in reach", wrong=f"{c} has no way", says=says)
                        continue
                    cost = exact.steps.ratio(best)
                    t.add("its cost", abs(F(got) - cost) / (cost or 1), says=f"{c}: {says}")
                    t.judge("its way", f"{c}: {says}", exact.judge, path, *((c, a) if back else (a, c)), inside)


# ── clusters ────────────────────────────────────────────────────────────────────────────────────────────────────────

def graph_least(exact, clusters, graph, a, b):
    """The least cost HPA*'s own graph allows: its nodes, joined inside each cluster by the least walks that stay in it, and across
    each entrance by one step. None when it joins nothing."""
    names = [*range(len(graph.at)), "goal"]
    at = dict(zip(names, [*graph.at, b]))
    inside = {}

    def costs(cell):
        if cell not in inside:
            inside[cell] = exact.costs_from(cell, truth.cluster(cell, clusters.size))
        return inside[cell]
    todo, done = {"start": 0}, {}
    at["start"] = a
    while todo:
        k = min(todo, key=lambda n: todo[n])
        done[k] = todo.pop(k)
        if k == "goal":
            return done[k]
        near = costs(at[k])
        ways = [(n, near[exact.index(at[n])]) for n in names if exact.index(at[n]) in near]
        if k != "start":
            other = k ^ 1
            if exact.cost[exact.index(at[other])] is not None:
                ways.append((other, exact.steps.one * exact.cost[exact.index(at[other])]))
        for n, c in ways:
            if n not in done and done[k] + c < todo.get(n, done[k] + c + 1):
                todo[n] = done[k] + c
    return None


@sweep(10)
def clusters(rng, rules, t):
    """HPA*: a path exactly when there is one, never dearer than its own graph allows, and how much dearer than the least."""
    for _ in range(45):
        g = ground(rng, rules, 14, [k for k in COSTS if k != "vast"])
        size = rng.choice((1, 2, 3, 4, 5, 8, 16))
        parts = hpa.GridClusters(g, size)
        graph = hpa.AbstractGraph(g, parts)
        exact = exactly(g)
        t.judge("entrances", f"clusters of {size}: {drawn(g)}", entrances, exact, size, parts.entrances, rules.hpa_walls)
        t.judge("where clusters lie", f"clusters of {size} on {g.width}×{g.height}", placed, g, size, parts)
        t.judge("nodes", f"clusters of {size}: {drawn(g)}", nodes, exact, parts, graph, rules.hpa_cheapest)
        t.judge("edges", f"clusters of {size}: {drawn(g)}", edges, exact, size, graph)
        for _ in range(3):
            a, b = some_cell(rng, g), some_cell(rng, g)
            says, path = f"clusters of {size}: {drawn(g, a, b)}", graph.find_path(g, parts, a, b)
            t.judge(f"find_path, against the least cost, {'weighted' if g.non_unit else 'unit cost'}", says, exact.judge, path, a, b, limit=None)
            if path is None or a == b:
                continue
            home = truth.cluster(a, size)
            allowed = exact.least(a, b, home) if home(b) else None
            if allowed is None:
                allowed = graph_least(exact, parts, graph, a, b)
            if allowed is not None:
                try:
                    t.add("find_path, against its own graph", max(F(exact.cost_of(path) - allowed, allowed), 0), says=says)
                except Wrong as why:
                    t.add("find_path, against its own graph", wrong=str(why), says=says)


def entrances(exact, size, found, walls):
    """The longest runs of pairs of cells, open on both sides of a border between two clusters, each run once. With `walls`, a cell of
    infinite cost is not open here."""
    def free(c):
        return exact.walkable(c) and not (walls and exact.cost[exact.index(c)] is None)
    want = set()
    for a in map(exact.cell, range(exact.n)):
        for k in (0, 1):                                        # its neighbour to the right, and the one below
            b = (a[0] + 1 - k, a[1] + k)
            if b[k] % size == 0 and free(a) and free(b):
                want.add((a, b))
    seen = [pair for run, *_ in found for pair in run]
    if len(seen) != len(set(seen)) or set(seen) != want:
        raise Wrong(f"differs in {sorted(set(seen) ^ want)[:2]}")
    ends = set()
    for run, a, b in found:
        along = 0 if run[0][0][0] == run[0][1][0] else 1
        if any(q_[0][along] != p[0][along] + 1 for p, q_ in zip(run, run[1:])) or \
                any((c[0] // size, c[1] // size) != side for pair in run for c, side in zip(pair, (a, b))):
            raise Wrong(f"{run} is no run between {a} and {b}")
        if (a, b, run[0][0][along]) in ends:
            raise Wrong("two runs that are one")
        ends.add((a, b, run[-1][0][along] + 1))
    return 0


def placed(g, size, parts):
    """Each cell in one cluster, and each cluster's corners those of its cells. Past the grid there is no cell between them."""
    of = {}
    for i in range(g.width * g.height):
        of.setdefault(parts.cluster_of(g.cell(i)), []).append(g.cell(i))
    if set(of) != {(x, y) for x in range(parts.wide) for y in range(parts.high)}:
        raise Wrong(f"{parts.wide}×{parts.high} clusters, and cells in {len(of)}")
    for name, cells in of.items():
        low, high = (tuple(f(c[k] for c in cells) for k in (0, 1)) for f in (min, max))
        if parts.cluster_bounds(name, g) != (low, high) or len(cells) != (high[0] - low[0] + 1) * (high[1] - low[1] + 1):
            raise Wrong(f"{name} lies in {parts.cluster_bounds(name, g)}, not {low}, {high}")
    for name in ((parts.wide, 0), (0, parts.high), (2 ** 32 - 1, 0), (2 ** 31, 2 ** 32 - 1)):
        low, high = parts.cluster_bounds(name, g)
        if (low[0] <= high[0] and low[1] <= high[1]) or max(low) > 2 ** 31 - 1 or high[0] >= g.width or high[1] >= g.height:
            raise Wrong(f"{name}, which is none, lies in {low}, {high}")
    return 0


def nodes(exact, parts, graph, cheapest):
    """Two for each entrance, a pair of its cells: the one that costs least to cross both ways, and of equals the nearest to the middle."""
    if graph.node_count() != 2 * len(parts.entrances):
        raise Wrong(f"{graph.node_count()} nodes for {len(parts.entrances)} entrances")
    for k, (run, *sides) in enumerate(parts.entrances):
        pair = tuple(graph.node_position(2 * k + i) for i in (0, 1))
        if pair not in run or [graph.node_cluster(2 * k + i) for i in (0, 1)] != sides:
            raise Wrong(f"{pair} is no pair of entrance {k}")
        price = [sum(exact.cost[exact.index(c)] for c in p) for p in run] if cheapest else [0] * len(run)
        near = [i for i, p in enumerate(price) if p == min(price)]
        if pair != run[min(near, key=lambda i: (abs(i - len(run) // 2), i))]:
            raise Wrong(f"entrance {k} is crossed at {pair}")
    return 0


def edges(exact, size, graph):
    """From each node one to its partner, and one to every node of its cluster that a walk inside reaches, at the least that costs and by
    a walk that costs so much. Returns by how much the worst is dearer."""
    excess, count, one = 0, 0, exact.steps.one
    for a, at in enumerate(graph.at):
        found, inside = dict(graph.edges[a]), truth.cluster(at, size)
        count += len(graph.edges[a])
        least = exact.costs_from(at, inside)
        want = {b: least[exact.index(p)] for b, p in enumerate(graph.at) if b != a and exact.index(p) in least and graph.home[b] == graph.home[a]}
        want[a ^ 1] = one * exact.cost[exact.index(graph.at[a ^ 1])]
        if set(found) != set(want):
            raise Wrong(f"node {a} leads to {sorted(found)}, not {sorted(want)}")
        for b, cost in found.items():
            best = exact.steps.ratio(want[b])
            excess = max(excess, abs(F(cost) - best) / (best or 1))
            if b != a ^ 1:
                excess = max(excess, exact.judge(graph.paths[a, b], at, graph.at[b], inside))
    if graph.edge_count() != count:
        raise Wrong(f"{graph.edge_count()} edges, not {count}")
    return excess


@sweep(6)
def stale_clusters(rng, rules, t):
    """HPA* on a map that changed after the build, or between the clusters and the graph: never an illegal path, and none missed. (1.1.0
    documents that it may miss a way that was opened since.)"""
    for _ in range(50):
        g = ground(rng, rules, 12, ("unit", "quarters", "walls"))
        size = rng.choice((2, 3, 4, 6))
        parts = hpa.GridClusters(g, size)
        for _ in range(rng.randint(1, 3) if rng.random() < .2 else 0):
            altered(rng, g)
        graph = hpa.AbstractGraph(g, parts)
        few = rng.random() < .7                                 # most maps only lose ways
        for _ in range(rng.randint(1, 6)):
            c = some_cell(rng, g, 0)
            if not few:
                altered(rng, g)
            elif rng.random() < .75:
                g.set_walkable(*c, False)
            elif rng.random() < .8:
                g.set_cost(*c, INF)
            else:
                g.allow_diagonal = False
        exact = exactly(g)
        for _ in range(4):
            a, b = some_cell(rng, g), some_cell(rng, g)
            t.judge("find_path, stale", f"clusters of {size}: {drawn(g, a, b)}", exact.judge, graph.find_path(g, parts, a, b), a, b, limit=None)


# ── places ──────────────────────────────────────────────────────────────────────────────────────────────────────────

SIZES = [M.f32(s) for s in (1, .25, .1, .3, .7, .5, 1.5, 2, 3.3, 10, 1 / 3, 1e-3, 1e-6, 1e6, 2.0 ** -23, 3e38, 1e-40)]


def beside(x, n):
    """The n-th f32 above x, or below it."""
    b = M.bits32(x)
    b = b if b < 2 ** 31 else 2 ** 31 - b                       # in order as whole numbers, −0 with +0
    b += n
    return M.from_bits32(b if b >= 0 else 2 ** 31 - b)


def last_before(rng):
    """(size, k, x) with x the last f32 before k·size, nearer to it than f64 can tell: k·size less one unit of the size's last place."""
    m, bits = rng.randrange(2 ** 23 + 1, 2 ** 24, 2), rng.randint(24, 31)
    k = pow(m, -1, 2 ** bits)
    size, x = m * 2.0 ** -20, (k * m - 1) * 2.0 ** -20
    return (size, -k, -x) if rng.random() < .5 else (size, k, x)    # below 0, −k·size is reached from beneath


@sweep(6)
def places(rng, rules, t):
    """A position's cell, on the last f32 before a cell's edge, on it and after it; a cell's middle; the way there and back."""
    for _ in range(5000):
        size = rng.choice(SIZES) if rng.random() < .8 else M.f32(math.exp(rng.uniform(-30, 30)))
        k = rng.choice((rng.randint(-40, 40), rng.randint(-10 ** 6, 10 ** 6), rng.randint(-2 ** 31, 2 ** 31 - 1)))
        x = M.f32(k * size)
        if not math.isinf(x):
            x = beside(x, rng.choice((-1, 0, 0, 1)))
        if rng.random() < .1:
            size, k, x = last_before(rng)
            if M.f32(x) != x:
                continue
        if math.isinf(x):
            continue
        want = max(-2 ** 31, min(2 ** 31 - 1, truth.cell_of((x,), size)[0]))
        got = model.cell_along(x, size, rules)
        t.add("world_to_grid", wrong="" if got == want else f"cell {got}, where {want} is right", says=f"{x!r} by {size!r}")
        g = model.NavGrid(1, 1, size, rules)
        middle = truth.centre_of((k,), size)[0]
        if abs(middle) < 2 ** 128 - 2 ** 103:
            got = g.grid_to_world((k, k))[0]
            t.close("grid_to_world", past_half(got, middle), abs(middle) * q(HAIR), f"{got!r}", f"cell {k} by {size!r}")
            if truth.cell_of((M.round_exact32(middle),), size)[0] == k:      # where an f32 can hold a point of the cell at its middle
                t.add("there and back", wrong="" if g.world_to_grid((got, got)) == (k, k) else "another cell", says=f"cell {k} by {size!r}")
    g = model.NavGrid(3, 3, 1.0, rules)
    for p in ((NAN, 1.0), (1.0, NAN), (NAN, NAN)):
        t.add("world_to_grid of a NaN", wrong="a cell" if g.world_to_grid(p) is not None else "", says=str(p))
    for x in (INF, -INF, 3e38, -3e38):
        want = 2 ** 31 - 1 if x > 0 else -2 ** 31
        t.add("world_to_grid far out", wrong="" if g.world_to_grid((x, 0.0)) == (want, 0) else "not the last cell", says=str(x))


@sweep(2)
def distances(rng, rules, t):
    """Octile distances: near ones against a search of open ground, and those to the ends of the i32s."""
    g = model.NavGrid(14, 14, 1.0, rules)
    a = rng.randrange(14), rng.randrange(14)
    exact = exactly(g)
    for i, cost in exact.costs_from(a).items():
        value = exact.steps.ratio(cost)
        got = M.f32(g.octile(a, g.cell(i)))
        t.close("octile_distance", past_half(got, value), value * q(HAIR), f"{got!r}", f"{a}→{g.cell(i)}")
    for _ in range(2000):
        a, b = [tuple(rng.choice((rng.randint(-2 ** 31, 2 ** 31 - 1), rng.randint(-10 ** 5, 10 ** 5), -2 ** 31, 2 ** 31 - 1)) for _ in "xy") for _ in "ab"]
        dx, dy = sorted(abs(m - n) for m, n in zip(a, b))
        # k diagonal steps leave dx − k and dy − k straight ones: the more the shorter, so dx of them
        value = value_of(Roots([(F(dx), 2)] if dx else []) + Roots([(F(dy - dx), 1)] if dy > dx else []))
        got = M.f32(g.octile(a, b))
        t.close("octile_distance, far", past_half(got, value), value * q(HAIR), f"{got!r}", f"{a}→{b}")


def past_half(got, exact):
    """|got − exact| past half a unit of the last place of an f32 at `exact`."""
    size = abs(exact)
    if not size:
        return abs(q(got))
    e = max(math.frexp(M.round_exact32(size) or 2.0 ** -149)[1] - 24, -149)
    if F(2) ** (e + 23) > size and e > -149:                    # rounded up to the next power of two
        e -= 1
    return abs(q(got) - exact) - F(2) ** e / 2


@sweep(6)
def areas(rng, rules, t):
    """The nearest open cell, from on the grid and far off it; cells in a circle; influence maps."""
    for _ in range(330):
        g = ground(rng, rules, 9, ("unit",), (0, .3, .7, .95, 1.0))
        at = rng.choice(((rng.randint(-2, 10), rng.randint(-2, 10)), (rng.randint(-60, 60), rng.randint(-60, 60)),
                         (rng.choice((-2 ** 31, 2 ** 31 - 1, 5)), rng.randint(-2 ** 31, 2 ** 31 - 1))))
        got, want = g.nearest_walkable(at) if abs(at[0]) < 99 or rules.nearest else None, exactly(g).nearest_open(at)
        t.add("nearest_walkable", wrong="" if (got in want if want else got is None) else f"{got}, where {sorted(want)[:2]} is right", says=drawn(g, at))
    for _ in range(330):
        w, h, size = rng.randint(1, 12), rng.randint(1, 12), M.f32(rng.choice((1, .1, .25, .3, .7, 2, 1e-3, 1e5)))
        centre = [M.f32(rng.choice((rng.uniform(-2, 14), rng.randint(0, 24) / 2)) * size) for _ in "xy"]
        centre[0] = rng.choice((INF, -INF, NAN)) if rng.random() < .05 else centre[0]
        radius = M.f32(rng.choice((0, .1, .5, 1, 5, 2.5, -.1, -3, rng.uniform(0, 8), 1e30, NAN, INF)) * size)
        says = f"{w}×{h} by {size!r}, centre {centre}, radius {radius!r}"
        want = set() if math.isnan(radius) or not all(map(math.isfinite, centre)) else truth.cells_in_circle(w, h, size, centre, radius)
        g = model.NavGrid(w, h, size, rules)
        g.fill_circle(centre, radius, False)
        got = {g.cell(i) for i in range(w * h) if not g.open[i]}
        t.add("block_circle", wrong="" if got == want else f"differs at {sorted(got ^ want)[:3]}", says=says)
        m = paths.InfluenceMap(w, h, size, rules)
        m.stamp_circle(centre, radius, 1.0)
        got = {(i % w, i // w) for i in range(w * h) if m.values[i]}
        t.add("stamp_circle", wrong="" if got == want else f"differs at {sorted(got ^ want)[:3]}", says=says)
        m.values = [float(i + 1) for i in range(w * h)]
        p = [M.f32(rng.choice((rng.randint(-1, w + 1) * size, rng.uniform(-1, w + 1) * size, NAN, -1e-40, -0.0, INF))) for _ in "xy"]
        cell = None if any(math.isnan(x) or math.isinf(x) for x in p) else truth.cell_of(p, size)
        inside = cell and 0 <= cell[0] < w and 0 <= cell[1] < h
        want = float(cell[1] * w + cell[0] + 1) if inside else 0.0
        t.add("sample", wrong="" if m.sample(p) == want else f"{m.sample(p)}, where {want} is right", says=f"{p} by {size!r}")


@sweep(2)
def influence(rng, rules, t):
    """Influence maps that are changed step by step: each value, and the greatest and the least, after every step."""
    for _ in range(120):
        w, h, size = rng.randint(0, 9), rng.randint(1, 9), M.f32(rng.choice((1, .1, .3, 2, 1e-3, 1e5)))
        m, exact = paths.InfluenceMap(w, h, size, rules), truth.Influence(w, h, size, M.round_exact32)
        told, scale = [], rng.choice((1.0, 1.0, 1e-38, 1e30))
        few = [M.f32(scale * rng.uniform(-9, 9)) for _ in range(3)] + [1.0, 16777216.0, M.f32(.1), -1.0, 2.0 ** -149]
        for _ in range(rng.randint(1, 25)):
            cell, value, act = (rng.randint(-1, w), rng.randint(-1, h)), rng.choice(few), rng.randrange(12)
            where = [M.f32(rng.choice((rng.uniform(-1, 10), rng.randint(0, 18) / 2)) * size) for _ in "xy"]
            if act < 4:
                radius = M.f32(rng.choice((0, .5, 1, 2.5, -1, rng.uniform(0, 6))) * size)
                told.append(("stamp", where, radius, value))
                m.stamp_circle(where, radius, value)
                exact.stamp(where, radius, value)
            elif act < 6:
                told.append(("set", cell, value))
                m.set(*cell, value)
                exact.set(cell, value)
            elif act < 8:
                told.append(("add", cell, value))
                m.add(*cell, value)
                exact.add(cell, value)
            elif act < 11:
                factor = M.f32(rng.choice((rng.random(), .95, .5, 0.0, 1.0, 1.5, -.5, 1e-30, NAN)))
                told.append(("decay", factor))
                m.decay(factor)
                exact.decay(1.0 if math.isnan(factor) else factor)       # a NaN leaves the map as it is
            else:
                told.append(("clear",))
                m.clear()
                exact.decay(0.0)
            says = f"{w}×{h} by {size!r}: {told[-3:]}"
            t.judge("influence map", says, exact.judge, m.values, m.max_value(), m.min_value())
            t.add("influence, get", wrong="" if q(m.get(*cell)) == exact.values.get(cell, 0) else f"{m.get(*cell)!r}", says=f"{cell} of {says}")
            t.add("influence, sample", wrong="" if q(m.sample(where)) == exact.sample(where) else f"{m.sample(where)!r}", says=f"{where} of {says}")


@sweep(4)
def sight(rng, rules, t):
    """has_line_of_sight, whole numbers in both: every pair of a map's cells, and cells off it."""
    for _ in range(14):
        g = ground(rng, rules, 9, ("unit",), (.1, .2, .4))
        exact = exactly(g)
        cells = [g.cell(i) for i in range(exact.n)] + [(-1, 0), (g.width, g.height)]
        for a in cells:
            for b in cells:
                got = g.has_line_of_sight(a, b)
                t.add("has_line_of_sight", wrong="" if got == exact.sees(a, b) else f"answers {got}", says=drawn(g, a, b))


@sweep(4)
def lengths(rng, rules, t):
    """A path result's length."""
    for _ in range(60):
        n, scale, dim = rng.choice((0, 1, 2, 3, 20, 200)), math.exp(rng.uniform(-40, 40)), rng.choice((2, 2, 3))
        points = [tuple(M.f32(rng.choice((rng.uniform(-1, 1), 0, .5)) * scale) for _ in range(dim)) for _ in range(n)]
        if n and rng.random() < .3:                             # a long straight diagonal of whole cells
            size = M.f32(rng.choice((.1, 1)))
            points = [(M.f32((k + .5) * size),) * dim for k in range(rng.choice((400, 1500)))]
        got = paths.path_length(points, rules)
        want = sum((root(sum((q(x) - q(y)) ** 2 for x, y in zip(a, b))) for a, b in zip(points, points[1:])), Roots()) if len(points) < 30 else None
        value = value_of(want) if want is not None else long_length(points)
        t.close("length", past_half(got, value), value * q(HAIR) * (1 + F(len(points), 32)), f"{got!r}", f"{len(points)} points")


def value_of(roots):
    n, _ = roots.at(400)
    return F(n, 2 ** 400)


def long_length(points):
    """The same to 2⁻²⁰⁰ of its size, by whole-number roots."""
    total = 0
    for a, b in zip(points, points[1:]):
        s = sum((q(x) - q(y)) ** 2 for x, y in zip(a, b))
        total += math.isqrt(s.numerator * s.denominator << 800) * F(1, s.denominator)
    return total / 2 ** 400


# ── requests ────────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(6)
def requests(rng, rules, t):
    """The batcher: equal requests start first come first served, no frame expands more than its budget, the most urgent of the
    active requests is served first, and every request that is not cancelled gets one answer: a path of the least cost, or on a map
    that changed meanwhile one that can be walked. Who is more urgent, and how many may be active, is known here and not asked."""
    for _ in range(60):
        g = ground(rng, rules, 9, ("unit", "quarters"), (0, .2))
        asked = rng.choice((0, 1, 2, 4))
        batch, most = paths.PathBatcher(asked, rules, rng.choice((0, 2 ** 32 - 3))), max(asked, 1)
        waiting, rank, often = {}, {}, rng.choice((0, 0, .4))
        for frame in range(400):
            while rng.random() < .5 and frame < 12:
                a, b, urgency = some_cell(rng, g), some_cell(rng, g), rng.randrange(3)
                name = batch.enqueue(a, b, urgency, g)
                assert (name is None) == (not g.walkable(*a) or not g.walkable(*b))
                if name is not None:
                    assert name not in rank
                    waiting[name] = [a, b, False, False]        # whether the map has changed since, and whether it opened
                    rank[name] = urgency, len(rank)
            if waiting and rng.random() < .1:
                name = rng.choice(list(waiting))
                assert batch.cancel(name) and not batch.cancel(name)
                del waiting[name]
            before = {name: x.expanded for _, name, x in batch.active}
            budget = rng.choice((0, 1, 2, 3, 5, 7, 40))
            queries = {name: x for _, name, x in batch.active}
            done = batch.process(g, budget)
            queries.update({name: x for _, name, x in batch.active})
            each = {name: x.expanded - before.get(name, 0) for name, x in queries.items()}
            spent, share, order = sum(each.values()), max(budget // max(len(queries), 1), 1), [name for _, name, _ in batch.active]
            t.add("no more than its share", wrong="" if max(each.values(), default=0) <= share or len(queries) > len(before) else f"{each} of {budget}")
            t.add("budget", wrong="" if spent <= budget else f"{spent} expansions for a budget of {budget}")
            t.add("a budget is used", wrong="nothing is done" if budget and before and not spent and not done else "")
            t.add("no more at once than may be", wrong="" if len(order) <= most else f"{len(order)} of {most}")
            t.add("the active ones in order", wrong="" if order == sorted(order, key=rank.get) else f"{order}")
            late = [name for name in order if name not in before and any(rank[other] < rank[name] for _, other, *_ in batch.queued)]
            t.add("the most urgent start", wrong=f"{late} started before a more urgent one" if late else "")
            vain = [name for name in order if name not in before and not all(g.walkable(*c) for c in waiting[name][:2])]
            t.add("none starts in vain", wrong=f"{vain} has an end that is closed" if vain else "")
            served = [each[name] > 0 for name in sorted(before, key=rank.get) if name in order]
            t.add("the most urgent are served first", wrong="" if served == sorted(served, reverse=True) else f"{served} by urgency")
            for name, path in done:
                a, b, changed, opened = waiting.pop(name)
                if path is not None or not opened:
                    t.judge("answers", drawn(g, a, b), exactly(g).judge, path, a, b, limit=None if changed else LIMIT)
            assert {name for _, name, *_ in batch.queued + batch.active} == set(waiting)
            t.add("no slot is left empty", wrong="a request waits beside it" if batch.queued and len(order) < most else "")
            if rng.random() < often:
                opened = altered(rng, g)
                for w in waiting.values():
                    w[2], w[3] = True, w[3] or opened
            if frame > 12 and not waiting:
                break
        assert not waiting
    for first in (0, 2 ** 32 - 3):                              # the ids start again, and the order goes on
        batch, g = paths.PathBatcher(1, rules, first), model.NavGrid(4, 1, 1.0, rules)
        names = [batch.enqueue((0, 0), (3, 0), 0, g) for _ in range(8)]
        out = [name for _ in range(40) for name, _ in batch.process(g, 9)]
        t.add("first come, first served", wrong="" if out == names else str(out))


@sweep(1)
def degenerate(rng, rules, t):
    """Maps with no cells, one cell or one row, and searches from a cell to itself, from and to closed cells and off the map."""
    names = ("find_path", "find_path_jps", "find_path_fringe", "find_path_bidirectional", "find_path_partial", *ANY_ANGLE)
    for w, h in ((0, 0), (0, 3), (3, 0), (1, 1), (1, 6), (6, 1), (2, 2)):
        for closed in (None, 0, w * h - 1):
            g = model.NavGrid(w, h, 1.0, rules)
            if closed is not None and w * h:
                g.open[closed] = False
            exact, parts = exactly(g), hpa.GridClusters(g, rng.choice((0, 1, 2, 9)))
            graph = hpa.AbstractGraph(g, parts)
            cells = [g.cell(i) for i in range(w * h)] + [(-1, 0), (w, h - 1), (0, h)]
            for a in cells:
                for b in cells:
                    for name in names:
                        judge = exact.judge_partial if name.endswith("partial") else exact.judge
                        path = getattr(g, name)(a, b)
                        if name in ANY_ANGLE and path and h < 2:
                            path = [(x, 0) for x in range(a[0], b[0] + (1 if b[0] >= a[0] else -1), 1 if b[0] >= a[0] else -1)]
                        elif name in ANY_ANGLE and path:
                            continue
                        t.judge(name, drawn(g, a, b) if w else f"{w}×{h}", judge, path, a, b)
                    path = graph.find_path(g, parts, a, b)
                    if parts.wide or path:                      # a clustering of size 0 finds nothing, as documented
                        t.judge("HPA*", f"{w}×{h} {a}→{b}", exact.judge, path, a, b, limit=None)
                t.judge("flow_field", f"{w}×{h} →{a}", exact.judge_flow, a, g.flow_field(a))
                want = exact.nearest_open(a)
                got = g.nearest_walkable(a)
                t.add("nearest_walkable", wrong="" if (got in want if want else got is None) else str(got), says=f"{w}×{h} {a}")
            t.judge("connected_components", f"{w}×{h}", lambda: exact.judge_components(g.connected_components(), None) or 0)
    for points in ((), ((1.0, 2.0),), ((1.0, 2.0),) * 3):
        length = paths.path_length(points, rules)
        t.add("length of no way", wrong="" if M.bits32(length) == 0 else str(length), says=str(points))


# ── what the audits published ───────────────────────────────────────────────────────────────────────────────────────

def from_rows(rows, rules):
    g = model.NavGrid(len(rows[0]), len(rows), 1.0, rules)
    for y, row in enumerate(rows):
        for x, c in enumerate(row):
            g.set_walkable(x, y, c != "#")
    return g


@sweep(1)
def published(rng, rules, t):
    """The maps and numbers printed in the audits of 2026-12-20."""
    g = from_rows(["#..#.", "..#..", ".....", ".....", "##..."], rules)
    s = dstar.DStarLite(g, (0, 1), (4, 4))
    s.compute_path(True)
    s.set_start((1, 2))
    g.set_walkable(4, 3, False)
    s.update_cell((4, 3))
    s.compute_path(True)
    t.judge("G1, the lazy stop", "5×5", step_from, exactly(g), (1, 2), (4, 4), s.next_step())
    for cost in (INF, 1000.0):
        g = model.NavGrid(16, 8, 1.0, rules)
        g.set_cost(7, 4, cost)
        c = hpa.GridClusters(g, 8)
        t.judge("G3, the middle of an entrance", f"cost {cost}", exactly(g).judge, hpa.AbstractGraph(g, c).find_path(g, c, (0, 0), (15, 7)),
                (0, 0), (15, 7), limit=F(1, 2))
    m = paths.InfluenceMap(3, 3, 1.0, rules)
    m.stamp_circle((.5, .5), M.f32(-.1), 1.0)
    t.add("G12, a negative radius", wrong="a cell is marked" if any(m.values) else "")
    g = model.NavGrid(24, 24, 1.0, rules)
    g.fill_rect(3, 0, 3, 23, False)
    g.set_walkable(3, 12, True)
    g.set_cost(3, 12, 2e7)
    exact, s = exactly(g), dstar.DStarLite(g, (22, 20), (0, 5))
    s.compute_path()
    t.judge("G4, a door of 2·10⁷", "path", exact.judge, s.path(), (22, 20), (0, 5))
    for name in ("find_path", "find_path_bidirectional", "find_path_fringe"):
        t.judge("G5, a door of 2·10⁷", name, exact.judge, getattr(g, name)((0, 5), (22, 20)), (0, 5), (22, 20))
    g = from_rows(["......"] * 4 + [".#...."] + ["......"] * 4, rules)
    for name in ANY_ANGLE:
        path = getattr(g, name)((2, 8), (1, 0))
        t.add(f"G6, {name}", wrong="" if float(exactly(g).length_of(path)) < 8.41 else f"{float(exactly(g).length_of(path)):.4f}", says=str(path))
    g = model.NavGrid(100, 100, 1.0, rules)
    ends = g.find_path_partial((50, 50), (10 ** 8, 50))[-1]
    t.add("G15, the nearest to a far goal", wrong="" if ends == (99, 50) else f"ends at {ends}")
    g = model.NavGrid(5, 1, 1.0, rules)
    g.set_cost(1, 0, M.f32(2e38))
    g.set_cost(3, 0, M.f32(2e38))
    t.judge("G16, a cost past f32", "5×1", exactly(g).judge, g.find_path((0, 0), (4, 0)), (0, 0), (4, 0))


# Each repair, and the sweep whose judge must object when it is taken away. The last holds what only makes routes better:
# there the mean excess must rise.
for rule, names in {
    "f64": "least_paths long_walks arrivals places distances areas lengths published", "whole_cells": "places", "nan_refused": "places",
    "nearest": "areas", "own_ids": "least_paths", "dstar_absorbed": "arrivals replans", "hpa_none_checked": "clusters stale_clusters",
    "path_checked": "shared_frames", "leg_margin": "straight_ways", "goal_drawn_in": "far_goals far_ties", "leg_by_cells": "any_angle weighted_legs", "dstar_margin": "lazy_replans", "dstar_exact": "fine_costs",
    "dstar_short": "doors", "dstar_tidy": "far_changes", "dstar_rise": "cheap_spells",
    "hpa_scaled": "clusters", "hpa_walls": "stale_clusters", "hpa_both_ways": "clusters", "radius_checked": "areas published", "in_turn": "requests",
}.items():
    needs(rule, names)
BETTER.update({"straight_theta": "any_angle", "hpa_cheapest": "clusters"})
