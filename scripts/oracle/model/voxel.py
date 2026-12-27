"""The port's voxel volumes. A position is (x, y, z); its index is z·width·height + y·width + x. The search is A* in f64 with a set of
closed cells; a heap entry is (f, index), the lower first (ADR 008), and neighbours come as 1.1.0 lists them: x runs fastest, then y."""
from heapq import heappop, heappush
from itertools import product
from math import inf, isnan, sqrt

from .grid import cell_along, centre_along
from .rules import EPSILON, F32_MAX, M, PORT


def _i32(x):
    """What an i32 keeps of a whole number, as a release build of 1.1.0 wraps it."""
    return (x + 2 ** 31) % 2 ** 32 - 2 ** 31


def _apart(a, b, rules):
    d = [x - y for x, y in zip(a, b)]
    return [abs(x) for x in d] if rules.wide_integers else [_i32(abs(_i32(x))) for x in d]


def chebyshev_distance(a, b, rules=PORT):
    return max(_apart(a, b, rules))


def distance_3d(a, b, rules=PORT):
    """The length of the shortest way over 26 neighbours, not yet rounded to an f32."""
    e = rules.e
    lo, mid, hi = sorted(e(float(x)) for x in _apart(a, b, rules))
    two, three = e(sqrt(2.0)), e(sqrt(3.0))
    return e(e(hi + e(e(two - 1.0) * mid)) + e(e(three - two) * lo))


def fits(*sides):
    """Whether a volume may have these sides: a cell's coordinate is an i32, and their number an i64."""
    return max(sides) <= 2 ** 31 and sides[0] * sides[1] * sides[2] < 2 ** 63


class NavVolume:
    def __init__(self, width, height, depth, cell_size=1.0, rules=PORT):
        """A cell size that is NaN or below f32's epsilon is the epsilon; an infinite one the largest f32, as a grid's."""
        size = EPSILON if isnan(cell_size) else max(cell_size, EPSILON)
        if not fits(width, height, depth):
            width = height = depth = 0
        self.size, self.rules = (width, height, depth), rules
        self.cell_size = min(size, F32_MAX) if rules.f64 else size
        n = width * height * depth
        self.open, self.costs = [True] * n, [1.0] * n
        self.least, self.least_cells = 1.0, n                   # min(1, least cost), and how many cells hold it

    @classmethod
    def loaded(cls, size, cell_size, is_open, costs, rules=PORT):
        """From a file, with its cell size as it is there. `null` is an infinite cost (row 24); one below 0 is 0, as where it is set."""
        v = cls(*size, 1.0, rules)
        v.cell_size = cell_size
        v.open, v.costs = list(is_open), [max(c, 0.0) if rules.cost_checked else c for c in costs]
        v._recount()
        return v

    def _recount(self):
        self.least = min(1.0, min(self.costs, default=1.0))
        self.least_cells = sum(min(c, 1.0) == self.least for c in self.costs)

    def index(self, p):
        (x, y, z), (w, h, d) = p, self.size
        return (z * h + y) * w + x if 0 <= x < w and 0 <= y < h and 0 <= z < d else None

    def cell(self, i):
        w, h, _ = self.size
        return i % w, i // w % h, i // (w * h)

    def set_navigable(self, p, on):
        i = self.index(p)
        if i is not None:
            self.open[i] = on

    def navigable(self, p):
        i = self.index(p)
        return i is not None and self.open[i]

    def cost(self, p):
        i = self.index(p)
        return inf if i is None else self.costs[i]

    def set_cost(self, p, cost):
        i = self.index(p)
        if i is None or isnan(cost):
            return
        cost = max(cost, 0.0)
        old, self.costs[i] = min(self.costs[i], 1.0), cost
        new = min(cost, 1.0)
        if not self.rules.least_in_step:                        # 1.1.0's bound never rises again
            self.least = min(self.least, new)
        elif new < self.least:
            self.least, self.least_cells = new, 1
        else:
            self.least_cells += (new == self.least) - (old == self.least)
            if self.least_cells == 0:
                self._recount()

    def voxel_to_world(self, p):
        return tuple(M.f32(centre_along(k, self.cell_size, self.rules)) for k in p)

    def world_to_voxel(self, position):
        """The cell that holds a position, in the volume or outside; None when a coordinate is NaN."""
        at = tuple(cell_along(x, self.cell_size, self.rules) for x in position)
        return None if None in at else at

    def clear(self, p, d):
        """Whether every partial step of a move is open, and its end."""
        return all(self.navigable(tuple(a + b for a, b in zip(p, part))) for part in product(*((0, c) if c else (0,) for c in d)))

    def find_path(self, start, goal):
        if not self.navigable(start) or not self.navigable(goal):
            return None
        if start == goal:
            return [start]
        rules, e = self.rules, self.rules.e
        lengths = {1: 1.0, 2: e(sqrt(2.0)), 3: e(sqrt(3.0))}
        moves = [(d, lengths[sum(map(abs, d))]) for z, y, x in product((-1, 0, 1), repeat=3) if (d := (x, y, z)) != (0, 0, 0)]
        n, s, target, scale = len(self.open), self.index(start), self.index(goal), max(self.least, 0.0)
        g, back, closed = [inf] * n, [None] * n, [False] * n
        g[s], heap = 0.0, [(e(distance_3d(start, goal, rules) * scale), s)]
        while heap:
            _, i = heappop(heap)
            if i == target:
                path = [self.cell(i)]
                while back[i] is not None:
                    i = back[i]
                    path.append(self.cell(i))
                return path[::-1]
            if closed[i]:
                continue
            closed[i], at = True, self.cell(i)
            for d, length in moves:
                p = tuple(a + b for a, b in zip(at, d))
                if not self.clear(at, d) or closed[j := self.index(p)]:
                    continue
                there = e(g[i] + e(length * self.costs[j]))
                if there < g[j]:
                    g[j], back[j] = there, i
                    heappush(heap, (e(there + e(distance_3d(p, goal, rules) * scale)), j))
        return None
