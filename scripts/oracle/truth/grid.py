"""The truth of grids and voxel volumes: least costs by Dijkstra over exact numbers, sight by exact intersection.

What 1.1.0 documents, and what is judged here:
- entering a cell costs the step's length (1, √2, or √3 in a volume) times the cell's cost; an infinite cost is a wall;
- a move along two or three axes needs every partial step of it to be open, so no corner is cut;
- a cell sees another when the segment between their centres passes through open cells only, and at a corner it passes exactly,
  both cells beside the corner are open too: that is, when the segment meets no closed square of a blocked cell.
"""
import heapq
from fractions import Fraction
from itertools import product
from math import floor, inf, isinf

from .exact import Steps, Wrong, ZERO, common_denominator, q, root


class Grid:
    """`size` is (w, h) or (w, h, d); `is_open` and `costs` (None: all 1) run along x, then y, then z, as 1.1.0 stores them."""

    def __init__(self, size, is_open, costs=None, diagonal=True):
        self.size, self.open, self.diagonal = tuple(size), list(is_open), diagonal
        n = 1
        for s in size:
            n *= s
        if len(self.open) != n or (costs is not None and len(costs) != n):
            raise ValueError("Grid: sizes differ")
        self.n, self.unit_costs = n, costs is None or all(c == 1 for c in costs)
        exact = [None if isinf(c) else q(c) for c in costs] if costs is not None else [Fraction(1)] * n
        finite = [c for c in exact if c is not None]
        d = common_denominator(finite)
        self.cost = [None if c is None else c.numerator * (d // c.denominator) for c in exact]
        self.longest = 4 * n + 8                                # steps of the longest path judged
        self.steps = Steps(self.longest * max([1, *(c.numerator * (d // c.denominator) for c in finite)]), d)
        self._moves, self._sight = {}, {}

    # ── cells and moves ──

    def index(self, cell):
        i = 0
        for c, s in zip(reversed(cell), reversed(self.size)):
            if not 0 <= c < s:
                return None
            i = i * s + c
        return i

    def cell(self, i):
        out = []
        for s in self.size:
            i, c = divmod(i, s)
            out.append(c)
        return tuple(out)

    def walkable(self, cell):
        i = self.index(cell)
        return i is not None and self.open[i]

    def moves(self, i):
        """[(j, axes)]: the legal moves out of cell i, whatever the cost of j."""
        if i not in self._moves:
            at, out = self.cell(i), []
            for d in product((-1, 0, 1), repeat=len(self.size)):
                axes = sum(map(abs, d))
                if axes == 0 or (axes > 1 and not self.diagonal):
                    continue
                partial = product(*((0, c) if c else (0,) for c in d))
                if all(self.walkable(tuple(a + b for a, b in zip(at, p))) for p in partial):
                    out.append((self.index(tuple(a + b for a, b in zip(at, d))), axes))
            self._moves[i] = out if self.open[i] else []
        return self._moves[i]

    # ── least costs ──

    def costs_from(self, start, inside=None):
        """{cell index: least cost of a path from `start`}, start itself free. `inside`: only through cells it accepts."""
        return self._dijkstra(start, inside, False)

    def costs_to(self, goal, inside=None):
        """{cell index: least cost of a path to `goal`}."""
        return self._dijkstra(goal, inside, True)

    def _dijkstra(self, source, inside, back):
        s = self.index(source)
        if s is None or not self.open[s]:
            return {}
        done, heap = {}, [(0, s)]
        while heap:
            g, i = heapq.heappop(heap)
            if i in done:
                continue
            done[i] = g
            for j, axes in self.moves(i):                       # a move is legal both ways
                entered = self.cost[i if back else j]
                if j in done or entered is None or (inside and not inside(self.cell(j))):
                    continue
                heapq.heappush(heap, (g + self.steps.unit[axes] * entered, j))
        return done

    def least(self, start, goal, inside=None):
        """The least cost of a path, as `steps` keeps it; None when there is none."""
        g = self.index(goal)
        return None if g is None else self.costs_from(start, inside).get(g)

    def cost_of(self, path):
        """The exact cost of a path given cell by cell; Wrong when a step of it is no legal move."""
        if not path:
            raise Wrong("an empty path")
        if len(path) > self.longest:
            raise Wrong(f"a path of {len(path)} cells")
        if not self.walkable(path[0]):
            raise Wrong(f"starts on the closed cell {path[0]}")
        total = 0
        for a, b in zip(path, path[1:]):
            i, j = self.index(a), self.index(b)
            axes = None if j is None else dict(self.moves(i)).get(j)
            if axes is None:
                raise Wrong(f"{a} → {b} is no legal move")
            if self.cost[j] is None:
                raise Wrong(f"enters {b}, whose cost is infinite")
            total += self.steps.unit[axes] * self.cost[j]
        return total

    # ── judges ──

    def judge(self, path, start, goal, inside=None):
        """(cost − least)/least of an answer to `find_path`: exactly 0 when it is a cheapest path."""
        best = self.least(start, goal, inside)
        if path is None:
            if best is None or not self.walkable(goal):
                return 0
            raise Wrong("no path, where one exists")
        if best is None:
            raise Wrong("a path, where none exists")
        if tuple(path[0]) != tuple(start) or tuple(path[-1]) != tuple(goal):
            raise Wrong("does not join start and goal")
        cost = self.cost_of(path)
        if inside and not all(inside(c) for c in path):
            raise Wrong("leaves the cells it is confined to")
        if cost < best:
            raise AssertionError("cheaper than the least cost: the reference is wrong")
        if start == goal:
            if len(path) != 1:
                raise Wrong("moves, where start is the goal")
            return 0
        return Fraction(cost - best, best) if best else (0 if cost == best else inf)

    def first_steps(self, start, goal):
        """The cells that begin a cheapest path: what D* Lite's `next_step` may answer."""
        to = self.costs_to(goal)
        i = self.index(start)
        if i not in to:
            return set()
        return {self.cell(j) for j, axes in self.moves(i)
                if j in to and self.cost[j] is not None and self.steps.unit[axes] * self.cost[j] + to[j] == to[i]}

    def judge_flow(self, goal, field):
        """A flow field: each cell points to a neighbour on a way to the goal; (0, 0) at the goal and where there is none. Returns the
        greatest (cost by that neighbour − least)/least of a cell: exactly 0 when each begins a cheapest path."""
        to, worst = self.costs_to(goal), 0
        for i, d in enumerate(field):
            at = self.cell(i)
            if i not in to or at == tuple(goal):
                if tuple(d) != (0, 0):
                    raise Wrong(f"{at} points {d}, and has nowhere to go")
                continue
            worst = max(worst, self.judge_step(at, tuple(a + b for a, b in zip(at, d)), to))
        return worst

    def judge_step(self, at, then, to):
        """(cost by way of the neighbour `then` − least)/least of a step from `at`; `to` is what `costs_to` the goal gave."""
        i, j = self.index(at), self.index(then)
        axes = dict(self.moves(i)).get(j)
        if axes is None or j not in to or self.cost[j] is None:
            raise Wrong(f"{at} goes to {then}, which is no move towards the goal")
        return Fraction(self.steps.unit[axes] * self.cost[j] + to[j] - to[i], to[i])

    def components(self):
        """[a number for each cell, None when closed]: equal when each can be reached from the other. A move is legal both ways, so
        only a cost can part two neighbours: nothing enters a cell of infinite cost, which is therefore alone."""
        out, count = [None] * self.n, 0
        for i in range(self.n):
            if not self.open[i] or out[i] is not None:
                continue
            out[i], todo = count, [i]
            while todo:
                i = todo.pop()
                for j, _ in self.moves(i) if self.cost[i] is not None else ():
                    if out[j] is None and self.cost[j] is not None:
                        out[j] = count
                        todo.append(j)
            count += 1
        return out

    def judge_components(self, ids, closed):
        """The ids of `connected_components`, `closed` being the one for a closed cell."""
        seen = {}
        for i, (got, want) in enumerate(zip(ids, self.components(), strict=True)):
            if (got == closed) != (want is None):
                raise Wrong(f"{self.cell(i)}: id {got}")
            if want is not None and (seen.setdefault(("to", want), got) != got or seen.setdefault(("from", got), want) != want):
                raise Wrong(f"{self.cell(i)}: id {got} joins or splits what moves do not")

    def closest_reachable(self, start, goal):
        """The reachable cells nearest the goal, by the grid's own distance over open unit ground (octile, or Manhattan)."""
        found = [self.cell(i) for i in self.costs_from(start)]
        far = max(abs(a - b) for c in found for a, b in zip(c, goal))
        s = Steps(4 * far + 4)

        def gap(c):
            dx, dy = sorted(abs(a - b) for a, b in zip(c, goal))
            return (dy - dx) * s.one + dx * s.two if self.diagonal else (dx + dy) * s.one
        least = min(map(gap, found))
        return {c for c in found if gap(c) == least}

    def judge_partial(self, path, start, goal):
        """An answer to `find_path_partial`: a cheapest path to the goal, or to a reachable cell nearest it."""
        if not self.walkable(start):
            if path is not None:
                raise Wrong("a path from a closed cell")
            return 0
        if path is None:
            raise Wrong("no path, though the start is open")
        ends = self.closest_reachable(start, goal)
        if tuple(path[-1]) not in ends:
            raise Wrong(f"ends at {path[-1]}, where {min(ends)} is nearer the goal")
        return self.judge(path, start, path[-1])

    def nearest_open(self, cell):
        """The open cells at the least straight distance from a cell, which may lie off the grid."""
        found = {}
        for i in range(self.n):
            if self.open[i]:
                c = self.cell(i)
                found.setdefault(sum((a - b) ** 2 for a, b in zip(c, cell)), set()).add(c)
        return found[min(found)] if found else set()

    # ── sight and any-angle paths ──

    def sees(self, a, b):
        """Whether the segment between two centres meets the closed square of no blocked cell. In half cells, all is whole."""
        if (a, b) not in self._sight:
            ax, ay, bx, by = (2 * c + 1 for c in (*a, *b))
            dx, dy = bx - ax, by - ay
            clear = self.walkable(a) and self.walkable(b)
            for x, y in product(range(min(a[0], b[0]), max(a[0], b[0]) + 1), range(min(a[1], b[1]), max(a[1], b[1]) + 1)):
                if clear and not self.walkable((x, y)):
                    side = [dx * (cy - ay) - dy * (cx - ax) for cx in (2 * x, 2 * x + 2) for cy in (2 * y, 2 * y + 2)]
                    clear = min(side) > 0 or max(side) < 0      # the whole square lies to one side of the line
            self._sight[a, b] = self._sight[b, a] = clear
        return self._sight[a, b]

    def shares(self, a, b):
        """{cell: the share of the segment between two centres that lies inside it}, for the cells it runs through."""
        out = {}
        for cell in product(*(range(min(u, v), max(u, v) + 1) for u, v in zip(a, b))):
            lo, hi = Fraction(0), Fraction(1)
            for c, u, v in zip(cell, a, b):                     # the centre of u is 0; the cell's sides are c − u ± 1/2
                if u != v:
                    ends = sorted((c - u + Fraction(s, 2)) / (v - u) for s in (-1, 1))
                    lo, hi = max(lo, ends[0]), min(hi, ends[1])
            if lo < hi:
                out[cell] = hi - lo
        return out

    def length_of(self, path):
        """The straight-line length of an any-angle path, in cells; Wrong when a leg of it is not in sight, or runs through a cell
        of infinite cost that is not the start."""
        return self._along(path, lambda a, b: 1)

    def weight_of(self, path):
        """The cost of an any-angle path over the ground it runs through: in each cell, the length inside it times its cost. The
        start must not have an infinite cost."""
        d = self.steps.d
        return self._along(path, lambda a, b: sum(s * Fraction(self.cost[self.index(c)], d) for c, s in self.shares(a, b).items()))

    def _along(self, path, mean):
        if not path or not self.walkable(path[0]):
            raise Wrong("starts nowhere")
        total = ZERO
        for a, b in zip(path, path[1:]):
            a, b = tuple(a), tuple(b)
            if not self.sees(a, b):
                raise Wrong(f"{a} does not see {b}")
            if not self.unit_costs:
                for c in self.shares(a, b):
                    if self.cost[self.index(c)] is None and c != tuple(path[0]):
                        raise Wrong(f"{a} → {b} runs through {c}, whose cost is infinite")
            total = total + root(sum((x - y) ** 2 for x, y in zip(a, b))) * mean(a, b)
        return total

    def shortest_any_angle(self, start, goal):
        """The least length of a path of straight legs between centres, by Dijkstra over every pair in sight; or None."""
        cells = [self.cell(i) for i in range(self.n) if self.open[i]]
        if start not in cells or goal not in cells:
            return None
        best, done = {start: ZERO}, set()
        while True:
            left = [c for c in best if c not in done]
            if not left:
                return None
            at = left[0]
            for c in left[1:]:
                if best[c] < best[at]:
                    at = c
            if at == goal:
                return best[at]
            done.add(at)
            for c in cells:
                if c not in done and self.sees(at, c):
                    g = best[at] + root(sum((x - y) ** 2 for x, y in zip(at, c)))
                    if c not in best or g < best[c]:
                        best[c] = g


# ── cells and world positions ───────────────────────────────────────────────────────────────────────────────────────

def cell_of(position, size):
    """The cell that holds a position: k with k·size ≤ x < (k + 1)·size, on each axis."""
    return tuple(floor(q(x) / q(size)) for x in position)


def centre_of(cell, size):
    return tuple((c + Fraction(1, 2)) * q(size) for c in cell)


def cells_in_circle(width, height, size, centre, radius):
    """The cells whose centre lies within the circle, its edge included; none for a negative radius, and every one for an infinite."""
    if radius < 0:
        return set()
    if radius == inf:
        return set(product(range(width), range(height)))
    cx, cy, r = q(centre[0]), q(centre[1]), q(radius)
    return {c for c in product(range(width), range(height))
            if sum((a - b) ** 2 for a, b in zip(centre_of(c, size), (cx, cy))) <= r * r}


class Influence:
    """An influence map as it is documented: rationals, each rounded once to an f32 where it is stored. `round32` does that."""

    def __init__(self, width, height, size, round32):
        self.width, self.height, self.size, self.round32 = width, height, size, round32
        self.values = dict.fromkeys(product(range(width), range(height)), Fraction(0))

    def store(self, cell, exact):
        self.values[cell] = q(self.round32(exact))

    def set(self, cell, value):
        if cell in self.values:
            self.values[cell] = q(value)

    def add(self, cell, delta):
        if cell in self.values:
            self.store(cell, self.values[cell] + q(delta))

    def stamp(self, centre, radius, value):
        for cell in cells_in_circle(self.width, self.height, self.size, centre, radius):
            self.add(cell, value)

    def decay(self, factor):
        for cell, v in self.values.items():
            self.store(cell, v * min(max(q(factor), Fraction(0)), Fraction(1)))

    def sample(self, position):
        return self.values.get(cell_of(position, self.size), Fraction(0))

    def judge(self, values, top, low):
        """The port's values row by row, and the greatest and the least it finds; 0 for both of a map without cells."""
        for (x, y), v in self.values.items():
            if q(values[y * self.width + x]) != v:
                raise Wrong(f"({x}, {y}) holds {values[y * self.width + x]!r}, where {float(v)!r} is right")
        for got, pick in ((top, max), (low, min)):
            if q(got) != pick(self.values.values(), default=0):
                raise Wrong(f"{pick.__name__}: {got!r}")
        return 0


def cluster(cell, size):
    """The test for the cells of the HPA* cluster that holds a cell."""
    home = tuple(c // size for c in cell)
    return lambda c: tuple(x // size for x in c) == home
