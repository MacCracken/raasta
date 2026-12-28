"""The port's D* Lite (dstar.rs): costs from every cell to the goal, repaired when cells change. A heap entry is (k1, k2, index).

It relies on every step adding to the cost. Where a finite sum does not exceed g, cells can hold each other's costs up with no way to the
goal, and no comparison of g finds one (E14). The search notices that when it looks at the step, gives up, and from then on every answer is
the grid's A*'s. It gives up at the cap on expansions too, which takes a way that costs more than SHORT allows for."""
from heapq import heapify, heappop, heappush
from math import inf, isinf

MARGIN = 1.0 + 1e-9                                             # far above what n roundings of a key can move (G1)
# On ground of one cost the key of a cell ties with that of the cell it hangs on, wherever the way there leads towards the start, and has
# to come after it. Rounding turns that about, and then cells that lose their way to the goal hold each other's costs up, and are settled
# over and over. An estimate that is this much shorter parts the two by 2⁻¹² of the step at the least. A cost is rounded by 2⁻⁵³ of itself at the
# most, so no order is turned until a way costs 2⁴¹ times the cheapest step, some 2·10¹². What the start has moved is added to both keys, and
# can only make them equal; then g decides, and rightly.
SHORT = 1.0 - 2.0 ** -12


class DStarLite:
    def __init__(self, grid, start, goal):
        """Both ends must lie on the grid; closed ones are allowed."""
        self.rules, self.width, self.height = grid.rules, grid.width, grid.height
        self.start, self.goal, self.diagonal = grid.index(*start), grid.index(*goal), grid.allow_diagonal
        n = grid.width * grid.height
        self.g, self.rhs, self.km, self.scale = [inf] * n, [inf] * n, 0.0, grid.min_cost
        self.grid, self.capped = grid, False
        self.times = {}                                         # how often the last search settled a cell, by index: once or twice
        self.absorbed = False                                   # it has given up, and the grid's A* answers
        self.rhs[self.goal] = 0.0
        self.heap = [self._entry(self.goal)]

    def _entry(self, i):
        e = self.rules.e
        k2 = min(self.g[i], self.rhs[i])
        return e(e(k2 + self._left(self.grid.cell(i))) + self.km), k2, i

    def _left(self, cell):
        """What is left to walk at the least between the start and `cell`, and a hair less."""
        e, grid = self.rules.e, self.grid
        h = e(grid.octile(grid.cell(self.start), cell) * self.scale)
        return e(h * SHORT) if self.rules.dstar_short else h

    def _agree(self, i):
        g, rhs = self.g[i], self.rhs[i]
        return g == rhs or not self.rules.dstar_exact and abs(g - rhs) <= 2.0 ** -23

    def _as_made(self, ask):
        """What `ask` finds on the grid with the steps that were allowed when the search was made."""
        grid = self.grid
        now, grid.allow_diagonal = grid.allow_diagonal, self.diagonal
        out = ask()
        grid.allow_diagonal = now
        return out

    def _neighbours(self, i):
        grid = self.grid
        return self._as_made(lambda: [(grid.index(x, y), step) for x, y, step in grid.neighbours(*grid.cell(i))])

    def _through(self, i):
        """[(neighbour, cost of the way to the goal through it)]."""
        e = self.rules.e
        return [(j, e(e(step * self.grid.costs[j]) + self.g[j])) for j, step in self._neighbours(i)]

    def _by_grid(self):
        return self._as_made(lambda: self.grid.find_path(self.grid.cell(self.start), self.grid.cell(self.goal)))

    def _update(self, i):
        if i != self.goal:
            ways = self._through(i) if self.grid.open[i] else []
            if any(c == self.g[j] and not isinf(c) for j, c in ways):
                self.absorbed = self.rules.dstar_absorbed
            self.rhs[i] = min((c for _, c in ways), default=inf)
        if not self._agree(i):
            heappush(self.heap, self._entry(i))

    def _tidy(self):
        """Makes the queue anew once it has many more entries than there are cells, with one for each that is not settled. An early stop never
        comes to those that lie past the start, and each change of a cell there adds some. Between two changes a cell brings a few at the most."""
        n = len(self.g)
        if self.rules.dstar_tidy and len(self.heap) > 2 * n + 64:
            self.heap = [self._entry(i) for i in range(n) if not self._agree(i)]
            heapify(self.heap)

    def update_cell(self, cell):
        """The cell's cost or walkability has changed. Call it for each changed cell, then compute."""
        i = self.grid.index(*cell)
        if i is not None and not self.absorbed:
            self._tidy()
            self._update(i)
            for j, _ in self._neighbours(i):
                self._update(j)

    def set_start(self, cell):
        i = self.grid.index(*cell)
        if i is not None:
            self.km = self.rules.e(self.km + self._left(cell))
            self.start = i

    def _arrived(self):
        """The start is settled, and every entry of the queue, which has some, comes after its own."""
        k1, k2, _ = self._entry(self.start)
        if self.rules.dstar_margin:
            before = self.heap[0][0] <= k1 * MARGIN
        else:
            before = self.heap[0][:2] < (k1, k2)
        return not before and self.rhs[self.start] == self.g[self.start]

    def compute_path(self, lazy=False):
        """`lazy`: stop once the start is settled, which is enough for one step."""
        if self.absorbed:
            return
        if self.grid.min_cost < self.scale:                     # cheaper ground has appeared: every key is made again
            self.scale = self.grid.min_cost
            self.heap = [self._entry(i) for *_, i in self.heap if not self._agree(i)]
            heapify(self.heap)
        elif self.rules.dstar_rise and not (self.heap and self._arrived()):
            self.scale = self.grid.min_cost                     # it may have risen: old keys are too low then, and are put right as they come up
        left, self.times = 4 * len(self.g) + 64, {}
        while self.heap and not self.absorbed:
            if lazy and self._arrived():
                break
            *key, i = heappop(self.heap)
            fresh = self._entry(i)
            if tuple(key) < fresh[:2]:
                heappush(self.heap, fresh)
                continue
            if self._agree(i):
                continue
            left, self.times[i] = left - 1, self.times.get(i, 0) + 1
            if left < 0:
                self.capped = True
                self.absorbed = self.rules.dstar_absorbed
                break
            if self.g[i] > self.rhs[i]:
                self.g[i] = self.rhs[i]
            else:
                self.g[i] = inf
                self._update(i)
            for j, _ in self._neighbours(i):
                self._update(j)

    def next_step(self):
        """The cell to walk to from the start; None when there is no path."""
        if self.absorbed:
            path = self._by_grid()
            return path and path[min(1, len(path) - 1)]
        if self.g[self.start] == inf or not self.grid.open[self.goal]:
            return None
        if self.start == self.goal:
            return self.grid.cell(self.goal)
        return self._best(self._through(self.start))

    def _best(self, ways):
        best, least = None, inf
        for j, c in ways:
            if c < least:
                best, least = j, c
        return None if best is None else self.grid.cell(best)

    def path(self):
        if self.absorbed:
            return self._by_grid()
        if self.g[self.start] == inf or not self.grid.open[self.goal]:
            return None
        at, path, seen = self.start, [], set()
        for _ in range(len(self.g)):
            path.append(self.grid.cell(at))
            if at == self.goal:
                return path
            seen.add(at)
            to = self._best([(j, c) for j, c in self._through(at) if j not in seen])
            if to is None:
                return None
            at = self.grid.index(*to)
        return None
