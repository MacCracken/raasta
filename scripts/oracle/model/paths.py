"""The port's path results, the search spread over frames, the batch of requests, and influence maps
(path.rs, incremental.rs, batch.rs, influence.rs)."""
from bisect import insort
from math import inf, isnan, sqrt

from .grid import AStar, cells_in_circle, legal_step, whole_along
from .rules import EPSILON, F32_MAX, M, PORT


def path_length(waypoints, rules=PORT):
    """The length of a path between f32 points of the plane or of space, as `PathResult` stores it."""
    return ([0.0] + lengths_along(waypoints, rules))[-1]


def lengths_along(waypoints, rules=PORT):
    """The length of the path up to each waypoint, as `PathVisualization` stores them: the sum runs on in f64."""
    e, total, out = rules.e, 0.0, [0.0][:len(waypoints)]
    for a, b in zip(waypoints, waypoints[1:]):
        square = 0.0
        for p, q in zip(a, b):
            d = e(q - p)
            square = e(square + e(d * d))
        total = e(total + e(sqrt(square)))
        out.append(M.f32(total))
    return out


class IncrementalGridPath:
    """`status` is "in progress", "found" or "not found". Both ends must be open when it is made.

    The grid may change between steps. A path that is no longer walkable when it is found is not given: the search starts again on
    the grid as it is. What the documentation has to say: the path is the least only if the grid did not change since the search
    began, or began again, and a cell opened behind the search may be missed."""

    def __init__(self, grid, start, goal):
        self.ends, self.search, self.before = (start, goal), AStar(grid, start, goal), 0
        self.size, self.status = (grid.width, grid.height), "in progress"

    @property
    def expanded(self):
        """The cells expanded so far, those of a search that was given up among them: what the steps have spent."""
        return self.before + self.search.expanded

    def step(self, grid, budget):
        if self.status != "in progress" or budget == 0:
            return self.status
        if (grid.width, grid.height) != self.size:
            self.status = "not found"
            return self.status
        while budget:
            if self.search.advance(grid) is not None:
                budget -= 1
                continue
            if not self.search.found:
                self.status = "not found"
            elif not grid.rules.path_checked or self._stands(grid):
                self.status = "found"
            elif not all(grid.walkable(*c) for c in self.ends):
                self.status = "not found"
            else:
                self.before = self.expanded
                self.search = AStar(grid, *self.ends)
                continue
            break
        return self.status

    def _stands(self, grid):
        path = self.search.path()
        return grid.walkable(*path[0]) and all(legal_step(grid, a, b) for a, b in zip(path, path[1:]))

    def path(self):
        return self.search.path() if self.status == "found" else None

    def to_path_result(self, grid):
        """(status, waypoints, length) as a `PathResult`: the middles of the path's cells on `grid`, which may be another one."""
        if self.status != "found":
            return {"in progress": "Pending", "not found": "NotFound"}[self.status], [], 0.0
        points = [grid.grid_to_world(c) for c in self.path()]
        return "Found", points, path_length(points, grid.rules)


class PathBatcher:
    """Requests are kept by (priority, how many came before): the lower priority first, and first come first served among equals. An
    id is a u32 and starts again at 0 after the last one, so it does not say who came first."""

    def __init__(self, max_active=4, rules=PORT, next_id=0):
        self.max_active, self.rules = max(max_active, 1), rules
        self.queued, self.active = [], []                       # (key, id, start, goal) and (key, id, query)
        self.next, self.came = next_id, 0

    def enqueue(self, start, goal, priority, grid):
        if not grid.walkable(*start) or not grid.walkable(*goal):
            return None
        name, self.next = self.next, (self.next + 1) % 2 ** 32
        insort(self.queued, ((priority, self.came), name, start, goal))
        self.came += 1
        return name

    def cancel(self, name):
        for line in (self.queued, self.active):
            for k, entry in enumerate(line):
                if entry[1] == name:
                    del line[k]
                    return True
        return False

    def clear(self):
        """Forgets every request. The ids go on."""
        self.queued, self.active = [], []

    def process(self, grid, budget):
        """[(id, path or None)] of the requests that this frame completes."""
        done = []
        self._promote(grid, done)
        if not self.active:
            return done
        share, k = max(budget // len(self.active), 1), 0
        while k < len(self.active) and budget:
            _, name, query = self.active[k]
            status = query.step(grid, share)
            budget -= share                                     # never below 0: they come to no more than the budget
            if status == "in progress":
                k += 1
                continue
            done.append((name, query.path()))
            if self.rules.in_turn:
                del self.active[k]
            else:                                               # 1.1.0 moves the last request into the gap
                self.active[k] = self.active[-1]
                self.active.pop()
        self._promote(grid, done)
        return done

    def _promote(self, grid, done):
        while len(self.active) < self.max_active and self.queued:
            key, name, start, goal = self.queued.pop(0)
            if not grid.walkable(*start) or not grid.walkable(*goal):
                done.append((name, None))
                continue
            entry = key, name, IncrementalGridPath(grid, start, goal)
            at = sum(k < key for k, *_ in self.active) if self.rules.in_turn else len(self.active)
            self.active.insert(at, entry)


class InfluenceMap:
    def __init__(self, width, height, cell_size, rules=PORT):
        """A cell size that is NaN or below f32's epsilon is the epsilon; an infinite one the largest f32, as a grid's. A map of more cells
        than can be counted has none."""
        size = EPSILON if isnan(cell_size) else max(cell_size, EPSILON)
        if width * height >= 2 ** 63:                           # 1.1.0: from 2⁶⁴ on, and below it there is no memory for them
            width = height = 0
        self.width, self.height, self.rules = width, height, rules
        self.cell_size = min(size, F32_MAX) if rules.f64 else size
        self.values = [0.0] * (width * height)

    def index(self, x, y):
        return y * self.width + x if 0 <= x < self.width and 0 <= y < self.height else None

    def get(self, x, y):
        i = self.index(x, y)
        return 0.0 if i is None else self.values[i]

    def set(self, x, y, value):
        if self.index(x, y) is not None:
            self.values[self.index(x, y)] = value

    def add(self, x, y, delta):
        self.set(x, y, M.f32(self.get(x, y) + delta))

    def sample(self, position):
        x, y = [-1 if isnan(x) or x < 0.0 else whole_along(x, self.cell_size, self.rules) for x in position]
        return self.get(int(x), int(y)) if self.index(x, y) is not None else 0.0

    def stamp_circle(self, centre, radius, value):
        for x, y in cells_in_circle(self.width, self.height, self.cell_size, centre, radius, self.rules):
            self.add(x, y, value)

    def decay(self, factor):
        if not isnan(factor):
            factor = min(max(factor, 0.0), 1.0)
            self.values = [M.f32(v * factor) for v in self.values]

    def clear(self):
        self.values = [0.0] * len(self.values)

    def max_value(self):
        """Rust's fold from −infinity: a NaN counts for nothing, and of two zeros the first stays."""
        top = -inf
        for v in self.values:
            top = v if v > top else top
        return top if self.values else 0.0

    def min_value(self):
        low = inf
        for v in self.values:
            low = v if v < low else low
        return low if self.values else 0.0
