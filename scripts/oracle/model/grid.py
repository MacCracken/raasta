"""The port's grids: storage, costs, places, and every search of grid.rs and query.rs, in the order the port takes them.

A cell is (x, y); its index is y·width + x. Searches keep g, h and f in f64. A heap entry is (f, index), the lower first (ADR 008).
Neighbours come as 1.1.0 lists them, a cost replaces another only when it is less, and so the first parent of equals stays.
Coordinates are i64 in every difference and product here, where 1.1.0's i32 could overflow."""
from heapq import heappop, heappush
from math import floor, fma, inf, isfinite, isinf, isnan, sqrt

from .rules import EPSILON, F32_MAX, M, PORT

CARDINAL = ((0, 1), (0, -1), (1, 0), (-1, 0))
DIAGONAL = ((1, 1), (1, -1), (-1, 1), (-1, -1))
I32_MIN, I32_MAX = -2 ** 31, 2 ** 31 - 1
LEG_ROOM = 1.0 + 2.0 ** -48         # what rounding can part a leg and a step by that cost the same: 32 roundings, ADR 006's hair


def to_i32(x):
    """Rust's cast: towards zero, saturating, and 0 for a NaN."""
    return 0 if isnan(x) else max(I32_MIN, min(I32_MAX, x if isinf(x) else int(x)))


def whole_along(x, size, rules=PORT):
    """The k with k·size ≤ x < (k + 1)·size, for f32 x and size, as a float; x is no NaN.

    The f64 quotient never falls short of a whole number that x/size reaches, but it can reach one that x/size falls short of. k·size − x
    is 0 or a whole number of 2⁻²⁵ths of the size, as both are f32s, so that takes a k past 2²⁸. There the sign of x − k·size decides,
    which one rounding keeps."""
    k = rules.e(x / size)
    if isinf(k):
        return k
    k = float(floor(k))
    if rules.whole_cells and abs(k) >= 2.0 ** 28:
        if fma(-k, size, x) < 0.0:
            k -= 1.0
    return k


def cell_along(x, size, rules=PORT):
    """The same as a cell's coordinate: held to the i32s, and None for a NaN."""
    if isnan(x):
        return None if rules.nan_refused else 0
    return to_i32(whole_along(x, size, rules))


def centre_along(k, size, rules=PORT):
    """The middle of cell k, not yet rounded to an f32."""
    e = rules.e
    return e(e(e(float(k)) + 0.5) * size)


def cells_in_circle(width, height, size, centre, radius, rules=PORT):
    """The cells whose centre lies within the circle, row by row. A centre that is not finite has none within any radius."""
    e, (cx, cy) = rules.e, centre
    if not (isfinite(cx) and isfinite(cy)) or isnan(radius) or radius < 0.0 and rules.radius_checked:
        return []
    spans = []
    for c, n in ((cx, width), (cy, height)):
        lo, hi = whole_along(e(c - radius), size, rules), whole_along(e(c + radius), size, rules)
        spans.append(range(int(min(max(lo, 0), n)), int(max(min(hi, n - 1), -1)) + 1))
    reach, out = e(radius * radius), []
    for y in spans[1]:
        dy = e(centre_along(y, size, rules) - cy)
        for x in spans[0]:
            dx = e(centre_along(x, size, rules) - cx)
            if e(e(dx * dx) + e(dy * dy)) <= reach:
                out.append((x, y))
    return out


class NavGrid:
    def __init__(self, width, height, cell_size=1.0, rules=PORT):
        self.width, self.height, self.cell_size, self.rules = width, height, cell_size, rules
        self.open, self.costs = [True] * (width * height), [1.0] * (width * height)
        self.allow_diagonal = True
        self.min_cost, self.min_cells, self.non_unit = 1.0, width * height, 0
        e = rules.e
        self.root2, self.diag = rules.root2, e(rules.root2 - 1.0)

    # ── cells ──

    def index(self, x, y):
        return y * self.width + x if 0 <= x < self.width and 0 <= y < self.height else None

    def cell(self, i):
        return i % self.width, i // self.width

    def walkable(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height and self.open[y * self.width + x]

    def set_walkable(self, x, y, on):
        i = self.index(x, y)
        if i is not None:
            self.open[i] = on

    def cost(self, x, y):
        i = self.index(x, y)
        return inf if i is None else self.costs[i]

    def set_cost(self, x, y, cost):
        i = self.index(x, y)
        if i is not None and not isnan(cost):
            self._write_cost(i, max(cost, EPSILON))
            self._weigh()

    def _write_cost(self, i, new):
        """Keeps min(1, least cost), how many cells hold it, and how many costs are not 1, without reading the map again. Once no cell holds
        the least cost, 0 cells do until `_weigh` finds the next one."""
        old = self.costs[i]
        if old == new:
            return
        self.costs[i] = new
        self.non_unit += (new != 1.0) - (old != 1.0)
        old, new = min(old, 1.0), min(new, 1.0)
        if new < self.min_cost:
            self.min_cost, self.min_cells = new, 1
            return
        if new == self.min_cost:
            self.min_cells += 1
        if old == self.min_cost:
            self.min_cells -= 1

    def _weigh(self):
        if self.min_cells == 0:
            self.min_cost, self.min_cells, self.non_unit = self.cost_stats()

    def cost_stats(self):
        least = min(1.0, min(self.costs, default=1.0))
        return least, sum(min(c, 1.0) == least for c in self.costs), sum(c != 1.0 for c in self.costs)

    def rect(self, x0, y0, x1, y1):
        """The cells of an inclusive rectangle that lie on the grid."""
        return [(x, y) for y in range(max(y0, 0), min(y1, self.height - 1) + 1)
                for x in range(max(x0, 0), min(x1, self.width - 1) + 1)]

    def fill_rect(self, x0, y0, x1, y1, on):
        for x, y in self.rect(x0, y0, x1, y1):
            self.set_walkable(x, y, on)

    def set_cost_rect(self, x0, y0, x1, y1, cost):
        """The map is read again once at the most: every cell of the rectangle gets the same cost, so none is the least again meanwhile."""
        for x, y in self.rect(x0, y0, x1, y1) if not isnan(cost) else ():
            self._write_cost(self.index(x, y), max(cost, EPSILON))
        self._weigh()

    def fill_circle(self, centre, radius, on):
        for x, y in cells_in_circle(self.width, self.height, self.cell_size, centre, radius, self.rules) if radius >= 0 else ():
            self.set_walkable(x, y, on)

    def world_to_grid(self, position):
        """The cell that holds a position, on the grid or off it; None when a coordinate is NaN."""
        at = tuple(cell_along(x, self.cell_size, self.rules) for x in position)
        return None if None in at else at

    def grid_to_world(self, cell):
        return tuple(M.f32(centre_along(k, self.cell_size, self.rules)) for k in cell)

    def nearest_walkable(self, pos):
        """The open cell at the least straight distance, the lower index of equals. Rings outwards, from the first that touches the
        grid to the farthest cell; past a hit at distance d, only the rings up to d can hold a nearer one."""
        if self.walkable(*pos):
            return pos
        if not self.rules.nearest:
            return self._nearest_1_1_0(pos)
        (x, y), w, h = pos, self.width, self.height
        if w == 0 or h == 0:
            return None
        r = max(1, -x, x - (w - 1), -y, y - (h - 1))
        last = max(abs(x), abs(x - (w - 1)), abs(y), abs(y - (h - 1)))
        best = None
        while r <= last and (best is None or r * r <= best[0]):
            row = range(max(x - r, 0), min(x + r, w - 1) + 1)
            column = range(max(y - r + 1, 0), min(y + r - 1, h - 1) + 1)
            for cx, cy in [(a, b) for b in (y - r, y + r) if 0 <= b < h for a in row] + \
                          [(a, b) for a in (x - r, x + r) if 0 <= a < w for b in column]:
                if self.open[cy * w + cx]:
                    found = (cx - x) ** 2 + (cy - y) ** 2, cy * w + cx
                    best = found if best is None else min(best, found)
            r += 1
        return None if best is None else self.cell(best[1])

    def _nearest_1_1_0(self, pos):
        x, y = pos
        for r in range(1, max(self.width, self.height) + 1):
            for c in [(x + a, y + b) for a in range(-r, r + 1) for b in (-r, r)] + \
                     [(x + a, y + b) for b in range(-r + 1, r) for a in (-r, r)]:
                if self.walkable(*c):
                    return c
        return None

    # ── distances ──

    def octile(self, a, b):
        e = self.rules.e
        dx, dy = sorted((e(float(abs(a[0] - b[0]))), e(float(abs(a[1] - b[1])))))
        return e(dy + e(self.diag * dx))

    def distance(self, a, b):
        """The length of the shortest way over open unit ground, by this grid's moves."""
        return self.octile(a, b) if self.allow_diagonal else self.rules.e(float(abs(a[0] - b[0]) + abs(a[1] - b[1])))

    def heuristic(self, a, b):
        return self.rules.e(self.distance(a, b) * self.min_cost)

    def straight(self, a, b):
        """What a Theta* leg over unit ground costs."""
        if not self.rules.straight_theta:
            return self.octile(a, b)
        dx, dy = float(abs(a[0] - b[0])), float(abs(a[1] - b[1]))
        return sqrt(dx * dx + dy * dy)

    def neighbours(self, x, y):
        """[(x, y, step length)]: no diagonal step passes a closed corner."""
        out = [(x + a, y + b, 1.0) for a, b in CARDINAL if self.walkable(x + a, y + b)]
        if self.allow_diagonal:
            out += [(x + a, y + b, self.root2) for a, b in DIAGONAL
                    if self.walkable(x + a, y + b) and self.walkable(x + a, y) and self.walkable(x, y + b)]
        return out

    # ── searches ──

    def _ends(self, start, goal):
        """The answer when no search is needed: None for a closed end, [start] when it is the goal; False otherwise."""
        if not self.walkable(*start) or not self.walkable(*goal):
            return None
        return [start] if start == goal else False

    def _walk(self, parent, i):
        path = [self.cell(i)]
        while parent[i] is not None:
            i = parent[i]
            path.append(self.cell(i))
        return path[::-1]

    def find_path(self, start, goal):
        return self.find_path_weighted(start, goal, 1.0)

    def find_path_weighted(self, start, goal, weight):
        """A weight below 1, or NaN, is 1; an infinite one is the largest f32, for infinity times an estimate of 0 is no number."""
        weight = max(1.0, weight) if weight == weight else 1.0
        if self.rules.f64:
            weight = min(weight, F32_MAX)
        ends = self._ends(start, goal)
        if ends is not False:
            return ends
        search = AStar(self, start, goal, weight)
        while search.advance() is not None:
            pass
        return search.path() if search.found else None

    def find_path_partial(self, start, goal):
        """One search for both answers: when it ends without the goal, it has expanded every cell that can be reached, and of those
        nearest the goal the first is where the path leads. 1.1.0 searches twice, and the second search repeats the first."""
        if not self.walkable(*start):
            return None
        if self.rules.goal_drawn_in:
            goal = self._drawn_in(goal)
        if start == goal:
            return [start]
        search = AStar(self, start, goal)
        best, nearest = self.index(*start), self.distance(start, goal)
        while (i := search.advance()) is not None:
            d = self.distance(self.cell(i), goal)
            if d < nearest:
                best, nearest = i, d
        return search.path() if search.found else self._walk(search.parent, best)

    def _drawn_in(self, goal):
        """A goal near the grid from which every cell is nearer than from `goal` by the same length, in exact arithmetic: so the cells close
        in the same order, and the same is the nearest. One off the grid on both axes comes nearer along both at once, and then along the
        one that is left while no cell is farther off along the other."""
        (x, y), w, h = goal, self.width, self.height
        off_x, off_y = max(-x, x - (w - 1), 0), max(-y, y - (h - 1), 0)
        both = min(off_x, off_y)
        by_x, by_y = both + max(off_x - both - (h - 1), 0), both + max(off_y - both - (w - 1), 0)
        return x + (by_x if x < 0 else -by_x), y + (by_y if y < 0 else -by_y)

    def find_path_jps(self, start, goal):
        if not self.allow_diagonal or self.non_unit > 0:
            return self.find_path(start, goal)
        ends = self._ends(start, goal)
        if ends is not False:
            return ends
        e = self.rules.e
        n, s, target = self.width * self.height, self.index(*start), self.index(*goal)
        g, parent, closed = [inf] * n, [None] * n, [False] * n
        g[s], heap = 0.0, [(self.octile(start, goal), s)]
        while heap:
            _, i = heappop(heap)
            if i == target:
                return self._fill_jumps(self._walk(parent, i))
            if closed[i]:
                continue
            closed[i] = True
            at = self.cell(i)
            if parent[i] is None:
                ways = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))
            else:
                ways = self._pruned(*at, *(_sign(a - b) for a, b in zip(at, self.cell(parent[i]))))
            for dx, dy in ways:
                to = self._jump(*at, dx, dy, goal)
                if to is None:
                    continue
                j = self.index(*to)
                if closed[j]:
                    continue
                there = e(g[i] + self.octile(at, to))
                if there < g[j]:
                    g[j], parent[j] = there, i
                    heappush(heap, (e(there + self.octile(to, goal)), j))
        return None

    def _jump(self, x, y, dx, dy, goal):
        if dx == 0 or dy == 0:
            return self._jump_straight(x, y, dx, dy, goal)
        while self.walkable(x + dx, y) and self.walkable(x, y + dy) and self.walkable(x + dx, y + dy):
            x, y = x + dx, y + dy
            if (x, y) == goal or self._jump_straight(x, y, dx, 0, goal) or self._jump_straight(x, y, 0, dy, goal):
                return x, y
        return None

    def _jump_straight(self, x, y, dx, dy, goal):
        """A cell where a side cell is open and the one before it closed can alone lead there at the least cost."""
        while self.walkable(x + dx, y + dy):
            x, y = x + dx, y + dy
            if (x, y) == goal:
                return x, y
            for sx, sy in ((dy, dx), (-dy, -dx)):
                if self.walkable(x + sx, y + sy) and not self.walkable(x + sx - dx, y + sy - dy):
                    return x, y
        return None

    def _pruned(self, x, y, dx, dy):
        if dx and dy:
            return (dx, 0), (0, dy), (dx, dy)
        out = [(dx, dy)]
        for s in (1, -1):
            sx, sy = (0, s) if dx else (s, 0)
            if self.walkable(x + sx, y + sy) and not self.walkable(x + sx - dx, y + sy - dy):
                out += [(sx, sy), (sx + dx, sy + dy)]
        return out

    @staticmethod
    def _fill_jumps(points):
        path = points[:1]
        for a, b in zip(points, points[1:]):
            step = _sign(b[0] - a[0]), _sign(b[1] - a[1])
            while a != b:
                a = a[0] + step[0], a[1] + step[1]
                path.append(a)
        return path

    def has_line_of_sight(self, a, b):
        """Whether the segment between two centres passes open cells only, and at a corner it meets both cells beside it are open.
        In whole numbers."""
        if not self.walkable(*a) or not self.walkable(*b):
            return False
        (x, y), dx, dy = a, b[0] - a[0], b[1] - a[1]
        nx, ny, sx, sy = abs(dx), abs(dy), _sign(dx), _sign(dy)
        ix = iy = 0
        while ix < nx or iy < ny:
            turn = (1 + 2 * ix) * ny - (1 + 2 * iy) * nx
            if turn == 0 and not (self.walkable(x + sx, y) and self.walkable(x, y + sy)):
                return False
            if turn <= 0:
                x, ix = x + sx, ix + 1
            if turn >= 0:
                y, iy = y + sy, iy + 1
            if not self.walkable(x, y):
                return False
        return True

    def _line_cost(self, a, b):
        """What a Theta* leg costs. On unit ground its length. Otherwise each cell it runs through charges its cost for the length
        inside it, and the half cell at the start is charged at the end's cost, as a step charges the cell it enters: a leg to the
        next cell costs what the step does. Lengths are kept as whole numbers of 1/whole of the leg until the end."""
        if self.non_unit == 0:
            return self.straight(a, b)
        if not self.rules.leg_by_cells:
            return self._line_cost_bresenham(a, b)
        (x, y), nx, ny = a, abs(b[0] - a[0]), abs(b[1] - a[1])
        sx, sy, across, up = _sign(b[0] - x), _sign(b[1] - y), max(ny, 1), max(nx, 1)
        whole, ix, iy, at, first, total = 2 * nx * ny if nx and ny else 2 * (nx + ny), 0, 0, 0, None, 0.0
        while ix < nx or iy < ny:
            right, over = (1 + 2 * ix) * across, (1 + 2 * iy) * up
            cut = right if iy == ny else over if ix == nx else min(right, over)
            if first is None:
                first = cut
            else:
                total += float(cut - at) * self.costs[y * self.width + x]
            at = cut
            if cut == right and ix < nx:
                x, ix = x + sx, ix + 1
            if cut == over and iy < ny:
                y, iy = y + sy, iy + 1
        total += float(whole - at + first) * self.costs[y * self.width + x]
        return self.straight(a, b) * (total / float(whole))

    def _line_cost_bresenham(self, a, b):
        """1.1.0's: the steps of Bresenham's line, whatever cells the leg cuts beside them."""
        e, (x, y) = self.rules.e, a
        dx, dy = abs(b[0] - x), abs(b[1] - y)
        sx, sy = 1 if x < b[0] else -1, 1 if y < b[1] else -1
        total, err = 0.0, dx - dy
        while (x, y) != b:
            twice, step = 2 * err, 1.0
            if twice > -dy:
                err, x = err - dy, x + sx
            if twice < dx:
                err, y = err + dx, y + sy
                if twice > -dy:
                    step = self.root2
            total = e(total + e(step * self.costs[y * self.width + x]))
        return self.straight(a, b) / self.octile(a, b) * total if self.rules.straight_theta else total

    def find_path_theta(self, start, goal):
        ends = self._ends(start, goal)
        if ends is not False:
            return ends
        e, scale, room = self.rules.e, self.min_cost, LEG_ROOM if self.rules.leg_margin else 1.0
        n, s, target = self.width * self.height, self.index(*start), self.index(*goal)
        g, parent, closed = [inf] * n, [None] * n, [False] * n
        g[s], heap = 0.0, [(e(self.straight(start, goal) * scale), s)]
        while heap:
            _, i = heappop(heap)
            if i == target:
                return self._walk(parent, i)
            if closed[i]:
                continue
            closed[i] = True
            at, up = self.cell(i), parent[i]
            for x, y, step in self.neighbours(*at):
                j = y * self.width + x
                if closed[j]:
                    continue
                there, by = e(g[i] + e(step * self.costs[j])), i
                if up is not None and self.has_line_of_sight(self.cell(up), (x, y)):
                    leg = e(g[up] + self._line_cost(self.cell(up), (x, y)))
                    if self.non_unit == 0 or leg <= there * room:
                        there, by = leg, up
                if there < g[j]:
                    g[j], parent[j] = there, by
                    heappush(heap, (e(there + e(self.straight((x, y), goal) * scale)), j))
        return None

    def find_path_lazy_theta(self, start, goal):
        ends = self._ends(start, goal)
        if ends is not False:
            return ends
        e, scale, room = self.rules.e, self.min_cost, LEG_ROOM if self.rules.leg_margin else 1.0
        n, s, target = self.width * self.height, self.index(*start), self.index(*goal)
        g, parent, closed = [inf] * n, [None] * n, [False] * n
        g[s], heap = 0.0, [(e(self.straight(start, goal) * scale), s)]
        while heap:
            _, i = heappop(heap)
            if closed[i]:
                continue
            at = self.cell(i)
            near = self.neighbours(*at)
            if parent[i] is not None and not self.has_line_of_sight(self.cell(parent[i]), at):
                least, by = inf, None                           # sight was assumed: go back to the best closed neighbour
                for x, y, step in near:
                    j = y * self.width + x
                    if closed[j]:
                        there = e(g[j] + e(step * self.costs[i]))
                        if there < least:
                            least, by = there, j
                if by is not None:
                    g[i], parent[i] = least, by
            if i == target:
                return self._walk(parent, i)
            closed[i] = True
            up = parent[i]
            for x, y, step in near:
                j = y * self.width + x
                if closed[j]:
                    continue
                there, by = e(g[i] + e(step * self.costs[j])), i
                if up is not None:
                    leg = e(g[up] + self._line_cost(self.cell(up), (x, y)))
                    if self.non_unit == 0 or leg <= there * room:
                        there, by = leg, up
                if there < g[j]:
                    g[j], parent[j] = there, by
                    heappush(heap, (e(there + e(self.straight((x, y), goal) * scale)), j))
        return None

    def find_path_fringe(self, start, goal):
        ends = self._ends(start, goal)
        if ends is not False:
            return ends
        e = self.rules.e
        n, s, target = self.width * self.height, self.index(*start), self.index(*goal)
        g, parent = [inf] * n, [None] * n
        g[s], limit, now, later = 0.0, self.heuristic(start, goal), [(s, 0.0)], []
        self.passes = self.visits = 0                           # measured by the sweep; the port keeps neither
        while True:
            following, self.passes = inf, self.passes + 1
            while now:
                i, queued = now.pop()
                self.visits += 1
                if queued != g[i]:
                    continue
                f = e(g[i] + self.heuristic(self.cell(i), goal))
                if f > limit:
                    later.append((i, g[i]))
                    following = min(following, f)
                    continue
                if i == target:
                    return self._walk(parent, i)
                for x, y, step in self.neighbours(*self.cell(i)):
                    j = y * self.width + x
                    there = e(g[i] + e(step * self.costs[j]))
                    if there < g[j]:
                        g[j], parent[j] = there, i
                        now.append((j, there))
            if not later:
                return None
            limit, now, later = following, later, now

    def find_path_bidirectional(self, start, goal):
        ends = self._ends(start, goal)
        if ends is not False:
            return ends
        e, n = self.rules.e, self.width * self.height
        roots, aims = (self.index(*start), self.index(*goal)), (goal, start)
        g, parent, closed = [[inf] * n, [inf] * n], [[None] * n, [None] * n], [[False] * n, [False] * n]
        h = self.heuristic(start, goal)
        heaps = [(h, roots[0])], [(h, roots[1])]
        g[0][roots[0]] = g[1][roots[1]] = 0.0
        best, meeting, side = inf, None, 0
        while True:
            for k in (0, 1):
                while heaps[k] and closed[k][heaps[k][0][1]]:
                    heappop(heaps[k])
            if not heaps[0] or not heaps[1] or heaps[0][0][0] >= best or heaps[1][0][0] >= best:
                break
            _, i = heappop(heaps[side])
            closed[side][i] = True
            for x, y, step in self.neighbours(*self.cell(i)):
                j = y * self.width + x
                if closed[side][j]:
                    continue
                entered = self.costs[i if side else j]          # the backward step i ← j enters i
                there = e(g[side][i] + e(step * entered))
                if there < g[side][j]:
                    parent[side][j], g[side][j] = i, there
                    heappush(heaps[side], (e(there + self.heuristic((x, y), aims[side])), j))
                total = e(g[0][j] + g[1][j])
                if total < best:
                    best, meeting = total, j
            side = 1 - side
        if meeting is None:
            return None
        return self._walk(parent[0], meeting) + self._walk(parent[1], meeting)[::-1][1:]

    def flow_field(self, goal):
        e, n = self.rules.e, self.width * self.height
        ways = [(0, 0)] * n
        if not self.walkable(*goal):
            return ways
        target = self.index(*goal)
        far, closed, heap = [inf] * n, [False] * n, [(0.0, target)]
        far[target] = 0.0
        while heap:
            _, i = heappop(heap)
            if closed[i]:
                continue
            closed[i] = True
            cx, cy = self.cell(i)
            for x, y, step in self.neighbours(cx, cy):
                j = y * self.width + x
                if closed[j]:
                    continue
                there = e(far[i] + e(step * self.costs[i]))     # the walk from j enters i
                if there < far[j]:
                    far[j], ways[j] = there, (cx - x, cy - y)
                    heappush(heap, (there, j))
        return ways

    def connected_components(self):
        """An id for each open cell, in order of its first cell; None (1.1.0's u32::MAX) for a closed one. Equal ids are cells that
        reach each other; nothing walks into a cell of infinite cost, so it is alone."""
        alone = [self.rules.own_ids and isinf(c) for c in self.costs]
        ids, count = [None] * (self.width * self.height), 0
        for s in range(len(ids)):
            if not self.open[s] or ids[s] is not None:
                continue
            ids[s], queue = count, [s]
            for i in queue:                                     # the list grows as it is read: first in, first out
                for x, y, _ in () if alone[i] else self.neighbours(*self.cell(i)):
                    j = y * self.width + x
                    if ids[j] is None and not alone[j]:
                        ids[j] = count
                        queue.append(j)
            count += 1
        return ids


class AStar:
    """A*, one expansion at a time: what find_path, GridPathQuery and IncrementalGridPath share. `weight` times the estimate."""

    def __init__(self, grid, start, goal, weight=1.0):
        n = grid.width * grid.height
        self.grid, self.goal, self.weight = grid, goal, weight
        self.target = grid.index(*goal)
        self.g, self.parent, self.closed = [inf] * n, [None] * n, [False] * n
        s = grid.index(*start)
        self.g[s], self.found, self.expanded = 0.0, False, 0
        self.heap = [(grid.rules.e(weight * grid.heuristic(start, goal)), s)]

    def advance(self, grid=None):
        """Expands the next cell and returns its index; None when the goal is reached or nothing is left."""
        grid = grid or self.grid
        e, g = grid.rules.e, self.g
        while self.heap:
            _, i = heappop(self.heap)
            if i == self.target:
                self.found = True
                return None
            if self.closed[i]:
                continue
            self.closed[i], self.expanded = True, self.expanded + 1
            for x, y, step in grid.neighbours(*grid.cell(i)):
                j = y * grid.width + x
                if self.closed[j]:
                    continue
                there = e(g[i] + e(step * grid.costs[j]))
                if there < g[j]:
                    self.parent[j], g[j] = i, there
                    heappush(self.heap, (e(there + e(self.weight * grid.heuristic((x, y), self.goal))), j))
            return i
        return None

    def path(self):
        return self.grid._walk(self.parent, self.target)


class RectSearch:
    """Dijkstra, or A* to a target, over the cells of an inclusive rectangle; `reverse` finds the costs of walking *to* the source.
    An index here counts the rectangle's own cells."""

    def __init__(self, grid, source, target, low, high, reverse=False):
        e = grid.rules.e
        self.low = max(low[0], 0), max(low[1], 0)
        high = min(high[0], grid.width - 1), min(high[1], grid.height - 1)
        self.w, self.h = (max(b - a + 1, 0) for a, b in zip(self.low, high))
        self.reverse, self.source, self.reached = reverse, self._local(source), False
        n = self.w * self.h
        self.g, self.parent, closed = [inf] * n, [None] * n, [False] * n
        if self.source is None or not grid.walkable(*source):
            return
        goal = None if target is None else self._local(target)
        if target is not None and (goal is None or not grid.walkable(*target)):
            return

        def h(p):
            return 0.0 if target is None else grid.heuristic(p, target)
        self.g[self.source], heap = 0.0, [(h(source), self.source)]
        while heap:
            _, i = heappop(heap)
            if target is not None and i == goal:
                self.reached = True
                return
            if closed[i]:
                continue
            closed[i] = True
            at = self._cell(i)
            here = grid.cost(*at)
            for x, y, step in grid.neighbours(*at):
                j = self._local((x, y))
                if j is None or closed[j]:
                    continue
                there = e(self.g[i] + e(step * (here if reverse else grid.cost(x, y))))
                if there < self.g[j]:
                    self.g[j], self.parent[j] = there, i
                    heappush(heap, (e(there + h((x, y))), j))
        self.reached = target is None

    def _local(self, p):
        x, y = p[0] - self.low[0], p[1] - self.low[1]
        return y * self.w + x if 0 <= x < self.w and 0 <= y < self.h else None

    def _cell(self, i):
        return self.low[0] + i % self.w, self.low[1] + i // self.w

    def cost_to(self, p):
        i = self._local(p)
        return None if i is None or isinf(self.g[i]) else self.g[i]

    def path_to(self, p):
        """From the source to p, or from p to the source when the search ran in reverse."""
        if self.cost_to(p) is None:
            return None
        i, path = self._local(p), []
        while i is not None:
            path.append(self._cell(i))
            i = self.parent[i]
        return path if self.reverse else path[::-1]


def legal_step(grid, a, b):
    """One step the grid allows now. A cell of infinite cost is not entered."""
    return any((x, y) == b for x, y, _ in grid.neighbours(*a)) and not (grid.rules.hpa_walls and isinf(grid.cost(*b)))


def _sign(v):
    return (v > 0) - (v < 0)
