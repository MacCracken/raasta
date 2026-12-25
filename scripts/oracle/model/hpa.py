"""The port's HPA* (hpa.rs): clusters, the entrances between them, the graph over the entrances, and the walk it is refined to.

A cluster is (column, row). Nodes are numbered in the order of the entrances, two to an entrance. The clusters and the graph belong to a
grid of their own sides: over any other neither is asked."""
from heapq import heappop, heappush
from math import inf, isinf

from .grid import RectSearch, legal_step

U32, I32 = 2 ** 32 - 1, 2 ** 31 - 1


class GridClusters:
    def __init__(self, grid, size):
        self.size, self.entrances = size, []                    # [([(cell in a, cell in b)], cluster a, cluster b)]
        self.wide = -(-grid.width // size) if size and grid.width and grid.height else 0
        self.high = -(-grid.height // size) if self.wide else 0
        for cy in range(self.high):
            for cx in range(self.wide - 1):
                x = (cx + 1) * size - 1
                self._scan(grid, [((x, y), (x + 1, y)) for y in range(cy * size, min((cy + 1) * size, grid.height))], (cx, cy), (cx + 1, cy))
        for cx in range(self.wide):
            for cy in range(self.high - 1):
                y = (cy + 1) * size - 1
                self._scan(grid, [((x, y), (x, y + 1)) for x in range(cx * size, min((cx + 1) * size, grid.width))], (cx, cy), (cx, cy + 1))

    def _scan(self, grid, pairs, a, b):
        """An entrance is a longest run of pairs both open, and both of finite cost."""
        run = []
        for pair in pairs:
            if all(grid.walkable(*c) and not (grid.rules.hpa_walls and isinf(grid.cost(*c))) for c in pair):
                run.append(pair)
            elif run:
                self.entrances.append((run, a, b))
                run = []
        if run:
            self.entrances.append((run, a, b))

    def cluster_of(self, cell):
        """(0, 0) when there are no clusters because their size is 0. A cell off the grid counts as a u32, as in 1.1.0."""
        return tuple((c & U32) // self.size if self.size else 0 for c in cell)

    def bounds(self, cluster):
        return tuple(c * self.size for c in cluster), tuple((c + 1) * self.size - 1 for c in cluster)

    def cluster_bounds(self, cluster, grid):
        """Its first and its last cell on the grid. For a cluster past the grid the first lies beyond the last."""
        low, high = self.bounds(cluster)
        return tuple(min(c, I32) for c in low), tuple(min(max(c, 0), I32, min(n, I32) - 1) for c, n in zip(high, (grid.width, grid.height)))


class AbstractGraph:
    def __init__(self, grid, clusters):
        self.rules, self.at, self.home = grid.rules, [], []
        self.edges, self.paths = [], {}                         # edges[a] = [(b, cost)]; paths[a, b] = the cells from a to b
        self.members = {}
        e = grid.rules.e
        for pairs, a, b in clusters.entrances:
            cells = pairs[self._crossing(grid, pairs)]
            i = len(self.at)
            self.at += cells
            self.home += [a, b]
            self.members.setdefault(a, []).append(i)
            self.members.setdefault(b, []).append(i + 1)
            self.edges += [[(i + 1, e(1.0 * grid.cost(*cells[1])))], [(i, e(1.0 * grid.cost(*cells[0])))]]
        both = grid.rules.hpa_both_ways and grid.non_unit > 0
        for cy in range(clusters.high):
            for cx in range(clusters.wide):
                nodes = self.members.get((cx, cy), ())
                for k, a in enumerate(nodes):
                    others = [b for b in nodes if b != a] if both else nodes[k + 1:]
                    if not others:
                        continue
                    search = RectSearch(grid, self.at[a], None, *clusters.bounds((cx, cy)))
                    for b in others:
                        path = search.path_to(self.at[b])
                        if path is None:
                            continue
                        self.edges[a].append((b, search.cost_to(self.at[b])))
                        self.paths[a, b] = path
                        if not both:
                            self.edges[b].append((a, _cost(grid, path[::-1])))
                            self.paths[b, a] = path[::-1]

    def node_count(self):
        return len(self.at)

    def edge_count(self):
        return sum(map(len, self.edges))

    def node_position(self, i):
        return self.at[i] if i < len(self.at) else (-1, -1)

    def node_cluster(self, i):
        return self.home[i] if i < len(self.home) else (U32, U32)

    @staticmethod
    def _crossing(grid, pairs):
        """The pair that costs least to cross both ways; of equals the one nearest the middle, then the lower."""
        middle = len(pairs) // 2
        if not grid.rules.hpa_cheapest:
            return middle
        return min(range(len(pairs)), key=lambda k: (sum(grid.cost(*c) for c in pairs[k]), abs(k - middle), k))

    def find_path(self, grid, clusters, start, goal):
        """None when no path exists. The route is good, not least; within one cluster it is the least that stays inside. The graph can miss
        a way that exists: past a border's infinite cell by a diagonal, or where a cell chosen at the build has closed, or one was opened since.
        The grid's A* is asked then, so that the answer never does."""
        if not clusters.wide:
            return None
        ends = grid._ends(start, goal)
        if ends is not False:
            return ends
        home, away = clusters.cluster_of(start), clusters.cluster_of(goal)
        if home == away:
            inside = RectSearch(grid, start, goal, *clusters.bounds(home))
            if inside.reached:
                return inside.path_to(goal)
        first = RectSearch(grid, start, None, *clusters.bounds(home))
        last = RectSearch(grid, goal, None, *clusters.bounds(away), reverse=True)
        route = self._route(grid, start, goal, first, last, self.members.get(home, ()), self.members.get(away, ()))
        if route is None:
            return grid.find_path(start, goal) if grid.rules.hpa_none_checked else None
        return self._refine(grid, clusters, route, start, goal, first, last)

    def _route(self, grid, start, goal, first, last, near, far):
        """The nodes from start to goal, both left out, by A* over the graph."""
        e, n = self.rules.e, len(self.at)
        out = [(b, first.cost_to(self.at[b])) for b in near if first.cost_to(self.at[b]) is not None]
        into = {a: last.cost_to(self.at[a]) for a in far if last.cost_to(self.at[a]) is not None}
        g, parent, closed = [inf] * (n + 2), [None] * (n + 2), [False] * (n + 2)

        def h(i):
            p = goal if i == n + 1 else self.at[i]
            return grid.heuristic(p, goal) if self.rules.hpa_scaled else grid.octile(p, goal)
        g[n], heap = 0.0, [(0.0, n)]
        while heap:
            _, i = heappop(heap)
            if i == n + 1:
                route = []
                while (i := parent[i]) != n:
                    route.append(i)
                return route[::-1]
            if closed[i]:
                continue
            closed[i] = True
            for j, cost in out if i == n else self.edges[i] + ([(n + 1, into[i])] if i in into else []):
                there = e(g[i] + cost)
                if not closed[j] and there < g[j]:
                    g[j], parent[j] = there, i
                    heappush(heap, (e(there + h(j)), j))
        return None

    def _refine(self, grid, clusters, route, start, goal, first, last):
        """Every cached piece is checked against the grid as it is now, and searched again when it no longer holds. The cell it starts at
        is open, unlike in 1.1.0 unasked: the step there was checked. A crossing is a straight step. It fails only when its far cell cannot be
        entered, so 1.1.0's search for another way to that cell finds none, and is left out."""
        path = first.path_to(self.at[route[0]])
        for a, b in zip(route, route[1:]):
            piece = self.paths.get((a, b))
            if piece is not None:
                if not all(legal_step(grid, p, q) for p, q in zip(piece, piece[1:])):
                    inside = RectSearch(grid, self.at[a], self.at[b], *clusters.bounds(self.home[a]))
                    piece = inside.path_to(self.at[b]) if inside.reached else grid.find_path(self.at[a], self.at[b])
            elif legal_step(grid, self.at[a], self.at[b]):
                piece = [self.at[a], self.at[b]]
            if piece is None:
                return grid.find_path(start, goal)
            path += piece[1:]
        return path + last.path_to(self.at[route[-1]])[1:]


def _cost(grid, path):
    e, total = grid.rules.e, 0.0
    for a, b in zip(path, path[1:]):
        total = e(total + e(grid.octile(a, b) * grid.cost(*b)))
    return total
