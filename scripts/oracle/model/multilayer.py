"""The port's layered navmesh: multilayer.rs. Layers lie over each other in one plane, and connections lead from one to another.

A polygon is (layer, id), and ties in the heap go by that. A connection costs what it says, whatever lies between."""
from math import inf, isnan

from .mesh import cheapest
from .plane import as_middle, between, finite
from .rules import EPSILON, PORT


class MultiLayerNavMesh:
    def __init__(self, rules=PORT):
        self.layers, self.connections, self.rules = {}, [], rules

    def add_layer(self, id, mesh):
        self.layers[id] = mesh

    def remove_layer(self, id):
        """The layer, and the connections to it and from it."""
        if self.layers.pop(id, None) is None:
            return False
        self.connections = [c for c in self.connections if id not in (c[0][0], c[1][0])]
        return True

    def add_connection(self, a, b, cost, both):
        """From a polygon (layer, id) to another. False when the cost is NaN."""
        if isnan(cost) and self.rules.cost_checked:
            return False
        self.connections.append((a, b, cost, both))
        return True

    def _known(self, u):
        """Whether a path can go over a polygon: it is there, by its id, and all its corners are somewhere. What a connection costs does not
        depend on where the polygon is, and so would not keep a path from one that is nowhere."""
        poly = self.layers[u[0]].get(u[1]) if u[0] in self.layers else None
        return poly is not None and (not self.rules.finite_only or bool(poly.vertices) and finite(*poly.vertices))

    def _weight(self, u):
        w = self.layers[u[0]]._weight(u[1], None)
        return w if self.rules.cost_checked else max(0.0, w)    # Rust's max takes a NaN for 0

    def find_path(self, start_layer, start, goal_layer, goal):
        """The cheapest path of (layer, polygon). When both points are on one layer its mesh is searched by itself first, and the others
        only when that has no path, whatever it costs."""
        if start_layer == goal_layer:
            path = start_layer in self.layers and self.layers[start_layer].find_path(start, goal)
            if path:
                return [(start_layer, i) for i in path]
        ends = []
        for k, p in ((start_layer, start), (goal_layer, goal)):
            ends.append([(k, i) for i in self.layers[k]._ends(p, None, None)] if k in self.layers else [])
            if not ends[-1]:
                return None
        return self._search(start, goal, *ends)

    def _search(self, start, goal, first, last):
        rules, e, middles, beyond = self.rules, self.rules.e, {}, {}

        def at(u):
            if u not in middles:
                middles[u] = self.layers[u[0]]._middle(u[1])
            return middles[u]
        scale = min(m.scale() for m in self.layers.values())
        for a, b, cost, both in self.connections:
            if self._known(a) and self._known(b):
                cost = (inf if rules.cost_checked else 0.0) if isnan(cost) else max(cost, 0.0)
                for u, v in ((a, b), (b, a))[:1 + both]:
                    if self._weight(v) < inf or not rules.closed_landing:
                        beyond.setdefault(u, []).append((v, cost))
                far = between(at(a), at(b), e)
                if far > (0.0 if rules.zero_tests else EPSILON):
                    scale = min(scale, e(cost / far))

        def walks(ends, p):
            if len(ends) == 1:
                return {ends[0]: 0.0}
            return {u: 0.0 if (w := self._weight(u)) == inf else e(between(as_middle(p), at(u), e) * w) for u in ends}
        out = walks(last, goal)

        def h(u):
            return min(e(e(between(at(u), at(v), e) * scale) + w) for v, w in out.items())

        def ways(u):
            mesh = self.layers[u[0]]
            for j in mesh.polys[u[1]].neighbors:
                if mesh.get(j):
                    v = u[0], j
                    yield v, e(between(at(u), at(v), e) * self._weight(v))
            yield from beyond.get(u, ())
        return cheapest(walks(first, start), out, ways, h, (inf,), e)
