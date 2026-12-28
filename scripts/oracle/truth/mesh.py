"""The truth of the navmesh searches and of string pulling.

- **Searches**: Dijkstra over the documented graph, with lengths kept as exact sums of roots. An edge costs the distance of
  the two centroids (choice E1) times the cost of the polygon entered. The six searches of `NavMesh`, the 3D, tiled and layered
  ones differ only in the graph. A tiled or layered mesh is first searched in the tile or layer that has both points, and as a whole
  only when that has no path, as its documentation says.
- **String pulling**: the shortest path that crosses the portals in order, among all paths by way of portal ends. That is
  enough: a portal parts the sleeve in two, so a shortest path never bends in the middle of one.
- **With a radius** (choice E3): the shortest path that also keeps the radius from every portal end. It is made of tangents and
  arcs. `rounded_path` finds one and then proves it. Being taut is not enough: a string looped the wrong way round a corner is
  taut too. The parts of a sleeve are convex: the polygon of the start, what lies between each portal and the next, and the
  polygon of the goal. Joined at the portals they are ground without a hole, and so is what is left of it by circles that reach
  its border. On such ground one string is taut: the shortest. So the proof is that each piece of the path lies in its own part,
  that every arc bends round its corner, and that the corner is on the border of this ground. The path also keeps clear of every
  other circle, and leaving those out could only have made it shorter. The first and the last polygon are not given: the answer
  holds for any two that contain their pieces of the path and have no corner inside, as no polygon of a mesh has.
"""
import heapq
import math
from collections import namedtuple
from fractions import Fraction
from itertools import count
from math import floor

from . import real as R, space
from .exact import ZERO, Wrong, distance, q
from .plane import border, ccw, centroid, contains, edges, gap2, nearest_on_segment, on_segment, orient, place, point_gap2, polygon_gap2

Poly = namedtuple("Poly", "verts neighbors cost layer", defaults=(Fraction(1), 0))
Link = namedtuple("Link", "start end start_poly end_poly cost both enabled", defaults=(True, True))


# ── graphs ──────────────────────────────────────────────────────────────────────────────────────────────────────────

class Graph:
    """Directed, with exact costs of at least 0. Between two nodes the cheapest edge counts."""

    def __init__(self):
        self.out = {}

    def node(self, u):
        self.out.setdefault(u, {})

    def edge(self, u, v, cost):
        self.node(u)
        self.node(v)
        if cost.sign() < 0:
            raise ValueError(f"Graph: {u} → {v} costs less than nothing")
        if v not in self.out[u] or cost < self.out[u][v]:
            self.out[u][v] = cost

    def costs_from(self, start):
        """{node: least cost of a path from start}."""
        if start not in self.out:
            return {}
        done, turn = {}, count()
        heap = [(ZERO, next(turn), start)]
        while heap:
            g, _, u = heapq.heappop(heap)
            if u in done:
                continue
            done[u] = g
            for v, c in self.out[u].items():
                if v not in done:
                    heapq.heappush(heap, (g + c, next(turn), v))
        return done

    def cost_of(self, path):
        total = ZERO
        for u, v in zip(path, path[1:]):
            if v not in self.out.get(u, {}):
                raise Wrong(f"{u} → {v} is no edge")
            total = total + self.out[u][v]
        return total

    def judge(self, path, start, goal):
        """(cost − least)/least of an answer: 0 exactly when it is a cheapest path."""
        best = self.costs_from(start).get(goal)
        if path is None:
            if best is None:
                return 0.0
            raise Wrong("no path, where one exists")
        if best is None:
            raise Wrong("a path, where none exists")
        if path[0] != start or path[-1] != goal:
            raise Wrong("does not join start and goal")
        over = self.cost_of(path) - best
        if over.sign() < 0:
            raise AssertionError("cheaper than the least cost: the reference is wrong")
        return float(over) / float(best) if over.terms and best.terms else (math.inf if over.terms else 0.0)


def unit(polys, i, multiplier=None):
    """What a unit of distance in polygon i costs an agent: ∞ when the polygon's own cost or the agent's factor closes it, whatever the
    other is; else their product, in which each counts as 0 when it is less."""
    own = [polys[i].cost, multiplier(i) if multiplier else 1]
    if any(c == math.inf or c != c for c in own):
        return math.inf
    return math.prod(q(c) if c > 0 else 0 for c in own)


def mesh_graph(polys, multiplier=None, allowed=None, links=(), middle=centroid):
    """The graph of one navmesh. `polys[i]` has the id i. `multiplier(i)` is the agent's own factor, `allowed(i)` the filter, the
    carver or the layers. A link costs its own cost and the walk to its start and from its end (choice E6), each at the cost of
    the polygon walked in. A polygon of infinite cost can be left, but not entered nor walked in. `middle` gives a polygon's
    centroid, in the plane or in space."""
    g, at = Graph(), {}
    for i, p in enumerate(polys):
        if allowed is None or allowed(i):
            at[i] = middle(p.verts)
            g.node(i)
    factor = {i: c for i in at if (c := unit(polys, i, multiplier)) != math.inf}
    for i in at:
        for j in polys[i].neighbors:
            if j in factor:
                g.edge(i, j, distance(at[i], at[j]) * factor[j])
    for k in links:
        if k.enabled and k.start_poly in factor and k.end_poly in factor:
            walk = distance(at[k.start_poly], k.start) * factor[k.start_poly]
            walk = walk + distance(k.end, at[k.end_poly]) * factor[k.end_poly] + max(q(k.cost), 0)
            g.edge(k.start_poly, k.end_poly, walk)
            if k.both:
                g.edge(k.end_poly, k.start_poly, walk)
    return g


def holding(polys, p, allowed=None, multiplier=None):
    """The polygons a path may begin or end in, for a point p: those that hold it, up to the first that holds it inside, where all
    lie side by side; of these the ones of finite cost to the agent, if there are any."""
    out = []
    for i, r in enumerate(polys):
        if (allowed is None or allowed(i)) and contains(r.verts, p):
            out.append(i)
            if place(r.verts, p) > 0:
                break
    return [i for i in out if unit(polys, i, multiplier) != math.inf] or out


def between(polys, start, goal, multiplier=None, allowed=None, links=()):
    """(graph, ends of the start, ends of the goal): `mesh_graph` with the nodes "start" and "goal". The walk from a point to the
    middle of a polygon that holds it costs what that polygon costs. It is the same for every path when only one does, and decides
    where a path begins when the point lies on a border."""
    g = mesh_graph(polys, multiplier, allowed, links)
    ends = [holding(polys, p, allowed, multiplier) for p in (start, goal)]
    for name, p, own in (("start", start, ends[0]), ("goal", goal, ends[1])):
        g.node(name)
        for i in own:
            c = unit(polys, i, multiplier)
            walk = ZERO if c == math.inf else distance(p, centroid(polys[i].verts)) * c
            g.edge(*((name, i) if name == "start" else (i, name)), walk)
    return g, *ends


def judge_between(path, polys, start, goal, **how):
    """(cost − least)/least of a path of polygons between two points, or None for no path. A polygon that holds both points is a path
    by itself."""
    g, first, last = between(polys, start, goal, **how)
    both = set(first) & set(last)
    return _judged(path, g, first, last, both)


def _judged(path, g, first, last, both):
    if both:
        if path is None or len(path) != 1 or path[0] not in both:
            raise Wrong(f"{path}, where {sorted(both)} holds both points")
        return 0.0
    if path is not None and (path[0] not in first or path[-1] not in last):
        raise Wrong(f"{path} does not join the points")
    return g.judge(path and ["start", *path, "goal"], "start", "goal")


def judge_partial(path, polys, start, goal):
    """The same for `find_path_partial`: where no path reaches the goal, the cheapest to a polygon nearest it."""
    g, first, last = between(polys, start, goal)
    if not first:
        if path is None:
            return 0.0
        raise Wrong("a path from off the mesh")
    if path is None:
        raise Wrong("no path, though the start is on the mesh")
    if set(first) & set(last) or "goal" in (costs := g.costs_from("start")):
        return judge_between(path, polys, start, goal)
    near = nearest_polygons(g, polys, "start", goal)
    if path[-1] not in near or path[0] not in first:
        raise Wrong(f"{path} ends where {sorted(near)} are nearest")
    best = min((costs[i] for i in near))
    over = g.cost_of(["start", *path]) - best
    return float(over) / float(best) if over.terms and best.terms else (math.inf if over.terms else 0.0)


def _walked(g, start, goal, first, last, at, cost):
    """The graph with the nodes "start" and "goal", joined to the polygons that a path may begin or end in by what the walk to their
    middles costs."""
    for name, p, own in (("start", start, first), ("goal", goal, last)):
        g.node(name)
        for i in own:
            walk = ZERO if cost(i) == math.inf else distance(p, at(i)) * max(q(cost(i)), 0)
            g.edge(*((name, i) if name == "start" else (i, name)), walk)
    return g


def _finite(ends, cost):
    return [i for i in ends if cost(i) != math.inf] or ends


def judge_in_space(path, polys, start, goal):
    """`judge_between` for a mesh in space, whose polygons a point is on as `space.level_with` has it."""
    def cost(i):
        return polys[i].cost
    first, last = (_finite(space.level_with([p.verts for p in polys], p), cost) for p in (start, goal))
    g = _walked(mesh_graph(polys, middle=space.centroid), start, goal, first, last, lambda i: space.centroid(polys[i].verts), cost)
    return _judged(path, g, first, last, set(first) & set(last))


def _judge_near_first(path, near, whole, start, goal, first, last, at, cost):
    """A path where one place, a tile or a layer, is searched before the whole. `near` holds the graphs of the places that have both
    points, `first` and `last` the ends anywhere. A path in one of these places is the answer, though the whole may have a cheaper."""
    both = set(first) & set(last)
    if near and not both:
        g = Graph()
        for part in near:
            for u, out in part.out.items():
                g.node(u)
                for v, c in out.items():
                    g.edge(u, v, c)
        here = [[i for i in own if i in g.out] for own in (first, last)]
        _walked(g, start, goal, *here, at, cost)
        if "goal" in g.costs_from("start"):
            return _judged(path, g, *here, both)
    return _judged(path, _walked(whole, start, goal, first, last, at, cost), first, last, both)


def layered_graph(layers, connections):
    """`layers`: {layer: polys}. A connection ((layer, poly), (layer, poly), cost, both) costs its own cost. It does not lead into a
    polygon of infinite cost."""
    g = Graph()
    for name, polys in layers.items():
        for u, out in mesh_graph(polys).out.items():
            g.node((name, u))
            for v, c in out.items():
                g.edge((name, u), (name, v), c)
    for a, b, cost, both in connections:
        if a in g.out and b in g.out and cost != math.inf:
            for u, v in ((a, b), (b, a))[:1 + both]:
                if layers[v[0]][v[1]].cost != math.inf:
                    g.edge(u, v, ZERO + max(q(cost), 0))
    return g


def judge_layered(path, layers, connections, start_layer, start, goal_layer, goal):
    """(cost − least)/least of a path of (layer, polygon) between points of two layers. One layer is searched by itself first."""
    def cost(u):
        return layers[u[0]][u[1]].cost

    def at(u):
        return centroid(layers[u[0]][u[1]].verts)
    first, last = ([(k, i) for i in holding(layers.get(k, ()), p)] for k, p in ((start_layer, start), (goal_layer, goal)))
    near = [layered_graph({start_layer: layers[start_layer]}, ())] if start_layer == goal_layer and start_layer in layers else []
    return _judge_near_first(path, near, layered_graph(layers, connections), start, goal, first, last, at, cost)


def tile_borders(tiles, size):
    """The pairs of polygons of neighbouring tiles that meet at their border: an edge of each lies within 5 % of a tile of it,
    and the two overlap along it over some length."""
    size = q(size)
    near = size / 20
    for (x, y), polys in tiles.items():
        for axis, other in ((0, (x + 1, y)), (1, (x, y + 1))):
            for i, p in enumerate(polys):
                for j, r in enumerate(tiles.get(other, ())):
                    here = _along_border(p.verts, axis, size, near)
                    there = _along_border(r.verts, axis, Fraction(0), near)
                    if any(max(a, c) < min(b, d) for a, b in here for c, d in there):
                        yield ((x, y), i), (other, j)


def _along_border(verts, axis, line, near):
    return [tuple(sorted((a[1 - axis], b[1 - axis]))) for a, b in zip(verts, [*verts[1:], *verts[:1]])
            if abs(a[axis] - line) <= near and abs(b[axis] - line) <= near]


def in_tile(p, tile, size):
    """A position of the world, in a tile's own coordinates."""
    return tuple(c - k * q(size) for c, k in zip(p, tile))


def tiles_holding(tiles, size, p):
    """[(tile, polygon)] that hold a position: those of its own tile up to one that holds it inside; when none does, those of every
    other tile too. So a point on the border of two tiles, or where the ground of one reaches over the border, is in either."""
    own = tuple(floor(c / q(size)) for c in p)
    out = []
    for tile in [own, *sorted(t for t in tiles if t != own)]:
        here = in_tile(p, tile, size)
        for i, r in enumerate(tiles.get(tile, ())):
            if contains(r.verts, here):
                out.append((tile, i))
                if place(r.verts, here) > 0:
                    if tile == own:
                        return _finite(out, lambda u: tiles[u[0]][u[1]].cost)
                    break
    return _finite(out, lambda u: tiles[u[0]][u[1]].cost)


def judge_tiled(path, tiles, size, start, goal, joins=None):
    """(cost − least)/least of a path of (tile, polygon) between two positions. A tile that has both is searched by itself first.
    `joins` are the pairs of polygons that are joined across borders; without it, those that `tile_borders` finds."""
    def cost(u):
        return tiles[u[0]][u[1]].cost

    def at(u):
        return tuple(c + k * q(size) for c, k in zip(centroid(tiles[u[0]][u[1]].verts), u[0]))
    first, last = (tiles_holding(tiles, size, p) for p in (start, goal))
    near = [tiled_graph({t: tiles[t]}, size) for t in {t for t, _ in first} & {t for t, _ in last}]
    return _judge_near_first(path, near, tiled_graph(tiles, size, joins), start, goal, first, last, at, cost)


def tiled_graph(tiles, size, joins=None):
    """`tiles`: {(x, y): polys in the tile's own coordinates}."""
    g, at = Graph(), {}
    for tile, polys in tiles.items():
        for u, out in mesh_graph(polys).out.items():
            g.node((tile, u))
            c = centroid(polys[u].verts)
            at[tile, u] = tuple(a + t * q(size) for a, t in zip(c, tile))
            for v, cost in out.items():
                g.edge((tile, u), (tile, v), cost)
    for a, b in tile_borders(tiles, size) if joins is None else joins:
        if a in at and b in at:
            for u, v in ((a, b), (b, a)):
                if tiles[v[0]][v[1]].cost != math.inf:
                    g.edge(u, v, distance(at[u], at[v]) * max(q(tiles[v[0]][v[1]].cost), 0))
    return g


def nearest_polygons(graph, polys, start, goal):
    """The polygons that can be reached from `start` and lie nearest the goal: where `find_path_partial` may end."""
    gaps = {i: point_gap2(goal, polys[i].verts) for i in graph.costs_from(start) if i not in ("start", "goal")}
    return {i for i, g in gaps.items() if g == min(gaps.values())}


# ── portals and the string through them ─────────────────────────────────────────────────────────────────────────────

def portal(p, r):
    """(left, right) of the whole border from polygon p to r, as one sees it walking from p into r; None when there is none."""
    s = border(ccw(p), ccw(r))
    return None if s is None else (s[1], s[0])


def passing(u, v, a, b):
    """The least and greatest t in [0, 1] at which u + t(v − u) lies on the segment a, b; None when it never does."""
    if u == v:
        return (Fraction(0), Fraction(1)) if on_segment(u, a, b) else None
    s, t = orient(a, b, u), orient(a, b, v)
    if s != t:
        w = Fraction(s) / (s - t)
        at = (u[0] + w * (v[0] - u[0]), u[1] + w * (v[1] - u[1]))
        return (w, w) if 0 <= w <= 1 and on_segment(at, a, b) else None
    if orient(u, v, a) or orient(u, v, b):
        return None
    full = gap2(u, v)
    lo, hi = sorted(Fraction((p[0] - u[0]) * (v[0] - u[0]) + (p[1] - u[1]) * (v[1] - u[1])) / full for p in (a, b))
    lo, hi = max(lo, Fraction(0)), min(hi, Fraction(1))
    return (lo, hi) if lo <= hi else None


def passes(u, v, portals):
    """Whether the segment from u to v crosses the portals one after the other."""
    at = Fraction(0)
    for a, b in portals:
        t = passing(u, v, a, b)
        if t is None or t[1] < at:
            return False
        at = max(at, t[0])
    return True


def shortest_string(start, portals, goal):
    """(length, corners) of the shortest path from start to goal through the portals in order. A corner is (portal, side), side
    1 for the left end and −1 for the right. The path bends at ends of portals only, as the shortest does when none turns it back."""
    nodes = [(0, 0, start)]
    for k, (a, b) in enumerate(portals, 1):
        nodes += [(k, 1, a), (k, -1, b)]
    nodes.append((len(portals) + 1, 0, goal))
    best = {nodes[0][:2]: (ZERO, None)}
    for j, sj, v in nodes[1:]:
        for i, si, u in nodes:
            if i < j and (i, si) in best and passes(u, v, portals[i:j - 1]):
                g = best[i, si][0] + distance(u, v)
                if (j, sj) not in best or g < best[j, sj][0]:
                    best[j, sj] = (g, (i, si))
    if nodes[-1][:2] not in best:
        raise Wrong("no path crosses the portals in order")
    length, back = best[nodes[-1][:2]]
    corners = []
    while back[0] or back[1]:
        corners.append((back[0] - 1, back[1]))
        back = best[back][1]
    return length, corners[::-1]


def judge_string(path, start, portals, goal):
    """The exact length of a path that joins start and goal through the portals in order; Wrong when it does not."""
    if path[0] != start or path[-1] != goal:
        raise Wrong("does not join start and goal")
    leg, at = 0, Fraction(0)
    for k, (a, b) in enumerate(portals):
        while True:
            if leg + 1 >= len(path):
                if len(path) == 1 and on_segment(path[0], a, b):
                    break
                raise Wrong(f"misses portal {k}")
            t = passing(path[leg], path[leg + 1], a, b)
            if t is not None and t[1] >= at:
                at = max(at, t[0])
                break
            leg, at = leg + 1, Fraction(0)
    return sum((distance(u, v) for u, v in zip(path, path[1:])), ZERO)


def comes_within(path, portals, off):
    """Whether a path comes to the portals in order, to within `off` of each: a walk along it that never goes back can stop so near the first
    one, then the next, and so on. It takes the earliest stop each time, in f64: for an `off` far above what that rounds away."""
    leg, at = 0, 0.0
    for a, b in portals:
        while leg < max(len(path) - 1, 1) and (stop := _first_within(path[leg], path[min(leg + 1, len(path) - 1)], a, b, at, off)) is None:
            leg, at = leg + 1, 0.0
        if leg >= max(len(path) - 1, 1):
            return False
        at = stop
    return True


def _first_within(u, v, a, b, least, off):
    """The least t from `least` to 1 at which u + t(v − u) is within `off` of the segment a, b; None when there is none. Those places are
    two discs and the band between them."""
    wx, wy, found = v[0] - u[0], v[1] - u[1], []
    for c in (a, b):
        x, y = u[0] - c[0], u[1] - c[1]
        p, q2, r = wx * wx + wy * wy, x * wx + y * wy, x * x + y * y - off * off
        if p == 0.0 and r <= 0.0:
            found.append((0.0, 1.0))
        elif p > 0.0 and q2 * q2 >= p * r:
            found.append(tuple((-q2 + s * math.sqrt(q2 * q2 - p * r)) / p for s in (-1, 1)))
    size = math.dist(a, b)
    if size:
        dx, dy, lo, hi = (b[0] - a[0]) / size, (b[1] - a[1]) / size, 0.0, 1.0
        for x, y, low, high in ((dx, dy, 0.0, size), (-dy, dx, -off, off)):
            s, d = (u[0] - a[0]) * x + (u[1] - a[1]) * y, wx * x + wy * y
            ends = sorted(((low - s) / d, (high - s) / d)) if d else (0.0, 1.0) if low <= s <= high else (1.0, 0.0)
            lo, hi = max(lo, ends[0]), min(hi, ends[1])
        found.append((lo, hi))
    return min((max(lo, least) for lo, hi in found if max(lo, least) <= min(hi, 1.0)), default=None)


def taut(points):
    """The length, in f64, of the shortest way from the first of some points to the last that keeps all others on its left, or on it: they are
    the corners, in order, of a wall that turns by less than once round. Each one that does not stick out is left out; no portal is looked at."""
    kept = []
    for x, y in points:
        while len(kept) > 1 and (kept[-1][0] - kept[-2][0]) * (y - kept[-2][1]) <= (kept[-1][1] - kept[-2][1]) * (x - kept[-2][0]):
            kept.pop()
        kept.append((x, y))
    return sum(map(math.dist, kept, kept[1:]))


def clearance2(path, corners):
    """The square of the least distance from a path to any of some points."""
    legs = list(zip(path, path[1:])) or [(path[0], path[0])]
    return min(gap2(c, nearest_on_segment(c, u, v)) for c in corners for u, v in legs)


# ── the string round corners of some radius ─────────────────────────────────────────────────────────────────────────

def sides(portals):
    """The sides of the sleeve: [(k, side, a, b)], from an end of portal k to the same end of the next, when it moves."""
    return [(k, side, one[m], two[m]) for k, (one, two) in enumerate(zip(portals, portals[1:]))
            for m, side in ((0, 1), (1, -1)) if one[m] != two[m]]


def pinches(portals, radius):
    """Where the sleeve is narrower than twice the radius: [(i, side, j)], from the end i of that side to the opposite end j, or to
    the opposite side of the sleeve between the portals j and j + 1. Only the portals are given, so the sides are its walls."""
    return sorted({(i, side, j) for _, i, side, j in _narrow(portals, radius)})


def berth2(start, portals, goal, radius):
    """The square of the least distance from the walls of a sleeve that every path through it must come down to, the radius at most:
    half the way across where it is narrowest, or where the path begins and ends."""
    out = [Fraction(radius) ** 2, *(g / 4 for g, *_ in _narrow(portals, radius))]
    for k, ends in enumerate(portals):
        for p in ends:
            out += [gap2(p, q) for q, between in ((start, portals[:k]), (goal, portals[k + 1:][::-1])) if passes(p, q, between[::-1])]
    for k, _, a, b in sides(portals):                           # and its sides between their ends, which either can be nearer to
        for q, between in ((start, portals[:k + 1]), (goal, portals[k + 1:][::-1])):
            near = nearest_on_segment(q, a, b)
            out += [gap2(q, near)] if passes(q, near, between) else []
    return min(out)


def _narrow(portals, radius):
    """[(the square of the gap, i, side, j)] of the pinches."""
    out, least = [], 4 * Fraction(radius) ** 2
    walls = [(k, side, a, b, 1) for k, side, a, b in sides(portals)]
    walls += [(k, side, ends[m], ends[m], 0) for k, ends in enumerate(portals) for m, side in ((0, 1), (1, -1))]
    for i, ends in enumerate(portals):
        for p, mine in zip(ends, (1, -1)):
            for j, side, a, b, more in walls:
                if side == mine:
                    continue
                near = nearest_on_segment(p, a, b)
                # `near` lies on portal j, or past it by `more`; the portals between it and p must be crossed on the way.
                between = portals[i + 1:j + more] if j >= i else portals[j + 1:i][::-1]
                if gap2(p, near) < least and passes(p, near, between):
                    out.append((gap2(p, near), i, mine, j))
    return out


def _tangent(a, b, r, sqrt):
    """The leg between two items (x, y, side, 1 to keep the distance r from it or 0): (unit direction, from, to), on the right of a
    left corner and the left of a right one."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    size = sqrt(dx * dx + dy * dy)
    dx, dy = dx / size, dy / size
    sa, sb = a[2] * a[3], b[2] * b[3]
    s = (sb - sa) * r / size
    rest = 1 - s * s
    if rest < -1e-12:
        return None
    c = sqrt(rest) if rest > 0 else 0 * rest                    # two corners just twice the radius apart leave room for one point
    u = (dx * c + dy * s, dy * c - dx * s)                      # so that the left normal n of u has n·(b − a) = (sb − sa)·r
    n = (-u[1], u[0])
    return u, (a[0] - sa * r * n[0], a[1] - sa * r * n[1]), (b[0] - sb * r * n[0], b[1] - sb * r * n[1])


def _turn(u, v, atan2):
    """The angle from u to v, counter-clockwise."""
    return atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1])


def _tighten(items, corners, r, sqrt, atan2):
    """Drops the corners a taut string leaves and adds those it presses against, until neither is left to do."""
    for _ in range(20 * len(corners) + 20):
        legs = [_tangent(a, b, r, sqrt) for a, b in zip(items, items[1:])]
        if None in legs:
            return None
        slack = []
        for k in range(1, len(items) - 1):
            a = _turn(legs[k - 1][0], legs[k][0], atan2) * items[k][2]
            if -1.5 < a < 0:                                    # a turn beyond a half circle also shows as negative, below −1.5
                slack.append((float(a), k))
        if slack:
            del items[min(slack)[1]]
            continue
        worst = None
        for k, (u, p, w) in enumerate(legs):
            size = (w[0] - p[0]) * u[0] + (w[1] - p[1]) * u[1]
            for c in corners:
                if c is items[k] or c is items[k + 1]:
                    continue
                along = (c[0] - p[0]) * u[0] + (c[1] - p[1]) * u[1]
                if along <= 0 or along >= size:
                    continue
                gap = float(((c[1] - p[1]) * u[0] - (c[0] - p[0]) * u[1]) * c[2] - r * c[3])
                # Between two radii the string moves little: a corner far on its other side lies elsewhere in the sleeve.
                if -2 * r < gap < -1e-12 * r and (worst is None or gap < worst[0]) and c not in items:
                    worst = (gap, k + 1, c)
        if worst is None:
            return items
        items.insert(worst[1], worst[2])
    return None


def rounded_path(start, portals, goal, radius):
    return rounded_string(start, portals, goal, radius)[:2]


@R.wide
def rounded_string(start, portals, goal, radius, parts=None, free=(), more=()):
    """(length, polyline, length of its arcs) of the shortest path that crosses the portals in order and keeps the radius from all
    their ends but the `free` ones. The polyline follows it, a little outside its arcs (5e-4 of the radius at most), to show which way
    it goes. `parts` are the convex polygons between the portals, where they are known: the path has to stay in them. `more` are corners beside them:
    [(point, side)], to keep the radius from as well. Raises ArithmeticError when it cannot prove its own answer."""
    if radius <= 0:
        raise ValueError("rounded_path: no radius")
    if parts is None and pinches(portals, radius):
        raise Wrong("a passage is narrower than twice the radius")
    where, corners = {}, []
    for k, ends in enumerate(portals):
        for side, p in zip((1, -1), ends):
            if (p, side) not in where:
                where[p, side] = len(corners)
                corners.append((float(p[0]), float(p[1]), side, int(p not in free)))
    for p, side in more:
        where[p, side] = len(corners)
        corners.append((float(p[0]), float(p[1]), side, 1))
    if any(gap2(p, end) < Fraction(radius) ** 2 for p, _ in where if p not in free for end in (start, goal)):
        raise Wrong("start or goal lies within the radius of a corner")
    _, touched = shortest_string(start, portals, goal)
    first, last = ((float(p[0]), float(p[1]), 0, 0) for p in (start, goal))
    for steps in (16, 256):
        # The string changes little when the radius does, so it is followed from a radius of 0, where it is known exactly.
        items = [first, *(corners[where[portals[k][0 if side > 0 else 1], side]] for k, side in touched), last]
        items = [x for k, x in enumerate(items) if x not in items[:k] or k == len(items) - 1]
        for n in range(1, steps + 1):
            items = items and _tighten(items, corners, float(radius) * n / steps, math.sqrt, math.atan2)
        if items:
            try:
                return _proved(items, corners, start, portals, goal, radius, where, parts, more)
            except ArithmeticError:
                if steps == 256:
                    raise
    raise ArithmeticError("rounded_path: found no taut string")


def string_among(start, portals, goal, radius, parts, walls):
    """The same through the polygons `parts` of a mesh without overlaps, keeping the radius from every one of its walls. Only the ends
    of walls hold a string, since it is straight elsewhere: those on a portal, and those that a string which does not know them comes
    too close to."""
    ends = {p for portal in portals for p in portal}
    free = {p for p in ends if not any(on_segment(p, *w) for w in walls)}
    more, least = [], Fraction(radius) ** 2 * (1 - Fraction(1, 2 ** 40))
    while True:
        found = rounded_string(start, portals, goal, radius, parts, free, more)
        legs = list(zip(found[1], found[1][1:]))
        near = [(gap2(w, nearest_on_segment(w, *leg)), w, leg) for w in {p for wall in walls for p in wall} for leg in legs]
        near = [(g, w, orient(*leg, w)) for g, w, leg in near if g < least and leg[0] != leg[1]]
        if not near:
            break
        _, w, side = min(near)
        if not side or len(more) > 20 or w in (p for p, _ in more) or w in ends - free:
            raise ArithmeticError("string_among: finds no string that keeps off a wall")
        more.append((w, 1 if side > 0 else -1))
    if any(polygon_gap2(leg, w) < least for leg in legs for w in walls):
        raise ArithmeticError("string_among: comes too close to a wall")
    return found


def _proved(items, corners, start, portals, goal, radius, where, parts=None, more=()):
    exact = [(R.Real(p[0]), R.Real(p[1]), side, c[3]) for (p, side), c in zip(where, corners)]
    ends = [(R.Real(p[0]), R.Real(p[1]), 0, 0) for p in (start, goal)]
    path = [ends[0], *(exact[corners.index(x)] for x in items[1:-1]), ends[1]]
    r, tiny = R.Real(Fraction(radius)), R.tiny(160)
    legs = [_tangent(a, b, r, R.sqrt) for a, b in zip(path, path[1:])]
    if None in legs:
        raise ArithmeticError("rounded_path: two corners overlap")
    length, turns = R.Real(0), []
    for k, (u, p, w) in enumerate(legs):
        length = length + (w[0] - p[0]) * u[0] + (w[1] - p[1]) * u[1]
        for c in exact:                                         # every leg keeps its distance from every corner
            t = (c[0] - p[0]) * u[0] + (c[1] - p[1]) * u[1]
            size = (w[0] - p[0]) * u[0] + (w[1] - p[1]) * u[1]
            t = R.Real(0) if t < 0 else size if t > size else t
            if R.hypot(c[0] - p[0] - t * u[0], c[1] - p[1] - t * u[1]) < r * c[3] * (1 - tiny):
                raise ArithmeticError("rounded_path: a leg cuts a corner")
        if k + 1 == len(legs):
            break
        turn = _turn(u, legs[k + 1][0], R.atan2) * path[k + 1][2]
        if turn < -1.5:
            turn = turn + 2 * R.pi()
        if turn < 0:
            raise ArithmeticError("rounded_path: an arc bends the wrong way")
        length = length + turn * r * path[k + 1][3]
        turns.append(turn)
        for o in exact if path[k + 1][3] else ():               # and so does every arc: its ends are the legs'
            d = (o[0] - path[k + 1][0], o[1] - path[k + 1][1])
            far = R.hypot(*d)
            if 0 < far < (1 + o[3]) * r * (1 - tiny):
                side = path[k + 1][2]
                past = _turn((u[1] * side, -u[0] * side), d, R.atan2) * side       # from where the arc begins to the corner
                if 0 < (past if past > 0 else past + 2 * R.pi()) < turn:
                    raise ArithmeticError("rounded_path: an arc meets another corner")
    line, bends = [start], []
    for k, turn in enumerate(turns):                            # the corners of a polyline drawn round each arc
        c, w, pieces = path[k + 1], legs[k][2], 1 + int(float(turn) * 16) * path[k + 1][3]
        half = turn / pieces * c[2] / 2
        co, si = R.cos(half), R.sin(half)
        grow = (1 + R.tiny(100)) / co
        x, y = (w[0] - c[0]) * grow, (w[1] - c[1]) * grow
        bends.append((*list(where)[corners.index(items[k + 1])], range(len(line), len(line) + pieces)))
        x, y = x * co - y * si, x * si + y * co
        co, si = co * co - si * si, 2 * co * si
        for _ in range(pieces):
            line.append((R.ratio(c[0] + x), R.ratio(c[1] + y)))
            x, y = x * co - y * si, x * si + y * co
    line.append(goal)
    part_of = _parts_of(line, start, portals, goal, parts)

    def on_border(p, side, arc):
        if (p, side) in more:
            return True
        for k, ends in enumerate(portals):                      # seen from the arc, across the portals between
            if ends[0 if side > 0 else 1] == p and any(
                    passes(line[n], p, portals[part_of[n]:k] if k >= part_of[n] else portals[k + 1:part_of[n]][::-1]) for n in arc):
                return True
        for part, ends in ((0, portals[0]), (len(portals), portals[-1])):
            if any(part_of[n] == part for n in arc):            # or on that of every polygon this end of the path can have
                held = [*ends, *(x for x, k in zip(line, part_of) if k == part)]
                if any(all(s >= 0 for s in turns) or all(s <= 0 for s in turns)
                       for turns in ([orient(p, x, y) for y in held] for x in held if x != p)):
                    return True
        return False
    if not all(on_border(*bend) for bend in bends):
        raise ArithmeticError("rounded_path: bends round a corner of another part, which lies over this one")
    return length, line, sum((turn * r * c[3] for turn, c in zip(turns, path[1:])), R.Real(0))


def _parts_of(line, start, portals, goal, polys=None):
    """The part of the sleeve that each point of a line lies in: 0 before the first portal, k between the portals k − 1 and k.
    Raises ArithmeticError unless each piece of the line, from where it crosses one portal to where it crosses the next, lies in
    its own part."""
    if polys:
        parts = [edges(ccw(p)) for p in polys]
    else:
        (a, b), (c, d) = portals[0], portals[-1]
        parts = [[(b, a)], *([(v, y), (y, x), (x, u), (u, v)] for (u, v), (x, y) in zip(portals, portals[1:])), [(c, d)]]

    def least(part, p):
        return min(orient(a, b, p) for a, b in part if a != b)
    if any(least(part, p) < 0 for part in parts[1:-1] for p, _ in part) or least(parts[0], start) < 0 or least(parts[-1], goal) < 0:
        raise ArithmeticError("rounded_path: not a sleeve")
    out, n, here = [0], 0, start
    for k, part in enumerate(parts):
        piece = [here]
        if k < len(portals):
            for m in range(n, len(line) - 1):                   # where it first meets the next portal, from here on
                met = passing(here if m == n else line[m], line[m + 1], *portals[k])
                if met:
                    break
            else:
                raise ArithmeticError(f"rounded_path: misses portal {k}")
            u = here if m == n else line[m]
            here = tuple(x + met[0] * (y - x) for x, y in zip(u, line[m + 1]))
            piece += [*line[n + 1:m + 1], here]
            out += [k] * (m - n)
            n = m
        else:
            piece += line[n + 1:]
            out += [k] * (len(line) - 1 - n)
        if any(least(part, p) < 0 for p in piece):
            raise ArithmeticError(f"rounded_path: leaves part {k} of the sleeve")
    return out


def corridor(polys, path):
    """The portals of a path of polygon ids; None when two that follow each other share no border."""
    out = [portal(polys[a].verts, polys[b].verts) for a, b in zip(path, path[1:])]
    return None if None in out else out
