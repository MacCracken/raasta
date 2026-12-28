"""The port's erosion of a navmesh by an agent's radius (choice E3).

A polygon loses what lies within the radius of a wall. Its walls are the parts of edges that no joined polygon shares, its own and
those of the polygons that can be reached from it through borders within the radius. Two shapes cover that ground, both convex: a
strip along each wall, and a fan at each corner the ground turns round, whose arc becomes short segments outside the circle. What a
polygon keeps is cut into convex pieces, so one polygon can become several.

Borders may be a hair apart (`border_slack`), and a hair between two corners is no wall: corners that belong together are made one
first. How loose the mesh was then says what is too thin to keep, so a mesh whose parts meet is eroded exactly."""
from math import inf, isnan, sqrt

from .mesh import NavMesh, NavPoly
from .plane import area2, border_edges, border_slack, distance, edge_overlap, finite, gap2, holds, nearest_on_segment, orient_sign, winding
from .rules import EPSILON, M, PORT
from .smooth import shared_border


def erode_navmesh(mesh, radius, rules=PORT):
    """The mesh for an agent of this radius: the pieces of each polygon in turn, with its cost and layer. A radius that is not above
    0 changes nothing. A piece lists first the other pieces of its polygon that it touches, then those of its polygon's neighbours, then
    those behind slivers that were too thin to keep."""
    out = NavMesh(mesh.rules)
    if isnan(radius) or radius <= 0.0:
        for p in mesh.polys:
            out.add_poly(NavPoly(p.id, p.vertices, p.neighbors, p.cost, p.layer))
        return out
    hair, ways = 0.0, [None] * len(mesh.polys)
    if not rules.wall_parts:
        kept = [_whole(_erode_1_1_0(mesh, p, radius, rules)) for p in mesh.polys]
    else:
        ground = Ground(mesh, rules)
        # Pieces that belong together can be as far apart as a sliver between them is wide that was too thin to keep.
        hair = max(ground.hair, 4.0 * EPSILON * ground.far)
        ways = ground.ways
        kept = [ground.pieces(i, radius) if radius < ground.across else [] for i in range(len(mesh.polys))]
    ids, n = [], 0
    for some in kept:
        ids.append(range(n, n + len(some)))
        n += len(some)

    def meet(one, two, i, j, near=hair):
        return shared_border(one, two, rules, near, ways[i] and (ways[i], ways[j]))

    def beside(k, i, q):
        """The pieces of polygon q that the piece k of polygon i meets. Either can have lost such a strip on its side of their border, and the
        border itself can be a gap: they may be as far apart as all of that. Where the gap is no wider than a hair this is asked only of two
        pieces neither of which meets any of the other's polygon. Two of one polygon can have lost two strips between them, where no piece that is
        left meets both. A wall between two pieces parts them by twice the radius."""
        verts, others = kept[i][k - ids[i][0]], [(j, other) for j, other in zip(ids[q], kept[q]) if j != k]
        some, gap = [j for j, other in others if meet(verts, other, i, q)], ground.gaps.get((min(i, q), max(i, q)), 0.0)
        most, wide = max(hair, min(2.0 * hair + gap, radius)), gap > hair or q == i and ground.thin[i]
        if not wide and (some or q == i):
            return some
        if q == i:
            return [j for j, other in others if j in some or meet(verts, other, i, i, most) and not any(meet(kept[i][n - ids[i][0]], other, i, i) for n in some)]
        return [j for j, other in others if j in some or meet(verts, other, i, q, most) and (wide or not any(meet(other, v, q, i) for v in kept[i]))]
    for i, (poly, some) in enumerate(zip(mesh.polys, kept)):
        for k, verts in zip(ids[i], some):
            there = [q for q in poly.neighbors if mesh.get(q) and q != i]
            if rules.wall_parts:
                near = [j for q in (i, *there) for j in beside(k, i, q)]
                ground.behind(i, verts, near, ids, kept, hair, radius)
            else:
                near = [j for j in ids[i] if j != k and meet(verts, some[j - ids[i][0]], i, i)] + [j for q in there for j in ids[q]]
            out.add_poly(NavPoly(k, verts, near, poly.cost, poly.layer))
    return out


def _whole(verts):
    return [verts] if verts else []


# ── walls ───────────────────────────────────────────────────────────────────────────────────────────────────────────

class Ground:
    """The walls of a mesh, and who is joined to whom: two polygons are when either lists the other and they share a border. A polygon
    without area, or with a corner that is not finite, has no ground, and joins none."""

    def __init__(self, mesh, rules):
        self.mesh, self.rules = mesh, rules
        beside, some = [set() for _ in mesh.polys], [p.vertices if finite(*p.vertices) and winding(p.vertices, rules) else [] for p in mesh.polys]
        for i, p in enumerate(mesh.polys):
            for j in p.neighbors if mesh.get(i) and some[i] else ():
                if mesh.get(j) and some[j] and j != i:
                    beside[i].add(j)
                    beside[j].add(i)
        self.beside = [sorted(s) for s in beside]
        self.polys, loose = _welded(some, self.beside, rules)
        # What is nearer than this is one: twice what two corners can be apart, on either side. Nothing, where all corners meet.
        self.hair = min(4.0 * loose, border_slack([v for p in self.polys for v in p]))
        self.far = max((abs(c) for p in self.polys for v in p for c in v), default=0.0)
        self.ways = [winding(p, rules) if len(p) > 2 else 0 for p in self.polys]
        self.rings = [list(p) if way > 0 else p[::-1] if way < 0 else [] for p, way in zip(self.polys, self.ways)]
        xs, ys = ([v[c] for ring in self.rings for v in ring] or [0.0] for c in (0, 1))
        self.across = max(xs) - min(xs) + max(ys) - min(ys)     # no point of the mesh is further from a wall
        # [(other, its edge, first, last)] of the borders of each polygon, and by two of them how far apart their sides are there
        self.shared, self.gaps = [[] for _ in mesh.polys], {}
        for i, j in ((i, j) for i, s in enumerate(self.beside) for j in s):
            parts = border_edges(self.rings[i], self.rings[j], rules, ways=(1, 1))
            self.shared[i] += [(j, k, a, b) for k, _, a, b, _ in parts]
            self.gaps[i, j] = max((apart for *_, apart in parts), default=0.0)
        self.border = [self._border(i) for i in range(len(mesh.polys))]
        self.marks = [[] for _ in mesh.polys]                   # the corners of each polygon in the middle of its walls
        self.walls = [self._walls(i) for i in range(len(mesh.polys))]
        self.thin = [False] * len(mesh.polys)                   # whether nothing is left of a polygon, or some of it was too thin to keep

    def _border(self, i):
        """The border of polygon i in order, with the ground on its left: [(first, last, who lies beside it there)], None for a wall."""
        out, ring = [], self.rings[i]
        for k, (a, b) in enumerate(zip(ring, ring[1:] + ring[:1])):
            if a == b:
                continue
            axis = 0 if abs(b[0] - a[0]) >= abs(b[1] - a[1]) else 1
            up = 1.0 if b[axis] > a[axis] else -1.0
            cuts, at = [(p[axis] * up, q[axis] * up, j, p, q) for j, m, p, q in self.shared[i] if m == k], a
            for _, _, j, p, q in sorted(cuts):
                if p[axis] * up > at[axis] * up:
                    out.append((at, p, None))
                out.append((p, q, j))
                if q[axis] * up > at[axis] * up:
                    at = q
            if b[axis] * up > at[axis] * up:
                out.append((at, b, None))
        return out

    def _walls(self, i):
        """The walls of polygon i, those that go straight on as one, with a mark where they do. One that turns back on itself is two."""
        def on(a, b, c):
            return orient_sign(a, b, c) == 0 and (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) > 0.0
        joined = []
        for a, b, other in self.border[i]:
            if other is not None:
                continue
            if joined and joined[-1][1] == a and on(joined[-1][0], a, b):
                joined[-1] = joined[-1][0], b
                self.marks[i].append(a)
            else:
                joined.append((a, b))
        if len(joined) > 1 and joined[-1][1] == joined[0][0] and on(joined[-1][0], *joined[0]):
            self.marks[i].append(joined[0][0])
            joined[0] = joined.pop()[0], joined[0][1]
        return joined

    def near(self, i, radius):
        """The walls that can take ground from polygon i."""
        return [w for k in self.close(i, radius) for w in self.walls[k]]

    def close(self, i, radius):
        """The polygons whose walls these are."""
        if not self.rules.across_portals:
            return [i]
        ring, seen, turn_ = self.rings[i], {i}, [i]
        for k in turn_:
            for j, _, a, b in self.shared[k]:
                if j not in seen and (k == i or _apart(a, b, ring, self.rules) < radius):
                    seen.add(j)
                    turn_.append(j)
        return turn_

    def pieces(self, i, radius):
        """What polygon i keeps, as convex polygons wound as it is."""
        ring = self.rings[i]
        if len(ring) < 3:
            return []
        walls = self.near(i, radius)
        o = ring[0]

        def here(p):
            return p[0] - o[0], p[1] - o[1]
        shapes = [_strip(here(a), here(b), _normal(a, b), radius) for a, b in walls]
        starts = {}
        for a, b in walls:
            starts.setdefault(a, []).append(b)
        for a, b in walls:
            shapes += _fans(a, b, *_goes_on(a, b, starts, walls), here(b), radius)
        whole = [here(p) for p in ring]
        size = max(radius, *(abs(c) for p in whole for c in p))
        tiny, left, touched = size * 2.0 ** -40, [whole], False
        for shape in shapes:
            after = []
            for piece in left:
                cut = _without(piece, shape, tiny)
                touched |= cut is not None
                after += [piece] if cut is None else cut
            left = after
        if not touched and not _settled(whole, tiny):           # thinner than a cut can tell
            self.thin[i] = True
            return []
        if not touched and self.polys[i] == self.mesh.polys[i].vertices:
            return [self.polys[i]]
        out, least = [], max(4.0 * EPSILON * max(abs(c) for p in ring for c in p), self.hair)
        for piece in left:
            piece = _settled([(M.f32(x + o[0]), M.f32(y + o[1])) for x, y in piece], least)
            if piece:
                out.append(piece)
        self.thin[i] = len(out) < max(len(left), 1)             # a needle can be so thin that a cut leaves nothing of it
        out = _rejoined(out)
        return out if self.ways[i] > 0 else [p[::-1] for p in out]

    def behind(self, i, verts, beside, ids, kept, hair, radius):
        """Adds to `beside` the pieces that one of polygon i meets behind slivers that were too thin to keep: from door to door, each of which
        leads on where the one before does, in the order in which one gets there. Where some of a sliver is kept, that is on the way itself. A
        closed sliver is not passed, nor one on a layer that is neither the one's nor the other's."""
        polys, rules, layer = self.mesh.polys, self.rules, self.mesh.polys[i].layer
        near = hair + 2.0 * EPSILON * self.far                  # as wide as a sliver is, and what rounding moves its two sides by

        def part(a, b, c, d, along, gap):
            """Where two sides lie along each other over more than a hair, which run the same way or against each other. Those that do not can
            be apart by a hair more, for a strip that a piece has lost, and by a `gap`, that of the borders that they are at, but by no more than
            the radius then."""
            both = _facing(a, b, c, d, along) and (edge_overlap(a, b, c, d, rules, near) or (
                most := min(near + (hair + gap), radius)) > near and edge_overlap(a, b, c, d, rules, most))
            return both if both and gap2(*both, float) > hair * hair else None
        # A polygon that is reached, with the layer of the slivers on the way that is not polygon i's, how far apart the border is that leads to
        # it, and the part of the door to it that is reached: the ground that one comes from is on the left of it.
        turn_ = [(i, layer, 0.0, *(ab if self.ways[i] > 0 else ab[::-1])) for ab in zip(verts, verts[1:] + verts[:1])]
        for q, odd, off, a, b in turn_ if any(self.thin[j] for j, *_ in self.shared[i]) else ():
            for r, _, c, d in self.shared[q]:
                if r == i or q == i and not self.thin[r]:
                    continue
                gap = self.gaps[q, r]
                door = part(a, b, c, d, True, off + gap)
                if not door or r not in polys[q].neighbors:
                    continue
                door = [tuple(M.f32(u) for u in nearest_on_segment(p, c, d, rules)) for p in door]
                bare = distance(*door, float)
                for other in kept[q] if q != i else ():
                    for c, d in zip(other, other[1:] + other[:1]):
                        there = part(*door, c, d, self.ways[q] > 0, gap)
                        bare -= distance(*there, float) if there else 0.0
                if bare <= hair:
                    continue
                if q != i and odd in (layer, polys[r].layer):
                    beside += [j for j, other in zip(ids[r], kept[r]) if j not in beside
                               and any(part(*door, c, d, self.ways[r] < 0, gap) for c, d in zip(other, other[1:] + other[:1]))]
                if self.thin[r] and polys[r].cost < inf and (odd == layer or polys[r].layer in (layer, odd)) and not any(
                        k == r and part(*door, c, d, True, gap + o) for k, _, o, c, d in turn_):
                    turn_.append((r, odd if polys[r].layer == layer else polys[r].layer, gap, *door))

    def portals(self, path, start, goal):
        """`extract_portals` between these polygons."""
        out = [(start, start)]
        for i, j in zip(path, path[1:]):
            shared = shared_border(self.rings[i], self.rings[j], self.rules, ways=(1, 1))
            if not shared:
                return None
            out.append(shared)
        return [*out, (goal, goal)]


def _welded(polys, beside, rules):
    """The polygons with one corner where joined ones have corners a hair apart, each an end of an edge with a part of their border: no
    further than two borders may be, nor than a quarter of their shortest edge or of the border. Other corners of a thin polygon can be as near,
    and are others: two are not made one when a polygon that has either of them would lose a side by it, or its area, or turn over, or cross
    itself. It may lose the side from the one to the other when the border that ends there is on the far side of it: that would stand as a wall in
    open ground. Of corners that are one the first counts, in the order of the polygons. A mesh whose corners meet stays as it is, but for a gap
    as narrow as that between two that are joined. And the furthest that a corner has moved."""
    order, spots, same, far, who = {}, [], [], 0.0, []
    for i, v in ((i, v) for i, p in enumerate(polys) for v in p):
        if v not in order:
            order[v] = len(spots)
            same.append(len(spots))
            spots.append(v)
            who.append(set())
        who[order[v]].add(i)
    ways = [winding(p, rules) if p else 0 for p in polys]

    def first(k):
        while same[k] != k:
            k = same[k]
        return k

    def join(v, w, end):
        """The two corners become one, the first in the order of the polygons, where no polygon is spoiled by it. A border ends there, and `end` is the
        other end of a side of it."""
        a, b = sorted((first(order[v]), first(order[w])))
        if a == b:
            return
        for k in who[a] & who[b]:                               # it has a side from the one to the other, with the border on its right
            here = [first(order[p]) in (a, b) for p in polys[k]]
            begins, stops = ([n for n, h in enumerate(here) if h and not here[(n + by) % len(here)]] for by in (-1, 1))
            if len(begins) != 1 or orient_sign(polys[k][begins[0]], polys[k][stops[0]], end) * ways[k] >= 0:
                return
        same[b] = a
        for k in who[b]:
            ring = [spots[first(order[p])] for p in polys[k]]
            if winding(ring, rules) != ways[k] or any(_crosses(ring, n) for n, p in enumerate(polys[k]) if first(order[p]) == a):
                same[b] = b
                return
        who[a] |= who[b]
    for i, others in enumerate(beside):
        for j in others:
            if j < i:
                continue
            some = [gap2(a, b, float) for p in (polys[i], polys[j]) for a, b in zip(p, p[1:] + p[:1]) if a != b]
            parts = border_edges(polys[i], polys[j], rules)
            some += [gap2(a, b, float) for _, _, a, b, _ in parts]
            least = min(border_slack((*polys[i], *polys[j])), sqrt(min(some, default=0.0)) * 0.25)
            for k, m, *_ in parts:
                side = polys[i][k], polys[i][(k + 1) % len(polys[i])]
                for v, end in (side, side[::-1]):
                    for w in (polys[j][m], polys[j][(m + 1) % len(polys[j])]):
                        if v != w and gap2(v, w, float) <= least * least:
                            join(v, w, end)
    for k, v in enumerate(spots):
        far = max(far, distance(v, spots[first(k)], float))
    return [[v if first(order[v]) == order[v] else spots[first(order[v])] for v in p] for p in polys], far


def _crosses(ring, k):
    """Whether a side of a polygon that ends at its corner k crosses another one."""
    n = len(ring)

    def parts(a, b, c, d):
        return orient_sign(a, b, c) * orient_sign(a, b, d) < 0
    return any(parts(a, b, c, d) and parts(c, d, a, b) for a, b in ((ring[k - 1], ring[k]), (ring[k], ring[(k + 1) % n]))
               for c, d in zip(ring, ring[1:] + ring[:1]))


def _facing(a, b, c, d, turned):
    """Whether two sides can lie face to face: they run against each other, or along, for polygons that are wound differently."""
    return ((b[0] - a[0]) * (d[0] - c[0]) + (b[1] - a[1]) * (d[1] - c[1]) > 0.0) == turned


def _apart(a, b, ring, rules):
    """The distance between a segment and a convex polygon that do not cross; 0 when they touch."""
    if holds(ring, a, rules) or holds(ring, b, rules):
        return 0.0
    least = min(gap2(p, nearest_on_segment(p, c, d, rules), rules.e) for p in (a, b) for c, d in zip(ring, ring[1:] + ring[:1]))
    return sqrt(min(least, min(gap2(p, nearest_on_segment(p, a, b, rules), rules.e) for p in ring)))


def _next_wall(a, v, ends):
    """The end of the wall that goes on from v along the same ground: the first one clockwise from v → a. None when there is none. Two
    walls a hair apart, the sides of one shut door, are straight back like those that lie on each other."""
    best, rank = None, None
    for c in ends:
        s, p, q = orient_sign(v, a, c), (a[0] - v[0], a[1] - v[1]), (c[0] - v[0], c[1] - v[1])
        short, long = sorted((distance(v, a, float), distance(v, c, float)))
        apart = abs(p[0] * q[1] - p[1] * q[0]) / long           # the nearer end from the other wall
        if p[0] * q[0] + p[1] * q[1] > 0.0 and apart <= min(border_slack((a, v, c)), short * 0.25):
            here = 3                                            # a whole turn
        else:
            here = 0 if s < 0 else 2 if s > 0 else 1            # straight on is half a turn
        if best is None or here < rank or here == rank and here in (0, 2) and orient_sign(v, best, c) > 0:
            best, rank = c, here
    return best and (best, rank)


def _goes_on(a, v, starts, walls):
    """Where the wall begins that goes on from the end v of the one from a, and `_next_wall`'s answer for it. Where the corners of polygons are
    apart by a few steps and did not become one, walls as short as that stand between them and lead anywhere. Then the first clockwise of
    the longer walls that begin as near to v is looked for too, and the ground turns to that one of the two that is farther round. Without a
    longer wall it turns by half a circle at least."""
    after, best = _next_wall(a, v, starts.get(v, [])), None
    if not after or not _is_step(a, v, v, after[0]):
        return v, after
    for at, c in walls:
        if _is_step(a, v, v, at) and not _is_step(a, v, at, c):
            one = at, _next_wall(a, at, [c])
            best = one if best is None or _is_sooner(one, best) else best
    if best is None:
        return v, after if after[1] == 3 else None
    own = _next_wall(v, after[0], starts.get(after[0], []))     # what the step's own end takes, when it turns there itself
    if own and own[1] > 1 and (after[0], own[0]) == (best[0], best[1][0]):
        return v, after
    return best if _is_sooner((v, after), best) else (v, after)


def _is_step(a, v, p, r):
    """Whether p and r are as near to each other as two corners that belong together, beside a wall from a to v."""
    step, slack = gap2(p, r, float), border_slack((a, v, p, r))
    return step <= slack * slack and 16.0 * step <= gap2(a, v, float)


def _is_sooner(one, two):
    """Which of two walls comes first clockwise: whether it is the first. Each is where it begins, where it ends, and its rank."""
    (o, (e, here)), (at, (c, rank)) = one, two
    return here < rank or here == rank and here in (0, 2) and orient_sign((0.0, 0.0), (c[0] - at[0], c[1] - at[1]), (e[0] - o[0], e[1] - o[1])) > 0


# ── what a wall takes ───────────────────────────────────────────────────────────────────────────────────────────────

def _normal(a, b):
    """The unit normal of a → b on its left. The two are f32 points as they lie in the world: those are never so near that f64 cannot tell
    them apart, as it may not once another one is taken off both."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    size = sqrt(dx * dx + dy * dy)
    return -dy / size, dx / size


def _strip(a, b, n, radius):
    return [a, b, (b[0] + radius * n[0], b[1] + radius * n[1]), (a[0] + radius * n[0], a[1] + radius * n[1])]


def _fans(a, b, at, after, v, radius):
    """The ground round the corner b, which is v in the polygon's own place, that no strip covers, none where the ground does not turn round
    it: up to the wall that goes on from `at`. A wall that ends at nothing has half a circle. Where a wall folds back it can be a hair more than
    that, and is two parts, as every shape has to be convex."""
    if after and after[1] < 2:
        return []
    n1 = _normal(a, b)
    n2 = _normal(at, after[0]) if after else (-n1[0], -n1[1])
    parts = [(n2, n1)]
    if after and (after[1] == 3 or at != b) and n2[0] * n1[1] - n2[1] * n1[0] < 0.0:
        if n2[0] * n1[0] + n2[1] * n1[1] > 0.0:                 # seen from b the wall behind the step does not turn away
            return []
        parts = [(n2, (-n2[1], n2[0])), ((-n2[1], n2[0]), n1)]
    return [[v, *((v[0] + radius * x, v[1] + radius * y) for x, y in (p, *around(p, q), q))] for p, q in parts]


COS_STEP = sqrt(0.5 + sqrt(0.125)) - 2.0 ** -40                 # of 22.5°: the most that one segment stands for


def around(u, w):
    """The corners of a line drawn outside the unit circle from u counter-clockwise to w, half a turn at most: the arc is halved until
    a part spans 22.5° at most, and the corners are where the tangents at the ends of the parts meet."""
    parts = [(u, w)]
    for _ in range(4):                                          # half a turn has 8 parts
        (ux, uy), (wx, wy) = parts[0]
        across, ahead = ux * wy - uy * wx, ux * wx + uy * wy
        if ahead > 0.0 and -2.0 ** -20 < across < 0.0:          # no turn at all, but for rounding
            return [u]
        if across >= 0.0 and ahead >= COS_STEP:
            break
        halved = []
        for p, q in parts:
            x, y = p[0] + q[0], p[1] + q[1]
            size = sqrt(x * x + y * y)
            if size < 2.0 ** -10:                               # half a turn
                m = -p[1], p[0]
            else:
                m = x / size, y / size
            halved += [(p, m), (m, q)]
        parts = halved
    out = []
    for p, q in parts:
        k = 1.0 + (p[0] * q[0] + p[1] * q[1])
        out.append(((p[0] + q[0]) / k, (p[1] + q[1]) / k))
    return out


# ── cutting ─────────────────────────────────────────────────────────────────────────────────────────────────────────

def _sides(piece, a, b, tiny):
    """Each vertex's distance to the left of a → b; what is nearer than `tiny` lies on the line."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    size = sqrt(dx * dx + dy * dy)
    out = [(dx * (y - a[1]) - dy * (x - a[0])) / size for x, y in piece]
    return [0.0 if abs(s) <= tiny else s for s in out]


def _part(piece, sides, sign):
    """The part of a convex polygon on one side of a line; None when it has no area."""
    if not any(s * sign > 0.0 for s in sides):
        return None
    out = []
    for k in range(len(piece)):
        p, q, s, t = piece[k], piece[(k + 1) % len(piece)], sides[k], sides[(k + 1) % len(piece)]
        if s * sign >= 0.0:
            out.append(p)
        if s * t < 0.0:
            w = s / (s - t)
            out.append((p[0] + w * (q[0] - p[0]), p[1] + w * (q[1] - p[1])))
    return out


def _without(piece, shape, tiny):
    """A convex polygon without a convex shape, as convex parts: cut each time along the edge that leaves most outside. None when
    the two share no ground."""
    inside, edges = piece, [(a, b) for a, b in zip(shape, shape[1:] + shape[:1]) if distance(a, b, float) > 0.0]
    for a, b in edges:
        inside = _part(inside, _sides(inside, a, b, tiny), 1.0)
        if inside is None:
            return None
    out, inside = [], piece
    while True:
        best, most = None, 0.0
        for a, b in edges:
            sides = _sides(inside, a, b, tiny)
            part = _part(inside, sides, -1.0)
            size = area2(part) if part else 0.0
            if size > most:
                best, most = (part, _part(inside, sides, 1.0)), size
        if best is None:
            return out
        out.append(best[0])
        inside = best[1]
        if inside is None:
            return out


def _settled(piece, least=0.0):
    """The polygon without the vertices that rounding has made equal, straight or reflex; None when nothing is left, or a sliver no
    wider than `least`: a corner that stands on a wall is not exactly on it."""
    out = [p for k, p in enumerate(piece) if p != piece[k - 1]]
    k = 0
    while len(out) > 2 and k < len(out):
        if orient_sign(out[k - 1], out[k], out[(k + 1) % len(out)]) <= 0:
            del out[k]
            k = 0                                               # the turns at both its neighbours have changed
        else:
            k += 1
    if len(out) < 3:
        return None
    wide = min(max((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) for p in out) / distance(a, b, float)
               for a, b in zip(out, out[1:] + out[:1]))
    return out if wide > least else None


def _rejoined(pieces):
    """Pieces that have a whole edge in common and are convex together become one; the first pair first, until there is none."""
    k = 0
    while k < len(pieces):
        for j in range(k + 1, len(pieces)):
            whole = _joined(pieces[k], pieces[j])
            if whole:
                pieces[k] = whole
                del pieces[j]
                k = -1
                break
        k += 1
    return pieces


def _joined(one, two):
    for i in range(len(one)):
        a, b = one[i], one[(i + 1) % len(one)]
        for j in range(len(two)):
            if two[j] == b and two[(j + 1) % len(two)] == a:
                out = one[i + 1:] + one[:i + 1] + [two[(j + 2 + k) % len(two)] for k in range(len(two) - 2)]
                n = len(out)
                if all(orient_sign(out[k - 1], out[k], out[(k + 1) % n]) >= 0 for k in range(n)):
                    return _settled(out)
                return None
    return None


# ── as 1.1.0 does it ────────────────────────────────────────────────────────────────────────────────────────────────

def _erode_1_1_0(mesh, poly, radius, rules):
    """Each edge that shares nothing moves inwards; one that shares anything stays whole."""
    e, verts = rules.e, poly.vertices
    signed = area2(verts, rules) if len(verts) > 2 else 0.0
    if signed == 0.0 or not rules.zero_tests and abs(signed) < EPSILON:
        return None
    way, left = 1.0 if signed > 0 else -1.0, list(verts)
    for a, b in zip(verts, verts[1:] + verts[:1]):
        if any(edge_overlap(a, b, c, d, rules) for j in poly.neighbors if (q := mesh.get(j))
               for c, d in zip(q.vertices, q.vertices[1:] + q.vertices[:1])):
            continue
        dx, dy = e(b[0] - a[0]), e(b[1] - a[1])
        size = e(sqrt(e(e(dx * dx) + e(dy * dy))))
        if size == 0.0:
            continue
        nx, ny = e(-dy * way / size), e(dx * way / size)
        after = []
        for k in range(len(left)):
            p, q = left[k], left[(k + 1) % len(left)]
            s, t = (e(e(e(e(v[0] - a[0]) * nx) + e(e(v[1] - a[1]) * ny)) - radius) for v in (p, q))
            if s >= 0.0:
                after.append(p)
            if (s >= 0.0) != (t >= 0.0):
                w = e(s / e(s - t))
                after.append((e(p[0] + e(e(q[0] - p[0]) * w)), e(p[1] + e(e(q[1] - p[1]) * w))))
        left = after
        if len(left) < 3:
            return None
    out = []
    for p in left:
        p = M.f32(p[0]), M.f32(p[1])
        if not out or gap2(out[-1], p, e) >= (0.0 if rules.zero_tests else 1e-12) and out[-1] != p:
            out.append(p)
    if len(out) > 1 and (out[0] == out[-1] or not rules.zero_tests and gap2(out[0], out[-1], e) < 1e-12):
        out.pop()
    if len(out) < 3 or abs(area2(out, rules)) * 0.5 <= (0.0 if rules.zero_tests else EPSILON):
        return None
    return out
