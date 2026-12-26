"""The port's erosion of a navmesh by an agent's radius (choice E3).

A polygon loses what lies within the radius of a wall. Its walls are the parts of edges that no joined polygon shares, its own and
those of the polygons that can be reached from it through borders within the radius. Two shapes cover that ground, both convex: a
strip along each wall, and a fan at each corner the ground turns round, whose arc becomes short segments outside the circle. What a
polygon keeps is cut into convex pieces, so one polygon can become several.

Borders may be a hair apart (`border_slack`), and a hair between two corners is no wall: corners that belong together are made one
first. How loose the mesh was then says what is too thin to keep, so a mesh whose parts meet is eroded exactly."""
from math import isnan, sqrt

from .mesh import NavMesh, NavPoly
from .plane import area2, border_parts, border_slack, distance, edge_overlap, finite, gap2, holds, nearest_on_segment, orient_sign, winding
from .rules import EPSILON, M, PORT
from .smooth import shared_border


def erode_navmesh(mesh, radius, rules=PORT):
    """The mesh for an agent of this radius: the pieces of each polygon in turn, with its cost and layer. A radius that is not above
    0 changes nothing. A piece lists first the other pieces of its polygon that it touches, then those of its polygon's neighbours."""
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
        hair = max(ground.hair, 4.0 * EPSILON * max((abs(c) for p in ground.polys for v in p for c in v), default=0.0))
        ways = ground.ways
        kept = [ground.pieces(i, radius) if radius < ground.across else [] for i in range(len(mesh.polys))]
    ids, n = [], 0
    for some in kept:
        ids.append(range(n, n + len(some)))
        n += len(some)

    def meet(one, two, i, j):
        return shared_border(one, two, rules, hair, ways[i] and (ways[i], ways[j]))
    for i, (poly, some) in enumerate(zip(mesh.polys, kept)):
        for k, verts in zip(ids[i], some):
            beside = [j for j in ids[i] if j != k and meet(verts, some[j - ids[i][0]], i, i)]
            for q in poly.neighbors:
                if mesh.get(q) and q != i:
                    beside += [j for j, other in zip(ids[q], kept[q])
                               if j != k and (not rules.wall_parts or meet(verts, other, i, q))]
            out.add_poly(NavPoly(k, verts, beside, poly.cost, poly.layer))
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
        self.ways = [winding(p, rules) if len(p) > 2 else 0 for p in self.polys]
        self.rings = [list(p) if way > 0 else p[::-1] if way < 0 else [] for p, way in zip(self.polys, self.ways)]
        xs, ys = ([v[c] for ring in self.rings for v in ring] or [0.0] for c in (0, 1))
        self.across = max(xs) - min(xs) + max(ys) - min(ys)     # no point of the mesh is further from a wall
        # [(other, its edge, first, last)] of the borders of each polygon
        self.shared = [[(j, *part) for j in s for part in border_parts(self.rings[i], self.rings[j], rules, ways=(1, 1))]
                       for i, s in enumerate(self.beside)]
        self.border = [self._border(i) for i in range(len(mesh.polys))]
        self.walls = [self._walls(i) for i in range(len(mesh.polys))]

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
        """The walls of polygon i, those that go straight on as one. One that turns back on itself is two."""
        def on(a, b, c):
            return orient_sign(a, b, c) == 0 and (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) > 0.0
        joined = []
        for a, b, other in self.border[i]:
            if other is not None:
                continue
            if joined and joined[-1][1] == a and on(joined[-1][0], a, b):
                joined[-1] = joined[-1][0], b
            else:
                joined.append((a, b))
        if len(joined) > 1 and joined[-1][1] == joined[0][0] and on(joined[-1][0], *joined[0]):
            joined[0] = joined.pop()[0], joined[0][1]
        return joined

    def near(self, i, radius):
        """The walls that can take ground from polygon i."""
        if not self.rules.across_portals:
            return self.walls[i]
        ring, seen, turn_ = self.rings[i], {i}, [i]
        for k in turn_:
            for j, _, a, b in self.shared[k]:
                if j not in seen and (k == i or _apart(a, b, ring, self.rules) < radius):
                    seen.add(j)
                    turn_.append(j)
        return [w for k in turn_ for w in self.walls[k]]

    def pieces(self, i, radius):
        """What polygon i keeps, as convex polygons wound as it is."""
        ring = self.rings[i]
        if len(ring) < 3:
            return []
        walls = self.near(i, radius)
        o = ring[0]

        def here(p):
            return p[0] - o[0], p[1] - o[1]
        shapes = [_strip(here(a), here(b), radius) for a, b in walls]
        starts = {}
        for a, b in walls:
            starts.setdefault(a, []).append(b)
        for a, b in walls:
            shapes += _fans(here(a), here(b), _next_wall(a, b, starts.get(b, [])), o, radius)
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
            return []
        if not touched and self.polys[i] == self.mesh.polys[i].vertices:
            return [self.polys[i]]
        out, least = [], max(4.0 * EPSILON * max(abs(c) for p in ring for c in p), self.hair)
        for piece in left:
            piece = _settled([(M.f32(x + o[0]), M.f32(y + o[1])) for x, y in piece], least)
            if piece:
                out.append(piece)
        out = _rejoined(out)
        return out if self.ways[i] > 0 else [p[::-1] for p in out]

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
    """The polygons with one corner where joined ones have corners a hair apart: no further than two borders may be, nor than a quarter
    of their shortest edge or of the border. Of corners that are one the first counts, in the order of the polygons. A mesh whose
    corners meet stays as it is. And the furthest that a corner has moved."""
    order, spots, same, far = {}, [], [], 0.0
    for v in (v for p in polys for v in p):
        if v not in order:
            order[v] = len(spots)
            same.append(len(spots))
            spots.append(v)

    def first(k):
        while same[k] != k:
            k = same[k]
        return k
    for i, others in enumerate(beside):
        for j in others:
            if j < i:
                continue
            some = [gap2(a, b, float) for p in (polys[i], polys[j]) for a, b in zip(p, p[1:] + p[:1]) if a != b]
            some += [gap2(a, b, float) for _, a, b in border_parts(polys[i], polys[j], rules)]
            least = min(border_slack((*polys[i], *polys[j])), sqrt(min(some, default=0.0)) * 0.25)
            for v in polys[i]:
                for w in polys[j]:
                    if v != w and gap2(v, w, float) <= least * least:
                        a, b = sorted((first(order[v]), first(order[w])))
                        same[b] = a
    for k, v in enumerate(spots):
        far = max(far, distance(v, spots[first(k)], float))
    return [[v if first(order[v]) == order[v] else spots[first(order[v])] for v in p] for p in polys], far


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


# ── what a wall takes ───────────────────────────────────────────────────────────────────────────────────────────────

def _normal(a, b):
    """The unit normal of a → b on its left."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    size = sqrt(dx * dx + dy * dy)
    return -dy / size, dx / size


def _strip(a, b, radius):
    n = _normal(a, b)
    return [a, b, (b[0] + radius * n[0], b[1] + radius * n[1]), (a[0] + radius * n[0], a[1] + radius * n[1])]


def _fans(a, v, after, o, radius):
    """The ground round the corner v that no strip covers, none where the ground does not turn round it. A wall that ends at nothing
    has half a circle. Where a wall folds back it can be a hair more than that, and is two parts, as every shape has to be convex."""
    if after and after[1] < 2:
        return []
    n1 = _normal(a, v)
    c = after and (after[0][0] - o[0], after[0][1] - o[1])
    n2 = _normal(v, c) if after else (-n1[0], -n1[1])
    parts = [(n2, n1)]
    if after and after[1] == 3 and n2[0] * n1[1] - n2[1] * n1[0] < 0.0:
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
