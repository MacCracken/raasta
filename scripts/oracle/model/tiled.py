"""The port's tiled navmesh: tiled.rs. Each tile has a mesh in coordinates of its own, from 0 to the tile's size.

A tile is (x, y) and a polygon (tile, id); both are ordered by their numbers, and so are the heap's ties. Nothing is moved to world
coordinates before it is returned: a position goes into the coordinates of a tile, and the distance of two centroids is taken from their
offsets and the number of tiles between. The size of a tile is a finite f32 above 0."""
from math import floor, fma, inf, nextafter

from .grid import cell_along, to_i32
from .mesh import NavMesh, cheapest, triangulate
from .plane import as_middle, between, distance, edge_overlap, finite
from .rules import M, PORT


def product32(k, size):
    """k·size as the nearest f32. It can need 55 bits: an f64 that something was cut from gets an odd last bit, so that it does not look as
    if it lay in the middle of two f32s."""
    x = k * size
    rest = fma(float(k), size, -x)
    if rest != 0.0 and M.bits(x) & 1 == 0:
        x = nextafter(x, inf if rest > 0.0 else -inf)
    return M.f32(x)


RIGHT, TOP = 0, 1                                               # the border between a tile and the next along x, and along y


class TiledNavMesh:
    def __init__(self, size, rules=PORT):
        self.size, self.tiles, self.joins, self.rules = size, {}, [], rules
        self.said = {}                                          # {tile: where a document says that its corner is}, until another mesh is put there

    # ── places ──

    def world_to_tile(self, p):
        """The tile a position is in: k with k·size ≤ x < (k + 1)·size on each axis; None when it is not finite."""
        if self.rules.finite_only and not finite(p):
            return None
        if not self.rules.tile_frames:
            return tuple(to_i32(floor(k) if abs(k) < inf else k) if (k := self.rules.e(c / self.size)) == k else 0 for c in p)
        k = tuple(cell_along(c, self.size, self.rules) for c in p)
        return None if None in k else k

    def origin(self, tile):
        """The corner of a tile in the world, as it is stored."""
        if tile in self.said:
            return self.said[tile]
        if not self.rules.tile_frames:
            return tuple(self.rules.e(M.f32(float(k)) * self.size) for k in tile)
        return tuple(product32(k, self.size) for k in tile)

    def local(self, p, tile):
        """A position in the tile's own coordinates. Rounding never moves one onto the tile's far border: it stays on its side."""
        if not self.rules.tile_frames:
            return tuple(self.rules.e(c - o) for c, o in zip(p, self.origin(tile)))
        out = []
        for c, k in zip(p, tile):
            x, past = fma(-float(k), self.size, c), fma(-(k + 1.0), self.size, c)
            out.append(nextafter(x, inf if past > 0.0 else 0.0) if x == self.size and past != 0.0 else x)
        return tuple(out)

    def _around(self, p):
        """[(tile, p in it)]: the tile a position is in, and the loaded ones of the eight about it, whose ground may reach over their border."""
        own = self.world_to_tile(p)
        if own is None:
            return []
        here = self.local(p, own)
        if not self.rules.tile_borders:
            return [(own, here)]
        (x, y), steps = own, (-1, 0, 1)
        return [(own, here), *((t, self.local(p, t)) for i in steps for j in steps if (t := (x + i, y + j)) != own and t in self.tiles)]

    def _ends(self, p):
        """The polygons a search may start or end in: those of the position's own tile that hold it, and unless one holds it inside those
        of the tiles about it. Of these the ones of finite cost, if there are any."""
        out = []
        for k, (tile, here) in enumerate(self._around(p)):
            held = self.tiles[tile].holding(here) if tile in self.tiles else []
            out += [(tile, i) for i, _ in held]
            if k == 0 and any(where == 2 for _, where in held):
                break
        return [u for u in out if self._weight(u) < inf] or out if self.rules.every_border else out[:1]

    # ── tiles ──

    def load_tile(self, tile, mesh):
        """Puts a mesh in a place. What was joined to the one it takes the place of is let go; nothing is joined to the new one yet. Where
        there was none, a document's joins may lead to the place all the same: 1.1.0 keeps them, for whatever polygons come."""
        if tile in self.tiles or self.rules.joined_when_asked:
            self._let_go(tile)
        self.tiles[tile] = mesh
        self.said.pop(tile, None)

    def unload_tile(self, tile):
        if self.tiles.pop(tile, None) is None:
            return False
        self.said.pop(tile, None)
        self._let_go(tile)
        return True

    def rebake_tile(self, tile, outline):
        """Whether the outline could be baked. One that is refused leaves everything as it was."""
        if triangulate(outline, self.rules) is None:
            return False
        self.load_tile(tile, NavMesh.bake(outline, self.rules))
        self.rebuild_tile_connections(tile)
        return True

    def _let_go(self, tile):
        self.joins = [j for j in self.joins if tile not in (j[0][0], j[1][0])]

    def rebuild_tile_connections(self, tile):
        """Joins one tile to the four beside it afresh."""
        self._let_go(tile)
        x, y = tile
        for a, b, border in ((tile, (x + 1, y), RIGHT), ((x - 1, y), tile, RIGHT), (tile, (x, y + 1), TOP), ((x, y - 1), tile, TOP)):
            self._join(a, b, border)
        if self.rules.joins_in_order:                           # 1.1.0 leaves them at the end
            self.joins.sort(key=lambda j: (j[0][0], j[0][0][0] == j[1][0][0], j[0][1], j[1][1]))

    def rebuild_connections(self):
        """Joins all tiles afresh: in the order of the tiles, the right border of each before its top one, then of the polygons."""
        self.joins = []
        for x, y in sorted(self.tiles):
            self._join((x, y), (x + 1, y), RIGHT)
            self._join((x, y), (x, y + 1), TOP)

    def _join(self, a, b, border):
        """Joins the polygons of two tiles whose sides on their border meet over some length."""
        if a not in self.tiles or b not in self.tiles:
            return
        one, two = self._sides(a, border, self.size), self._sides(b, border, 0.0)
        for i, here in one:
            for j, there in two:
                if any(self._meet(s, r, border) for s in here for r in there):
                    p, r = self.tiles[a].polys[i], self.tiles[b].polys[j]
                    self.joins.append(((a, p.id), (b, r.id), M.f32(self._apart((a, self.tiles[a]._middle(i)), (b, self.tiles[b]._middle(j))))))

    def _sides(self, tile, border, line):
        """[(polygon, [its sides on a border])]: both ends within a twentieth of a tile of it. A side is (low, high) along the border."""
        e, out = self.rules.e, []
        near = e(self.size * e(0.05))
        whole = self.tiles[tile]._whole()
        for i, poly in enumerate(self.tiles[tile].polys):
            if self.rules.joined_in_place and (poly.id != i or poly not in whole):
                continue
            v, found = poly.vertices, []
            on = [20.0 * abs(p[border] - line) <= self.size if self.rules.f64 else e(abs(e(p[border] - line))) < near for p in v]
            for k in range(len(v)):
                m = (k + 1) % len(v)
                if on[k] and on[m]:
                    found.append(tuple(sorted((v[k][1 - border], v[m][1 - border]))))
            if found:
                out.append((i, found))
        return out

    def _meet(self, s, r, border):
        if self.rules.exact_border:
            return max(s[0], r[0]) < min(s[1], r[1])
        ends = [(self.size, c) if border == RIGHT else (c, self.size) for c in (*s, *r)]
        return edge_overlap(*ends, self.rules) is not None

    # ── the search ──

    def _weight(self, u):
        return self.tiles[u[0]]._weight(u[1], None)

    def _apart(self, one, two):
        """The distance of two centroids, each (tile, middle). The whole tiles between are taken first from the farther of the two, so
        that the distance of two close to one border is as good as that of two in one tile."""
        rules, e = self.rules, self.rules.e
        (s, a), (t, b) = one, two
        if not rules.tile_frames:
            return distance(*(tuple(e(e(m[k] + m[k + 2]) + o) for k, o in enumerate(self.origin(tile))) for tile, m in (one, two)), e)
        a, b = list(a), list(b)
        for k in (0, 1):
            if s[k] > t[k]:
                a[k], b[k] = a[k], b[k] - (s[k] - t[k]) * self.size
            elif s[k] < t[k]:
                a[k] -= (t[k] - s[k]) * self.size
        return between(a, b, e)

    def find_path(self, start, goal):
        """The way as the centroids of its polygons, in the world."""
        path = self.find_polygons(start, goal)
        return path and [self.waypoint(u) for u in path]

    def waypoint(self, u):
        (tile, i), e = u, self.rules.e
        x, y, dx, dy = self.tiles[tile]._middle(i)
        if not self.rules.tile_frames:
            return tuple(M.f32(e(e(c + d) + o)) for c, d, o in zip((x, y), (dx, dy), self.origin(tile)))
        return tuple(M.f32(k * self.size + c + d) for k, c, d in zip(tile, (x, y), (dx, dy)))

    def find_polygons(self, start, goal):
        """The cheapest path of polygons. A tile that has both points is searched by itself first, and all the tiles only when it has no
        path, whatever it costs."""
        first, last = self._ends(start), self._ends(goal)
        if not first or not last:
            return None
        both = [u for u in first if u in last]
        if both:
            return [min(both, key=lambda u: (self._weight(u), u))]
        shared = {t for t, _ in first} & {t for t, _ in last}
        return shared and self._search(start, goal, first, last, shared, False) or self._search(start, goal, first, last, self.tiles, True)

    def _search(self, start, goal, first, last, tiles, across):
        e, middles, beside = self.rules.e, {}, {}
        if across:
            for a, b, _ in self.joins:
                beside.setdefault(a, []).append(b)
                beside.setdefault(b, []).append(a)

        def at(u):
            if u not in middles:
                middles[u] = u[0], self.tiles[u[0]]._middle(u[1])
            return middles[u]

        def walks(ends, p):
            """As in a mesh: they decide between several ends, so that a single one needs none."""
            if len(ends) == 1:
                return {ends[0]: 0.0}
            return {u: 0.0 if (w := self._weight(u)) == inf else
                    e(between(as_middle(self.local(p, u[0])), at(u)[1], e) * w) for u in ends}
        scale, out = min((self.tiles[t].scale() for t in tiles), default=1.0), walks(last, goal)

        def h(u):
            return min(e(e(self._apart(at(u), at(v)) * scale) + w) for v, w in out.items())

        def ways(u):
            tile, i = u
            mesh = self.tiles[tile]
            for j in mesh.polys[i].neighbors:
                if mesh.get(j):
                    yield (tile, j), e(self._apart(at(u), at((tile, j))) * mesh._weight(j, None))
            for v in beside.get(u, ()):
                if v[0] in self.tiles and self.tiles[v[0]].get(v[1]):       # a document's joins may lead nowhere
                    yield v, e(self._apart(at(u), at(v)) * self._weight(v))
        return cheapest(walks(first, start), out, ways, h, ((inf,),), e)
