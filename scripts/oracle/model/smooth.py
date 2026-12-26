"""The port's string pulling and path corridors: smooth.rs and corridor.rs, for an agent without a radius."""
from math import sqrt

from .plane import NEAR, border_parts, centroid, cross, edge_overlap, finite, holds, turn, winding
from .rules import EPSILON, M, PORT


def funnel_smooth(points, rules=PORT):
    """Drops the waypoints where the way turns by less than about 15 degrees (a sine of 0.26), as seen from the last one kept."""
    if len(points) <= 2:
        return list(points)
    e, out, anchor = rules.e, [points[0]], 0
    for i in range(2, len(points)):
        prev, mid, after = points[anchor], points[i - 1], points[i]
        ax, ay, bx, by = e(mid[0] - prev[0]), e(mid[1] - prev[1]), e(after[0] - mid[0]), e(after[1] - mid[1])
        size = e(e(sqrt(e(e(ax * ax) + e(ay * ay)))) * e(sqrt(e(e(bx * bx) + e(by * by)))))
        if size > (0.0 if rules.zero_tests else EPSILON):
            sine, cosine = e(abs(cross(ax, ay, bx, by, e)) / size), e(e(e(ax * bx) + e(ay * by)) / size)
            if sine > e(0.26) or cosine < 0.0:
                out.append(mid)
                anchor = i - 1
    return [*out, points[-1]]


# ── portals ─────────────────────────────────────────────────────────────────────────────────────────────────────────

def extract_portals(mesh, path, start, goal):
    """[(left, right)] of the borders a path of polygon ids crosses, between a portal at the start and one at the goal; None when two
    polygons that follow each other share no border. One without area, or with a corner that is not finite, has none: it has no left."""
    rules = mesh.rules
    if not path:
        return []
    out = [(start, start)]
    for i, j in zip(path, path[1:]):
        a, b = mesh.get(i), mesh.get(j)
        shared = a and b and (not rules.finite_only or winding(a.vertices, rules) and winding(b.vertices, rules))
        shared = shared and shared_border(a.vertices, b.vertices, rules)
        if not shared:
            return None
        out.append(shared)
    return [*out, (goal, goal)]


def shared_border(one, two, rules=PORT, near=NEAR, ways=None):
    """(left, right) of the border of two convex polygons, as one sees it walking from the first into the second: all of it, whatever
    vertices lie along it."""
    if len(one) < 3 or len(two) < 2:
        return None
    if rules.whole_border and rules.exact_border:
        parts = [part[1:] for part in border_parts(one, two, rules, near, ways)]
    else:
        parts = [part for a0, a1 in zip(one, one[1:] + one[:1]) for b0, b1 in zip(two, two[1:] + two[:1])
                 if (part := edge_overlap(a0, a1, b0, b1, rules, near))]
    if not parts:
        return None
    first, last = parts[0]
    if rules.whole_border:
        axis = 0 if abs(last[0] - first[0]) >= abs(last[1] - first[1]) else 1
        up = 1.0 if last[axis] > first[axis] else -1.0
        first = min((p for p, _ in parts), key=lambda p: p[axis] * up)
        last = max((q for _, q in parts), key=lambda p: p[axis] * up)
    return (last, first) if (ways[0] if ways else winding(one, rules)) >= 0 else (first, last)


# ── the funnel ──────────────────────────────────────────────────────────────────────────────────────────────────────

def funnel(portals, rules=PORT):
    """The shortest path through portals in order, by Mononen's funnel. It starts at the first portal's left end and stops at the
    last one's. There is none through a portal that is not finite."""
    def same(p, q):
        if rules.zero_tests:
            return p == q
        return abs(rules.e(p[0] - q[0])) < rules.e(1e-5) and abs(rules.e(p[1] - q[1])) < rules.e(1e-5)

    def push(p):
        if not rules.once or path[-1] != p:
            path.append(p)
    if not portals or rules.finite_only and not finite(*(p for ends in portals for p in ends)):
        return []
    if len(portals) == 1:
        return [portals[0][0]]
    apex = left = portals[0][0]
    right, path = portals[0][1], [apex]
    left_at = right_at = 0
    i = 1
    while i < len(portals):
        new_left, new_right = portals[i]
        if turn(apex, right, new_right, rules) >= 0:            # not wider on the right
            if same(apex, right) or turn(apex, left, new_right, rules) < 0:
                right, right_at = new_right, i
            else:                                               # the right end has crossed the left: turn there
                push(left)
                apex, right, right_at = left, left, left_at
                i = left_at + 1
                continue
        if turn(apex, left, new_left, rules) <= 0:
            if same(apex, left) or turn(apex, right, new_left, rules) > 0:
                left, left_at = new_left, i
            else:
                push(right)
                apex, left, left_at = right, right, right_at
                i = right_at + 1
                continue
        i += 1
    if not same(path[-1], portals[-1][0]):
        path.append(portals[-1][0])
    return path


# ── corridors ───────────────────────────────────────────────────────────────────────────────────────────────────────

class PathCorridor:
    """The polygons of a path, and where on them the agent is."""

    def __init__(self, polys, position, goal, current=0):
        self.polys, self.position, self.goal = list(polys), position, goal
        self.current = min(current, max(len(self.polys) - 1, 0))

    @classmethod
    def find(cls, mesh, position, goal):
        path = mesh.find_path(position, goal)
        return path and cls(path, position, goal)

    def move_position(self, mesh, position):
        """The polygon the agent is in now: the first ahead that holds it, or else the first behind; as it was when none does."""
        self.position = position
        for i in (*range(self.current, len(self.polys)), *range(self.current)):
            poly = mesh.get(self.polys[i])
            if poly and holds(poly.vertices, position, mesh.rules):
                self.current = i
                return

    def trim_passed(self):
        del self.polys[:self.current]
        self.current = 0

    def replan(self, mesh):
        path = mesh.find_path(self.position, self.goal)
        if path is None:
            return False
        self.polys, self.current = path, 0
        return True

    def replan_local(self, mesh, rejoin):
        """A new way to the polygon at `rejoin`, or to an earlier meeting with the corridor beyond the agent when it crosses one. A
        way that does not meet it, as to a floor below the polygon, is none. What lies behind the agent stays when the way begins in
        the polygon where the agent was; else it does not lead there."""
        rejoin = min(rejoin, max(len(self.polys) - 1, 0))
        if rejoin <= self.current:
            return self.replan(mesh)
        poly = mesh.get(self.polys[rejoin])
        if poly is None:
            return self.replan(mesh)
        x, y = centroid(poly.vertices, mesh.rules)
        path = mesh.find_path(self.position, (M.f32(x), M.f32(y)))
        if path is None:
            return self.replan(mesh)
        tail, starts, here = self.polys[rejoin:], path[0], self.polys[self.current]
        if mesh.rules.tail_met and not any(i in tail for i in path):
            return self.replan(mesh)
        if mesh.rules.loops_cut:
            for k, i in enumerate(path):
                if i in tail:
                    path, tail = path[:k], tail[len(tail) - 1 - tail[::-1].index(i):]
                    break
        elif path[-1] == tail[0]:
            path = path[:-1]
        self.polys[self.current:] = path + tail
        if mesh.rules.behind_led and starts != here:
            self.trim_passed()
        return True

    def smooth_path(self, mesh):
        """The waypoints from the position to the goal; none when one of the two is not finite. Where two polygons of the corridor share
        no border, as at an off-mesh link, it goes by way of the polygons' centroids, but not of one that is nowhere."""
        rest, known = self.polys[self.current:], mesh.rules.finite_only
        if known and not finite(self.position, self.goal):
            return []
        if not rest:
            return [self.position]
        if len(rest) == 1 and not mesh.rules.once:
            return [self.position, self.goal]
        portals = extract_portals(mesh, rest, self.position, self.goal)
        if portals:
            return funnel(portals, mesh.rules)
        middle = [centroid(p.vertices, mesh.rules) for i in rest if (p := mesh.get(i)) and (p.vertices or not known)]
        middle = [(M.f32(x), M.f32(y)) for x, y in middle]
        path = [self.position, *(p for p in middle if finite(p) or not known), self.goal]
        return [p for k, p in enumerate(path) if not k or p != path[k - 1] or not mesh.rules.once]

    def set_goal(self, mesh, goal):
        old, self.goal = self.goal, goal
        if self.replan(mesh):
            return True
        if mesh.rules.goal_kept:
            self.goal = old
        return False
