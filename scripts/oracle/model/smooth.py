"""The port's string pulling and path corridors: smooth.rs and corridor.rs, for an agent without a radius."""
from math import sqrt

from .plane import NEAR, border_gap, border_parts, border_slack, centroid, cross, edge_overlap, finite, gap2, holds, turn, winding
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
        ground = a and b and (not rules.finite_only or winding(a.vertices, rules) and winding(b.vertices, rules))
        shared = ground and shared_border(a.vertices, b.vertices, rules)
        if ground and not shared and rules.over_slivers and j in a.neighbors:
            shared = border_past(mesh, a.vertices, b.vertices)
        if not shared:
            return None
        out.append(shared)
    return [*out, (goal, goal)]


def joined_most(points):
    """How far apart two pieces that erosion joins can be, in a mesh with these corners. It keeps nothing thinner than its hair, which is 2⁻²¹
    of the largest coordinate, and either piece can have lost such a strip, with a sliver as thin between them: three hairs."""
    return 3.0 * (4.0 * EPSILON * max((abs(c) for p in points for c in p), default=0.0))


def border_past(mesh, one, two):
    """`shared_border` of two polygons of a mesh of which the first lists the second and that are too far apart to have one, as pieces of an
    eroded mesh can be; None where erosion does not leave them so far apart. They may be as far apart as `joined_most` has it for the two, and
    by three times 10⁻⁴, which is a hair where corners do not meet. A border has to be longer than its sides may be apart: where there is none
    for all that is allowed, the door can be a short one, and then the sides nearest to each other are asked for alone. A sliver that reaches far
    out is dropped by its farthest corner, and a loose mesh has one hair for all of it: so where the two are farther apart than that, it is held
    against the whole mesh, and then sides up to three times as far apart as the nearest ones count."""
    most = max(joined_most(one + two), 3.0 * NEAR)
    if shared := shared_border(one, two, mesh.rules, most):
        return shared
    gap = border_gap(one, two, mesh.rules)
    if gap > most:
        most = min(joined_most(v for p in mesh.polys if finite(*p.vertices) for v in p.vertices), 3.0 * gap)
        if gap > most:
            return None
        if shared := shared_border(one, two, mesh.rules, most):
            return shared
    return shared_border(one, two, mesh.rules, gap)


def shared_border(one, two, rules=PORT, near=NEAR, ways=None):
    """(left, right) of the border of two convex polygons, as one sees it walking from the first into the second: all of it, whatever
    vertices lie along it. It runs as its longest part does: a short end of a needle can be a part too, and lies across."""
    if len(one) < 3 or len(two) < 2:
        return None
    if rules.whole_border and rules.exact_border:
        parts = [part[1:] for part in border_parts(one, two, rules, near, ways)]
    else:
        parts = [part for a0, a1 in zip(one, one[1:] + one[:1]) for b0, b1 in zip(two, two[1:] + two[:1])
                 if (part := edge_overlap(a0, a1, b0, b1, rules, near))]
    if not parts:
        return None
    first, last = max(parts, key=lambda part: gap2(*part, rules.e)) if rules.whole_border else parts[0]
    if rules.whole_border:
        axis = 0 if abs(last[0] - first[0]) >= abs(last[1] - first[1]) else 1
        up = 1.0 if last[axis] > first[axis] else -1.0
        first = min((p for p, _ in parts), key=lambda p: p[axis] * up)
        last = max((q for _, q in parts), key=lambda p: p[axis] * up)
    return (last, first) if (ways[0] if ways else winding(one, rules)) >= 0 else (first, last)


# ── the funnel ──────────────────────────────────────────────────────────────────────────────────────────────────────

def hair2(portals):
    """The square of the hair: of how far off a line of the funnel a point may be and still count as on it. It is 0 for a way that does not
    turn back. Rounding, or a gap between polygons, can put an end of a portal a little behind the portal before it, or beyond the next one,
    and so turn the way back. The hair is 64 times the most that an end is off so, for the others can be off by more than the ones that show
    it; but at least what rounding to f32 can make, and at most `border_slack`. Where an end is farther off than that the way really turns
    back, and it does not count."""
    points = [p for ends in portals for p in ends]
    slack, least, most = border_slack(points), 2.0 * EPSILON * max(abs(c) for p in points for c in p), -1.0
    for (l, r), (a, b) in zip(portals, portals[1:]):
        for o, p, q in ((l, r, a), (l, r, b), (b, a, l), (b, a, r)):
            if turn(o, p, q) < 0:
                px, py, qx, qy, dx, dy = p[0] - o[0], p[1] - o[1], q[0] - o[0], q[1] - o[1], q[0] - p[0], q[1] - p[1]
                off, sides = px * qy - py * qx, sorted((px * px + py * py, qx * qx + qy * qy, dx * dx + dy * dy))
                off = off * off / sides[1]                      # how far off one line the three are, seen from the one that sees the most
                if off <= slack * slack:
                    most = max(most, off)
    return min(slack * slack, max(least * least, 4096.0 * most)) if most >= 0.0 else 0.0


def funnel(portals, rules=PORT):
    """The shortest path through portals in order, by Mononen's funnel, for a way that does not turn back through one of them by more than a
    hair (`hair2`). It starts at the first portal's left end and stops at the last one's. There is none through a portal that is not finite."""
    def same(p, q):
        if rules.zero_tests:
            return p == q
        return abs(rules.e(p[0] - q[0])) < rules.e(1e-5) and abs(rules.e(p[1] - q[1])) < rules.e(1e-5)

    def push(p):
        if not rules.once or path[-1] != p:
            path.append(p)

    def off_line(o, p, q):
        """(a, b): a / b is the square of how far the nearer of p and q is off the line from o through the other."""
        px, py, qx, qy = p[0] - o[0], p[1] - o[1], q[0] - o[0], q[1] - o[1]
        off = px * qy - py * qx
        return off * off, max(px * px + py * py, qx * qx + qy * qy)

    def turns(o, p, q):
        """The turn from o → p to o → q, but 0 when the nearer of p and q is within the hair of the line from o through the other."""
        way = turn(o, p, q, rules)
        if not way or not hair:
            return way
        off, size = off_line(o, p, q)
        return 0 if off <= hair * size else way

    def along(o, p, q):
        """For three points on one line: above 0 when p and q lie on the same side of o, below 0 when it is between them."""
        return (p[0] - o[0]) * (q[0] - o[0]) + (p[1] - o[1]) * (q[1] - o[1])

    def nearer(o, p, q):
        """Whether p is nearer to o than q, from the products of what they differ by and what they are off together: for two points ahead on
        one line no part of the sum is above 0 and another below it."""
        return (q[0] - p[0]) * ((q[0] - o[0]) + (p[0] - o[0])) + (q[1] - p[1]) * ((q[1] - o[1]) + (p[1] - o[1])) > 0

    def crossed(over, side, p):
        """Whether p, the new end of one side, has crossed the other one, whose end is `side`, when the turn from there to p is `over`,
        above 0 for past it. On one line with it it has when that end is the apex, and else not when both lie ahead, nor when the funnel
        is half a turn wide. Where a hair counts it has only at the apex: a later end can lie on that line by less than a hair and not have
        come over, and a portal that is seen from behind makes no funnel (`flat`)."""
        if over or not rules.ends_in_line:
            return over >= 0
        return same(apex, side) or not hair and along(apex, side, p) <= 0 and turns(apex, left, right) != 0

    def comes(o, ends, off2):
        """Whether a portal comes to within the distance of o that has this square."""
        px, py, dx, dy = ends[0][0] - o[0], ends[0][1] - o[1], ends[1][0] - ends[0][0], ends[1][1] - ends[0][1]
        on, size = -(px * dx + py * dy), dx * dx + dy * dy
        if 0.0 < on < size:
            off = px * dy - py * dx
            return off * off <= off2 * size
        if on > 0.0:
            px, py = ends[1][0] - o[0], ends[1][1] - o[1]
        return px * px + py * py <= off2

    def leaves(p, ends):
        """Whether a string that goes straight to p, an end of a later portal on one line with an end of this one, leaves this one out: p is nearer
        than both of its ends, and does not come to it, nor does the way there cross it. Within two hairs is near enough: one for the line, and
        one for what the way turns back by."""
        if hair <= 0.0 or not all(nearer(apex, p, e) for e in ends) or comes(p, ends, 4.0 * hair):
            return False
        return turn(*ends, p, rules) < 0 or turn(apex, p, ends[0], rules) < 0 or turn(apex, p, ends[1], rules) > 0

    def wider(side, p, wide):
        """Whether p, a new end of one side, is wider than its last one by less than a hair, and `wide` is that turn. The last one stays then,
        for else the hairs would add up from portal to portal."""
        return hair > 0.0 and along(apex, side, p) > 0 and turn(apex, side, p, rules) == wide

    def flat(l, r, first=False):
        """Whether two ends lie ahead on one line. For the first portal behind a bend, where a hair counts, also when it is seen from behind by
        up to two hairs: one that the string may be short of the portal before it, and one that the way turns back by."""
        way = turns(apex, l, r)
        if along(apex, l, r) <= 0 or way < 0:
            return False
        off, size = off_line(apex, l, r)
        return way == 0 or first and hair > 0.0 and off <= hair * (4.0 * size)

    def misses(p, q, ends):
        """Whether the way straight from p to q, which has the left one of a portal's ends on its right, passes the portal by."""
        return turn(p, q, ends[1], rules) < 0 or turn(*ends, p, rules) * turn(*ends, q, rules) > 0
    if not portals or rules.finite_only and not finite(*(p for ends in portals for p in ends)):
        return []
    if len(portals) == 1:
        return [portals[0][0]]
    hair = hair2(portals) if rules.line_by_hair else 0.0
    apex = left = portals[0][0]
    right, path = portals[0][1], [apex]
    left_at = right_at = left_from = right_from = 0             # the portal of each end, and the first one with an end on the same line
    fresh = same(apex, right)                                   # no portal has been looked at since the last bend
    i = 1
    while i < len(portals):
        new_left, new_right = portals[i]
        if fresh and hair and along(apex, new_left, new_right) <= 0 and apex not in portals[i] and comes(apex, portals[i], hair):
            i += 1                                              # the string is there already, between its ends
            continue
        first, fresh = fresh, False
        thin = False                                            # both ends ahead on one line
        side = turns(apex, right, new_right)
        if side >= 0:                                           # not wider on the right
            over = turns(apex, left, new_right)
            if same(apex, right) or not crossed(over, left, new_right):
                thin = rules.ends_in_line and flat(left, new_right)
                if first or side > 0:
                    right_from = i
                if side > 0 or not wider(right, new_right, -1):
                    right, right_at = new_right, i
            else:                                               # the right end has crossed the left: turn there
                push(left)
                apex, right, right_at, fresh = left, left, left_at, True
                i = left_at + 1
                continue
        side = turns(apex, left, new_left)
        if not thin and side <= 0:
            over = -turns(apex, right, new_left)
            if same(apex, left) or not crossed(over, right, new_left):
                thin = rules.ends_in_line and flat(new_left, right, first)
                if first or side < 0:
                    left_from = i
                if side < 0 or not wider(left, new_left, 1):
                    left, left_at = new_left, i
            else:
                push(right)
                apex, left, left_at, fresh = right, right, right_at, True
                i = right_at + 1
                continue
        if thin:                                                # every way on goes by the nearer of them
            near, i = (left, left_at) if nearer(apex, left, right) else (right, right_at)
            old = min(left_from, right_from)
            if i > old and leaves(near, portals[old]):          # but first by the portal at which the line began
                near, i = portals[old][0 if nearer(apex, *portals[old]) else 1], old
            if not hair or gap2(near, apex, float) > hair:      # it is there already when that is no farther than a hair
                push(near)
                apex = near
            left = right = apex
            left_at = right_at = i
            fresh = True
        i += 1
        if i == len(portals) and left_at < i - 1 and rules.last_leg and misses(apex, portals[-1][0], portals[left_at]):
            push(left)                                          # the goal is to the left of the funnel, and no portal behind it says so
            apex, right, right_at, fresh = left, left, left_at, True
            i = left_at + 1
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
        the polygon where the agent was, else it does not lead there, and goes through none of what lies behind."""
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
        again = mesh.rules.behind_once and any(i in path for i in self.polys[:self.current])
        self.polys[self.current:] = path + tail
        if mesh.rules.behind_led and starts != here or again:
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
