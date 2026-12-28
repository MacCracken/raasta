"""The port's ORCA and crowds: rvo.rs and crowd.rs.

A half-plane is (nx, ny, c): the velocities v with n·v ≥ c, for a unit normal n. A velocity breaks it by c − n·v. Two planes are parallel
when their normals agree, or are opposite, to within NOISE, which is what rounding may leave between equal ones. No others are, however
near: then either answer breaks the planes by no more than the numbers are off, which is what SLACK allows. What they are off by goes by the
velocities at hand and by how far the plane itself is, not by the speed limit, which may be infinite, nor by the other planes. The steps are
RVO2's: the planes in their order, each tried on the line where it is just kept."""
from dataclasses import dataclass
from math import floor, fma, inf, isnan, sqrt

from .agent import moved, span
from .grid import to_i32
from .plane import finite
from .rules import EPSILON, F32_MAX, M, PORT
from .steer import STILL, dot, length, minus, plus, stored, times

LEAST_SPAN = M.from_decimal32("0.001")                          # seconds: an overlap is never resolved in less without a time step
PARALLEL = M.from_decimal32("0.00001")                          # RVO2's RVO_EPSILON, which only 1.1.0's form uses
NOISE = 2.0 ** -48                                              # of a velocity: what a plane may seem to be broken by, or by more than another; and
#                                                                 what may seem to lie between two unit normals that are the same
SLACK = 2.0 ** -30                                              # of a velocity: a least violation is not told from one this near


@dataclass
class RvoAgent:
    position: tuple
    velocity: tuple
    preferred: tuple
    radius: float
    max_speed: float


# ── the half-plane ──────────────────────────────────────────────────────────────────────────────────────────────────

def half_plane(a, b, inv_tau, inv_dt, tiebreak, rules=PORT):
    """(point, normal) of the plane that agent a keeps to for b, not yet rounded. The least change that takes the relative velocity out
    of the velocity obstacle is u; a makes half of it."""
    e = rules.e
    p, v = minus(b.position, a.position, e), minus(a.velocity, b.velocity, e)
    size = e(a.radius + b.radius)
    far2, size2 = dot(p, p, e), e(size * size)
    if far2 > size2:
        w = minus(v, times(p, inv_tau, e), e)
        w2, back = dot(w, w, e), dot(w, p, e)
        if back < 0.0 and e(back * back) > e(size2 * w2):       # out by the round end
            n = e(sqrt(w2))
            normal = tuple(e(c / n) for c in w)
            u = times(normal, e(e(size * inv_tau) - n), e)
        else:                                                   # out by a leg: the left one, or the right one when dead ahead
            leg, (x, y) = e(sqrt(e(far2 - size2))), p
            if e(e(x * w[1]) - e(y * w[0])) > 0.0:
                d = e(e(x * leg) - e(y * size)), e(e(x * size) + e(y * leg))
            else:
                d = -e(e(x * leg) + e(y * size)), -e(e(-x * size) + e(y * leg))
            d = tuple(e(c / far2) for c in d)
            u, normal = minus(times(d, dot(v, d, e), e), v, e), (-d[1], d[0])
    else:                                                       # they overlap: out by the end of the time step
        w = minus(v, times(p, inv_dt, e), e)
        n = length(w, e)
        if n > (0.0 if rules.zero_tests else EPSILON):
            normal = tuple(e(c / n) for c in w)
        else:                                                   # every way out is as short: straight apart, or along x by the order of the pair
            n = 0.0
            away = length(p, e)
            normal = tuple(e(-c / away) for c in p) if away > 0.0 else (tiebreak, 0.0)
        u = times(normal, e(e(size * inv_dt) - n), e)
    return plus(a.velocity, times(u, 0.5, e), e), normal


def orca_half_plane(a, b, tau, rules=PORT):
    """The plane for one pair alone, as it is returned. Its two agents take the same side when nothing tells them apart (S14)."""
    if rules.crowd_checked and not tau > 0.0:
        return None
    e = rules.e
    return tuple(map(stored, half_plane(a, b, e(1.0 / tau) if tau else inf, e(1.0 / max(LEAST_SPAN, e(tau * 0.5))), 1.0, rules)))


# ── the velocity ────────────────────────────────────────────────────────────────────────────────────────────────────

def as_line(point, normal):
    return *normal, normal[0] * point[0] + normal[1] * point[1]


def lines_of(planes):
    """The planes with their normals at length 1. One without a direction, or that is not finite, says nothing. How far a plane is from rest is
    divided last: so it is off by its own last digits, not by those of a point that lies far along the plane."""
    out = []
    for p, n in planes:
        size = length(n, float)
        if size > 0.0 and finite(p, n):
            out.append((n[0] / size, n[1] / size, (n[0] * p[0] + n[1] * p[1]) / size))
    return out


def broken(line, v):
    return line[2] - (line[0] * v[0] + line[1] * v[1])


def _on_line(lines, k, limit, want, along):
    """The best velocity on the line of plane k, within the limit and the planes before it; None when there is none."""
    nx, ny, c = lines[k]
    if not abs(c) <= limit:
        return None
    x, y, dx, dy = c * nx, c * ny, ny, -nx                      # the point of the line nearest 0, and the way along it
    hi = sqrt((limit - c) * (limit + c))
    lo = -hi
    for mx, my, b in lines[:k]:
        slope, short = dx * mx + dy * my, b - (mx * x + my * y)
        if abs(slope) <= NOISE:                                 # parallel: it permits the whole line, or nothing of it
            if short > NOISE * abs(c):                          # where this is close, b is about as large as c
                return None
        elif slope > 0.0:
            lo = max(lo, short / slope)
        else:
            hi = min(hi, short / slope)
        if lo > hi:
            return None
    t = dx * want[0] + dy * want[1]
    if along:                                                   # as far that way as it goes; not at all when no way is
        t = hi if t > NOISE else lo if t < -NOISE else 0.0
    t = min(max(t, lo), hi)
    return x + dx * t, y + dy * t


def _crossing(v, w, a, b):
    """Where the way from v to w crosses a line that v is `a` from, on the one side, and w is `b` from, on the other."""
    part = a / (a + b) if a > 0.0 else 0.0
    return v[0] + (w[0] - v[0]) * part, v[1] + (w[1] - v[1]) * part


def _nearest(lines, limit, want, along=False, known=None):
    """(the velocity nearest `want` within the limit and the planes, or the one farthest along it; the first plane that leaves none). `known` is a
    velocity that keeps to all of them, if there is one at hand. Then every plane leaves some, and only rounding can say that one does not: where
    two others meet on its line, back to back, or its line is all but theirs. What it leaves is where the way from `known` crosses the line."""
    size = length(want, float)
    v = times(want, limit / size, float) if along or size > limit else want
    for k, line in enumerate(lines):
        if broken(line, v) > NOISE * (abs(line[2]) + abs(v[0]) + abs(v[1])):
            on = _on_line(lines, k, limit, want, along)
            if on is None:
                if known is None:
                    return v, k
                on = _crossing(known, v, -broken(line, known), broken(line, v))
            v = on
    return v, len(lines)


def _least_broken(lines, first, limit, v):
    """The velocity whose greatest violation is least, but no less than 0. v is the best for the planes before `first`. When a plane is broken
    by more than all before it, the best is where it is broken least while no other is broken by more: a problem of the same kind, in which the
    planes are the bisectors, and v keeps to them. By more than rounding makes it, that is: else v may lie on the wrong side of the bisector
    with a plane that is almost the same, and the best is lost. Where that keeps to the plane by more than just, something keeps to all of them,
    and only rounding has said that nothing does: then the way there ends on the plane's line, for it may lead to any speed."""
    worst = 0.0
    for i in range(first, len(lines)):
        a, b, c = lines[i]
        much, room = broken(lines[i], v), NOISE * (abs(c) + abs(v[0]) + abs(v[1]))
        if not all(much > by + room for by in (worst, *(broken(line, v) for line in lines[:i]))):
            continue
        between = []
        for p, q, r in lines[:i]:
            x, y = p - a, q - b
            size = sqrt(x * x + y * y)
            if size > 0.0:
                between.append((x / size, y / size, (r - c) / size))
        best, _ = _nearest(between, limit, (a, b), True, v)
        worst = broken(lines[i], best)
        v = best if not worst < 0.0 else _crossing(v, best, much, -worst)
        worst = max(worst, 0.0)
    return v


def best_velocity(lines, want, limit, rules=PORT):
    """The velocity nearest `want` that is within the limit and keeps to all planes. When there is none, the nearest of those that break
    the planes least."""
    limit = min(limit, F32_MAX) if limit > 0.0 else 0.0         # no f32 is faster
    if not finite(want):
        want = STILL
    v, k = _nearest(lines, limit, want)
    if k == len(lines):
        return v
    v = _least_broken(lines, k, limit, v)
    if not rules.nearest_least:
        return v
    give, size = max(broken(line, v) for line in lines), abs(v[0]) + abs(v[1])
    return _nearest([(a, b, c - (give + SLACK * min(limit, size + abs(c)))) for a, b, c in lines], limit, want, known=v)[0]


def solve_velocity(planes, preferred, max_speed, rules=PORT):
    """The same for f32 half-planes (point, normal), as it is returned."""
    e = rules.e
    if rules.plane_offsets and rules.unit_normals:
        return stored(best_velocity(lines_of(planes), preferred, max_speed, rules))
    if rules.unit_normals or any(not abs(e(dot(n, n, e) - 1.0)) <= M.from_decimal32("0.0001") for _, n in planes):
        planes = [(p, _unit_or_zero(n, e)) for p, n in planes]
    return stored(_solve(planes, preferred, max_speed, rules))


def _solve(planes, preferred, max_speed, rules):
    if rules.plane_offsets:
        return best_velocity([as_line(p, n) for p, n in planes if finite(p, n) and any(n)], preferred, max_speed, rules)
    return _solve_1_1_0(planes, preferred, max_speed if max_speed > 0.0 else 0.0, rules.e)


# ── RVO2's linear programs, as 1.1.0 has them ───────────────────────────────────────────────────────────────────────

def _unit_or_zero(v, e):
    n = length(v, e)
    k = e(1.0 / n) if n > 0.0 else 0.0
    return times(v, k, e) if 0.0 < k < inf else STILL


def _perp_dot(a, b, e):
    return e(e(a[0] * b[1]) - e(a[1] * b[0]))


def _broken_1_1_0(plane, v, e):
    return dot(minus(plane[0], v, e), plane[1], e)


def _program1(planes, k, limit, want, along, e):
    p, n = planes[k]
    d = n[1], -n[0]
    at = dot(p, d, e)
    rest = e(e(e(at * at) + e(limit * limit)) - dot(p, p, e))
    if isnan(rest) or rest < 0.0:
        return None
    half = e(sqrt(rest))
    left, right = e(-at - half), e(-at + half)
    for q, m in planes[:k]:
        o = m[1], -m[0]
        denominator, numerator = _perp_dot(d, o, e), _perp_dot(o, minus(p, q, e), e)
        if abs(denominator) <= PARALLEL:
            if numerator < 0.0:
                return None
            continue
        t = e(numerator / denominator)
        if denominator >= 0.0:
            right = min(right, t)
        else:
            left = max(left, t)
        if left > right:
            return None
    if along:
        t = right if dot(want, d, e) > 0.0 else left
    else:
        t = min(max(dot(d, minus(want, p, e), e), left), right)
    return plus(p, times(d, t, e), e)


def _program2(planes, limit, want, along, e):
    if along:
        v = times(want, limit, e)
    elif dot(want, want, e) > e(limit * limit):
        v = times(_unit_or_zero(want, e), limit, e)
    else:
        v = want
    for k, plane in enumerate(planes):
        if _broken_1_1_0(plane, v, e) > 0.0:
            on = _program1(planes, k, limit, want, along, e)
            if on is None:
                return v, k
            v = on
    return v, len(planes)


def _solve_1_1_0(planes, want, limit, e):
    v, first = _program2(planes, limit, want, False, e)
    worst = 0.0
    for i in range(first, len(planes)):
        if not _broken_1_1_0(planes[i], v, e) > worst:
            continue
        (p, n), between = planes[i], []
        d = n[1], -n[0]
        for q, m in planes[:i]:
            o = m[1], -m[0]
            det = _perp_dot(d, o, e)
            if abs(det) <= PARALLEL:
                if dot(d, o, e) > 0.0:
                    continue
                at = times(plus(p, q, e), 0.5, e)
            else:
                at = plus(p, times(d, e(_perp_dot(o, minus(p, q, e), e) / det), e), e)
            x, y = _unit_or_zero(minus(o, d, e), e)
            between.append((at, (-y, x)))
        best, done = _program2(between, limit, (-d[1], d[0]), True, e)
        if done == len(between):
            v = best
        worst = _broken_1_1_0(planes[i], v, e)
    return v


# ── many agents ─────────────────────────────────────────────────────────────────────────────────────────────────────

def to_i64(x):
    """Rust's cast, and Cyrius's: towards zero, saturating, and 0 for a NaN."""
    return 0 if isnan(x) else -2 ** 63 if x <= -2.0 ** 63 else 2 ** 63 - 1 if x >= 2.0 ** 63 else int(x)


def floor_to(x, cast):
    return cast(float(floor(x)) if abs(x) < inf else x)


class RvoSimulation:
    """Every agent takes its new velocity from the state before the tick; then all move. The planes of an agent are in the order of the
    neighbours: the cells of the hash by y, then by x, and in a cell by the agent's number."""

    def __init__(self, tau, neighbour_dist=None, rules=PORT):
        far = rules.e(tau * 20.0) if neighbour_dist is None else neighbour_dist
        if rules.crowd_checked and not (tau > 0.0 and far > 0.0):
            raise ValueError("a horizon and a distance above 0")
        self.agents, self.tau, self.far, self.rules = [], tau, far, rules
        self.per_cell = rules.e(1.0 / far) if far else inf

    def add_agent(self, agent):
        self.agents.append(agent)
        return len(self.agents) - 1

    def _key(self, x):
        return floor_to(self.rules.e(x * self.per_cell), to_i64 if self.rules.crowd_checked else to_i32)

    def neighbours(self, cells, i):
        """The other agents no farther than the greatest distance, in order. One that is nowhere is no neighbour."""
        e, own, far2 = self.rules.e, self.agents[i].position, self.rules.e(self.far * self.far)
        if self.rules.finite_only and not finite(own):
            return []
        (x0, x1), (y0, y1) = ((self._key(e(c - self.far)), self._key(e(c + self.far))) for c in own)
        near = [j for y in range(y0, y1 + 1) for x in range(x0, x1 + 1) for j in cells.get((x, y), ()) if j != i]
        out = []
        for j in near:
            d = minus(self.agents[j].position, own, e)
            if not dot(d, d, e) > far2:
                out.append(j)
        return out

    def step(self, dt, preferred=None):
        """`preferred` holds what the agents want in this tick, when that is not what they hold."""
        rules, e, cells, dt = self.rules, self.rules.e, {}, span(dt, self.rules)
        for i, a in enumerate(self.agents):
            if finite(a.position) or not rules.finite_only:
                cells.setdefault(tuple(map(self._key, a.position)), []).append(i)
        inv_tau = e(1.0 / self.tau) if self.tau else inf
        inv_dt = e(1.0 / (dt if dt > EPSILON else max(LEAST_SPAN, e(self.tau * 0.5))))
        found = []
        for i, a in enumerate(self.agents):
            planes = [half_plane(a, self.agents[j], inv_tau, inv_dt, 1.0 if i < j else -1.0, rules) for j in self.neighbours(cells, i)]
            found.append(stored(_solve(planes, preferred[i] if preferred else a.preferred, a.max_speed, rules)))
        for a, v in zip(self.agents, found):
            a.velocity = v
            a.position = moved(a.position, v, dt, rules)


class CrowdSimulation:
    def __init__(self, tau, cell_size, max_density, rules=PORT):
        if not rules.crowd_checked:
            cell_size = max(cell_size, EPSILON)
        elif not (0.0 < cell_size < inf and max_density >= 0.0):
            raise ValueError("a cell size above 0 and a density that is not negative")
        self.rvo, self.cell_size, self.max_density = RvoSimulation(tau, None, rules), cell_size, max_density
        self.density, self.rules = {}, rules

    def cell(self, p):
        """The cell that holds a position; None when it is not finite. The quotient is rounded up to a border now and then: the sign of
        x − k·size tells."""
        rules, out = self.rules, []
        if rules.finite_only and not finite(p):
            return None
        for x in p:
            k = rules.e(x / self.cell_size)
            if rules.crowd_checked and rules.whole_cells and abs(k) < 2.0 ** 53:
                k = float(floor(k))
                k -= 1.0 if fma(-k, self.cell_size, x) < 0.0 else 0.0
            out.append(floor_to(k, to_i64 if rules.crowd_checked else to_i32))
        return tuple(out)

    def density_at(self, p):
        """How many agents were in the cell of p before the last step."""
        return float(self.density.get(self.cell(p), 0))

    def step(self, dt):
        agents, e = self.rvo.agents, self.rules.e
        if not agents:
            return
        self.density = {}
        for a in agents:
            if (cell := self.cell(a.position)) is not None:
                self.density[cell] = self.density.get(cell, 0) + 1
        wants = []
        for a in agents:
            here = self.density_at(a.position)
            k = e(self.max_density / here) if here > self.max_density else 1.0
            wants.append(times(a.preferred, k, e))
        self.rvo.step(dt, wants)
