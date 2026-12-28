"""The truth of the closed forms: steering, blending, formations, crowds and influence, at 256 bits on the same f32 inputs.

A result is a pair (or triple) of Reals, not yet rounded: the gate compares the port's f32 with it. Decisions — inside a radius,
nearest, over a threshold — are taken on exact rationals, so none depends on rounding.

`NEAR` is 1.1.0's f32::EPSILON, which it keeps as the distance at which a target counts as reached. A *direction* is another
matter: only a zero vector has none (the audit's S9 and S11).
"""
from fractions import Fraction
from math import inf, isfinite

from . import real as R
from .exact import q
from .grid import cell_of

NEAR = Fraction(1, 2 ** 23)
STILL = (R.Real(0), R.Real(0))


def _vec(v):
    return tuple(q(c) for c in v)


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _mean(vs):
    return tuple(Fraction(sum(c), len(vs)) for c in zip(*vs))


def _len2(v):
    return sum(c * c for c in v)


def _zero(v):
    return tuple(R.Real(0) for _ in v)


def _towards(d, size):
    """`size` along d; nothing when d is shorter than NEAR, for a target that is reached."""
    n = R.sqrt(sum((R.Real(c) * R.Real(c) for c in d), R.Real(0)))
    return _zero(d) if n < NEAR else tuple(R.Real(c) / n * size for c in d)


# ── steering, in the plane and in space ─────────────────────────────────────────────────────────────────────────────

@R.wide
def seek(position, target, speed):
    return _towards(_sub(_vec(target), _vec(position)), q(speed))


@R.wide
def flee(position, target, speed):
    return _towards(_sub(_vec(position), _vec(target)), q(speed))


@R.wide
def arrive(position, target, speed, slow_radius):
    """Full speed outside the slow radius, and in proportion to the distance within it."""
    d, slow = _sub(_vec(target), _vec(position)), q(slow_radius)
    if _len2(d) >= NEAR ** 2 and slow > 0 and _len2(d) < slow ** 2:
        return tuple(R.Real(c * q(speed) / slow) for c in d)
    return _towards(d, q(speed))


@R.wide
def pursuit(position, target, target_velocity, speed, away=False):
    """Seeks (or flees) where the target will be after the time the agent needs for the present distance."""
    d, v, s = _sub(_vec(target), _vec(position)), _vec(target_velocity), q(speed)
    if _len2(d) < NEAR ** 2 or s <= NEAR:
        return STILL
    t = R.sqrt(R.Real(_len2(d))) / s
    return _towards([R.Real(a) + R.Real(b) * t for a, b in zip(d, v)], -s if away else s)


@R.wide
def wander(velocity, speed, circle_distance, circle_radius, angle):
    """Seeks a point on a circle ahead; ahead is +x for an agent at rest. The position does not matter (S20)."""
    v = _vec(velocity)
    n = R.sqrt(R.Real(_len2(v)))
    ahead = [R.Real(c) / n for c in v] if n > NEAR else [R.Real(1), R.Real(0)]
    a, far, r = R.Real(q(angle)), q(circle_distance), q(circle_radius)
    return _towards([ahead[0] * far + R.cos(a) * r, ahead[1] * far + R.sin(a) * r], q(speed))


@R.wide
def separation(position, neighbours, radius, force):
    """Away from every neighbour within the radius, with a share of the force that falls evenly from all of it at the neighbour to nothing
    at the radius. The shares add up as arrows, to the whole force at most (choice E9)."""
    push, reach = [R.Real(0), R.Real(0)], q(radius)
    for n in neighbours:
        d = _sub(_vec(position), _vec(n))
        if reach > 0 and NEAR ** 2 < _len2(d) < reach ** 2:
            share = 1 / R.sqrt(R.Real(_len2(d))) - R.Real(1 / reach)
            push = [p + R.Real(c) * share for p, c in zip(push, d)]
    whole = R.sqrt(push[0] * push[0] + push[1] * push[1])
    return tuple(p * q(force) / whole if whole > 1 else p * q(force) for p in push)


@R.wide
def alignment(velocity, velocities, force):
    if not velocities:
        return STILL
    return _towards(_mean([_sub(_vec(v), _vec(velocity)) for v in velocities]), q(force))


@R.wide
def cohesion(position, neighbours, speed):
    if not neighbours:
        return STILL
    return _towards(_mean([_sub(_vec(n), _vec(position)) for n in neighbours]), q(speed))


@R.wide
def avoid(position, velocity, obstacles, look_ahead, force):
    """The forces the documentation allows: the ray along the velocity enters the nearest obstacle after t; the push is to the
    side its centre is not on, to the right when it lies dead ahead, and has the size force·(1 − t/look_ahead). Several answers
    when two obstacles are entered at the same t."""
    v, far = _vec(velocity), q(look_ahead)
    if _len2(v) < NEAR ** 2 or far <= 0:
        return [STILL]
    hits = []
    for centre, radius in obstacles:
        d, r = _sub(_vec(centre), _vec(position)), q(radius)
        along, across = d[0] * v[0] + d[1] * v[1], v[0] * d[1] - v[1] * d[0]        # both times |v|
        rest = r * r * _len2(v) - across ** 2                                       # the square of half the chord, times |v|²
        if r < 0 or rest < 0 or (along < 0 and along ** 2 > rest):
            continue                                                                # beside the ray, or wholly behind
        n = R.sqrt(R.Real(_len2(v)))
        t = (R.Real(along) - R.sqrt(R.Real(rest))) / n if along > 0 and along ** 2 > rest else R.Real(0)
        if t <= far:
            hits.append((t, -1 if across >= 0 else 1))
    if not hits:
        return [STILL]
    least = hits[0][0]
    for t, _ in hits:
        if t < least:
            least = t
    left = _towards((-v[1], v[0]), (1 - least / far) * q(force))
    sides = sorted({side for t, side in hits if t == least})
    return [tuple(c * side for c in left) for side in sides]


# ── blending ────────────────────────────────────────────────────────────────────────────────────────────────────────

def _blend(inputs):
    total = sum((q(w) for _, w in inputs), Fraction(0))
    if total == 0:
        return (Fraction(0), Fraction(0))
    return tuple(sum((q(v[k]) * q(w) for v, w in inputs), Fraction(0)) / total for k in (0, 1))


def _limit(v, most):
    if _len2(v) > q(most) ** 2:
        n = R.sqrt(R.Real(_len2(v)))
        return tuple(R.Real(c) / n * q(most) for c in v)
    return tuple(R.Real(c) for c in v)


@R.wide
def blend_weighted(inputs, speed):
    """The weighted mean of [(velocity, weight)], held to the speed; nothing when the weights add up to 0."""
    return _limit(_blend(inputs), speed)


@R.wide
def blend_priority(inputs, speed, threshold):
    """[(velocity, priority, weight)]: the first group, lowest number first, whose blend is faster than the threshold before it is
    held to the speed (S10); else the last group."""
    out, t = (Fraction(0), Fraction(0)), q(threshold)
    for level in sorted({p for _, p, _ in inputs}):
        out = _blend([(v, w) for v, p, w in inputs if p == level])
        if t < 0 or _len2(out) > t * t:
            break
    return _limit(out, speed)


# ── formations ──────────────────────────────────────────────────────────────────────────────────────────────────────

def turn_of(n):
    """The place of follower n (from 0) on the circle, in turns: the binary digits of n behind the point, reversed."""
    out, half = Fraction(0), Fraction(1, 2)
    while n:
        out, half, n = out + half * (n & 1), half / 2, n >> 1
    return out


def slot_offset(shape, index):
    """(to the right, ahead) of slot `index` ≥ 1, in Reals. A shape is ("line", spacing), ("wedge", spacing, angle), ("circle",
    radius), ("grid", spacing, columns) or ("custom", offsets)."""
    kind, *of = shape
    rank, side = (index + 1) // 2, 1 if index % 2 else -1
    if kind == "line":
        return R.Real(side * rank * q(of[0])), R.Real(0)
    if kind == "wedge":
        return R.Real(side * rank * q(of[0])), -R.cos(R.Real(q(of[1]))) * (rank * q(of[0]))
    if kind == "circle":
        a = 2 * R.pi() * turn_of(index - 1)
        return R.cos(a) * q(of[0]), R.sin(a) * q(of[0])
    if kind == "grid":
        columns = max(of[1], 1)
        row, column = divmod(index - 1, columns)
        return R.Real((column - Fraction(columns - 1, 2)) * q(of[0])), R.Real(-(row + 1) * q(of[0]))
    offsets = of[0]
    return tuple(R.Real(q(c)) for c in offsets[index - 1]) if index <= len(offsets) else STILL


@R.wide
def slot_position(shape, leader, forward, index):
    f = _vec(forward)
    n = R.sqrt(R.Real(_len2(f)))
    ahead = (R.Real(f[0]) / n, R.Real(f[1]) / n) if _len2(f) else (R.Real(1), R.Real(0))
    right, front = slot_offset(shape, index) if index else STILL
    x, y = _vec(leader)
    return x + ahead[0] * front + ahead[1] * right, y + ahead[1] * front - ahead[0] * right


# ── following, crowds, influence ────────────────────────────────────────────────────────────────────────────────────

def next_waypoint(waypoints, current, position, threshold):
    """The first waypoint from `current` on that is not nearer than the threshold; len(waypoints) when all are passed."""
    while current < len(waypoints):
        if q(threshold) <= 0 or _len2(_sub(_vec(waypoints[current]), _vec(position))) >= q(threshold) ** 2:
            break
        current += 1
    return current


@R.wide
def agent_tick(position, velocity, most, force, route, current, near, slow, obstacles, dt):
    """(the waypoint it goes to next, [(force, velocity)]) of an agent that follows `route` from `current`: it seeks the waypoint, or
    arrives at the last one, and is pushed aside by what it would run into within two seconds at its speed, however slow it is. The sum is
    held to its force. That is its velocity, held to its speed, and to what takes it to the waypoint in this tick (E7). Several answers when
    two obstacles are as near.

    An infinite force is no limit; its shares are those of the greatest f32. Another limit that is not finite: with such a speed the agent
    stands still, and there is no force. A force that is a NaN holds no wish back, and one of −∞ leaves none. A push is a share of it, so that
    is no number either: then there is no force, and the agent stands still."""
    current = next_waypoint(route, current, position, near)
    if force == inf:
        force = float(2 ** 128 - 2 ** 104)
    if not isfinite(most):
        return current, [(STILL, STILL)]
    endless, below = not isfinite(force), force == -inf
    aim, still, most, force = route[current] if current < len(route) else None, NEAR, q(most), Fraction(1) if endless else q(force)
    wish = STILL if aim is None else arrive(position, aim, most, slow) if current == len(route) - 1 else seek(position, aim, most)
    pushes = avoid(position, velocity, obstacles, 2 * most, force) if obstacles else [STILL]
    out = []
    for push in pushes:
        total = tuple(a + b for a, b in zip(wish, push))
        n = R.hypot(*total)
        if endless:
            if below or _len2(push) > 0:
                total, n = STILL, R.Real(0)
        elif n > force:
            total, n = tuple(c * (force / n) for c in total), force
        v = total if n > still else STILL
        n = R.hypot(*v)
        if n > most:
            v, n = tuple(c * (most / n) for c in v), R.Real(most)
        if aim is not None and dt > 0:
            left = R.sqrt(R.Real(_len2(_sub(_vec(aim), _vec(position)))))
            if n * q(dt) > left:
                v = tuple(c * (left / (n * q(dt))) for c in v)
        out.append((total, v))
    return current, out


@R.wide
def damped(preferred, positions, own, cell_size, most):
    """The preferred velocity of an agent in a crowd: times most/count when more than `most` share its density cell."""
    here = sum(cell_of(p, cell_size) == cell_of(positions[own], cell_size) for p in positions)
    k = min(Fraction(1), max(q(most), Fraction(0)) / here)
    return tuple(R.Real(q(c) * k) for c in preferred)


def decayed(value, factor):
    return q(value) * min(Fraction(1), max(Fraction(0), q(factor)))
