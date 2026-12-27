"""The port's steering and blending: steer.rs, steer3d.rs and blend.rs.

A function returns f64 numbers; what is stored or returned to a caller is `stored` of them, rounded once. A position may be an f32 or an
agent's own f64. Nothing goes by way of world coordinates: a target ahead of an agent is where it is from the agent (S20)."""
from math import inf, sqrt

from .rules import EPSILON, M, PORT

STILL = (0.0, 0.0)


def stored(v):
    return tuple(map(M.f32, v))


def minus(a, b, e):
    return tuple(e(x - y) for x, y in zip(a, b))


def plus(a, b, e):
    return tuple(e(x + y) for x, y in zip(a, b))


def times(v, k, e):
    return tuple(e(c * k) for c in v)


def dot(a, b, e):
    total = e(a[0] * b[0])
    for x, y in zip(a[1:], b[1:]):
        total = e(total + e(x * y))
    return total


def length(v, e):
    return e(sqrt(dot(v, v, e)))


def along(d, size, rules):
    """`size` along d; nothing when d is shorter than EPSILON: the target is reached. Nor when it is not finite."""
    e = rules.e
    n = length(d, e)
    if n < EPSILON or rules.finite_only and not n < inf:
        return (0.0,) * len(d)
    return tuple(e(e(c / n) * size) for c in d)


# ── to a point, and from it, in the plane or in space ───────────────────────────────────────────────────────────────

def seek(position, target, speed, rules=PORT):
    return along(minus(target, position, rules.e), speed, rules)


def flee(position, target, speed, rules=PORT):
    return along(minus(position, target, rules.e), speed, rules)


def arrive(position, target, speed, slow_radius, rules=PORT):
    e = rules.e
    d = minus(target, position, e)
    n = length(d, e)
    return along(d, e(speed * e(n / slow_radius)) if n < slow_radius else speed, rules)


def pursuit(position, target, velocity, speed, rules=PORT, away=False):
    """Seeks where the target will be after the time the agent needs for the present distance, or flees from there."""
    e = rules.e
    d = minus(target, position, e)
    n = length(d, e)
    if n < EPSILON or not speed > EPSILON:
        return STILL
    ahead = times(velocity, e(n / speed), e)
    if not rules.from_agent:
        d = minus(plus(target, ahead, e), position, e)
    else:
        d = plus(d, ahead, e)
    return along(tuple(-c for c in d) if away else d, speed, rules)


def wander(position, velocity, speed, circle_distance, circle_radius, angle, rules=PORT):
    e = rules.e
    n = length(velocity, e)
    forward = tuple(e(c / n) for c in velocity) if n > EPSILON else (1.0, 0.0)
    centre = times(forward, circle_distance, e)
    out = times((e(M.cos(angle)), e(M.sin(angle))), circle_radius, e)
    if not rules.from_agent:
        return along(minus(plus(plus(position, centre, e), out, e), position, e), speed, rules)
    return along(plus(centre, out, e), speed, rules)


# ── among neighbours ────────────────────────────────────────────────────────────────────────────────────────────────

def mean(vs, e):
    total = STILL
    for v in vs:
        total = plus(total, v, e)
    return tuple(e(c / len(vs)) for c in total)


def separation(position, neighbours, radius, force, rules=PORT):
    """Every neighbour within the radius pushes straight away, with 1 − distance/radius of the force; together they push with the whole
    force at most (E9)."""
    if not rules.near_pushes:
        return _evened_1_1_0(position, neighbours, radius, force, rules)
    e, push = rules.e, STILL
    for other in neighbours:
        d = minus(position, other, e)
        n = length(d, e)
        if EPSILON < n < radius:
            push = plus(push, times(d, e(e(1.0 - e(n / radius)) / n), e), e)
    return times(held(push, 1.0, rules), force, e)


def _evened_1_1_0(position, neighbours, radius, force, rules):
    """1.1.0 weighs the pushes by 1/distance and then brings their mean to the whole force, however far the neighbours are; but one of no
    more than EPSILON it leaves as it is."""
    e, pushes = rules.e, []
    for other in neighbours:
        d = minus(position, other, e)
        n = length(d, e)
        if EPSILON < n < radius:
            pushes.append(tuple(e(c / e(n * n)) for c in d))
    push = mean(pushes, e) if pushes else STILL
    return along(push, force, rules) if length(push, e) > EPSILON else push


def alignment(velocity, velocities, force, rules=PORT):
    return _to_mean(velocity, velocities, force, rules)


def cohesion(position, neighbours, speed, rules=PORT):
    return _to_mean(position, neighbours, speed, rules)


def _to_mean(own, others, size, rules):
    e = rules.e
    if not others:
        return STILL
    if not rules.from_agent:
        return along(minus(mean(others, e), own, e), size, rules)
    return along(mean([minus(v, own, e) for v in others], e), size, rules)


# ── obstacles ───────────────────────────────────────────────────────────────────────────────────────────────────────

def avoid_obstacles(position, velocity, obstacles, look_ahead, force, rules=PORT):
    """A push to the side, away from the obstacle that the ray along the velocity enters first, the first in the list of equals; to the
    right when its centre lies dead ahead. It grows from 0 at the end of the ray to the whole force inside an obstacle."""
    e = rules.e
    speed = length(velocity, e)
    if not rules.ray_cast:
        return _boxed_1_1_0(position, velocity, speed, obstacles, look_ahead, force, e)
    if not (speed >= EPSILON and look_ahead > 0.0):
        return STILL
    (vx, vy), nearest, turn = velocity, inf, 0.0
    for centre, radius in obstacles:
        dx, dy = minus(centre, position, e)
        ahead, across = e(e(e(vx * dx) + e(vy * dy)) / speed), e(e(e(vx * dy) - e(vy * dx)) / speed)
        chord = e(e(radius - abs(across)) * e(radius + abs(across)))
        if not (radius >= 0.0 and chord >= 0.0):                # the ray's line passes it by
            continue
        half = e(sqrt(chord))
        enter = max(e(ahead - half), 0.0)
        if e(ahead + half) >= 0.0 and enter <= look_ahead and enter < nearest:
            nearest, turn = enter, -1.0 if across >= 0.0 else 1.0
    if nearest == inf:
        return STILL
    size = e(e(turn * force) * e(1.0 - e(nearest / look_ahead)))
    return e(e(-vy / speed) * size), e(e(vx / speed) * size)


def _boxed_1_1_0(position, velocity, speed, obstacles, look_ahead, force, e):
    """1.1.0 tests a box along the ray, and goes by the centres."""
    if speed < EPSILON:
        return STILL
    forward = tuple(e(c / speed) for c in velocity)
    lateral = -forward[1], forward[0]
    nearest, turn = (inf, inf), 0.0
    for centre, radius in obstacles:
        d = minus(centre, position, e)
        ahead, across = dot(d, forward, e), dot(d, lateral, e)
        if ahead < -radius or ahead > e(look_ahead + radius) or e(radius - abs(across)) < 0.0:
            continue
        if (ahead, dot(d, d, e)) < nearest:
            nearest, turn = (ahead, dot(d, d, e)), -1.0 if across >= 0.0 else 1.0
    if nearest[0] == inf:
        return STILL
    urgency = e(1.0 - min(max(e(nearest[0] / e(look_ahead + EPSILON)), 0.0), 1.0))
    return tuple(e(e(e(c * turn) * force) * urgency) for c in lateral)


# ── blending ────────────────────────────────────────────────────────────────────────────────────────────────────────

def _blend(inputs, rules):
    """The weighted mean of [(velocity, weight)]; nothing when the weights add up to 0."""
    e, total, weights = rules.e, STILL, 0.0
    for v, w in inputs:
        total, weights = plus(total, times(v, w, e), e), e(weights + w)
    if weights == 0.0 if rules.zero_tests else weights < EPSILON:
        return STILL
    return tuple(e(c / weights) for c in total)


def held(v, most, rules):
    """v, or `most` along it when it is longer."""
    e = rules.e
    n = length(v, e)
    if n > most and n > (0.0 if rules.zero_tests else EPSILON):
        return tuple(e(e(c / n) * most) for c in v)
    return v


def blend_weighted(inputs, speed, rules=PORT):
    return held(_blend(inputs, rules), speed, rules)


def blend_priority(inputs, speed, threshold, rules=PORT):
    """[(velocity, priority, weight)]: the first group, lowest number first, whose blend is faster than the threshold before it is held to
    the speed; else the last group. Those of one group are added up in the order given."""
    out = STILL
    for level in sorted({p for _, p, _ in inputs}):
        blend = _blend([(v, w) for v, p, w in inputs if p == level], rules)
        out = held(blend, speed, rules)
        if length(blend if rules.before_limit else out, rules.e) > threshold:
            break
    return out
