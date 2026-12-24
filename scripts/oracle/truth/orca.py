"""The truth of ORCA (van den Berg, Guy, Lin and Manocha, "Reciprocal n-body collision avoidance", 2011), at 256 bits.

- **The half-plane.** With p the position of B from A, R the sum of the radii and τ the horizon, the velocity obstacle is the
  set of relative velocities that bring the two within R of each other in the time 0 to τ: all v with |t·v − p| ≤ R for such a
  t. Its border is an arc of the circle round p/τ of radius R/τ, and two rays that touch it. Let u be the least change that
  brings the relative velocity to the border, and n the outward normal there. Then A keeps to (v − (vA + u/2))·n ≥ 0.
- **Agents that overlap** resolve it over a time of their own, so only the circle round p/dt counts, of radius R/dt.
- **The velocity.** The one nearest the preferred that all half-planes and the speed limit permit. When there is none, the one
  whose greatest violation is least; and when several are equally good, the nearest the preferred of those (S3).

The best velocity always lies at a vertex of the problem, or at the foot of a perpendicular on one edge. So all of these are
tried, and the best permitted one is the answer.
"""
from itertools import combinations

from . import real as R
from .exact import q

EPS = R.tiny(140)                       # far above the error of 256 bits on f32 inputs, far below any difference that counts


def _reals(v):
    return tuple(c if isinstance(c, R.Real) else R.Real(q(c)) for c in v)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _size(a):
    return R.hypot(*a)


class _Key:
    """An exact order for `max` and `min` over Reals."""
    __slots__ = ("x",)

    def __init__(self, x):
        self.x = x

    def __lt__(self, o):
        return self.x < o.x

    def __gt__(self, o):
        return self.x > o.x


# ── the half-plane ──────────────────────────────────────────────────────────────────────────────────────────────────

@R.wide
def borders(pa, va, ra, pb, vb, rb, tau, dt):
    """[(distance, u, n)], nearest first: the nearest point of each piece of the obstacle's border to the relative velocity.
    n is None where every direction is as near: at the centre of the circle. Two entries that are equally near are both right."""
    p, v = tuple(q(b) - q(a) for a, b in zip(pa, pb)), tuple(q(a) - q(b) for a, b in zip(va, vb))
    size, reach = q(ra) + q(rb), p[0] ** 2 + p[1] ** 2
    overlap = reach <= size ** 2
    span = q(dt if overlap else tau)
    c, rho = (R.Real(p[0] / span), R.Real(p[1] / span)), R.Real(size / span)
    v = (R.Real(v[0]), R.Real(v[1]))
    w = _sub(v, c)
    far, out = _size(w), []
    if overlap:
        return [(abs(far - rho), None if far == 0 else _scaled(w, (rho - far) / far), None if far == 0 else _scaled(w, 1 / far))]
    # The points where the two rays touch the circle: at the distance of the tangent from the origin, on either side of c.
    leg2, cc = _dot(c, c) - rho * rho, _dot(c, c)
    for side in (1, -1):
        k = rho * R.sqrt(leg2) * side
        t = ((c[0] * leg2 - c[1] * k) / cc, (c[1] * leg2 + c[0] * k) / cc)
        s = _dot(v, t) / leg2
        foot = t if s < 1 else _scaled(t, s)
        n = _scaled((-t[1], t[0]), side / R.sqrt(leg2))
        u = _sub(foot, v)
        out.append((_size(u), u, n))
    if far == 0:
        return [(rho, None, None)]
    x = (c[0] + w[0] * rho / far, c[1] + w[1] * rho / far)
    if _dot(x, c) <= leg2:                                      # on the side of the circle that faces the origin
        out.append((abs(far - rho), _sub(x, v), _scaled(w, 1 / far)))
    return sorted(out, key=lambda b: _Key(b[0]))


def _scaled(v, k):
    return (v[0] * k, v[1] * k)


@R.wide
def half_plane(pa, va, ra, pb, vb, rb, tau, dt):
    """(point, normal) of the half-plane agent A keeps to; the normal is None where the definition leaves it open."""
    _, u, n = borders(pa, va, ra, pb, vb, rb, tau, dt)[0]
    if n is None:
        return None, None
    return tuple(R.Real(q(a)) + b / 2 for a, b in zip(va, u)), n


# ── the velocity ────────────────────────────────────────────────────────────────────────────────────────────────────

def _lines(planes):
    """[(n, b)] with n·v ≥ b permitted: the normals brought to length 1; a plane without a direction says nothing (S4)."""
    out = []
    for p, n in planes:
        p, n = _reals(p), _reals(n)
        size = _size(n)
        if size > 0:
            n = _scaled(n, 1 / size)
            out.append((n, _dot(n, p)))
    return out


def _meet(l1, l2):
    """The point of two lines n·v = b; None when they are parallel."""
    (a, b), (c, d) = l1, l2
    det = a[0] * c[1] - a[1] * c[0]
    if abs(det) <= EPS * EPS:
        return None
    return ((b * c[1] - d * a[1]) / det, (a[0] * d - c[0] * b) / det)


def _on_circle(line, s):
    """The points of the line n·v = b at the distance s from the origin; n of any length."""
    n, b = line
    nn = _dot(n, n)
    rest = s * s - b * b / nn
    if rest < 0:
        return []
    h, foot = R.sqrt(rest / nn), _scaled(n, b / nn)
    return [(foot[0] - n[1] * h, foot[1] + n[0] * h), (foot[0] + n[1] * h, foot[1] - n[0] * h)]


def violation(lines, v):
    """The greatest violation of the lines at v; negative or 0 when all permit it."""
    return max((b - _dot(n, v) for n, b in lines), key=_Key, default=R.Real(0))


def _least_violation(lines, s):
    """The least greatest violation of any velocity within s, tried at every vertex: one plane alone, two and the circle, three."""
    spots = [_scaled(n, s) for n, _ in lines]
    for (n1, b1), (n2, b2) in combinations(lines, 2):
        n = _sub(n1, n2)
        if _dot(n, n) > EPS * EPS:
            spots += _on_circle((n, b1 - b2), s)
    for (n1, b1), (n2, b2), (n3, b3) in combinations(lines, 3):
        v = _meet((_sub(n1, n2), b1 - b2), (_sub(n1, n3), b1 - b3))
        if v is not None and _size(v) <= s * (1 + EPS):
            spots.append(v)
    return min((violation(lines, v) for v in spots), key=_Key)


@R.wide
def best_velocity(planes, preferred, limit):
    """(velocity, violation): the violation is 0 when the half-planes and the speed limit leave a choice."""
    lines, want, s = _lines(planes), _reals(preferred), R.Real(max(q(limit), 0))
    if s == 0:
        v = (R.Real(0), R.Real(0))
        worst = violation(lines, v)
        return v, worst if worst > 0 else R.Real(0)
    over = R.Real(0)
    if lines:
        least = _least_violation(lines, s)
        if least > EPS * (1 + s):
            over = least
    # With `over` conceded to every plane there is a choice, if only of one point. The nearest to `want` is one of these.
    lines = [(n, b - over) for n, b in lines]
    spots, size = [want], _size(want)
    if size > 0:
        spots.append(_scaled(want, s / size))
    for n, b in lines:
        k = b - _dot(n, want)
        spots.append((want[0] + n[0] * k, want[1] + n[1] * k))
        spots += _on_circle((n, b), s)
        spots.append(_scaled(n, s))                             # where the line only touches the circle
    for one, two in combinations(lines, 2):
        v = _meet(one, two)
        if v is not None:
            spots.append(v)
    slack = R.tiny(100) * (1 + s)
    fit = [v for v in spots if _size(v) <= s + slack and violation(lines, v) <= slack]
    if not fit:
        raise ArithmeticError("best_velocity: no vertex is permitted")
    return min(fit, key=lambda v: _Key(_size(_sub(v, want)))), over


@R.wide
def judge_velocity(v, planes, preferred, limit, unsure=0):
    """How much worse v is than the best velocity: the most by which it is faster than the limit, breaks the planes by more, or is
    farther from the preferred. Where the least violation is reached far off by a hair, a nearer velocity within that hair is as good:
    so v is not compared with the best velocity itself. Nor is that known when the offsets are, to within `unsure`: the corner of two
    planes that are almost parallel moves by much more. Then v need only be the best for the planes moved by no more than that, so
    that those it all but touches pass through it."""
    best, over = best_velocity(planes, preferred, limit)
    lines, want, v = _lines(planes), _reals(preferred), _reals(v)
    if unsure and _size(_sub(v, want)) > _size(_sub(best, want)):
        there = [(n, b - over, _dot(n, v)) for n, b in lines]
        best, _ = best_velocity([(_scaled(n, at if abs(at - b) <= q(unsure) else b), n) for n, b, at in there], want, limit)
    out = [_size(v) - max(q(limit), 0), violation(lines, v) - over, _size(_sub(v, want)) - _size(_sub(best, want))]
    return max(0.0, *map(float, out))


@R.wide
def proof(planes, preferred, limit, v, over):
    """Why no velocity is better, by the multipliers of the problem, or a text that says what is missing.

    v is the nearest permitted one when v − preferred is a sum, with weights ≥ 0, of the normals of the planes that v touches and
    of −v when it is at the speed limit. The violation is the least when the normals of the planes that reach it, weighted by
    numbers ≥ 0 and not all 0, add up to a multiple ≥ 0 of v at the speed limit, or to 0."""
    lines, want, s = _lines(planes), _reals(preferred), R.Real(max(q(limit), 0))
    near = R.tiny(90) * (1 + s)
    at_limit = abs(_size(v) - s) <= near
    if _size(v) > s + near:
        return "faster than the limit"
    if s == 0:
        return None
    if abs(over - violation(lines, v)) > near and over > 0:
        return "another violation than it says"
    if violation(lines, v) > over + near:
        return "breaks a plane"
    touched = [n for n, b in lines if abs(b - over - _dot(n, v)) <= near]
    pull = [_scaled(v, -1 / s)] if at_limit else []
    if over > 0 and not _spans(touched, pull):
        return "a smaller violation is possible"
    if over > 0 and len(touched) + len(pull) > 1 and not _antiparallel(touched, near):
        return None                                             # the least violation is reached at one point only
    if not _in_cone(_sub(v, want), touched + pull, near):
        return "a permitted velocity is nearer"
    return None


def _antiparallel(normals, near):
    return any(_size((a[0] + b[0], a[1] + b[1])) <= near for a, b in combinations(normals, 2))


def _spans(normals, pull):
    """Whether 0 is a sum of the normals and of `pull`, with weights ≥ 0 and some weight on a normal."""
    slack = R.tiny(80)
    every = normals + pull
    for a in normals:
        if any(_dot(a, b) <= slack - 1 for b in every):         # one straight against the other
            return True
    return any(_in_cone(_scaled(a, -1), [b for b in every if b is not a], slack) for a in normals)


def _in_cone(d, rays, near):
    if _size(d) <= near:
        return True
    for a in rays:
        k = _dot(d, a)
        if k >= 0 and _size(_sub(d, _scaled(a, k))) <= near * (1 + _size(d)):
            return True
    for a, b in combinations(rays, 2):
        det = a[0] * b[1] - a[1] * b[0]
        if abs(det) > R.tiny(120):
            x, y = (d[0] * b[1] - d[1] * b[0]) / det, (a[0] * d[1] - a[1] * d[0]) / det
            if x >= -near * (1 + abs(x)) and y >= -near * (1 + abs(y)):
                return True
    return False
