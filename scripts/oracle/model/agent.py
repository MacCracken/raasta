"""The port's followers, agents and formations: follow.rs, agent.rs and formation.rs.

An agent's position is an f64, as small steps vanish in an f32 (D1, S5). Everything else it holds is f32, so it moves by the velocity
that a caller can read."""
from math import inf, isnan, pi

from .plane import finite
from .rules import EPSILON, F32_MAX, M, PORT
from .steer import STILL, arrive, avoid_obstacles, dot, held, length, minus, plus, seek, stored, times


class PathFollower:
    def __init__(self, waypoints, arrival_threshold, slow_radius, rules=PORT):
        """A NaN threshold or a waypoint that is not finite is refused: the first ends every path at once, the second none."""
        if rules.finite_only and (isnan(arrival_threshold) or not finite(*waypoints)):
            raise ValueError("a path of numbers")
        self.waypoints, self.current, self.rules = list(waypoints), 0, rules
        self.arrival_threshold, self.slow_radius = arrival_threshold, slow_radius

    def is_finished(self):
        return self.current >= len(self.waypoints)

    def current_index(self):
        """The number of waypoints when all are passed. A document may hold any number from there on, which it keeps."""
        return min(self.current, len(self.waypoints)) if self.rules.index_held else self.current

    def current_target(self):
        return None if self.is_finished() else self.waypoints[self.current]

    def steer(self, position, speed):
        """Goes on past every waypoint nearer than the threshold, and steers to the next: at full speed, but slowing down to the last."""
        rules = self.rules
        if rules.finite_only and not finite(position):
            return STILL
        while (target := self.current_target()) and not length(minus(position, target, rules.e), rules.e) >= self.arrival_threshold:
            self.current += 1
        if target is None:
            return STILL
        if self.current == len(self.waypoints) - 1:
            return arrive(position, target, speed, self.slow_radius, rules)
        return seek(position, target, speed, rules)


class Agent:
    def __init__(self, position, max_speed, max_force, rules=PORT):
        self.position, self.velocity, self.follower = position, STILL, None
        self.max_speed, self.max_force, self.rules = max_speed, max_force, rules

    def has_path(self):
        return self.follower is not None and not self.follower.is_finished()

    def update(self, dt, obstacles=()):
        """One tick. The force becomes the velocity, held to the greatest speed and to what reaches the waypoint in this tick. An infinite
        greatest force is no limit. Any other limit that is not finite may give a force that is not, which would leave the agent nowhere for
        good: that is no force. Nor is there any when the greatest speed is not finite. Returns the force."""
        rules, e, dt = self.rules, self.rules.e, span(dt, self.rules)
        path = self.follower.steer(self.position, self.max_speed) if self.has_path() else STILL
        aside, strongest = STILL, F32_MAX if rules.force_unlimited and self.max_force == inf else self.max_force
        if obstacles and (rules.slow_pushed or dot(self.velocity, self.velocity, e) > EPSILON):
            aside = avoid_obstacles(self.position, self.velocity, obstacles, e(self.max_speed * 2.0), strongest, rules)
        force = plus(path, aside, e)
        n = length(force, e)
        if n > strongest and n > 0.0:                           # below 0 it turns a force round, as in 1.1.0, but no force stays none
            force = times(force, e(strongest / n), e)
        if rules.force_finite and not finite(force, (self.max_speed,)):
            force = STILL
        velocity = held(force, self.max_speed, rules) if length(force, e) > EPSILON else STILL
        target = self.follower.current_target() if self.follower else None
        if dt > 0.0 and target:
            step, left = e(length(velocity, e) * dt), length(minus(self.position, target, e), e)
            if step > left:
                velocity = times(velocity, e(left / step), e)
        self.velocity = stored(velocity)
        self.position = moved(self.position, self.velocity, dt, rules)
        return stored(force)


def span(dt, rules):
    """A time step that is not finite is no time: it would leave everyone nowhere for good."""
    return 0.0 if rules.finite_only and not -inf < dt < inf else dt


def moved(position, velocity, dt, rules):
    to = plus(position, times(velocity, dt, rules.e), rules.e)
    return to if rules.wide_state else stored(to)


# ── formations ──────────────────────────────────────────────────────────────────────────────────────────────────────

def van_der_corput(n):
    """The binary digits of n behind the point, reversed, as n < 2⁶⁴."""
    return float(int(f"{n:064b}"[::-1], 2)) / 2.0 ** 64


class Formation:
    """A shape is ("line", spacing), ("wedge", spacing, angle), ("circle", radius), ("grid", spacing, columns) or ("custom", offsets)."""

    def __init__(self, shape, rules=PORT):
        self.shape, self.rules, self.position, self.forward = shape, rules, STILL, (1.0, 0.0)

    def update_leader(self, position, forward):
        self.position, self.forward = position, stored(self._ahead(forward))

    def _ahead(self, forward):
        """A direction of any length will do, as long as it has one; without one the leader faces +x."""
        rules, n = self.rules, length(forward, self.rules.e)
        faces = n > (0.0 if rules.zero_tests else EPSILON) and not (rules.finite_only and n == inf)
        return tuple(rules.e(c / n) for c in forward) if faces else (1.0, 0.0)

    def slot(self, index):
        """The place of a slot, not yet rounded."""
        if index == 0:
            return self.position
        e, (x, y) = self.rules.e, self._offset(index)           # as it is stored, or was read, its length is not quite 1
        fx, fy = self._ahead(self.forward) if self.rules.forward_unit else self.forward
        return tuple(e(e(p + e(f * y)) + e(r * x)) for p, f, r in zip(self.position, (fx, fy), (fy, -fx)))

    def slot_position(self, index):
        return stored(self.slot(index))

    def _offset(self, index):
        """(to the right, ahead)."""
        e, (kind, *of) = self.rules.e, self.shape
        side, rank = 1.0 if index % 2 else -1.0, float((index + 1) // 2)
        if kind == "line":
            return e(e(side * rank) * of[0]), 0.0
        if kind == "wedge":
            return e(e(side * rank) * of[0]), e(e(-rank * of[0]) * e(M.cos(of[1])))
        if kind == "circle":
            a = e(e(van_der_corput(index - 1)) * e(2.0 * pi))
            return e(e(M.cos(a)) * of[0]), e(e(M.sin(a)) * of[0])
        if kind == "grid":
            wide = max(of[1], 1)
            row, column = divmod(index - 1, wide)
            return e(e(e(float(column)) - e(e(e(float(wide)) - 1.0) * 0.5)) * of[0]), e(-e(e(float(row)) + 1.0) * of[0])
        return of[0][index - 1] if index <= len(of[0]) else STILL

    def steer_to_slot(self, position, index, speed):
        """Arrives at a slot, slowing down over what it goes in half a second."""
        to = self.slot(index) if self.rules.f64 else self.slot_position(index)
        return arrive(position, to, speed, self.rules.e(speed * 0.5), self.rules)
