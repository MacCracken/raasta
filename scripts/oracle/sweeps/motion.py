"""The sweeps of motion: `steer`, `steer3d`, `blend`, `follow`, `agent`, `formation`, `rvo` and `crowd`."""
import math
from fractions import Fraction as F
from itertools import product

import mpfr_ref as M
from model import agent as agents, rvo, steer
from model.paths import lengths_along
from model.plane import finite
from model.rules import EPSILON, F32_MAX
from truth import motion as truth, orca, real as R
from truth.exact import Wrong, distance, point, q

from . import HAIR, INF, NAN, needs, sweep
from .mesh import ulp

STILL = (0.0, 0.0)
TICK = M.from_decimal32("0.016666667")


def off(got, want, stored):
    """How far `got` is from `want`: as f64 has it, or `stored`, past the half ulp that rounding to f32 may cost."""
    return max(abs(float(R.Real(g) - w)) - (.5 * ulp(float(w)) if stored else 0) for g, w in zip(got, want)) if all(map(math.isfinite, got)) else INF


def close(t, label, got, wants, room, says, stored=False):
    t.close(label, min(off(got, w, stored) for w in wants), room, f"{got}, not {[tuple(map(float, w)) for w in wants]}", says)


def dist(a, b):
    return math.dist(tuple(map(float, a)), tuple(map(float, b)))


def near(rng, p, size):
    return tuple(M.f32(c + rng.uniform(-size, size)) for c in p)


def somewhere(rng, m=2):
    """(a place, the size of things there): at the origin and far from it."""
    far, size = rng.choice(((0, 10), (0, 10), (0, 1e-3), (100, 10), (1e4, 10), (1e6, 10), (1e8, 1e3), (0, 1e19)))
    return tuple(M.f32(rng.choice((1, -1)) * far + rng.uniform(-size, size)) for _ in range(m)), size


# ── steering ────────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(8)
def to_a_point(rng, rules, t):
    """Seek, flee and arrive in the plane and in space; pursuit, evasion and wandering."""
    for _ in range(220):
        for m in (2, 3):
            p, size = somewhere(rng, m)
            a, s, slow = near(rng, p, size), M.f32(rng.uniform(.1, 9)), M.f32(rng.choice((0, .5, 1, 2)) * size)
            if rng.random() < .1:
                a = p[:-1] + (rng.choice((p[-1], M.f32(p[-1] + 1e-7), M.f32(p[-1] + 2e-7))),)
            for name, got, want in (("seek", steer.seek(p, a, s, rules), truth.seek(p, a, s)), ("flee", steer.flee(p, a, s, rules), truth.flee(p, a, s)),
                                    ("arrive", steer.arrive(p, a, s, slow, rules), truth.arrive(p, a, s, slow))):
                close(t, f"{name} {m}D", got, [want], s * HAIR, says=f"{p} {a} at {s}, slow {slow}")
        v = near(rng, STILL, rng.choice((5, 1e-3)))
        far = dist(p := p[:2], a := a[:2])
        lost = (far + math.hypot(*v) * far / s) * HAIR
        if rng.random() < .1:                                   # it is just caught
            a, v, s, lost = tuple(M.f32(c + d) for c, d in zip(p, (4, 0))), (-2.0, 0.0), 2.0, 0.0
        for away in (False, True):
            want = truth.pursuit(p, a, v, s, away)
            aim = math.hypot(*(b - c + d * far / s for b, c, d in zip(a, p, v)))
            room = s * (lost / aim + HAIR if aim else HAIR)
            close(t, "evade" if away else "pursuit", steer.pursuit(p, a, v, s, rules, away), [want], room, says=f"{p} {a} {v} at {s}")
        reach, r, turn = M.f32(rng.uniform(0, 5)), M.f32(rng.uniform(.1, 3)), M.f32(rng.uniform(-7, 7))
        v = rng.choice((v, STILL, near(rng, STILL, 1e-7)))
        n = math.hypot(*v)
        ahead = tuple(c / n for c in v) if n > EPSILON else (1, 0)
        aim = math.hypot(ahead[0] * reach + r * math.cos(turn), ahead[1] * reach + r * math.sin(turn))
        close(t, "wander", steer.wander(p, v, s, reach, r, turn, rules), [truth.wander(v, s, reach, r, turn)],
              s * HAIR * (1 + (reach + r) / aim), says=f"{p} {v} at {s}, {reach} {r} {turn}")


@sweep(8)
def among_others(rng, rules, t):
    """Separation, alignment and cohesion: with flocks that are aligned, neighbours that balance each other, and maps far from the origin."""
    for _ in range(260):
        p, size = somewhere(rng)
        others = [near(rng, p, size) for _ in range(rng.choice((0, 1, 2, 3, 7, 19)))]
        if rng.random() < .3:                                   # each has another opposite
            steps = [near(rng, STILL, size) for _ in others[:4]]
            others = [q_ for d in steps for q_ in (tuple(M.f32(a + b) for a, b in zip(p, d)), tuple(M.f32(a - b) for a, b in zip(p, d)))]
            rng.shuffle(others)
        if rng.random() < .1:
            others.append(p)
        s, radius = M.f32(rng.uniform(.1, 9)), M.f32(size * rng.choice((.5, 1, 2)))
        for way, some in (("some", others), ("one", others[:1])):
            close(t, f"separation from {way}", steer.separation(p, some, radius, s, rules), [truth.separation(p, some, radius, s)], s * HAIR * (1 + len(some)),
                  says=f"{p} {some} {radius} {s}")
        for name, own, them in (("cohesion", p, others), ("alignment", *flock(rng))):
            want = getattr(truth, name)(own, them, s)
            mean = math.hypot(*(sum(o[k] - own[k] for o in them) for k in (0, 1))) if them else 1
            lost = sum(dist(o, own) for o in them) * HAIR
            room = s * (2 if mean <= 4 * lost else lost / mean) + s * HAIR if lost else s * HAIR
            close(t, name, getattr(steer, name)(own, them, s, rules), [want], room, says=f"{own} {them} {s}")


def flock(rng):
    v = near(rng, STILL, 10)
    return v, [v if rng.random() < .7 else near(rng, v, rng.choice((3, 1e-5))) for _ in range(rng.randint(3, 19))] if rng.random() < .4 else \
        [v] * rng.randint(1, 19)


def ray_room(p, v, rocks, look):
    """(what f64 may move of the place where the ray enters, over its length; whether rounding decides if it does)."""
    room, unsure = 0.0, False
    n2 = float(sum(q(c) ** 2 for c in v))
    for centre, r in rocks:
        d = [q(a) - q(b) for a, b in zip(centre, p)]
        along, across = (q(v[0]) * d[0] + q(v[1]) * d[1]) ** 2, (q(v[0]) * d[1] - q(v[1]) * d[0]) ** 2
        chord = float(q(r) ** 2 * F(n2) - across) / n2
        noise = HAIR * (r * r + float(sum(c * c for c in d)))
        unsure = unsure or 0 < abs(chord) <= noise or 0 < abs(float(along - q(r) ** 2 * F(n2) + across)) / n2 <= noise
        room = max(room, (noise / math.sqrt(max(chord, noise) or 1) + HAIR * (r + math.hypot(*map(float, d)))) / look)
    return room, unsure


@sweep(8)
def past_obstacles(rng, rules, t):
    """The push away from what the ray enters first: beside it, behind, touched, dead ahead, about the agent, and two at once."""
    for _ in range(420):
        p, v = rng.choice(((0.0, 0.0), near(rng, STILL, 9), near(rng, (1e4, -1e4), 9))), rng.choice(((1.0, 0.0), (3.0, 4.0), near(rng, STILL, 3)))
        look, force = M.f32(rng.choice((10, rng.uniform(1, 12)))), M.f32(rng.uniform(.1, 9))
        rocks = []
        for _ in range(rng.choice((0, 1, 1, 2, 5))):
            r = M.f32(rng.choice((1, .5, rng.uniform(.1, 3), 0)))
            at = near(rng, p, 12)
            if rng.random() < .4:                               # along the ray, by whole and half radii to its side
                k, side = rng.randint(-2, 24) / 2, rng.choice((0, 0, .5, 1, 1.5, -.5, -1)) * r
                at = tuple(M.f32(c + k * a + side * b) for c, a, b in zip(p, v, (-v[1], v[0])))
            rocks.append((at, r))
        room, unsure = ray_room(p, v, rocks, look)
        if not unsure:
            got = steer.avoid_obstacles(p, v, rocks, look, force, rules)
            wants = truth.avoid(p, v, rocks, look, force)
            close(t, "avoid_obstacles", got, wants[:1] if len(wants) == 1 else wants, force * (room + HAIR), says=f"{p} {v} {rocks} {look} {force}")


@sweep(4)
def blends(rng, rules, t):
    """The weighted mean and the first group that is fast enough, with weights of any size, below 0 too, and thresholds at the limit."""
    for _ in range(420):
        unit = rng.choice((1, 1, 1e-9, 1e-30, 1e38))
        inputs = [(near(rng, STILL, rng.choice((4, 4, 1e-6))), rng.randint(0, 3), M.f32(unit * rng.choice((0, .5, 1, 3, rng.uniform(0, 2), rng.uniform(-1, 1)))))
                  for _ in range(rng.choice((0, 1, 1, 2, 5)))]
        s = M.f32(rng.choice((3, rng.uniform(0, 6))))

        def room(some):
            whole = abs(float(sum((q(w) for _, w in some), F(0))))
            return sum(math.hypot(*v) * abs(w) for v, w in some) * HAIR / whole * (1 + sum(abs(w) for _, w in some) / whole) if whole else 0
        plain = [(v, w) for v, _, w in inputs]
        slack = room(plain)
        if slack < .01:
            close(t, "blend_weighted", steer.blend_weighted(plain, s, rules), [truth.blend_weighted(plain, s)], slack + s * HAIR,
                  says=f"{plain} {s}")
        least = rng.choice((s, M.f32(rng.uniform(0, 4)), 0.0, -1.0, M.f32(math.hypot(*inputs[0][0])) if inputs else 1.0))
        groups = [[(v, w) for v, p, w in inputs if p == level] for level in range(4)]
        slack = max(map(room, groups))
        means = [math.hypot(*(float(c) for c in truth._blend(g))) for g in groups if g]
        if slack < .01 and all(abs(n - least) > slack + 1e-14 or n == least for n in means):
            close(t, "blend_priority", steer.blend_priority(inputs, s, least, rules), [truth.blend_priority(inputs, s, least)],
                  slack + s * HAIR, says=f"{inputs} {s} {least}")


@sweep(4)
def slots(rng, rules, t):
    """Where the slots of a formation are, whatever the length of the leader's direction, and the way to them."""
    for _ in range(300):
        at, size = somewhere(rng)
        size = min(size, 1e3)
        forward = tuple(M.f32(c * rng.choice((1, 1, 1e-8, 2e19, 1e-30))) for c in rng.choice(((1.0, 0.0), (0.0, 1.0), near(rng, STILL, 2))))
        gap, many = M.f32(size * rng.uniform(.1, 1)), rng.randint(0, 9)
        shape = rng.choice((("line", gap), ("wedge", gap, M.f32(rng.uniform(0, 1.6))), ("circle", gap), ("grid", gap, rng.randint(0, 5)),
                            ("custom", [near(rng, STILL, size) for _ in range(many)])))
        f = agents.Formation(shape, rules)
        f.update_leader(at, forward)
        n = R.hypot(*forward)
        close(t, "the leader's direction", f.forward, [(R.Real(forward[0]) / n, R.Real(forward[1]) / n) if n > 0 else (R.Real(1), R.Real(0))], HAIR,
              says=f"{forward}", stored=True)
        if rng.random() < .2:                                   # read from a file, it need not have length 1
            f.forward = rng.choice((near(rng, STILL, 3), near(rng, STILL, 3), STILL, (0.0, M.f32(1e-30))))
        for index in (0, 1, 2, rng.randint(3, 40), rng.randint(3, 10 ** 6)):
            want = truth.slot_position(shape, at, f.forward, index)
            reach = math.hypot(*map(float, truth.slot_offset(shape, index))) if index else 0.0
            room = (reach + math.hypot(*at)) * HAIR
            close(t, "slot_position", f.slot_position(index), [want], room, says=f"{shape} {at} {f.forward} slot {index}", stored=True)
            p, s = near(rng, tuple(map(float, want)), size), M.f32(rng.uniform(.1, 9))
            far = dist(p, want)
            if far:
                got, want = f.steer_to_slot(p, index, s), truth.arrive(p, tuple(map(R.ratio, want)), s, F(s) / 2)
                close(t, "steer_to_slot", got, [want], s * (room / far + HAIR), says=f"{shape} {at} {f.forward} slot {index} from {p} at {s}")


@sweep(4)
def drawn_paths(rng, rules, t):
    """The length of a path up to each of its points: thousands of steps, and each stored value rounded once."""
    for k in range(12):
        if k < 6:
            step = M.f32(rng.choice((.1, 1, rng.uniform(.1, 9))))
            path = [(M.f32(i * step), M.f32(i * step) if k % 2 else 0.0) for i in range(rng.randint(2, 1500))]
        else:
            path = [near(rng, STILL, 50) for _ in range(rng.randint(0, 200))]
        with R.wide_range():
            total, got = R.Real(0), lengths_along(path, rules)
            t.add("a length for each point", wrong="" if len(got) == len(path) else f"{len(got)}", says=f"{len(path)}")
            for i, length in enumerate(got):
                if i:
                    total = total + R.hypot(q(path[i][0]) - q(path[i - 1][0]), q(path[i][1]) - q(path[i - 1][1]))
                close(t, "the length up to each point", (length,), [(total,)], float(total) * HAIR * (1 + i / 32), says=f"{path[:4]}, point {i}", stored=True)


# ── agents ──────────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(8)
def ticks(rng, rules, t):
    """An agent along its path between obstacles, each tick from the state the last one left: on maps in small units, where every speed is
    small, and with limits that are not finite, too."""
    for _ in range(80):
        unit = rng.choice((1, 1, 1e-4))
        at = tuple(M.f32(c * unit) for c in rng.choice(((0.0, 0.0), (1e4, -1e4), (1e5, 1e5))))
        size = rng.choice((10, 10, 1)) * unit
        route = [near(rng, at, size) for _ in range(rng.randint(0, 4))]
        most, force = M.f32(rng.uniform(.5, 9) * unit), M.f32(rng.choice((20, rng.uniform(.5, 9))) * unit)
        if rng.random() < .25:                                  # the greatest force is not finite, or the speed, or both
            odd, other = rng.choices((NAN, INF, -INF), k=2)
            most, force = rng.choice(((most, odd), (most, odd), (odd, force), (odd, other)))
        a = agents.Agent(near(rng, at, size), most, force, rules)
        threshold, slow = M.f32(rng.choice((.1, .5, 2)) * size / 10), M.f32(rng.choice((0, .2, 1)) * size)
        if rng.random() < .95:
            a.follower = agents.PathFollower(route, threshold, slow, rules)
        rocks = [(near(rng, at, size), M.f32(rng.uniform(.05, .2) * size)) for _ in range(rng.choice((0, 1, 1, 4)))]
        if rng.random() < .5:                                   # it is on its way already, and up to two seconds before a rock
            a.velocity, k = near(rng, STILL, 5 * unit), rng.uniform(0, 2)
            rocks[:1] = [(near(rng, tuple(c + k * d for c, d in zip(a.position, a.velocity)), size / 10), r) for _, r in rocks[:1]]
        dt = rng.choice((TICK, TICK, .1, .5, 0.0))
        dt = M.f32(dt)
        for _ in range(30):
            p, v, current = a.position, a.velocity, a.follower.current if a.follower else 0
            path = route if a.follower else []
            gaps = [abs(dist(w, p) - threshold) for w in path]
            room, unsure = ray_room(p, v, rocks, 2 * most) if any(v) and math.isfinite(most) else (0.0, False)
            force_out = a.update(dt, rocks)
            if unsure or min(gaps, default=1) < 1e-9 * size:
                continue
            aimed, wants = truth.agent_tick(p, v, most, force, path, current, threshold, slow, rocks, dt)
            whole = sum(x for x in (most, force) if math.isfinite(x))
            says, room = f"{p} {v} {path} from {current} {rocks} {most} {force} {threshold} {slow} {dt}", whole * (room + HAIR)
            strong = room if force != INF or room == 0 else room / whole * F32_MAX             # without a limit a push is as great as can be
            t.add("the next waypoint", wrong="" if not a.follower or a.follower.current == aimed else f"{a.follower.current}, not {aimed}", says=says)
            close(t, "an agent's force", force_out, [f for f, _ in wants], strong, says=says, stored=True)
            close(t, "an agent's velocity", a.velocity, [w for _, w in wants], room, says=says, stored=True)
            t.add("an agent's step", wrong=step_of(p, a.velocity, dt, a.position), says=says)
            if not finite(a.position):
                break


def step_of(p, v, dt, now):
    """The new position is the old one and the velocity times the time, to the last place of an f64."""
    if not finite(now):
        return f"nowhere, at {v}"
    off = max(abs(q(b) - q(a) - q(c) * q(dt)) for a, b, c in zip(p, now, v))
    return "" if off <= max(map(abs, (*p, *now))) * 2.0 ** -52 else f"{float(off):.3g} off"


@sweep(4)
def walks(rng, rules, t):
    """Small steps far from the origin: a walk of thousands of ticks, and the slow last metres to a waypoint."""
    for _ in range(3):
        x = rng.choice((0.0, 100.0, 1e3, 1e4, 1e5, 1e6))
        v = M.f32(rng.choice((.02, .2, 1, rng.uniform(.01, 2))))
        n, sim = 1500, rvo.RvoSimulation(2.0, 5.0, rules)
        sim.add_agent(rvo.RvoAgent((x, 0.0), STILL, (v, 0.0), .5, 5.0))
        for _ in range(n):
            sim.step(TICK)
        off = abs(q(sim.agents[0].position[0]) - q(x) - n * q(v) * q(TICK))
        t.add("a walk of 1,500 ticks", wrong="" if off <= n * (abs(x) + n * v * TICK) * 2.0 ** -52 else f"{float(off):.3g} off", says=f"from {x} at {v}")
        s, near_ = M.f32(rng.choice((1, rng.uniform(.5, 2)))), M.f32(.1)
        a = agents.Agent((x - 10.0, 0.0), s, 10.0, rules)
        a.follower = agents.PathFollower([(x, 0.0)], near_, 10.0, rules)
        ticks_, most = 0, math.ceil(10 / s * math.log(10 / near_) / TICK * 1.01) + 5   # d' = −d·s/10 from 10 down to the threshold
        while a.has_path() and ticks_ < most:
            a.update(TICK)
            ticks_ += 1
        t.add("the last metres to a waypoint", wrong="" if not a.has_path() else f"still {abs(a.position[0] - x):.3g} short after {most} ticks", says=f"to {x} at {s}")


# ── the half-plane ──────────────────────────────────────────────────────────────────────────────────────────────────

def pair(rng):
    """Two agents: apart, about to touch, touching, overlapping, on one spot; at rest, alike, or head on."""
    far = rng.choice((0, 0, 1e2, 1e4, 1e6))
    pa, ra, rb = near(rng, (far, -far), 5), M.f32(rng.choice((.5, rng.uniform(.1, 2)))), M.f32(rng.choice((.5, rng.uniform(.1, 2))))
    a, k = rng.uniform(0, math.tau), rng.choice((0, .3, .9, 1, 1, 1 + 1e-6, 1.01, 1.5, 3, 8))
    pb = tuple(M.f32(c + (ra + rb) * k * x) for c, x in zip(pa, rng.choice(((math.cos(a), math.sin(a)), (1, 0), (0, -1)))))
    va, vb = near(rng, STILL, 3), near(rng, STILL, 3)
    kind = rng.random()
    if kind < .1:
        va = vb = STILL
    elif kind < .2:
        vb = va
    elif kind < .35 and pa != pb:                               # head on
        d = [y - x for x, y in zip(pa, pb)]
        va, vb = tuple(M.f32(c / math.hypot(*d)) for c in d), tuple(M.f32(-c / math.hypot(*d)) for c in d)
    return rvo.RvoAgent(pa, va, STILL, ra, 2.0), rvo.RvoAgent(pb, vb, STILL, rb, 2.0)


def plane_verdict(got, a, b, tau, dt):
    """Whether a half-plane (point, normal) is that of a nearest point of the velocity obstacle's border."""
    p, n = got
    d, v, size = [y - x for x, y in zip(a.position, b.position)], [x - y for x, y in zip(a.velocity, b.velocity)], a.radius + b.radius
    far = math.hypot(*d)
    outside = distance(point(a.position), point(b.position)) > q(a.radius) + q(b.radius)
    span = tau if outside else dt
    w = [x - y / span for x, y in zip(v, d)]
    leg = math.sqrt(max(far * far - size * size, 0))
    graze = far / max(leg, far * 2.0 ** -26) if outside else 0.0    # the legs turn fast when the two all but touch
    turn = HAIR * (1 + graze + (math.hypot(*v) + far / span) / (math.hypot(*w) or 1))
    borders = orca.borders(a.position, a.velocity, a.radius, b.position, b.velocity, b.radius, tau, dt)
    scale = math.hypot(*a.velocity) + math.hypot(*v) + (far + size) / span
    c, least = p[0] * n[0] + p[1] * n[1], float(borders[0][0])
    for gap, u, k in borders:
        if float(gap) > least + HAIR * scale * (1 + graze):
            continue
        if k is None:                                           # every way out is as short: by the round end, or anywhere when they overlap
            if outside and -(n[0] * d[0] + n[1] * d[1]) / far < size / far - turn:
                continue
            if abs(math.hypot(*n) - 1) < HAIR and abs(c - (a.velocity[0] * n[0] + a.velocity[1] * n[1]) - float(gap) / 2) <= HAIR * scale:
                return ""
            continue
        k, u = tuple(map(float, k)), tuple(map(float, u))
        own = sum((x + y / 2) * z for x, y, z in zip(a.velocity, u, k))
        if math.dist(n, k) <= turn and abs(c - own) <= turn * scale:
            return ""
    return f"{got} is on none of {[(float(g), k and tuple(map(float, k))) for g, _, k in borders]}"


@sweep(8)
def pairs(rng, rules, t):
    """The half-plane of a pair, against the obstacle's border; and two agents that both keep to theirs do not collide."""
    for _ in range(260):
        a, b = pair(rng)
        tau, dt = M.f32(rng.choice((2, .5, rng.uniform(.1, 5)))), rng.choice((TICK, M.f32(.1), M.f32(rng.uniform(.01, 1))))
        if rng.random() < .1:                                   # one lands on the other as the time ends
            span, off = tau if dist(a.position, b.position) > a.radius + b.radius else dt, rng.choice((0, 1e-5))
            b.velocity = STILL
            a.velocity = tuple(M.f32((y - x) / span + rng.uniform(-off, off)) for x, y in zip(a.position, b.position))
        e = rules.e
        got = rvo.half_plane(a, b, e(1.0 / tau), e(1.0 / dt), 1.0, rules)
        t.add("half-plane", wrong=plane_verdict(got, a, b, tau, dt), says=f"{a} {b} {tau} {dt}")
    for _ in range(3):
        a, b = pair(rng)
        while dist(a.position, b.position) <= a.radius + b.radius:
            a, b = pair(rng)
        sim, dt = rvo.RvoSimulation(M.f32(rng.uniform(1, 4)), 50.0, rules), M.f32(.05)
        for one, other in ((a, b), (b, a)):
            sim.add_agent(one)
            one.preferred, one.max_speed = near(rng, tuple(o - c for c, o in zip(one.position, other.position)), .5), 4.0
        least = INF
        for _ in range(60):
            before = [x.position for x in sim.agents]
            sim.step(dt)
            least = min(least, closest(before, [x.position for x in sim.agents]))
        t.add("two that both obey", wrong="" if least >= (a.radius + b.radius) * (1 - 2.0 ** -20) else f"{least} apart, of {a.radius + b.radius}", says=f"{a} {b}")


def closest(before, after):
    """The least distance of two agents over one tick."""
    d, e = ([x - y for x, y in zip(*two)] for two in (before, after))
    m = [y - x for x, y in zip(d, e)]
    k = min(max(-(d[0] * m[0] + d[1] * m[1]) / (m[0] ** 2 + m[1] ** 2), 0), 1) if any(m) else 0
    return math.hypot(*(x + k * y for x, y in zip(d, m)))


# ── the velocity ────────────────────────────────────────────────────────────────────────────────────────────────────

def some_planes(rng):
    """Half-planes any way, almost alike, almost against each other, exactly so, repeated, and without a direction."""
    kind = rng.choice(("any", "any", "near", "near", "alike", "alike", "squeeze", "ring", "far"))
    out, base, spread, hub = [], rng.uniform(0, math.tau), 10 ** rng.uniform(-9, -1), near(rng, STILL, 1)
    for k in range(rng.randint(1, 7)):
        a = {"any": rng.uniform(0, math.tau), "near": base + math.pi * rng.randint(0, 1) + spread * rng.uniform(-1, 1), "far": rng.uniform(0, math.tau),
             "squeeze": base + math.pi * rng.randint(0, 1), "ring": base + math.tau * k / 6}.get(kind, base + math.pi * rng.randint(0, 1) + spread * rng.uniform(-1, 1))
        size, wide = rng.choice((1, 1, 1, 1 + 4e-5, .3, 40, 1e-9)), {"far": 1e4}.get(kind, rng.choice((1, 2)))
        n = M.f32(size * math.cos(a)), M.f32(size * math.sin(a))
        p = near(rng, STILL, wide)
        if kind == "alike":                                     # along almost the same line, from either side
            k = rng.uniform(-2, 2)
            p = tuple(M.f32(c + k * d + spread * rng.uniform(-1, 1)) for c, d in zip(hub, (-math.sin(a), math.cos(a))))
        if kind == "ring":
            p = tuple(M.f32(c * rng.choice((.5, -.5, 1))) for c in n)
        out.append((p, n))
    if rng.random() < .3:
        p, n = rng.choice(out)
        out.append(rng.choice(((p, n), (tuple(M.f32(-c) for c in p), tuple(-c for c in n)), (near(rng, STILL, 2), STILL), (p, tuple(-c for c in n)))))
    rng.shuffle(out)
    return out


def some_walls(rng, kind):
    """Half-planes of which two say the same, or all but. "again": three on whole numbers that leave nothing, and two of them given again. "back":
    two back to back, which leave one line, or nothing. There one normal of a pair is 3 to 13 times as long, and f64 gets other last bits when
    it brings the two to length 1. "close": two through one point whose directions are 2⁻³⁵ to 2⁻⁴⁷ apart, or as near to back to back, and no
    rounding is as much. "tied": three as f64 has them, and one 2⁻²⁴ to 2⁻⁵³ from the first that is broken by as much where they are broken
    least; that may be at rest, and by much more than any speed there. "often": one line from both sides, or three that leave nothing, given up to
    40 times in all, by points up to 1,000 steps along them, or 2⁴⁰ where they go through rest. "across": two back to back that overlap by a hair
    near rest, and one across them that lets rest be. "corner": some through one point that leave a narrow wedge, and one that cuts the point off."""
    def some(most):
        return rng.randint(-most, most), rng.randint(-most, most)

    def longer(n):
        return [m for k in range(3, 14, 2) if rvo.lines_of([(STILL, m := (k * n[0], k * n[1]))]) != rvo.lines_of([(STILL, n)])]

    def turns_left(a, b):
        return a[0] * b[1] > a[1] * b[0]
    if kind == "often":
        a = b = c = STILL
        while not (turns_left(a, b) and turns_left(b, c) and turns_left(c, a)):
            a, b, c = some(9), some(9), some(9)
        at, whole, far = rng.choice((STILL, some(5))), [], 10 ** rng.uniform(0, 3)
        if rng.random() < .5:                                   # one line, from both sides
            whole = [(at, a), (at, (-a[0], -a[1]))]
        else:
            for n in (a, b, c):
                while not n[0] * at[0] + n[1] * at[1] > 0:
                    at = some(8)
                whole.append((at, n))
        out = list(whole)
        for _ in range(rng.randint(1, 40 - len(whole))):
            (x, y), n = rng.choice(whole)
            along, k = rng.randint(1, 9) * 2 ** rng.randint(0, 40) if not (x or y) else int(rng.uniform(-far, far)), rng.randint(1, 23)
            out.append(((x - along * n[1], y + along * n[0]), (k * n[0], k * n[1])))
    elif kind == "across":
        a = b = at = STILL
        while not (longer(a) and a[0] * b[1] != a[1] * b[0] and b[0] * at[0] + b[1] * at[1] < 0):
            a, b, at = some(9), some(9), some(2)
        gap = 2 ** rng.uniform(-60, -24)
        out = [(STILL, tuple(-c for c in rng.choice(longer(a)))), (tuple(M.f32(gap * c) for c in a), a), (at, b)]
    elif kind == "corner":
        d, hub, most = (0, 0), some(5), 2 ** rng.randint(8, 16)
        while math.gcd(*d) != 1:
            d = some(5)

        def leaves(side, out):                                  # a normal that leaves the way along d
            return out * d[0] - side * d[1], out * d[1] + side * d[0]
        sides = [rng.randint(1, most), -rng.randint(1, most), *(rng.randint(-9, 9) for _ in range(rng.randint(1, 2)))]
        out = [(hub, leaves(k, rng.randint(1, 3 if abs(k) > 9 else 9))) for k in sides]
        cut = rng.randint(1, 4) / 64
        out.append(((hub[0] + cut * d[0], hub[1] + cut * d[1]), leaves(rng.choice((1, -1)) * rng.randint(1, most), rng.randint(1, 3))))
    elif kind == "close":
        a, b, size = 0, 0, 2 ** rng.randint(18, 23)
        while math.gcd(a, b) != 1:
            a, b = rng.randint(size // 2, size), rng.randint(-size, size)
        c, at, flip = pow(-b, -1, a), some(3), rng.choice((1, 1, -1))
        out = [(at, (a, b)), (at, (flip * c, flip * (1 + b * c) // a))]                    # a·d − b·c is 1, and that is the least there is
        if rng.random() < .5:
            out = [(at, (-x, -y)) for _, (x, y) in out]
    elif kind == "back":
        n, (x, y) = STILL, some(4)
        while not longer(n):
            n = some(5)
        along, gap = rng.randint(-2, 2), rng.choice((0, 0, 1))
        out = [((x, y), n), ((x - along * n[1] - gap * n[0], y + along * n[0] - gap * n[1]), tuple(-c for c in rng.choice(longer(n))))]
    elif kind == "tied":
        a, w = rng.uniform(0, math.tau), rng.choice((rng.uniform(.1, 2), 2 ** rng.uniform(0, 8)))
        ns = [(math.cos(b), math.sin(b)) for b in (a, a + rng.uniform(1.7, 2.4), a - rng.uniform(1.7, 2.4))]
        x, y = rng.choice((near(rng, STILL, 2), STILL, tuple(-w * c for c in ns[0])))      # at rest, or where the first goes through rest
        turn = rng.choice((1, -1)) * 2 ** rng.uniform(-53, -24)
        ns.append((ns[0][0] - turn * ns[0][1], ns[0][1] + turn * ns[0][0]))
        out = [((x + w * n[0], y + w * n[1]), n) for n in ns]
    else:
        a = b = c = STILL
        while not (turns_left(a, b) and turns_left(b, c) and turns_left(c, a) and longer(a) and longer(b)):
            a, b, c = some(9), some(9), some(9)
        out = []
        for n in (a, b, c):
            at = STILL
            while not n[0] * at[0] + n[1] * at[1] > 0:
                at = some(8)
            out.append((at, n))
        more = [(at, rng.choice(longer(n))) for at, n in out[:2]]
        rng.shuffle(out)
        return [tuple(tuple(map(float, c)) for c in plane) for plane in out + more]
    if kind not in ("across", "corner") or rng.random() < .5:   # in these rounding does most when the last one comes last
        rng.shuffle(out)
    return [tuple(tuple(map(float, c)) for c in plane) for plane in out]


def once(planes):
    """The planes but for those that say just what another one says: the same side of the same line."""
    out = []
    for p, n in planes:
        (x, y), (a, b) = point(p), point(n)
        if not any(a * d == b * c and a * c + b * d > 0 and a * (x - z) + b * (y - w) == 0 for (z, w), (c, d) in (map(point, plane) for plane in out)):
            out.append((p, n))
    return out


def away(planes):
    """How far from rest the farthest of their lines is. A point may lie much farther, along its line."""
    return max((abs(float(sum(a * b for a, b in zip(point(p), point(n))))) / math.hypot(*n) for p, n in planes if any(n)), default=0.0)


def judged(v, planes, want, limit, room):
    """How much worse than the best for the planes, whose offsets are known to within `room`; that takes a second look only when needed."""
    worse = orca.judge_velocity(v, planes, want, limit)
    return worse if worse <= room else orca.judge_velocity(v, planes, want, limit, room)


def within(excess, room):
    if excess > room:
        raise Wrong(f"{excess:.3g} worse than the best")
    return 0.0


def speed_judge(v, planes, want, limit, room):
    if not all(map(math.isfinite, v)):
        raise Wrong(f"{v}")
    return within(judged(v, planes, want, limit, room), room)


@sweep(12)
def speeds(rng, rules, t):
    """The best velocity for half-planes that no crowd would give, for those that a crowd gives when it is squeezed, for walls that are given
    again, back to back or almost alike, and for lines that are off by a little more than rounding."""
    def ask(planes, want, limit, of=""):
        noise, says, all_of = (away(planes) + limit) * HAIR + 1e-40, f"{planes} {want} {limit}", once(planes)
        t.judge(f"solve_velocity{of}", says, speed_judge, rvo.solve_velocity(planes, want, limit, rules), all_of, want, limit, limit * 2.0 ** -23 + noise)
        if rules.plane_offsets and rules.unit_normals:          # before it is rounded
            t.judge(f"the best velocity, in f64{of}", says, speed_judge, rvo.best_velocity(rvo.lines_of(planes), want, limit, rules), all_of, want, limit,
                    limit * 1.01 * rvo.SLACK + noise)
    for _ in range(170):
        planes = some_planes(rng)
        limit = M.f32(rng.choice((2, 2, 1, rng.uniform(.1, 9), 0)))
        ask(planes, rng.choice((near(rng, STILL, 3), near(rng, STILL, 3), STILL, (M.f32(1e20), 1.0), (limit, 0.0))), limit)
    for kind in ("again", "often", "back", "across", "close", "corner", "tied"):
        for _ in range(40):
            ask(some_walls(rng, kind), (float(rng.randint(-4, 4)), float(rng.randint(-4, 4))), rng.choice((10.0, 50.0)), f", walls {kind}")
    for _ in range(120 if rules.plane_offsets and rules.unit_normals else 0):
        turn, hub, noise = rng.uniform(0, math.tau), near(rng, STILL, 2), 2 ** rng.uniform(-48, -46)
        lines, some = [], [(a, rng.uniform(.1, 1)) for a in (turn, turn + rng.uniform(1.7, 2.5), turn - rng.uniform(1.7, 2.5))]
        for a, over in some:
            for _ in range(rng.randint(1, 8)):
                x, y = (f(a + rng.uniform(-noise, noise)) for f in (math.cos, math.sin))
                lines.append((x, y, x * hub[0] + y * hub[1] + over + rng.uniform(-noise, noise)))
        rng.shuffle(lines)
        want, limit, planes = near(rng, STILL, 4), rng.choice((5.0, 10.0)), []
        for a, over in some:
            x, y = math.cos(a), math.sin(a)
            planes.append(((hub[0] + over * x, hub[1] + over * y), (x, y)))
        t.judge("the best velocity, in f64, neighbours on one spot", f"{lines} {want} {limit}", speed_judge, rvo.best_velocity(lines, want, limit, rules), planes, want, limit,
                limit * 1.01 * rvo.SLACK + (away(planes) + limit) * HAIR)


@sweep(6)
def without_limit(rng, rules, t):
    """The same with a speed limit far above any speed that counts, and with none. A best velocity that a limit of 10¹⁸ does not hold is the
    best under any greater one. What rounding may do to it goes by its own size and by how much it has to break the planes, and not by a
    plane that is far from it."""
    def ask(planes, want, limit, of="", noise=0.0):
        all_of = once(planes)
        best, over = orca.best_velocity(all_of, want, min(limit, 1e18))
        size = math.hypot(*map(float, best))
        if limit > 1e18 and size > 1e15:
            return False
        t.judge(f"solve_velocity without a limit{of}", f"{planes} {want} {limit}", speed_judge, rvo.solve_velocity(planes, want, limit, rules), all_of, want,
                min(limit, 1e18), size * 2.0 ** -23 + (size + float(over)) * 1.01 * rvo.SLACK + noise)
        return True
    done = 0
    while done < 60:
        planes, limit = some_planes(rng), M.f32(rng.choice((1e3, 1e6, 1e9, 1e14, 1e18, F32_MAX, INF)))
        want = rng.choice((near(rng, STILL, 3), near(rng, STILL, 3), STILL, near(rng, STILL, 1e4)))
        if rng.random() < .6:                                   # it allows all but what is faster than `far` one way
            a, far = rng.uniform(0, math.tau), 10 ** rng.uniform(3, 12)
            n = M.f32(math.cos(a)), M.f32(math.sin(a))
            planes.insert(rng.randint(0, len(planes)), (tuple(M.f32(-far * c) for c in n), n))
        done += ask(planes, want, limit)
    for kind in ("again", "often", "back", "corner"):          # on whole numbers, so that the best may be to stand, whose size allows nothing
        for _ in range(40):
            planes, want = some_walls(rng, kind), (float(rng.randint(-4, 4)), float(rng.randint(-4, 4)))
            most = max(math.hypot(*p) for p in [want, *(p for p, _ in once(planes))])
            ask(planes, want, M.f32(rng.choice((1e6, 1e14, 1e18, F32_MAX, INF))), f", walls {kind}", most * HAIR)


# ── crowds ──────────────────────────────────────────────────────────────────────────────────────────────────────────

def scene(rng):
    """Agents and where they want to go: into each other, round a ring, squeezed, in rows, piled up, or anywhere."""
    kind, n = rng.choice(("crush", "ring", "squeeze", "rows", "pile", "any")), rng.randint(2, 8)
    far, r, s = rng.choice((0, 0, 1e4, 1e6)), M.f32(.5), M.f32(rng.choice((2, 1)))
    out = []
    for k in range(n):
        a = math.tau * k / n
        if kind == "ring" or kind == "crush":
            at = (math.cos(a) * n * .4, math.sin(a) * n * .4)
            go = (-2 * at[0], -2 * at[1]) if kind == "ring" else (-at[0], -at[1])
        elif kind == "squeeze":
            at = (0, .9 * ((k + 1) // 2) * (1 if k % 2 else -1))
            go = (0, -at[1])
        elif kind == "rows":
            at, go = (3 * (k % 2) - 1.5, 1.1 * (k // 2)), (3 - 6 * (k % 2), 0)
        else:
            at, go = ((rng.uniform(-1, 1) * w, rng.uniform(-1, 1) * w) for w in ((.6 if kind == "pile" else 3), 3))
        size = math.hypot(*go) or 1
        out.append(rvo.RvoAgent(tuple(M.f32(far + c) for c in at), tuple(M.f32(c / size * s) for c in go) if rng.random() < .7 else STILL,
                                tuple(M.f32(c / size * s) for c in go), r, s))
    if kind == "pile" and rng.random() < .5:
        out[0].position = out[-1].position
    return out


@R.wide
def ways_out(a, b, order):
    """The normals to choose from when b is met just as the time ends, where every way out is as short. Two that are apart take a leg of
    the obstacle. Two that overlap go straight apart, or along x by the pair's order when they are on one spot."""
    x, y = (q(d) - q(c) for c, d in zip(a.position, b.position))
    far, size = R.hypot(x, y), q(a.radius) + q(b.radius)
    if far == 0:
        return [(R.Real(order), R.Real(0))]
    if not far > size:
        return [(-x / far, -y / far)]
    leg = R.sqrt(R.Real(x * x + y * y - size * size))
    return [((-x * size - s * y * leg) / (far * far), (-y * size + s * x * leg) / (far * far)) for s in (1, -1)]


def step_judge(before, i, v, want, tau, dt, far):
    """The velocity of agent i against the best for the exact half-planes of the neighbours it had. Two pieces of an obstacle's border can
    be equally near, as the legs are head on: then either plane is right."""
    a, planes, scale = before[i], [], 1.0
    for j, b in enumerate(before):
        if j == i or distance(point(a.position), point(b.position)) > q(far):
            continue
        gap, reach = dist(a.position, b.position), a.radius + b.radius
        leg = math.sqrt(max(gap ** 2 - reach ** 2, 0))
        size = ((gap + reach) / (tau if leg else dt) + 4) * (gap / max(leg, gap * 2.0 ** -26) if leg else 1)
        scale = max(scale, size)
        borders = orca.borders(a.position, a.velocity, a.radius, b.position, b.velocity, b.radius, tau, dt)
        ways = []
        for d, u, n in borders:
            if float(d - borders[0][0]) > size * HAIR:
                continue
            some = [(n, u)] if n is not None else [(m, tuple(c * d for c in m)) for m in ways_out(a, b, 1 if i < j else -1)]
            ways += [(tuple(R.Real(c) + e / 2 for c, e in zip(a.velocity, u)), n) for n, u in some]
        planes.append(ways)
    if math.prod(map(len, planes)) > 64:
        raise ArithmeticError("too many ties")
    room = a.max_speed * 2.0 ** -23 + scale * HAIR
    return within(min(judged(v, some, want, a.max_speed, room) for some in product(*planes)), room)


@sweep(12)
def crowds(rng, rules, t):
    """Every agent's velocity in a crowd, tick by tick, from the state before; its step; and how many share a cell."""
    for _ in range(7):
        group, tau, dt = scene(rng), M.f32(rng.choice((2, .5, 1))), rng.choice((TICK, M.f32(.1), 0.0))
        cell, most = M.f32(rng.choice((1, 2, .7, .001))), M.f32(rng.choice((1, 2, 3, 0, INF)))
        plain = rng.random() < .5
        world = rvo.RvoSimulation(tau, M.f32(rng.choice((3, 5, 40))), rules) if plain else rvo.CrowdSimulation(tau, cell, most, rules)
        sim = world if plain else world.rvo
        for a in group:
            sim.add_agent(a)
        for _ in range(3):
            before = [rvo.RvoAgent(a.position, a.velocity, a.preferred, a.radius, a.max_speed) for a in sim.agents]
            world.step(dt)
            spots = [a.position for a in before]
            for i, (a, old) in enumerate(zip(sim.agents, before)):
                says = f"{i} of {before} {tau} {dt} {'' if plain else (cell, most)}"
                want = old.preferred if plain or most == INF else tuple(map(R.ratio, truth.damped(old.preferred, spots, i, cell, most)))
                span = dt if dt > EPSILON else max(rvo.LEAST_SPAN, tau / 2)
                t.judge("a velocity in a crowd", says, step_judge, before, i, a.velocity, want, tau, span, sim.far)
                t.add("a step in a crowd", wrong=step_of(old.position, a.velocity, dt, a.position), says=says)
                if not plain:
                    n = sum(truth.cell_of(p, cell) == truth.cell_of(old.position, cell) for p in spots)
                    got = world.density_at(old.position)
                    t.add("how many are in a cell", wrong="" if got == n else f"{got}, not {n}", says=says)


@sweep(2)
def crowd_cells(rng, rules, t):
    """The density cell of a position on a cell's border, or a hair from it."""
    for _ in range(600):
        size = M.f32(rng.choice((.1, .7, 1, 3.3, .001, rng.uniform(.01, 9))))
        world = rvo.CrowdSimulation(2.0, size, 1.0, rules)
        k = [rng.choice((1, -1)) * rng.randint(0, 10 ** rng.randint(0, 14)) for _ in range(2)]
        p = tuple(rng.choice((c := i * size, math.nextafter(c, INF), math.nextafter(c, -INF), c + size * rng.random())) for i in k)
        got, want = world.cell(p), truth.cell_of(p, size)
        t.add("density cell", wrong="" if got == want else f"{got}, not {want}", says=f"{p} in cells of {size}")


# ── odd inputs ──────────────────────────────────────────────────────────────────────────────────────────────────────

@sweep(1)
def odd_motion(rng, rules, t):
    """What has no answer, what is refused, and the examples of 1.1.0's audit."""
    def says(label, got, want):
        t.add("odd inputs of motion", wrong="" if got == want else f"{label}: {got}, not {want}", says=label)

    def refused(fn, *args):
        try:
            fn(*args, rules)
        except (ValueError, ZeroDivisionError, OverflowError):
            return True
        return False
    f = M.f32
    ahead, nowhere = ((10.0, 0.0), 5.0, rules), (NAN, 0.0)
    says("from nowhere", [steer.stored(fn(nowhere, *ahead)) for fn in (steer.seek, steer.flee)], [STILL] * 2)
    says("to nowhere", steer.stored(steer.arrive(STILL, (INF, 0.0), 5.0, 1.0, rules)), STILL)
    says("S8: a threat that is just met", steer.stored(steer.pursuit(STILL, (5.0, 0.0), (-5.0, 0.0), 5.0, rules, True)), STILL)
    says("too slow to follow", [steer.stored(steer.pursuit(STILL, (5.0, 0.0), (0.0, 1.0), s, rules)) for s in (0.0, f(1e-7))], [STILL] * 2)
    says("a neighbour on the same spot", steer.stored(steer.separation(STILL, [(f(1e-7), 0.0), (0.0, 1.0)], 5.0, 2.0, rules)), (0.0, f(-1.6)))
    says("E9: neighbours that all but balance each other all but give no push",
         [steer.stored(steer.separation(STILL, [(1.0, 0.0), (-1.0 - k * EPSILON, 0.0)], 5.0, 10.0, rules)) for k in (0, 2)],
         [STILL, (-4 * EPSILON, 0.0)])
    says("E9: at the neighbour, half way and at the radius", [steer.stored(steer.separation(STILL, [(x, 0.0)], 4.0, 8.0, rules))[0] for x in (2.0 ** -20, 1.0, 2.0, 4.0)],
         [f(-8 + 2.0 ** -19), -6.0, -4.0, 0.0])
    says("E9: a crowd on one side pushes with the whole force at most", steer.stored(steer.separation(STILL, [(3.0, 0.0)] * 5, 5.0, 10.0, rules)), (-10.0, 0.0))
    says("E9: a force below 0 draws near", steer.stored(steer.separation(STILL, [(1.0, 0.0)], 2.0, -4.0, rules)), (2.0, 0.0))
    says("neighbours without end", steer.stored(steer.separation(STILL, [(1.0, 0.0)], INF, 2.0, rules)), (-2.0, 0.0))
    says("S9: a small weight", steer.stored(steer.blend_weighted([((3.0, 4.0), f(1e-8))], 9.0, rules)), (3.0, 4.0))
    says("weights that add up to 0", steer.stored(steer.blend_weighted([((3.0, 4.0), 1.0), ((1.0, 4.0), -1.0)], 9.0, rules)), STILL)
    says("S10: a threshold at the limit", steer.stored(steer.blend_priority([((9.0, 1.0), 0, 1.0), ((0.0, 1.0), 1, 1.0)], 3.0, 3.0, rules))[0] > 2, True)
    says("S6: behind, and to the side", steer.stored(steer.avoid_obstacles(STILL, (1.0, 0.0), [((f(-.9), f(.9)), 1.0)], 10.0, 5.0, rules)), STILL)
    says("S6: the far side of the range", steer.stored(steer.avoid_obstacles(STILL, (1.0, 0.0), [((10.5, 0.0), 1.0)], 10.0, 5.0, rules)), (0.0, -.25))
    says("no look ahead", steer.stored(steer.avoid_obstacles(STILL, (1.0, 0.0), [((.5, 0.0), 1.0)], 0.0, 5.0, rules)), STILL)
    says("a rock of radius -1", steer.stored(steer.avoid_obstacles(STILL, (1.0, 0.0), [((5.0, 0.0), -1.0)], 10.0, 5.0, rules)), STILL)
    two = [((3.0, .5), 1.0), ((3.0, -.5), 1.0)]
    says("two as near: the first", [math.copysign(1, steer.avoid_obstacles(STILL, (1.0, 0.0), r, 10.0, 5.0, rules)[1]) for r in (two, two[::-1])], [-1, 1])

    for route, threshold in (([(1.0, 0.0)], NAN), ([nowhere], .1)):
        says(f"a path of {route} within {threshold}", refused(agents.PathFollower, route, threshold, 1.0), True)
    lost = agents.PathFollower([(1.0, 0.0), (2.0, 0.0)], f(.1), 1.0, rules)
    says("a follower that is nowhere", (lost.steer(nowhere, 1.0), lost.current), (STILL, 0))
    just = agents.PathFollower([(3.0, 4.0), (9.0, 0.0)], 5.0, 1.0, rules)
    says("a waypoint as far as the threshold", (steer.stored(just.steer(STILL, 5.0)), just.current), ((3.0, 4.0), 0))
    says("a path of no points", agents.PathFollower([], .5, 1.0, rules).steer(STILL, 1.0), STILL)
    for current in (1, 2, 3, 2 ** 63 - 1):                      # what a document may hold
        just.current = current
        says(f"the index of a follower at {current} of 2", (just.current_index(), just.is_finished(), just.current), (min(current, 2), current > 1, current))
    chain = agents.Agent(STILL, 10.0, 10.0, rules)
    chain.follower = agents.PathFollower([(f(k / 10), 0.0) for k in range(1, 21)], f(.05), 0.0, rules)
    count = 0
    while chain.has_path() and count < 100:
        chain.update(f(.1))
        count += 1
    says("E7: one waypoint a tick", count, 21)
    idle = agents.Agent(STILL, 1.0, 1.0, rules)
    idle.velocity = (1.0, 0.0)
    for dt in (NAN, INF):
        one, two = agents.Agent(STILL, 1.0, 1.0, rules), rvo.RvoSimulation(2.0, 5.0, rules)
        one.follower = agents.PathFollower([(5.0, 0.0)], 1.0, 1.0, rules)
        two.add_agent(rvo.RvoAgent(STILL, STILL, (1.0, 0.0), .5, 2.0))
        one.update(dt)
        two.step(dt)
        says(f"a tick of {dt}", [(a.position, a.velocity) for a in (one, two.agents[0])], [(STILL, (1.0, 0.0))] * 2)
    says("without a path it stops", (idle.update(1.0), idle.velocity, idle.position), (STILL, STILL, STILL))

    def tick(most, force, v, route=None, rocks=()):
        one = agents.Agent(STILL, most, force, rules)
        one.velocity = v
        if route:
            one.follower = agents.PathFollower(route, .5, 0.0, rules)
        return one.update(.5, rocks), one.velocity, one.position
    ahead = [((5.0, 0.0), 0.0)]                                 # half way along the ray of an agent that can do 5 m/s
    for odd in (NAN, INF, -INF):
        for force, route, rocks in product((10.0, NAN, INF, -INF), (None, [(9.0, 0.0)]), ((), ahead)):
            says(f"a greatest speed of {odd}, a force of {force}, {route} {rocks}", tick(odd, force, (3.0, 0.0), route, rocks), (STILL,) * 3)
        says(f"a force of {odd}, and nothing to do", tick(5.0, odd, STILL), (STILL,) * 3)
        goes = (STILL,) * 3 if odd == -INF else ((5.0, 0.0), (5.0, 0.0), (2.5, 0.0))
        says(f"a force of {odd}, on its way", tick(5.0, odd, STILL, [(9.0, 0.0)]), goes)
        if odd != INF:
            says(f"a force of {odd}, and a rock ahead", [tick(5.0, odd, (3.0, 0.0), route, ahead) for route in (None, [(9.0, 0.0)])], [(STILL,) * 3] * 2)
    says("a force without a limit, and a rock ahead", tick(5.0, INF, (3.0, 0.0), None, ahead), ((0.0, -F32_MAX / 2), (0.0, -5.0), (0.0, -2.5)))
    says("the same on its way: the rock comes first", [v[1] for v in tick(5.0, INF, (3.0, 0.0), [(9.0, 0.0)], ahead)], [-F32_MAX / 2, -5.0, -2.5])
    for v in (3.0, f(3e-4), EPSILON):
        says(f"a rock ahead, at {v} m/s", tick(5.0, 4.0, (v, 0.0), None, ahead), ((0.0, -2.0), (0.0, -2.0), (0.0, -1.0)))
    says("a rock ahead of one that all but stands", tick(5.0, 4.0, (f(EPSILON * .99), 0.0), None, ahead), (STILL,) * 3)
    ring = agents.Formation(("circle", 1000.0), rules)
    says("S21: straight behind", abs(ring.slot_position(2)[0]) < 1e-9, True)

    for tau in (0.0, -1.0, NAN):
        says(f"a horizon of {tau}", refused(rvo.RvoSimulation, tau, 5.0), True)
        says(f"a pair's horizon of {tau}", None if refused(rvo.orca_half_plane, *pair(rng), tau) else rvo.orca_half_plane(*pair(rng), tau, rules), None)
    for far in (0.0, -1.0, NAN):
        says(f"neighbours within {far}", refused(rvo.RvoSimulation, 2.0, far), True)
    for size, most in ((0.0, 1.0), (-1.0, 1.0), (NAN, 1.0), (INF, 1.0), (1.0, -1.0), (1.0, NAN)):
        says(f"a crowd in cells of {size}, {most} in each", refused(rvo.CrowdSimulation, 2.0, size, most), True)

    def sim(*some, far=20.0):
        out = rvo.RvoSimulation(2.0, far, rules)
        for p, v, w in some:
            out.add_agent(rvo.RvoAgent(p, v, w, .5, 2.0))
        return out
    goes = (1.0, 0.0)
    ghost = sim(((1.0, 1.0), STILL, goes), (nowhere, STILL, goes), ((INF, 0.0), goes, goes))
    ghost.step(f(.05))
    says("S15: an agent that is nowhere is in nobody's way, nor is anybody in its", [a.velocity for a in ghost.agents], [goes] * 3)
    for w in ((NAN, 1.0), (INF, 0.0)):
        lost = sim((STILL, STILL, w))
        lost.step(1.0)
        says(f"S15: one that wants {w}", (lost.agents[0].velocity, lost.agents[0].position), (STILL, STILL))
    odd = sim((STILL, STILL, goes), ((1.5, 0.0), (NAN, 0.0), goes))
    odd.step(f(.05))
    says("a neighbour of no velocity", odd.agents[0].velocity, goes)
    odd = sim((STILL, STILL, STILL), ((.5, 0.0), (NAN, 0.0), goes))
    odd.step(.5)
    says("nor where they overlap: straight apart", odd.agents[0].velocity, (-1.0, 0.0))
    a, b = (rvo.RvoAgent(p, v, STILL, .5, 2.0) for p, v in ((STILL, goes), ((.5, 0.0), STILL)))
    says("about to land on the other: straight apart", rvo.half_plane(a, b, .5, 2.0, 1.0, rules)[1], (-1.0, 0.0))
    a.velocity = STILL
    least = 0 if refused(rvo.orca_half_plane, a, b, f(1e-5)) else rvo.orca_half_plane(a, b, f(1e-5), rules)[0][0]
    says("an overlap, over a millisecond at the least", abs(least + 250) < .001, True)
    all_ = sim((STILL, STILL, goes), ((1e6, 0.0), STILL, goes), far=INF)
    says("neighbours at any distance", [all_.neighbours({(0, 0): [0, 1]}, i) for i in (0, 1)], [[1], [0]])
    for flip in (1, -1):
        tight = sim((STILL, STILL, STILL), ((0.0, f(flip * .9)), (0.0, -1.0 * flip), STILL), ((0.0, f(flip * -.9)), (0.0, 1.0 * flip), STILL))
        tight.step(f(.05))
        says("S3: squeezed from both sides", tight.agents[0].velocity, STILL)
    spot = sim((STILL, STILL, STILL), (STILL, STILL, STILL))
    spot.step(1.0)
    says("two on one spot part", [a.velocity for a in spot.agents], [(.5, 0.0), (-.5, 0.0)])
    meet = sim((STILL, goes, goes), ((3.0, 0.0), (-1.0, 0.0), (-1.0, 0.0)))
    meet.step(f(.05))
    says("head on, both keep to their right", [a.velocity[1] < 0 for a in meet.agents], [True, False])
    says("a limit of NaN", [rvo.solve_velocity([((0.0, 0.0), (0.0, 1.0))], goes, s, rules) for s in (NAN, -1.0)], [STILL, STILL])
    says("S4: a plane without a direction", rvo.solve_velocity([(STILL, STILL), ((0.0, 6.0), (0.0, 1.0))], STILL, 5.0, rules), (0.0, 5.0))
    for far in (1e3, 1e8, 1e10, f(1e30)):
        got = rvo.solve_velocity([((1.0, 0.0), goes), ((0.0, -far), (0.0, 1.0)), ((-1.0, 0.0), (-1.0, 0.0))], (5.0, 0.0), INF, rules)
        says(f"squeezed, and a plane {far:g} away", (abs(got[0]) < 1e-8, got[1]), (True, 0.0))
    says("a plane that is nowhere", [rvo.solve_velocity([(p, goes)], goes, 2.0, rules) for p in ((INF, 0.0), (0.0, NAN))], [goes] * 2)
    says("nor does it hide another", rvo.solve_velocity([((INF, 0.0), goes), ((0.0, 1.0), (0.0, 1.0))], goes, 2.0, rules), (1.0, 1.0))
    says("S11: a wish of 1e20", rvo.solve_velocity([], (f(1e20), 0.0), 2.0, rules), (2.0, 0.0))
    crowd = rvo.CrowdSimulation(2.0, f(.001), 1.0, rules) if not refused(rvo.CrowdSimulation, 2.0, f(.001), 1.0) else None
    for x in (3e6, 6e6):
        crowd.rvo.add_agent(rvo.RvoAgent((x, 0.0), STILL, goes, .5, 2.0))
    crowd.step(f(.05))
    says("S12: two far apart are no crowd", [crowd.density_at((x, 0.0)) for x in (3e6, 6e6)], [1.0, 1.0])
    says("nobody there", crowd.density_at((1.0, 1.0)), 0.0)
    crowd = rvo.CrowdSimulation(2.0, 1.0, 1.0, rules)
    for p in ((.5, .5), nowhere):
        crowd.rvo.add_agent(rvo.RvoAgent(p, STILL, goes, .5, 2.0))
    crowd.step(f(.05))
    says("S15: who is nowhere is in no cell", [crowd.density_at(p) for p in ((.5, .5), nowhere)], [1.0, 0.0])


needs("from_agent", "to_a_point among_others")
needs("near_pushes", "among_others odd_motion")
needs("ray_cast", "past_obstacles odd_motion")
needs("before_limit", "blends odd_motion")
needs("wide_state", "ticks walks")
needs("slow_pushed", "ticks odd_motion")
needs("force_finite", "ticks odd_motion")
needs("force_unlimited", "ticks odd_motion")
needs("index_held", "odd_motion")
needs("forward_unit", "slots")
needs("plane_offsets", "speeds")
needs("nearest_least", "speeds odd_motion")
needs("unit_normals", "speeds")
needs("crowd_checked", "odd_motion crowd_cells")
needs("zero_tests", "blends slots pairs odd_motion")
needs("finite_only", "odd_motion")
needs("whole_cells", "crowd_cells")
needs("f64", "to_a_point among_others past_obstacles blends slots drawn_paths ticks walks pairs speeds crowds")
