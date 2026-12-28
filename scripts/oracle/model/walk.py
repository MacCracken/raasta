"""Agents and crowds of raasta's that walk as bodies of impetus's (ADR 010, src/physics_walk.cyr).

Of a body the bridge reads and writes numbers only: its place and its velocity, in f64 and with y up. What becomes of a velocity is impetus's, and here only
`free` knows it, for a body that meets nothing: that is how a crowd of bodies can be held to a crowd without any."""
from dataclasses import dataclass
from math import inf, isfinite, sqrt

from .rules import F32_MAX, M


DYNAMIC, STATIC, KINEMATIC = range(3)


class Refused(ValueError):
    pass


@dataclass
class Body:
    position: tuple
    velocity: tuple
    kind: int = DYNAMIC


def most_of(grip, span):
    """By how much a velocity may change in one step of `span` seconds."""
    if not (grip >= 0.0 and 0.0 < span < inf):
        raise Refused
    return grip * span


def found(body):
    """The place and the velocity of a body over the ground. None is a body that the world does not have."""
    if body is None:
        raise Refused
    (x, _, z), (vx, _, vz) = body.position, body.velocity
    if not all(map(isfinite, (x, z, vx, vz))) or max(abs(M.f32(vx)), abs(M.f32(vz))) > F32_MAX:
        raise Refused
    return (x, z), (vx, vz)


def go(body, wish, most):
    """Gives the body the velocity nearest to `wish` that is no farther than `most` from the one it has. A static one keeps its own."""
    if body.kind == STATIC:
        return
    vx, up, vz = body.velocity
    dx, dz = wish[0] - vx, wish[1] - vz
    size = sqrt(dx * dx + dz * dz)
    x, z = wish if not size > most else (vx + dx * (most / size), vz + dz * (most / size))
    if not (x == vx and z == vz):                               # else a zero keeps its sign
        body.velocity = (x, up, z)


def walk(body, wish, grip, span):
    most = most_of(grip, span)
    found(body)
    if not all(map(isfinite, wish)):
        raise Refused
    go(body, wish, most)


def agent_step(agent, obstacles, body, grip, span):
    """The agent is told where its body is, and keeps its own velocity, which is the one that it wants. Returns its force."""
    most = most_of(grip, span)
    agent.position, _ = found(body)
    force = agent.update(M.f32(span), obstacles)
    go(body, agent.velocity, most)
    return force


def group_step(world, bodies, grip, span):
    """One step of an RvoSimulation or a CrowdSimulation, whose agents are told where their bodies are and how fast."""
    sim = getattr(world, "rvo", world)
    if len(bodies) != len(sim.agents):
        raise Refused
    most = most_of(grip, span)
    for a, (place, velocity) in zip(sim.agents, [found(b) for b in bodies]):
        a.position, a.velocity = place, tuple(map(M.f32, velocity))
    world.step(M.f32(span))
    for a, b in zip(sim.agents, bodies):
        go(b, a.velocity, most)


def free(body, span):
    """Where a body is after a step of impetus's in which it meets nothing and nothing pulls at it. A pull of 0 makes 0 of a −0 for one that can be pulled."""
    if body.kind == DYNAMIC:
        body.velocity = tuple(v + 0.0 for v in body.velocity)
    if body.kind != STATIC:
        body.position = tuple(p + v * span for p, v in zip(body.position, body.velocity))
