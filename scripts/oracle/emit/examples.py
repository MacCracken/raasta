"""What the examples print (docs/examples/*.expected): 1.1.0's four, its examples/*.rs, transcribed on the port's model, and `walker`, which has bodies of
impetus's. They meet nothing but the floor, so the model needs no more of impetus than that a body goes on as fast as it is; and no number that is
printed lies so near to where it would be rounded the other way that the floor's part in it, a millionth of a metre, could tell.

Python's `f` format rounds a double's exact value half to even, as Rust's does. Where 1.1.0 keeps an f32 so does this: a point that goes into
the library is rounded once. The agents of rvo_crowd keep f64 positions (ADR 005 row 15).
"""
import math

import mpfr_ref as M
from model import agent, bake, mesh, outline, rvo, smooth, steer, walk
from model.grid import NavGrid
from model.plane import centroid

from .mesh import bytes_of


def basic():
    grid = NavGrid(20, 20, 1.0)
    for y in range(15):
        grid.set_walkable(10, y, False)
    for x in range(5, 20):
        grid.set_walkable(x, 15, False)
    path = grid.find_path((0, 0), (19, 19))
    if path is None:
        return ["No path found!"]
    out = [f"Path found! {len(path)} steps"]
    for k, cell in enumerate(path):
        x, y = grid.grid_to_world(cell)
        out.append(f"  [{k}] grid({cell[0]}, {cell[1]}) -> world({x:.1f}, {y:.1f})")
    return out


def navmesh():
    world = mesh.NavMesh.bake([(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (10.0, 10.0), (10.0, 20.0), (0.0, 20.0)])
    out = [f"Baked navmesh: {len(world.polys)} polygons"]
    path = world.find_path((5.0, 5.0), (5.0, 15.0))
    if path is None:
        out.append("No path found!")
    else:
        out.append(f"Path found through {len(path)} polygons:")
        for k, i in enumerate(path):
            x, y = map(M.f32, centroid(world.polys[i].vertices))
            out.append(f"  [{k}] poly {i} — centroid ({x:.1f}, {y:.1f})")
    return out + ["", f"Serialized: {len(bytes_of(world))} bytes", f"Deserialized: {len(world.polys)} polygons"]


def rvo_crowd():
    n, sim = 8, rvo.RvoSimulation(2.0)
    for k in range(n):
        angle = math.tau * k / n
        at = M.f32(M.cos(angle) * 10.0), M.f32(M.sin(angle) * 10.0)
        away = math.sqrt(at[0] * at[0] + at[1] * at[1])
        sim.add_agent(rvo.RvoAgent(at, (0.0, 0.0), tuple(M.f32(-c / away * 2.0) for c in at), .5, 2.0))

    def where():
        return [f"  Agent {k}: ({a.position[0]:.2f}, {a.position[1]:.2f})" for k, a in enumerate(sim.agents)]
    out = ["Initial positions:", *where()]
    for _ in range(100):
        sim.step(M.from_decimal32("0.05"))
    out += ["", "After 5 seconds of simulation:", *where()]
    least = min(math.sqrt((a.position[0] - b.position[0]) ** 2 + (a.position[1] - b.position[1]) ** 2) for k, a in enumerate(sim.agents) for b in sim.agents[k + 1:])
    return out + ["", f"Minimum inter-agent distance: {least:.2f} (radius sum = 1.0)"]


def steering():
    at, speed = (10.0, 10.0), 5.0
    seek = steer.stored(steer.seek(at, (50.0, 50.0), speed))
    arrive = steer.stored(steer.arrive(at, (12.0, 12.0), speed, 5.0))
    avoid = steer.stored(steer.avoid_obstacles(at, (1.0, 0.0), [((15.0, 10.0), 2.0)], 10.0, 5.0))
    blend = steer.stored(steer.blend_weighted([(seek, 1.0), (avoid, 3.0)], speed))
    size = M.f32(steer.length(arrive, float))
    return [f"Seek:   velocity ({seek[0]:.2f}, {seek[1]:.2f})", f"Arrive: velocity ({arrive[0]:.2f}, {arrive[1]:.2f}), speed {size:.2f}",
            f"Avoid:  velocity ({avoid[0]:.2f}, {avoid[1]:.2f})", f"Blend:  velocity ({blend[0]:.2f}, {blend[1]:.2f})"]


def told(x, places):
    """x with so many decimals, where a hair more or less would not change them."""
    said = {f"{x + d:.{places}f}" for d in (-2e-5, 0.0, 2e-5)}
    assert len(said) == 1, f"{x!r} is too near to a tie"
    return said.pop()


def walker():
    half, upright = 0.5235987755982988 * .5, (0.0, 0.0, 0.0, 1.0)
    things = (((20.0, .5, 20.0), (6.0, -.5, 4.0), upright), ((2.0, .5, .5), (6.0, .5, 4.0), (0.0, M.sin(half), 0.0, M.cos(half))), ((.5, .25, .5), (9.0, 3.0, 4.5), upright))
    walls = [w for sides, at, turn in things if (w := outline.outline((outline.BOX, sides), (0.0, 0.0, 0.0), at, turn, .3, 1.8))]
    ground = bake.navmesh_from_colliders([(0.0, 0.0), (12.0, 0.0), (12.0, 8.0), (0.0, 8.0)], walls, .25, .5)
    way = smooth.PathCorridor.find(ground, (1.0, 4.0), (11.0, 4.0)).smooth_path(ground)
    out = [f"A floor, a crate and a lamp: {len(walls)} of them is in the way", "Its way: " + " ".join(f"({x:.2f}, {y:.2f})" for x, y in way)]
    who, body, steps = agent.Agent((1.0, 4.0), 1.5, 10.0), walk.Body((1.0, .9, 4.0), (0.0, 0.0, 0.0)), 0
    who.follower = agent.PathFollower(way, M.from_decimal32("0.2"), 0.0)

    def where():
        return f"({told(body.position[0], 2)}, {told(body.position[2], 2)})"
    while who.has_path():
        if steps == 300:
            x, up, z = body.velocity
            body.velocity = (x, up, z + 210.0 / 70.0)
            out.append("  a blow from the side")
        gap = math.dist((body.position[0], body.position[2]), way[who.follower.current]) - .2
        assert abs(gap) > 1e-4, "it is too near to where it takes the next waypoint"
        walk.agent_step(who, (), body, 10.0, 1 / 60)
        walk.free(body, 1 / 60)
        steps += 1
        if steps % 60 == 0:
            out.append(f"After {steps // 60} s at {where()}")
    return [*out, f"There after {steps / 60:.1f} s, at {where()}", "The crate is where it was, at (6.00, 4.00)"]


NAMES = {"basic": basic, "navmesh": navmesh, "rvo_crowd": rvo_crowd, "steering": steering, "walker": walker}


def text(name):
    return "\n".join(NAMES[name]()) + "\n"
