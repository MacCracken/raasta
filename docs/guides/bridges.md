# Raasta beside other libraries

What a program does with raasta next to impetus, jantu and pavan, from 2.1.0 on. raasta needs none of them for it: what they exchange are plain numbers, and
the functions are part of both bundles. Only [a mesh round impetus's bodies](#impetus-a-mesh-round-its-bodies) and [agents that walk as bodies](#impetus-agents-that-walk-as-bodies)
take a bundle of its own. Why it is built so is in
[ADR 010](../adr/010-bridges.md).

| From | Function | Gives |
|---|---|---|
| impetus | `raasta_collider_to_obstacle` | a round obstacle, for steering past it |
| | `raasta_velocity_3d_to_2d` | a body's velocity over the ground |
| | `raasta_physics_outline`, in `dist/raasta-physics.cyr` | what a collider takes from the ground, for a mesh |
| | `raasta_physics_agent_step`, `raasta_physics_rvo_step`, `raasta_physics_crowd_step` and `raasta_physics_walk`, in the same | agents, groups, crowds and single bodies that walk |
| jantu | `raasta_group_target_to_destination` | the place on the ground that a group makes for |
| | `raasta_flee_point_to_repulsion` | how strongly a point drives an agent away, and where it is on the ground |
| pavan | `raasta_wind_to_movement_cost` | what a wind makes of the cost of going one way |
| any terrain | `raasta_slope_to_speed_scale` | what a slope leaves of an agent's speed |

**Axes.** Here y is up, as in impetus's 3D world, and raasta's plane is x and z: a point (x, y, z) of the world is (x, z) for raasta. Its functions leave the
height out. In a game that is seen from above and has no height, x and y are raasta's as they are, and none of this is needed.

**Numbers.** impetus and pavan have f64, raasta and jantu f32. Storing an f64 in a field of an `HVec3f` rounds it to the nearest f32.

## impetus: bodies as obstacles

`get_body_state` gives a body's place and velocity. In the example `at` and `goes` stand for its `position` and `linear_velocity`, copied number by number.

```cyrius
var at: HVec3f;                            # state.position
var goes: HVec3f;                          # state.linear_velocity
at.x = 6.0;
at.y = 1.0;
at.z = 0.25;
goes.x = 0.0;
goes.y = -3.0;
goes.z = 0.5;

var rock: RaastaObstacle;
var drift: HVec2f;
raasta_collider_to_obstacle(&at, 0.5, &rock);          # a ball with a radius of 0.5
raasta_velocity_3d_to_2d(&goes, &drift);               # (0, 0.5): that it falls does not count

# An agent at (0, 0) that walks along +x, and looks 10 ahead
var here: HVec2f;
var way: HVec2f;
var push: RaastaSteerOutput;
here.x = 0.0;
here.y = 0.0;
way.x = 2.0;
way.y = 0.0;
if (raasta_avoid_obstacles(&here, &way, &rock, 1, 10.0, 4.0, &push) != RAASTA_ERR_NONE) { return 1; }
if (push.velocity.y >= 0.0) { return 2; }              # aside, away from the ball's middle
```

- **The radius is yours to choose**, since an obstacle is round and few colliders are: a ball's own, that of a capsule which stands upright, and for a box half the
  diagonal of its sides on the ground, √(hx² + hz²).
- **A collider with an offset** is not where its body is. Turn the offset by the body's rotation and add it to the body's place first.
- **The height does not count.** A lamp above the agents' heads becomes an obstacle too, unless you leave it out.
- **A long box is a poor circle.** A crate of 4 by 1 m takes 4 m² of a floor, and the circle about it 13 m². For a mesh with colliders in it, give
  `raasta_navmesh_from_colliders` the box's own outline, as below.

## impetus: a mesh round its bodies

`dist/raasta-physics.cyr` works out what a collider of impetus's takes from the ground, with its offset and its body's rotation, for agents who are between two heights. It
stands on impetus's 3D bundle, so a program names both, impetus before raasta:

```toml
[deps.hisab]
git = "https://github.com/MacCracken/hisab.git"
tag = "3.6.0"
modules = ["dist/hisab.cyr"]

[deps.impetus]
git = "https://github.com/MacCracken/impetus.git"
tag = "2.1.0"
modules = ["dist/impetus-3d.cyr"]

[deps.raasta]
git = "https://github.com/MacCracken/raasta.git"
tag = "2.1.1"
modules = ["dist/raasta.cyr", "dist/raasta-physics.cyr"]
```

```cyrius
var world: ImPhysicsWorld = ImPhysicsWorld_new(ImWorldConfig_default());
var place: ImBodyDesc = ImBodyDesc_default();
place.position = ImVec3_new(5.0, 0.5, 5.0);
var crate = world.add_body(place);
var wood: ImColliderDesc = ImColliderDesc_new(ImColliderShape_box(2.0, 0.5, 0.5));
var added, wooden = world.add_collider(crate, wood);

# What it takes from the ground of somebody 1.8 high who steps over 0.3
var state: ImBodyState;
var found, nothing = world.get_body_state(crate, &state);
var wall: RaastaColliderShape;
var blocks = 0;
raasta_collider_shape_init(&wall, 0);
if (raasta_physics_outline(&wall, &wood, &state, 0.3, 1.8, &blocks, 0) != RAASTA_ERR_NONE) { return 1; }
if (blocks != 1 || wall.vertices.len != 4) { return 2; }

# The mesh of a yard of 10 by 10 m with the crate in it
var mesh: RaastaNavMesh;
var config: RaastaColliderNavConfig;
var low: HVec2f;
var high: HVec2f;
low.x = 0.0;
low.y = 0.0;
high.x = 10.0;
high.y = 10.0;
raasta_nav_mesh_init(&mesh, 0);
raasta_collider_nav_config_default(&config);
if (raasta_navmesh_from_colliders_rect(&mesh, &low, &high, &wall, blocks, &config, 0) != RAASTA_ERR_NONE) { return 3; }
low.x = 5.0;
low.y = 5.0;
if (raasta_nav_mesh_find_poly_at(&mesh, &low) >= 0) { return 4; }      # no ground under the crate
raasta_nav_mesh_drop(&mesh);
raasta_collider_shape_drop(&wall);
world.free();
```

With several bodies, keep a list of `RaastaColliderShape` records and go on to the next one only where `blocks` is 1.

- **Keep what you give to `add_collider`.** impetus shows a body's place and rotation, but not its colliders.
- **The low height keeps the floor out.** A floor is a collider like any other, and is in the way of nobody when it ends at `low` or below. With `low` at the height of the
  ground itself that still holds, by a hair of 10⁻⁴; but every pebble is then a wall.
- **It is a flat mesh.** Ramps and floors above each other need `raasta_bake_navmesh_from_geometry` or a mesh for each floor, with a band about each.
- **A mesh is for what stays.** Bake it round the static bodies. For those that move, steer round a circle about the outline:

```cyrius
var state: ImBodyState;
var cart: ImColliderDesc = ImColliderDesc_new(ImColliderShape_box(1.5, 0.5, 2.0));
state.position = ImVec3_new(3.0, 0.5, 0.0);
state.rotation = ImQuat_from_rotation_y(0.5);
var edge: RaastaColliderShape;
var blocks = 0;
raasta_collider_shape_init(&edge, 0);
if (raasta_physics_outline(&edge, &cart, &state, 0.3, 1.8, &blocks, 0) != RAASTA_ERR_NONE) { return 1; }

var rock: RaastaObstacle;                  # about the body's own place, as far as the farthest corner
var wide: f64 = 0.0;
rock.center.x = state.position.x;
rock.center.y = state.position.z;
for (var k = 0; k < edge.vertices.len; k += 1) {
    var x: f32 = load32(edge.vertices.ptr + 8 * k);
    var z: f32 = load32(edge.vertices.ptr + 8 * k + 4);
    var dx: f64 = x;
    var dz: f64 = z;
    dx = dx - state.position.x;
    dz = dz - state.position.z;
    var far: f64 = f64_sqrt(dx * dx + dz * dz);
    if (far > wide) { wide = far; }
}
rock.radius = wide;
if (wide < 2.499 || wide > 2.501) { return 2; }
raasta_collider_shape_drop(&edge);
```

  A ball or an upright capsule has a disc for its outline, `edge.center` and `edge.radius`, and needs none of this.

## impetus: agents that walk as bodies

The same bundle lets raasta say where an agent goes, and impetus move it: so it is stopped by walls, pushes crates, falls off ledges and is knocked about. Before every
`step()` of the world call one function for each agent, group or crowd. It asks where the bodies are, takes raasta's step by the world's timestep, and gives the bodies their
velocities. [`walker.cyr`](../examples/walker.cyr) has all of it in one program: a yard with a crate, the mesh round it, a path, the walk, and a blow on the way.

```cyrius
var world: ImPhysicsWorld = ImPhysicsWorld_new(ImWorldConfig_default());
var ground: ImBodyDesc = ImBodyDesc_default();
ground.body_type = IM_BODY_STATIC;
ground.position = ImVec3_new(0.0, -0.5, 0.0);
var floor = world.add_body(ground);
var made, flat = world.add_collider(floor, ImColliderDesc_new(ImColliderShape_box(50.0, 0.5, 50.0)));

# Somebody 1.8 high, who does not fall over and whom the floor does not hold back
var stands: ImBodyDesc = ImBodyDesc_default();
stands.position = ImVec3_new(0.0, 0.9, 0.0);
stands.fixed_rotation = 1;
var body = world.add_body(stands);
var skin: ImColliderDesc = ImColliderDesc_new(ImColliderShape_capsule(0.5, 0.4));
skin.has_mass = 1;
skin.mass = 70.0;
skin.material.friction = 0.0;
skin.material.friction_combine = IM_COMBINE_MULTIPLY;
var worn, coat = world.add_collider(body, skin);

# The agent, and its path from a search: here (3, 0), then (3, 2)
var route: f32[4];
route[0] = 3.0;
route[1] = 0.0;
route[2] = 3.0;
route[3] = 2.0;
var follower: RaastaPathFollower;
var agent: RaastaAgent;
var here: HVec2f;
here.x = 0.0;
here.y = 0.0;
raasta_path_follower_init(&follower, 0);
raasta_agent_init(&agent, 0);
raasta_agent_new(&agent, &here, 1.5, 10.0);
if (raasta_path_follower_new(&follower, &route, 2, 0.2, 0.0, 0) != RAASTA_ERR_NONE) { return 1; }
if (raasta_agent_set_path(&agent, &follower) != RAASTA_ERR_NONE) { return 2; }

var steps = 0;
while (raasta_agent_has_path(&agent) == 1 && steps < 600) {
    if (raasta_physics_agent_step(&agent, 0, 0, &world, body, 10.0, 0, 0) != RAASTA_ERR_NONE) { return 3; }
    world.step();
    steps = steps + 1;
}
var there: ImBodyState;
var found, nobody = world.get_body_state(body, &there);
if (steps > 240 || there.position.z < 1.7) { return 4; }           # 5 m at 1.5 m/s, within 4 s
raasta_agent_drop(&agent);
raasta_path_follower_drop(&follower);
world.free();
```

- **No friction, by the product.** With impetus's default of 0.5 the floor takes some 0.08 m/s in each step. A walk at 1.5 m/s then loses 5 % of its way, and who wants to go more
  slowly than 0.08 m/s does not go at all: of 24 people crossing a square of 8 by 8 m, 7 to 10 had arrived after 30 s, and all of them after 14 to 24 s without. Other rules than the product
  leave some of the floor's friction.
- **`fixed_rotation`**, or the capsule lies on its side in the end.
- **The grip**, here 10 m/s², is how quickly a body can change its velocity. A blow of 8 m/s then carries it some 3 m off, and it takes 0.15 s from standing to walking.
  With `F64_INFINITY` the body goes just as raasta says, and no blow moves it. The grip is a limit to how hard it pushes, too: with 10 a person moves a crate
  of 100 kg along and one of a ton hardly at all.
- **Room to arrive.** Give the follower a threshold of some centimetres and what the body slides, speed² / (2 · grip): with 1.5 m/s and 10 that is 0.11. With a threshold of 0 it never arrives.
- **Tell it to stop.** Without friction a body slides on when nobody tells it anything. An agent whose path is finished stops, as long as you go on calling the step.
- **Slopes** are walked as they are: up 30 degrees the body gets some 6 % less far than on the level, and down 6 % farther. One without friction creeps down a slope while it stands, some 3 cm/s on one of 11
  degrees.
- **What falls is steered as well.** If that is not wanted, leave the step out for it, and take it up again when it has landed.

A group is the same with a list of bodies, in the order of its agents. With `raasta_physics_crowd_step` it is a crowd's:

```cyrius
var world: ImPhysicsWorld = ImPhysicsWorld_new(ImWorldConfig_default());
var ground: ImBodyDesc = ImBodyDesc_default();
ground.body_type = IM_BODY_STATIC;
ground.position = ImVec3_new(0.0, -0.5, 0.0);
var floor = world.add_body(ground);
var made, flat = world.add_collider(floor, ImColliderDesc_new(ImColliderShape_box(50.0, 0.5, 50.0)));

var group: RaastaRvoSimulation;
var bodies: i64[2];
raasta_rvo_simulation_init(&group, 0);
if (raasta_rvo_simulation_new(&group, 2.0) != RAASTA_ERR_NONE) { return 1; }
for (var k = 0; k < 2; k += 1) {
    var side: f64 = 1.0;
    if (k == 1) { side = -1.0; }
    var stands: ImBodyDesc = ImBodyDesc_default();
    stands.position = ImVec3_new(-4.0 * side, 0.9, 0.05 * side);
    stands.fixed_rotation = 1;
    bodies[k] = world.add_body(stands);
    var skin: ImColliderDesc = ImColliderDesc_new(ImColliderShape_capsule(0.5, 0.4));
    skin.material.friction = 0.0;
    skin.material.friction_combine = IM_COMBINE_MULTIPLY;
    var worn, coat = world.add_collider(bodies[k], skin);

    var who: RaastaRvoAgent;
    var at: HVec2f;
    at.x = 0.0;                            # the step puts it where its body is
    at.y = 0.0;
    raasta_rvo_agent_new(&who, &at, 0.45, 1.5);    # 5 cm more than the capsule
    who.preferred_velocity.x = 1.5 * side;
    if (raasta_rvo_simulation_add_agent(&group, &who, 0) != RAASTA_ERR_NONE) { return 2; }
}
for (var step = 0; step < 360; step += 1) {
    if (raasta_physics_rvo_step(&group, &world, &bodies, 2, 10.0, 0) != RAASTA_ERR_NONE) { return 3; }
    world.step();
}
var first: ImBodyState;
var found, nobody = world.get_body_state(bodies[0], &first);
if (first.position.x < 3.5) { return 4; }                          # they have passed each other
raasta_rvo_simulation_drop(&group);
world.free();
```

- **A group knows only its agents.** Walls and crates stop the bodies, and the others are told so, but nobody goes round them unless what the agents want does. Take that from paths on a mesh
  [round the bodies](#impetus-a-mesh-round-its-bodies).
- **A few centimetres more than the collider's radius** keep the bodies from touching. With the same radius they touch by a hair now and then.
- **A static body stays**, and the others go round it. To take somebody out of a group for good, make the group anew without them.
- **`raasta_physics_walk`** gives one body one velocity: that of a steering function, of a formation, or of the player.

## jantu: groups and flight

jantu writes a place as three f32s in a row, which is what an `HVec3f` is. So `jnt_target_to_direction(&from, &to, &way)` takes the addresses of three of
them. `jnt_group_spread_to_arrival_radius` gives the radius within which a group has arrived, which is the `slow_radius` of raasta's way to arrive.

```cyrius
var target: HVec3f;                        # where the herd is going
var spot: HVec2f;
target.x = 10.0;
target.y = 1.0;
target.z = 0.0;
raasta_group_target_to_destination(&target, &spot);

var wish: RaastaSteerBehavior;
var herd: HVec2f;
var out: RaastaSteerOutput;
herd.x = 6.0;
herd.y = 0.0;
raasta_steer_behavior_arrive(&wish, &spot, 8.0);       # jnt_group_spread_to_arrival_radius(2.0, 16)
if (raasta_compute_steer(&wish, &herd, 4.0, &out) != RAASTA_ERR_NONE) { return 1; }
if (out.velocity.x != 2.0) { return 2; }               # half the speed, half way in
```

The strength of a point to flee from is a share from 0 to 1. It can weigh the flight against what the agent wants otherwise, or be stamped on an influence map for
all of them:

```cyrius
var wolf: HVec3f;
var deer: HVec3f;
var from: HVec2f;
var here: HVec2f;
wolf.x = 3.0;
wolf.y = 0.0;
wolf.z = 4.0;
deer.x = 0.0;
deer.y = 0.0;
deer.z = 0.0;
here.x = 0.0;
here.y = 0.0;
var fear: f32 = raasta_flee_point_to_repulsion(&wolf, &deer, 20.0, &from);     # 0.75, for it is 5 away

var both: f32[6];                          # two RaastaWeightedSteer: a velocity's x and y, and a weight
var goal: RaastaSteerBehavior;
var away: RaastaSteerBehavior;
var out: RaastaSteerOutput;
var water: HVec2f;
water.x = 9.0;
water.y = 0.0;
raasta_steer_behavior_seek(&goal, &water);
raasta_steer_behavior_flee(&away, &from);
if (raasta_compute_steer(&goal, &here, 5.0, &out) != RAASTA_ERR_NONE) { return 1; }
both[0] = out.velocity.x;
both[1] = out.velocity.y;
both[2] = 1.0 - fear;
if (raasta_compute_steer(&away, &here, 5.0, &out) != RAASTA_ERR_NONE) { return 1; }
both[3] = out.velocity.x;
both[4] = out.velocity.y;
both[5] = fear;
if (raasta_blend_weighted(&both, 2, 5.0, &out) != RAASTA_ERR_NONE) { return 1; }
if (out.velocity.y >= 0.0) { return 2; }               # it runs from the wolf
```

- **Only the distance on the ground counts.** An eagle 50 m above the agent is right on it.
- **Nothing is behind a wall for it.** Where that matters, look first: `raasta_nav_grid_has_line_of_sight`, or `raasta_nav_mesh_raycast`.

## pavan: wind

```cyrius
# pavan_wind_from_speed_direction(&w, 8.0, 1.5707963): 8 m/s along +y of a map with z up
var wind: HVec2f;
wind.x = 0.0;                              # w.x
wind.y = -8.0;                             # -w.y, for north is -z here
var north: HVec2f;
north.x = 0.0;
north.y = -1.0;
var south: HVec2f;
south.x = 0.0;
south.y = 1.0;
var with: f64 = raasta_wind_to_movement_cost(&wind, &north);       # 0.5
var against: f64 = raasta_wind_to_movement_cost(&wind, &south);    # 1.8
var speed: f64 = 3.0 / against;            # what is left of 3 m/s
if (with != 0.5 || speed > 1.7) { return 1; }
```

- **Turn the wind first.** A `PavanWindField` has z up. With y up its (x, y, z) is (x, z, −y), so raasta's pair is (`w.x`, −`w.y`). Handed over as (`w.x`, `w.y`), a wind
  along the map's y blows the other way.
- **It is the way the wind blows to**, in both libraries, and not the compass direction that it comes from.
- **Take the wind where the agent is.** Wind is mostly given for 10 m above the ground. `pavan_log_wind_profile(8.0, 1.5, 10.0, 0.03)` has 5.4 m/s of its 8 at 1.5 m over grass.
- **The answer is for one direction.** A cell of a grid costs the same whichever way it is crossed, so do not store it there: the way back would be as cheap as
  the way out. It fits a stretch of a path, or an agent's speed.

## Slopes

```cyrius
var grid: RaastaNavGrid;
raasta_nav_grid_init(&grid, 0);
if (raasta_nav_grid_new(&grid, 4, 4, 1.0) != RAASTA_ERR_NONE) { return 1; }
var left: f64 = raasta_slope_to_speed_scale(0.5235988);            # 30 degrees: half the speed
if (left > 0.0) {
    raasta_nav_grid_set_cost(&grid, 1, 1, 1.0 / left);             # so it costs twice as much
} else {
    raasta_nav_grid_set_walkable(&grid, 1, 1, 0);                  # too steep
}
raasta_nav_grid_drop(&grid);
```

The slope is an angle in radians, up or down alike. It ends where the ground of a heightfield with its default settings ends, 45 degrees and a hair, so a ramp that was
baked can be walked. With another `max_slope` the two do not end together: ask the mesh, and take the scale for the speed alone.
