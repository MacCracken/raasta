# Raasta beside other libraries

What a program does with raasta next to impetus, jantu and pavan, from 2.1.0 on. raasta needs none of them for it: what they exchange are plain numbers, and
the functions are part of both bundles. Why it is built so is in [ADR 010](../adr/010-bridges.md).

| From | Function | Gives |
|---|---|---|
| impetus | `raasta_collider_to_obstacle` | a round obstacle, for steering past it |
| | `raasta_velocity_3d_to_2d` | a body's velocity over the ground |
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
  `raasta_navmesh_from_colliders` the box's four corners as a convex polygon.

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
