# 010 — Bridges: plain numbers in the core, a bundle where another library's types are needed

**Status**: Accepted (the maintainer, 2026-12-28: "Both", for the conversions and the bundle on impetus)
**Date**: 2026-12-28

## Context

1.1.0 has a module of six conversions between plain numbers, `bridge.rs`, for impetus, jantu and pavan. They were held until the port, its audit and
its repairs were done (D19). All three partners are Cyrius libraries now, so there is more to build on than 1.1.0 had.

The siblings have settled how a bridge is built (falak's ADR 012, pavan's 004, badal's 006) and who owns one (dravya's 004).

Probes on 2026-12-28, at cyrius 6.7.24, with hisab 3.6.0, raasta 2.0.1, impetus 2.1.0's 3D bundle, jantu 2.2.0 and pavan 2.1.1:

- All five are in one program without a warning, and no name of one is another's.
- What jantu writes as three f32s in a row is an `HVec3f`: `jnt_target_to_direction` fills one.
- What raasta and impetus exchange is no number. Two agents of ORCA were made capsules of impetus's on a floor, each given its velocity before every
  step:
  - With a wall between them, raasta had the agent 4.07 m past the place where its body stood, after 5 s: it was never told that the body had stopped.
  - The floor's friction took 6 % of the way that raasta had reckoned with.
  - A capsule that may turn lay on its side in the end.
- A crate of 4 by 1 m that is turned by 30 degrees takes 13.8 m² of a floor as the circle about it, 11.6 m² as the upright box about it, and 4.3 m² as
  its outline, in cells of 0.05.

## Decision

- **Plain numbers belong in the core.** 1.1.0's six functions are `src/bridge.cyr`, part of both bundles. They name no partner in their code. Their
  comments say what the other side's number means where that is easily mistaken, and [the guide](../guides/bridges.md) has the recipes.
- **A bundle where a partner's records are read or changed.** That is impetus alone: `dist/raasta-physics.cyr`, behind the feature `physics`, on the 3D
  bundle of impetus 2.1.0, which is an optional dependency at its tag. What jantu and pavan exchange with raasta are numbers, so they get no bundle.
- **The library that needs the other's types owns the bridge.** raasta names impetus, and none of the three names raasta.
- **A bridge answers what neither library answers alone.** It offers no second version of a partner's function, and calls public names only of it.
- **The two gates hold for a bridge** ([ADR 006](006-two-gates-truth-and-bits.md)), from its arguments and the numbers in the partner's record to the
  answer. Orders are written down ([ADR 008](008-specified-orders.md)).
- **What 2.0.1 answers, 2.1.0 answers to the bit.** The golden rows of its modules keep their digests.

| Part of 2.1.0 | Where | What |
|---|---|---|
| 1. The six conversions | core, `src/bridge.cyr` | 1.1.0's, with its 14 tests |
| 2. Outlines | `dist/raasta-physics.cyr` | what a collider of impetus's, moved and turned, takes from the ground of an agent of some height |
| 3. Walking | `dist/raasta-physics.cyr` | agents and crowds of raasta's that move as bodies of impetus's |

### Choices within the conversions

- **The arguments are f32**, as in 1.1.0 and as everywhere in raasta ([ADR 007](007-f32-data-f64-evaluation.md)), though impetus and pavan have f64. For a
  place or a velocity that makes no difference, for it is stored as f32 anyway. A wind is rounded once more on the way, by less than one part in 10⁷.
- **A slope can be walked up to where the baker's default takes it**, 5·10⁻⁵ of a radian past 45 degrees, so that a ramp that was baked is no wall to
  the agent who comes to it ([ADR 005](005-port-api-divergences.md) row 189).
- **What is no number is no wind, no repulsion and no way**, and never a NaN that goes on into an agent's place (row 190).

### Choices within the outlines

`raasta_physics_outline` takes a collider as the program gave it to impetus, the state of its body, and two heights: the band in which agents are. It gives a
`RaastaColliderShape`, which is what `raasta_navmesh_from_colliders` takes, or says that the collider is in nobody's way.

- **What counts is the part between the two heights.** The low one is what an agent steps over, and the high one its head. So a floor, a curb and a lamp are no walls,
  and a pyramid is as wide as it is at knee height.
- **What reaches into the band by 10⁻⁴ or less is not in the way.** A floor whose top is at 0.1 + 0.2 is 5·10⁻¹⁷ above a band from 0.3 on, and would be one wall. The number is
  the one that raasta has for borders that count as one.
- **An outline is exact, and rounded once**, for a box, a hull, a segment, a ball and an upright capsule. Any other capsule has a curved outline, which raasta has no
  shape for. It gets a polygon that holds it, whose sides all touch it, and that has no corner farther off than a 64th of the radius: 8 mm for a radius of 0.5.
  Sides at even angles would do for a circle, but they are off by up to 0.7 of the radius where a long capsule that is nearly level is cut by an end of the band. So a side is
  added where two of them meet too far out, and nowhere else: 32 corners for one that lies.
- **The corners come in one order**, counter-clockwise from the one of least x, and are told by exact signs. So a hull has the same outline in whatever order its points are.
- **A box is cut along its edges, a hull along all lines between its points**, since impetus does not say which are edges. Where the band cuts through a hull the time goes
  with the square of its points.
- **A sensor is in nobody's way**, for impetus pushes nothing away from it. The layers of a collider are the caller's to look at, who alone knows those of the agents.
- **The program names the collider.** impetus shows a body's place and rotation, but neither its colliders nor a list of its bodies.
- **The heights are f64**, as everything that is impetus's. An f32 can be passed as it is.

It was held to impetus itself: in 900 rounds of the fuzzer a plumb line over a place meets a solid between the two heights, by impetus's own rays, just where the outline covers the
place.

### What is left out

- **A collider's triangles**, for `raasta_bake_navmesh_from_geometry`, so that ramps and floors above each other could be ground. An outline says where agents cannot be, and not
  what they can stand on.
- **A circle about a collider**, for steering and carving. It is five lines over the outline's corners, which the guide has.

- **Paths that count the wind.** A cell of raasta's has one cost, whichever way it is crossed, so a wind fits a way in one direction and not a search. A
  search that knows directions would be a new one, and nobody asks for it.
- **Triangle meshes and heightfields of impetus's.** It takes them as colliders and makes no contact with them yet (its roadmap), so a mesh made of
  them would be ground that a body falls through.
- **impetus's 2D bundle.** Its plane is a side view, with gravity along −y, and raasta's is the ground.

## Consequences

- **Positive** — a program that uses no bridge changes only its tag, and vendors nothing new.
- **Positive** — every test of 1.1.0's is ported: 744 of 744.
- **Negative** — `cyrius distlib --all` ends with status 1: it compiles each bundle by itself, and the bridge's needs the library's and impetus's. `cyrius distlib --check` ends
  with 0, and is what the gate, CI and the release ask.
- **Negative** — `lib/` holds impetus's 3D bundle, 0.5 MB, for the suites. A consumer gets it only by naming it.
- **Negative** — on aarch64 and Windows, whose builds keep what is not called, a program grows by the six functions.
- **Negative** — a new release of impetus reaches the bundle only when its tag is moved here.
- **Neutral** — nothing calls the bundle yet. kiran, which has both libraries, is not ported.

## Alternatives considered

- **The conversions alone**, with the bundle left for 2.2.0. The maintainer took both.
- **Bundles for jantu and pavan too.** Each would tie a release to a tag of theirs for the sake of a line in a program.
- **A bridge that impetus owns.** It would then name what is built on it.
- **f64 arguments** for the conversions. They would be the only functions of raasta that take a place in f64, for a digit that is lost in the next
  record.
