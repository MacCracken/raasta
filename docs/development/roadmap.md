# Raasta roadmap

What is done is in the [changelog](../../CHANGELOG.md), how the port was made in [its plan](raasta-port-plan.md), and what holds today in [`state.md`](state.md). This page has only what is left to do.

- **A minor release has one theme.** The numbers are an order and not a promise: whoever needs a later one first can have it first.
- **An item is taken up when somebody needs it**, 2.2.x before all others: it is for those who use raasta.
- **Every item keeps the two gates** ([ADR 006](../adr/006-two-gates-truth-and-bits.md)): its truth and its model come before its code, and the bits are the same on every target. What changes an answer gets a row in [ADR 005](../adr/005-port-api-divergences.md).
- **What is faster is measured** before it is said to be, beside [today's figures](../benchmarks-rust-v-cyrius.md).

| Release | Theme |
|---|---|
| [2.2.x](#22x--those-who-use-it) | those who use it: kiran, joshua and soorat, and what a game calls at every turn |
| [2.3.x](#23x--large-worlds) | large worlds: tiles, and strings for many agents |
| [2.4.x](#24x--ground-from-bodies-and-slopes) | ground from bodies, and slopes |
| [2.5.x](#25x--motion) | motion: agents that see further ahead, and larger crowds |
| [2.6.x](#26x--costs-with-a-direction) | costs with a direction: wind, and up and down |
| [2.7.x](#27x--other-targets-and-languages) | other targets and languages |
| [2.x.x](#2xx--with-any-release) | with any release: upkeep |

## 2.2.x — Those who use it

kiran's port waited for 2.1.0, which is out. What it, joshua and soorat run into comes before everything else here.

| Today | Better |
|---|---|
| kiran is still Rust and calls 1.1.0; joshua has no repository here yet; soorat is in Cyrius and does not name raasta, so nothing draws the overlays that are made for it | Whatever their ports show to be wrong, missing or awkward |
| A program that wants to know that a path is no longer good, that a waypoint is reached or that an agent has left its corridor asks each time | Events: a list that a step fills, for the program to read |
| A crowd looks 20 times its horizon far, until the program sets the field `rvo.neighbor_dist` itself | A crowd that is made with its own distance, as a group of ORCA is |
| Obstacles, cost factors and excluded polygons are added one at a time | Many in one call |

## 2.3.x — Large worlds

| Today | Better |
|---|---|
| Every change of one tile numbers all polygons of the world anew: 1,024 tiles of 16 polygons take 50 ms when they are joined once, and 1.3 to 1.4 s when each is joined as it comes | An index that is changed in place, or made when a search asks for it, so that a tile costs what the tile costs |
| `raasta_path_corridor_smooth_path` works out the walls of the whole mesh at each call that has a radius | A record of a mesh's ground that the caller keeps, for all agents of one mesh |
| Its time grows with the polygons that are left times the walls within the radius: 0.35 s for a radius of 1000 and a corridor of 61 on 1,024 rooms, up to 2.6 s for one of 125 on 4,096 | A search that leaves out the walls which cannot touch the string |
| A tile far away has as many polygons as one nearby | Simpler tiles for what is far away |

## 2.4.x — Ground from bodies, and slopes

The first two are what [ADR 010](../adr/010-bridges.md) left out of the bundle on impetus.

| Today | Better |
|---|---|
| An outline says where agents cannot be, and not what they can stand on: a ramp made of a box is a wall | The triangles of a collider, for `raasta_bake_navmesh_from_geometry` |
| Triangle meshes and heightfields of impetus's are refused, since its bodies fall through them | Their outlines and triangles, once impetus makes contacts with them. **Waits for impetus** |
| A slope that is too steep is walked over, up to twice `max_climb` high, where the floor goes on beneath it (row 87) | **The maintainer's to decide**: a stricter rule was tried on the model, and refuses kerbs and stairs with leaning faces too |
| A ceiling no more than a voxel above a floor leaves the floor ground | Such a floor is closed |

## 2.5.x — Motion

| Today | Better |
|---|---|
| An agent alone sees the rocks in its way and not when it will be there: of 900 walks of 20 m past one to three rocks 58 go into one, by 0.53 m at most, and 21 have not arrived after 30 s | Avoidance that ranks what is ahead by the time until it is met |
| A group of ORCA knows its agents and no walls: a wall stops a body, but nobody plans for it | Walls as lines that an agent keeps to |
| A step of 100 agents takes 591 µs, 4.7 times the Rust crate's | An inner loop that works on several neighbours at once, with the same bits |

## 2.6.x — Costs with a direction

| Today | Better |
|---|---|
| A cell costs the same whichever way it is crossed, so a wind fits a stretch of a path and not a search | A search whose costs know directions, for wind and for whatever else is dearer one way than the other |

## 2.7.x — Other targets and languages

| Today | Better |
|---|---|
| x86_64, aarch64 and Windows | WebAssembly, held to the same rows. **Waits for a target of cyrius's** |
| Programs in Cyrius | A C interface, for programs in other languages |

## 2.x.x — With any release

- **impetus's tag.** A new release of it reaches `dist/raasta-physics.cyr` only when the tag is moved here.
- **A run on real hardware.** aarch64 runs under qemu and Windows under wine; neither has been run on a machine of its own.
- **All of the gate's planted faults in one go.** `scripts/gates_faults.py` runs a whole group of checks for each of its 84 copies, which takes hours. So only those near a change are run at each part. Each needs only the one check that has to object to it.
- **hisab**: a small bundle with the f32 vectors and `orient2d_sign` alone (L3) saves a program on aarch64 half of its size; and `abs` by components (L4) ends a stand-in in `mesh3d`. Both are filed there ([the ledger](raasta-port-plan.md#10-upstream-ledger)).
- **cyrius**: it reads a file's include only at the last place that names it, against its guide, so a program has to name hisab first. Not filed yet.
