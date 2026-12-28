"""The truth gate's reference solvers (ADR 006, port plan §3.1): what each family of raasta must answer, in exact arithmetic.

Each question is taken from a function's documentation and answered by the plainest correct method, never by 1.1.0's formula.
A judge raises `exact.Wrong` for an answer the documentation does not allow, and otherwise returns how far the answer is from
the best one. `truth_check.py` checks every solver here against a second method.

| Module | Answers |
|---|---|
| `exact` | exact numbers: rationals, sums of square roots, and grid costs a + b√2 + c√3 as single integers |
| `real` | 256-bit MPFR numbers, for what no root expresses |
| `grid` | grids and voxel volumes: least costs, sight, reachability, any-angle paths, cells and circles |
| `plane` | polygons: triangulations, convex parts, neighbours, walls, clearance, nearest points, rays |
| `mesh` | the navmesh graphs, flat, in space, in tiles and in layers; portals, and the shortest path through a sleeve, with and without a radius |
| `orca` | velocity obstacles and the best permitted velocity |
| `motion` | the closed forms of steering, blending, formations, crowds and influence, and an agent's tick |
| `space` | polygons in 3D: the foot on their plane, membership, centroids, the polygons a point is on, heights at a place |
| `bake` | cells against colliders, triangles in columns, slopes, erosion and climb |
| `bridge` | the plain numbers of the bridges: a point to flee from, a wind along a way, a slope |
| `outline` | what a box, a hull, a ball or a capsule, moved and turned, covers of the ground between two heights |
"""
