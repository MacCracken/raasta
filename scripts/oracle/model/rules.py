"""How the model computes. The defaults are the port's rules; each field is one repair of a finding in the audits of 1.1.0
(docs/audit/2026-12-20-accuracy-of-1.1.0/), and False is what 1.1.0 does there. `sweep.py --undo` takes the repairs away one at
a time, and the truth gate must object each time: a repair that nothing needs is no repair."""
import sys
from dataclasses import dataclass, fields, replace
from math import sqrt
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import mpfr_ref as M  # noqa: E402

EPSILON = 2.0 ** -23                                            # f32::EPSILON, wherever 1.1.0 names it
F32_MAX = M.from_bits32(0x7F7FFFFF)


@dataclass(frozen=True)
class Rules:
    f64: bool = True                # G4, G5, G10, G13 to G16: f64, and one rounding where a value is stored or returned
    whole_cells: bool = True        # G9: a position's cell by the sign of its distance to the cell's edges, not by the quotient alone
    nan_refused: bool = True        # G11: a NaN position is in no cell
    nearest: bool = True            # G7, G8: the nearest open cell by straight distance, over the whole map
    straight_theta: bool = True     # G6 (E8): a Theta* shortcut costs its straight-line length
    leg_by_cells: bool = True       # a Theta* leg over weighted ground is charged for the cells it runs through (P4)
    own_ids: bool = True            # a cell of infinite cost is a component of its own (P4)
    dstar_margin: bool = True       # G1: D* Lite stops early only past a margin that rounding cannot reach
    dstar_exact: bool = True        # G17: g and rhs agree only when they are equal
    dstar_short: bool = True        # D* Lite's estimate is a hair short, so that rounding does not turn the order of two keys that would tie
    dstar_tidy: bool = True         # its queue is made anew when it has many more entries than there are cells
    dstar_rise: bool = True         # its estimate grows again with the grid's least cost, and not only shrinks with it
    dstar_absorbed: bool = True     # once a cost is too great for a step to show, D* Lite answers by A* (P4)
    hpa_scaled: bool = True         # G2: HPA*'s estimate allows for cells cheaper than 1
    hpa_walls: bool = True          # G3: a cell of infinite cost is a wall to HPA*'s borders
    hpa_cheapest: bool = True       # G3: an entrance is crossed where that costs least
    hpa_both_ways: bool = True      # G18: on weighted ground each direction inside a cluster has its own path
    hpa_none_checked: bool = True   # no route over the entrances is not yet no path: the grid is asked (P4)
    path_checked: bool = True       # a search spread over frames gives no path that has since been closed (P4)
    leg_margin: bool = True         # a Theta* leg that costs as much as the step is taken, whichever of the two is rounded up (audit of 2.0.0)
    goal_drawn_in: bool = True      # a goal far off the grid is moved near it, for costs vanish beside so long a way (audit of 2.0.0)
    radius_checked: bool = True     # G12: a negative or NaN radius stamps nothing
    in_turn: bool = True            # ADR 008: equal requests first come first served; the active ones stay in order
    # ── navmeshes ──
    exact_signs: bool = True        # M6, M7, M20, M21: a sign that decides structure is exact (hisab's orient2d_sign)
    own_origin: bool = True         # M16: a polygon's area and centroid are taken about its own first vertex
    area_centroid: bool = True      # M11 (E1): a polygon's centroid is its area's
    zero_tests: bool = True         # M20, M22 to M25: what is tested for zero is compared with zero, at every scale
    whole_outline: bool = True      # an outline that runs out of ears is refused, not half covered (P4)
    no_spikes: bool = True          # a merged polygon that turns back on itself is not convex (P4)
    once_round: bool = True         # nor is one that goes round twice, or that hides a corner behind a point that is there twice
    every_border: bool = True       # a point on a border is in every polygon it touches, for a search (P4)
    cost_checked: bool = True       # M29: a NaN cost is refused, and a negative one is free
    costs_apart: bool = True        # a polygon's cost and an agent's factor are each 0 when less, and each closes the polygon when infinite
    walk_to_links: bool = True      # E6: the walk to an off-mesh link and from it is charged
    nearest_end: bool = True        # M8: a partial path ends at the polygon nearest the goal, not at the nearest centroid
    exact_places: bool = True       # which place is nearest to a point is told exactly: from any distance, and of places as near as each other
    partial_charged: bool = True    # M9: a partial path is charged for the cost of the polygons it enters
    overlap_blocks: bool = True     # M12 (E2): an obstacle blocks the polygons it overlaps
    finite_only: bool = True        # M28: a point or a direction that is not finite has no answer, and a polygon with such a corner gives none
    chances_held: bool = True       # a number for a random point that is outside [0, 1] counts as the nearer end, and a NaN as 0
    on_the_mesh: bool = True        # a point given as on the mesh is rounded to one the mesh holds (P4)
    noise_room: bool = True         # ... also near zero, where the f32 points lie closer together than what f64 is off by (M5)
    near_walls: bool = True         # a ray meets the wall that it starts a hair before, though f64 puts the hit at the start or behind it
    whole_border: bool = True       # M3: a portal is the whole border of two polygons
    exact_border: bool = True       # M26: edges that lie exactly along each other meet at any scale
    far_border: bool = True         # a vertex rounded onto a long edge is still on it far from the origin (P4)
    over_slivers: bool = True       # pieces that erosion has joined over slivers have a portal, though they are farther apart than borders may be (2.0.1)
    once: bool = True               # M13: no waypoint twice in a row
    ends_in_line: bool = True       # an end on the line of the funnel's other side has not crossed it: the string turns at the nearer of the two (2.0.1)
    line_by_hair: bool = True       # ... nor has an end that is a hair off that line, on a way that rounding or a gap between polygons turns back by a hair (2.0.1)
    last_leg: bool = True           # the string turns on its last leg too, where that would pass a portal by: a goal can lie beside the funnel (2.0.1)
    loops_cut: bool = True          # a corridor mended by a local search visits no polygon twice (P4)
    tail_met: bool = True           # a local search that does not lead to the rest of the corridor has failed (M4): there is a full one
    behind_led: bool = True         # what lies behind an agent stays only when it still leads to the new way (M4)
    behind_once: bool = True        # ... and when the new way goes through none of it (2.0.1)
    goal_kept: bool = True          # a new goal that cannot be reached leaves the corridor as it was (P4)
    # ── meshes in space, in tiles and in layers ──
    foot_on_plane: bool = True      # M10: a point is projected onto a polygon's plane at right angles, and only then seen along an axis
    stands_over: bool = True        # a point straight above or below a polygon is on it too, wherever its foot falls (P4)
    folds_empty: bool = True        # a polygon folded back on itself has no area, in space and flat: neither its triangles' nor what rounding leaves
    tile_frames: bool = True        # M14, M19: positions and centroids stay in their tile's own coordinates; tiles are whole sizes apart
    tile_borders: bool = True       # M15: ground at the border of a tile is looked for from both sides
    joined_in_place: bool = True    # only ground that a path can go over is joined across a border: whole, with its id its place (M5)
    joins_in_order: bool = True     # ADR 008: the pairs joined across borders are in order, whatever was loaded or built when
    joined_when_asked: bool = True  # a tile that is loaded is joined to nothing yet, also where a document joins its place to others
    closed_landing: bool = True     # a connection does not lead into a polygon of infinite cost (P4)
    # ── an agent's radius ──
    wall_parts: bool = True         # M1: erosion cuts the wall parts of an edge, and only those
    across_portals: bool = True     # M2 (E3): a wall takes ground from every polygon within the radius, not only from its own
    round_corners: bool = True      # M4 (E3): a string goes round the ends of portals at the radius, not through shrunken portals
    narrow_reported: bool = True    # M5 (E3): the clearance a string really keeps is reported
    walls_known: bool = True        # a corridor's string knows its polygons' walls, and leaves open ground out of account (P4)

    # ── steering, ORCA and crowds ──
    from_agent: bool = True         # S20: what lies ahead, and the middle of a flock, are taken from the agent, not by way of the world
    near_pushes: bool = True        # S7 (E9): a neighbour pushes the harder the nearer it is, and the pushes add up to the whole force at most
    ray_cast: bool = True           # S6: obstacles are met by the ray along the velocity, at the point where it enters them
    before_limit: bool = True       # S10: a group's blend is compared with the threshold before it is held to the speed
    wide_state: bool = True         # S5: a position that adds up from tick to tick is an f64
    slow_pushed: bool = True        # an obstacle is in the way of a slow agent too: what counts is its speed, and not the square of it
    force_finite: bool = True       # an agent's force that is not finite is none, and so is that of one whose greatest speed is not
    force_unlimited: bool = True    # an infinite max_force is no limit, and counts as the greatest f32
    index_held: bool = True         # a follower whose waypoints are all passed is at their number, whatever a document says
    forward_unit: bool = True       # a leader's stored direction is taken for a direction, whatever its length (P4)
    plane_offsets: bool = True      # S1, S2, S4, S16: a half-plane is a unit normal and an offset, and no two are "almost parallel"
    nearest_least: bool = True      # S3: of the velocities that break the planes least, the nearest to the preferred
    unit_normals: bool = True       # S17: every normal is brought to length 1, not only those far from it
    crowd_checked: bool = True      # S12, S13: a horizon, a density or a cell size that is not positive is refused; cells are i64
    # ── baking and voxels ──
    whole_squares: bool = True      # K1, K2 (E4): a cell is clear when its whole square is, and not its centre alone
    round_corners_kept: bool = True # K3: a radius round a box is a distance, so its corners are round
    snapped: bool = True            # H9: what is over a whole cell or voxel by a 10⁻⁴th of it is not over it
    walls_between: bool = True      # E4: what lies between two clear cells and is too thin to reach into either closes both
    grid_limited: bool = True       # H12: a grid of more than 2³¹ − 1 cells is refused before memory is taken for it
    low_steps: bool = True          # H1: a riser or a curb no higher than the climb is stepped on
    square_gaps: bool = True        # H2 (E5): erosion keeps the radius between the squares of cells, in world units
    exact_tops: bool = True         # H3 (E5): a step is the difference of two exact heights
    exact_room: bool = True         # H3: the air over a floor is counted from its exact top, not from the voxel above it
    slope_checked: bool = True      # H5: only what faces up is walkable, and a slope that is no angle admits nothing
    slope_snapped: bool = True      # H4: a slope that is over the limit by less than 5·10⁻⁵ of a radian is not over it
    wide_integers: bool = True      # H7, V4: voxels go up to 2³² − 1, and the difference of two positions is an i64
    own_bounds: bool = True         # H8: the grid is laid round the triangles that count
    touching_only: bool = True      # H10: solids with a voxel of air between them stay two
    columns_in_order: bool = True   # ADR 008: a column's spans are in order, whatever came first
    least_in_step: bool = True      # ADR 008: a volume's least cost rises again with its cells, so a loaded one takes the same way

    def e(self, x):
        """One operation's result, as the evaluation's own type holds it."""
        return x if self.f64 else M.f32(x)

    @property
    def root2(self):
        return sqrt(2.0) if self.f64 else M.f32(sqrt(2.0))


PORT = Rules()
RUST = Rules(**{f.name: False for f in fields(Rules)})          # as 1.1.0 computes


def without(name):
    return replace(PORT, **{name: False})
