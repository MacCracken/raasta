"""The port's bridges: bridge.rs, conversions between raasta and impetus, jantu and pavan that need plain numbers only (ADR 010).

Places and velocities have y up, and raasta's plane is x and z. A function returns f64 numbers; what is stored or returned to a caller is
rounded once, by `stored` or M.f32."""
from math import pi, sqrt

from .bake import SLOPE_SNAP
from .num import clamp
from .rules import M, PORT

STEEPEST = M.f32(pi / 4)                                        # 45 degrees, as a heightfield's default settings have it


def on_the_ground(place):
    """collider_to_obstacle's centre, velocity_3d_to_2d and group_target_to_destination: the height is left out."""
    return place[0], place[2]


def repulsion(flee_from, agent, reach, rules=PORT):
    """How strongly an agent is driven from a point. A place that is no number drives nobody; 1.1.0 gives a NaN there."""
    e = rules.e
    dx, dz = e(agent[0] - flee_from[0]), e(agent[2] - flee_from[2])
    if not reach > 0.0:
        return 0.0
    left = e(1.0 - e(e(sqrt(e(e(dx * dx) + e(dz * dz)))) / reach))
    return 0.0 if rules.finite_only and left != left else clamp(left, 0.0, 1.0)


def wind_cost(wind, way, rules=PORT):
    """What a wind makes of the cost of a way. What is no number is no wind; 1.1.0 gives a NaN there."""
    e = rules.e
    along = e(e(wind[0] * way[0]) + e(wind[1] * way[1]))
    cost = e(1.0 - e(along / 10.0))
    return 1.0 if rules.finite_only and cost != cost else clamp(cost, 0.5, 2.0)


def slope_speed(slope, rules=PORT):
    """What a slope leaves of the speed on level ground: nothing where the baker's default settings would not let an agent stand, or the
    slope is no number. 1.1.0 gives a NaN there, and compares degrees with 45."""
    e = rules.e
    degrees = e(e(abs(slope) * 180.0) / e(pi))
    if rules.slope_snapped:
        steep = abs(slope) > STEEPEST + SLOPE_SNAP
    else:
        steep = degrees > 45.0
    if steep or rules.finite_only and slope != slope:
        return 0.0
    return e(1.0 - e(degrees / 60.0))
