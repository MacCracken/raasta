"""The truth of the bridges' plain numbers (ADR 010): what a point to flee from, a wind along a way and a slope come to, by what the
functions' documentation says of the ends of each line and nothing of how 1.1.0 works it out.

Numbers go in as f32 values, or as Fractions, and come out as Reals or Fractions, not yet rounded. What is no number is not asked here."""
from fractions import Fraction

from . import real as R
from .exact import q


def on_the_ground(place):
    """(x, z) of a place with y up."""
    return q(place[0]), q(place[2])


@R.wide
def repulsion(source, agent, reach):
    """1 at the point fled from, nothing at the end of the reach and beyond, and in proportion between, by the distance on the ground.
    Without a reach there is none."""
    (sx, sz), (ax, az), reach = on_the_ground(source), on_the_ground(agent), q(reach)
    square = (ax - sx) ** 2 + (az - sz) ** 2
    if reach <= 0 or square >= reach ** 2:
        return R.Real(0)
    return (R.Real(reach) - R.sqrt(R.Real(square))) / reach


def wind_cost(wind, way):
    """1 without a wind along the way, 2 against 10 m/s and more, a half with 5 m/s and more behind, on one line between. `way` is a unit
    vector; one of another length counts for that much more wind."""
    along = sum((q(a) * q(b) for a, b in zip(wind, way)), Fraction(0))
    if along <= -10:
        return Fraction(2)
    if along >= 5:
        return Fraction(1, 2)
    return (10 - along) / 10


@R.wide
def slope_speed(slope, over=0):
    """1 on the level, a quarter at 45 degrees and in proportion between, up or down, and going on so for what is steeper by no more than
    `over` radians; nothing beyond, for that cannot be walked."""
    steep = R.Real(abs(q(slope)))
    quarter = R.pi() / 4
    if steep > quarter + R.Real(q(over)):
        return R.Real(0)
    return 1 - steep / quarter * Fraction(3, 4)
