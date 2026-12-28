"""The truth of bodies that walk (ADR 010): the velocity that a body can have after a step, in exact arithmetic."""
from . import real as R
from .exact import q


@R.wide
def nearest(have, wish, most):
    """The velocity nearest to `wish` that is no farther than `most` from `have`: the wish itself, or where the way to it leaves that disc."""
    away = [q(w) - q(h) for h, w in zip(have, wish)]
    square = sum(c * c for c in away)
    if most is None or square <= q(most) ** 2:
        return tuple(R.Real(q(w)) for w in wish)
    size = R.sqrt(R.Real(square))
    return tuple(R.Real(q(h)) + R.Real(c * q(most)) / size for h, c in zip(have, away))
