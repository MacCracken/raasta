"""The truth of the drawings and overlays: where the edges of cells lie, by exact rationals, and arrows at 256 bits.

A cell k of size s covers [k·s, (k + 1)·s]. A drawn square leaves a tenth of the cell free on each side. An arrow is 2/5 of a cell long,
from the cell's middle along its step."""
from fractions import Fraction as F

from . import real as R
from .exact import q


def square(cell, size):
    """(left, low, right, high) of the square drawn in a cell."""
    s = q(size)
    return tuple((k + F(part, 10)) * s for part in (1, 9) for k in cell)


@R.wide
def heading(step):
    """The unit vector along a step of two integers, which are not both 0."""
    n = R.sqrt(R.Real(step[0] * step[0] + step[1] * step[1]))
    return tuple(R.Real(c) / n for c in step)


@R.wide
def arrow(cell, size, step):
    """(where it begins, where it ends)."""
    s = q(size)
    start = tuple((k + F(1, 2)) * s for k in cell)
    return tuple(map(R.Real, start)), tuple(R.Real(a) + d * (s * F(2, 5)) for a, d in zip(start, heading(step)))


def _home(cell, size):
    """The cluster that holds a cell."""
    return tuple(c // size for c in cell)


def cluster_rects(width, height, cell_size, size):
    """{cluster: (left, low, right, high)}, the least rectangle round the cells of each, found cell by cell."""
    s, found = q(cell_size), {}
    for y in range(height):
        for x in range(width):
            a = found.setdefault(_home((x, y), size), [x, y, x, y])
            a[:] = min(a[0], x), min(a[1], y), max(a[2], x), max(a[3], y)
    return {c: (x0 * s, y0 * s, (x1 + 1) * s, (y1 + 1) * s) for c, (x0, y0, x1, y1) in found.items()}


def joined_clusters(width, height, open_, size):
    """Every two clusters with a step straight over their border, `open_(x, y)` saying where one can stand."""
    found = set()
    for y in range(height):
        for x in range(width):
            for there in ((x + 1, y), (x, y + 1)):
                a, b = _home((x, y), size), _home(there, size)
                if a != b and there[0] < width and there[1] < height and open_(x, y) and open_(*there):
                    found.add((a, b))
    return found
