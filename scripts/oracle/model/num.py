"""The port's own forms of Rust's float methods (src/mathx.cyr). A NaN is passed over by `max_` and `min_`, as Rust documents. Of two
equal ones, which may be zeros of either sign, Rust leaves open which is returned: here it is the first, as Python's max and min have it."""


def max_(a, b):
    return b if b > a or a != a else a


def min_(a, b):
    return b if b < a or a != a else a


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x
