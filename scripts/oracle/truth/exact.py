"""Exact numbers for the truth gate: rationals, sums of square roots, and grid costs as single integers.

- `q(x)`: the exact rational a float holds. An f32 is held in a Python float, so nothing is lost.
- `Roots`: a sum c1·√r1 + c2·√r2 + … with rational c and r, compared exactly. Lengths of paths are such sums.
- `Steps`: grid costs a + b√2 + c√3 as plain integers that add and compare exactly as the costs do.
"""
from fractions import Fraction
from math import gcd, isfinite, isqrt


class Wrong(Exception):
    """An answer the documentation does not allow; the text says why."""


def q(x):
    if isinstance(x, float) and not isfinite(x):
        raise ValueError(f"q: {x!r} is not a number of the plane")
    return Fraction(x)


def point(p):
    return tuple(q(c) for c in p)


# ── sums of square roots ────────────────────────────────────────────────────────────────────────────────────────────

_NEAR = 128                             # bits after the point of the cached approximation


class Roots:
    """Σ c·√r, c a rational and r a positive integer, no two of the r having a square ratio.

    Square roots of integers with no square ratio between any two are independent over the rationals (Besicovitch, 1940), so
    a sum in this form is zero only when it has no terms. That makes `sign` certain to end: it raises the precision until the
    sum is larger than its own error."""
    __slots__ = ("terms", "near")

    def __init__(self, terms=()):
        self.terms, self.near = tuple(terms), None

    def __add__(self, o):
        out = list(self.terms)
        for c, r in as_roots(o).terms:
            for k, (c2, r2) in enumerate(out):
                m = c2 + c if r2 == r else None
                if m is None:
                    s = isqrt(r * r2)
                    if s * s != r * r2:
                        continue
                    m = c2 + c * Fraction(s, r2)        # √r = s/√r2 = (s/r2)·√r2
                if m:
                    out[k] = (m, r2)
                else:
                    del out[k]
                break
            else:
                out.append((c, r))
        return Roots(out)

    __radd__ = __add__

    def __neg__(self):
        return Roots((-c, r) for c, r in self.terms)

    def __sub__(self, o):
        return self + -as_roots(o)

    def __rsub__(self, o):
        return as_roots(o) - self

    def __mul__(self, k):
        k = Fraction(k)
        return Roots((c * k, r) for c, r in self.terms) if k else ZERO

    __rmul__ = __mul__

    def at(self, bits):
        """(n, e): the sum times 2^bits lies within e of the integer n."""
        n = 0
        for c, r in self.terms:
            s = isqrt(c.numerator * c.numerator * r << 2 * bits) // c.denominator
            n += s if c > 0 else -s
        return n, 2 * len(self.terms)

    def sign(self):
        if not self.terms:
            return 0
        bits = _NEAR
        while True:
            n, e = self.at(bits)
            if abs(n) > e:
                return 1 if n > 0 else -1
            bits *= 2

    def _cmp(self, o):
        o = as_roots(o)
        for x in (self, o):
            if x.near is None:
                x.near = x.at(_NEAR)
        d = self.near[0] - o.near[0]
        if abs(d) > self.near[1] + o.near[1]:
            return d
        return (self - o).sign()

    def __eq__(self, o):
        return self._cmp(o) == 0

    def __lt__(self, o):
        return self._cmp(o) < 0

    def __le__(self, o):
        return self._cmp(o) <= 0

    def __gt__(self, o):
        return self._cmp(o) > 0

    def __ge__(self, o):
        return self._cmp(o) >= 0

    __hash__ = None

    def __float__(self):
        if not self.terms:
            return 0.0
        bits = _NEAR
        while True:
            n, e = self.at(bits)
            if abs(n) > e << 70:
                return float(Fraction(n, 1 << bits))
            bits *= 2

    def __repr__(self):
        return f"Roots({float(self)!r})"


def root(x):
    """√x of an exact rational x ≥ 0."""
    x = Fraction(x)
    if x < 0:
        raise ValueError("root: negative")
    if x == 0:
        return ZERO
    n, c = x.numerator * x.denominator, Fraction(1, x.denominator)
    twos = ((n & -n).bit_length() - 1) // 2
    n, c = n >> 2 * twos, c * (1 << twos)
    s = isqrt(n)
    return Roots([(c * s, 1)] if s * s == n else [(c, n)])


def as_roots(x):
    if isinstance(x, Roots):
        return x
    x = Fraction(x)
    return Roots([(x, 1)]) if x else ZERO


ZERO = Roots()


def distance(a, b):
    """The exact distance of two exact points."""
    return root(sum((x - y) ** 2 for x, y in zip(a, b)))


# ── grid costs ──────────────────────────────────────────────────────────────────────────────────────────────────────

class Steps:
    """The numbers (a + b√2 + c√3)/d, for integers with |a| + |b| + |c| ≤ most, as single integers.

    `one`, `two` and `three` stand for 1/d, √2/d and √3/d. Sums of them compare exactly as the numbers do:
    let x = a + b√2 + c√3 be the difference of two costs, not zero, and m = 2·most, which bounds |a| + |b| + |c|. The product
    of the four numbers a ± b√2 ± c√3 is an integer, and not 0, so |x| ≥ 1/(2m)³. The integer kept for x is within m of
    x·2^k. So it has the sign of x once 2^k > m·(2m)³, and it is 0 when x is, because then a = b = c = 0. The 64 bits more are
    for `ratio`, whose value is then good to more digits than a float holds."""

    def __init__(self, most, d=1):
        self.most, self.d = most, d
        self.k = 4 * (4 * most).bit_length() + 65
        self.one, self.two, self.three = 1 << self.k, isqrt(2 << 2 * self.k), isqrt(3 << 2 * self.k)
        self.unit = (None, self.one, self.two, self.three)      # by the number of axes a step moves along

    def ratio(self, key):
        """The cost a key stands for, within `most`/2^k."""
        return Fraction(key, self.d << self.k)


def common_denominator(values):
    d = 1
    for v in values:
        d = d * v.denominator // gcd(d, v.denominator)
    return d
