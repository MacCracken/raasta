"""Correctly rounded results from the system MPFR library, and binary32's own rounding: the primitives of raasta's bits
gate (ADRs 006 and 007).

    python3 -I -B scripts/oracle/mpfr_ref.py               # the self-checks
    python3 -I -B scripts/oracle/mpfr_ref.py --check .     # every class-C golden row of a single primitive against MPFR

MPFR (libmpfr.so.6, 4.x) is called through ctypes, so no Python package is needed. It runs at 53 bits with binary64's
exponent range (emin = -1073, emax = 1024) and `mpfr_subnormalize`, so subnormal results, overflow and exact ties round
once, exactly as IEEE round-to-nearest-even does. The binding is falak 2.0.0's scripts/oracle/mpfr_ref.py (tara's, bhava's
and kimiya's before it), cut to what raasta calls and given binary32. No Rust anywhere.

Interface (a Python float is a binary64; one that holds an f32 holds exactly a binary32's value):
- `sin`, `cos`, `hypot(x, y)`: every transcendental 1.1.0 calls (rustsrc.fn_calls; `self_checks` compares);
- `f32(x)`: a binary64 rounded once to binary32, D1's rounding; `round_exact32(q)`: an exact rational's nearest binary32;
- `from_decimal(text)`, `from_decimal32(text)`: a decimal text's nearest value, as rustc rounds an f64 or f32 literal. The
  second rounds the text itself: through binary64 it could round twice;
- `round_exact(q)`: the nearest binary64 of an exact rational;
- `bits`, `from_bits`, `bits32`, `from_bits32`, `same` (bit-identical, or both NaN), `VERSION`.
"""
import ctypes
import ctypes.util
import math
import pathlib
import re
import struct
import sys
from decimal import Decimal
from fractions import Fraction

_m = ctypes.CDLL(ctypes.util.find_library("mpfr") or "libmpfr.so.6")

# mpfr_t on LP64: _mpfr_prec (long), _mpfr_sign (int, padded), _mpfr_exp (long), _mpfr_d (limb *).
_T = ctypes.c_byte * 32
_P = ctypes.c_void_p
_RNDN = 0

ONE_ARG = ("sin", "cos")
TWO_ARG = ("hypot",)

_m.mpfr_get_version.restype = ctypes.c_char_p
_m.mpfr_set_emin.argtypes = [ctypes.c_long]
_m.mpfr_set_emax.argtypes = [ctypes.c_long]
_m.mpfr_init2.argtypes = [_P, ctypes.c_long]
_m.mpfr_set_d.argtypes = [_P, ctypes.c_double, ctypes.c_int]
_m.mpfr_get_d.argtypes = [_P, ctypes.c_int]
_m.mpfr_get_d.restype = ctypes.c_double
_m.mpfr_subnormalize.argtypes = [_P, ctypes.c_int, ctypes.c_int]
_m.mpfr_subnormalize.restype = ctypes.c_int
# mpfr_strtofr returns the ternary value mpfr_subnormalize needs to round a subnormal text once.
_m.mpfr_strtofr.argtypes = [_P, ctypes.c_char_p, _P, ctypes.c_int, ctypes.c_int]
_m.mpfr_strtofr.restype = ctypes.c_int
for _n in ONE_ARG:
    getattr(_m, "mpfr_" + _n).argtypes = [_P, _P, ctypes.c_int]
    getattr(_m, "mpfr_" + _n).restype = ctypes.c_int
for _n in TWO_ARG:
    getattr(_m, "mpfr_" + _n).argtypes = [_P, _P, _P, ctypes.c_int]
    getattr(_m, "mpfr_" + _n).restype = ctypes.c_int

_a, _b, _r = _T(), _T(), _T()
for _v in (_a, _b, _r):
    _m.mpfr_init2(ctypes.byref(_v), 53)
_m.mpfr_set_emin(-1073)
_m.mpfr_set_emax(1024)

VERSION = _m.mpfr_get_version().decode()


def bits(x):
    return struct.unpack("<Q", struct.pack("<d", x))[0]


def from_bits(b):
    return struct.unpack("<d", struct.pack("<Q", b))[0]


def same(x, y):
    """Bit-identical, or both NaN (a NaN's payload is not a rounding)."""
    return (x != x and y != y) or bits(x) == bits(y)


# ── binary32 ────────────────────────────────────────────────────────────────────────────────────────────────────────

def f32(x):
    """x rounded once to binary32, ties to even, overflow to an infinity: what storing an f64 in an f32 does."""
    if x != x or math.isinf(x):
        return x
    try:
        return struct.unpack("<f", struct.pack("<f", x))[0]
    except OverflowError:                       # struct refuses a value that rounds past the largest binary32
        return math.copysign(math.inf, x)


def bits32(x):
    """The bits of a binary32 held in a Python float; a value that is no binary32 is refused, never rounded here."""
    if x != x:
        return 0x7FC00000
    if not math.isinf(x) and f32(x) != x:
        raise ValueError(f"bits32: {x!r} is not a binary32")
    return struct.unpack("<I", struct.pack("<f", x))[0]


def from_bits32(b):
    return struct.unpack("<f", struct.pack("<I", b))[0]


# ── the transcendentals ─────────────────────────────────────────────────────────────────────────────────────────────

def _one(name):
    fn, pa, pr = getattr(_m, "mpfr_" + name), ctypes.byref(_a), ctypes.byref(_r)

    def call(x):
        _m.mpfr_set_d(pa, x, _RNDN)
        _m.mpfr_subnormalize(pr, fn(pr, pa, _RNDN), _RNDN)
        return _m.mpfr_get_d(pr, _RNDN)
    call.__name__ = name
    return call


def _two(name):
    fn, pa, pb, pr = getattr(_m, "mpfr_" + name), ctypes.byref(_a), ctypes.byref(_b), ctypes.byref(_r)

    def call(x, y):
        _m.mpfr_set_d(pa, x, _RNDN)
        _m.mpfr_set_d(pb, y, _RNDN)
        _m.mpfr_subnormalize(pr, fn(pr, pa, pb, _RNDN), _RNDN)
        return _m.mpfr_get_d(pr, _RNDN)
    call.__name__ = name
    return call


sin, cos, hypot = _one("sin"), _one("cos"), _two("hypot")


# ── exact values, rounded once ──────────────────────────────────────────────────────────────────────────────────────

def _nearest(q, prec, emin, emax):
    """The nearest number of `prec` bits to the exact rational q, ties to even: its least unit is 2^(emin - prec + 1), and
    2^emax overflows. The result is an exact Fraction, or an infinity."""
    if q == 0:
        return Fraction(0)
    a = abs(q)
    e = a.numerator.bit_length() - a.denominator.bit_length()
    while Fraction(2) ** e > a:
        e -= 1
    while Fraction(2) ** (e + 1) <= a:
        e += 1
    unit = Fraction(2) ** (max(e, emin) - prec + 1)
    n, rem = divmod(a, unit)
    if rem * 2 > unit or (rem * 2 == unit and n % 2 == 1):
        n += 1
    v = n * unit
    if v >= Fraction(2) ** emax:
        return math.copysign(math.inf, q)
    return v if q > 0 else -v


def round_exact(q):
    """The nearest binary64 of an exact rational."""
    return float(_nearest(q, 53, -1022, 1024))


def round_exact32(q):
    """The nearest binary32 of an exact rational, as a Python float."""
    return float(_nearest(q, 24, -126, 128))


_DECIMAL = re.compile(r"[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?")


def from_decimal(text):
    if not _DECIMAL.fullmatch(text):
        raise ValueError(f"from_decimal: {text!r} is not a decimal text")
    p = ctypes.byref(_r)
    _m.mpfr_subnormalize(p, _m.mpfr_strtofr(p, text.encode(), None, 10, _RNDN), _RNDN)
    return _m.mpfr_get_d(p, _RNDN)


def from_decimal32(text):
    if not _DECIMAL.fullmatch(text):
        raise ValueError(f"from_decimal32: {text!r} is not a decimal text")
    d = Decimal(text)
    if d and not -60 < d.adjusted() < 60:                    # far past the f32s: `1e2147483647` is not to be written out
        x = math.inf if d.adjusted() > 0 else 0.0
        return -x if text.startswith("-") else x
    x = round_exact32(Fraction(d))
    return -0.0 if x == 0 and text.startswith("-") else x


# ── the self-checks ─────────────────────────────────────────────────────────────────────────────────────────────────

def _series(fn, x):
    """sin or cos of a moderate x by its series in exact rationals, rounded once."""
    q = Fraction(x)
    k = 1 if fn == "sin" else 0
    s, t = Fraction(0), q if k else Fraction(1)
    while abs(t) > Fraction(1, 10 ** 60):
        s, t, k = s + t, -t * q * q / ((k + 1) * (k + 2)), k + 2
    slack = Fraction(1, 10 ** 58)
    lo, hi = round_exact(s - slack), round_exact(s + slack)
    if lo != hi:
        raise AssertionError(f"_series: {fn}({x}) lies too close to a rounding boundary")
    return lo


def _hypot_exact(x, y):
    """Whether hypot(x, y) is the binary64 nearest the exact root: its square lies between those of the two midpoints."""
    h, s = hypot(x, y), Fraction(x) ** 2 + Fraction(y) ** 2
    lo, hi = Fraction(math.nextafter(h, 0.0)), Fraction(math.nextafter(h, math.inf))
    return ((lo + Fraction(h)) / 2) ** 2 <= s <= ((Fraction(h) + hi) / 2) ** 2


def self_checks():
    inf, nan = math.inf, math.nan
    for fn, x, want in ((sin, -0.0, -0.0), (sin, inf, nan), (sin, nan, nan), (cos, inf, nan), (cos, -0.0, 1.0),
                        (sin, 5e-324, 5e-324)):
        assert same(fn(x), want), (fn.__name__, x)
    for x, y, want in ((3.0, 4.0, 5.0), (inf, nan, inf), (nan, -inf, inf), (nan, 1.0, nan), (-0.0, -0.0, 0.0),
                       (1e300, 1e300, 1.4142135623730952e300), (5e-324, 0.0, 5e-324), (1.7e308, 1.7e308, inf)):
        assert same(hypot(x, y), want), (x, y)
    for x in (2.0 ** -30, 0.1, 0.5, -0.55, 3.0, -10.0, 22.0, 6.2831854820251465):
        for name, fn in (("sin", sin), ("cos", cos)):
            assert fn(x) == _series(name, x), (name, x)
    for x, y in ((0.1, 0.2), (1e-160, 3e-160), (12345.678, 0.001), (1.0, 2.0 ** -27)):
        assert _hypot_exact(x, y), (x, y)
    # binary32: the tie rule, subnormals, overflow, and agreement with exact rational rounding.
    for x, want in ((1.0 + 2.0 ** -24, 1.0), (1.0 + 3 * 2.0 ** -24, 1.0 + 2.0 ** -22), (2.0 ** -150, 0.0),
                    (3 * 2.0 ** -150, 2.0 ** -148), (-(2.0 ** -150), -0.0), (3.4028235677973366e38, inf),
                    (3.4028235677973362e38, 3.4028234663852886e38), (nan, nan), (-inf, -inf), (0.1, 0.10000000149011612)):
        assert same(f32(x), want), (x, f32(x))
        if math.isfinite(x) and x:
            assert abs(f32(x)) == abs(round_exact32(Fraction(x))), x
    # 1 + 2^-24 + 2^-60 rounds up from its text and to even through binary64: the double rounding a literal must not have.
    twice = format(1 + Fraction(1, 2 ** 24) + Fraction(1, 2 ** 60), ".60f")
    assert from_decimal32(twice) == 1.0 + 2.0 ** -23 and f32(from_decimal(twice)) == 1.0
    assert bits32(from_decimal32("0.9")) == 0x3F666666 and bits32(from_decimal32("1e-5")) == 0x3727C5AC
    assert bits32(from_decimal32("-0.0")) == 1 << 31 and from_decimal32("3.5e38") == inf
    for text, want in (("1e2147483647", inf), ("-1e99999999999", -inf), ("-1e-99999999999", -0.0), ("0e99999999999", 0.0), ("0.0000001e45", 1e38),
                       ("7006492321624085e-61", 0.0), ("7006492321624086e-61", 2.0 ** -149)):
        assert same(from_decimal32(text), f32(want)), text
    assert from_bits32(1) == 2.0 ** -149 and bits32(-inf) == 0xFF800000
    # A binary64 text rounds once: just above and below the midpoint 5·2^-1075.
    assert from_decimal("1.2351641146031164e-323") == 3 * 5e-324
    assert from_decimal("1.2351641146031163e-323") == 2 * 5e-324
    assert from_decimal("1.8e308") == inf and bits(from_decimal("-0.0")) == 1 << 63
    for q in (Fraction(1, 3), Fraction(-7, 10 ** 30), Fraction(2 ** 200 + 1, 3 ** 40)):
        assert round_exact(q) == q.numerator / q.denominator, q
    for call, bad in ((from_decimal, "1_000.0"), (from_decimal, "1.0f64"), (from_decimal32, ""), (from_decimal32, "0x10"),
                      (bits32, 0.1)):
        try:
            call(bad)
        except ValueError:
            continue
        raise AssertionError(f"{call.__name__} accepted {bad!r}")


# ── the golden corpus's class-C rows ────────────────────────────────────────────────────────────────────────────────

# Golden function name → its model: one call of one primitive.
CR_FN = {"f64::sin": sin, "f64::cos": cos, "f64::hypot": hypot}


def check(root):
    """Every class-C row of a single primitive, recomputed here. Rows of other functions are counted, not judged: their
    models are gen.py's. Returns the number of failures."""
    golden = pathlib.Path(root) / "tests" / "golden"
    if not golden.is_dir():
        raise SystemExit(f"mpfr_ref: no {golden} (write it first: scripts/oracle/gen.py --write .)")
    rows = bad = other = 0
    for path in sorted(golden.glob("*.tsv")):
        for n, line in enumerate(path.read_text(encoding="utf-8").split("\n"), 1):
            if not line or line.startswith("#"):
                continue
            fn, cls, ins, outs, _ = line.split("\t", 4)
            if cls != "C":
                continue
            if fn not in CR_FN:
                other += 1
                continue
            rows += 1
            args = [from_bits(int(t[2:], 16)) for t in ins.split(" ")]
            if not same(CR_FN[fn](*args), from_bits(int(outs[2:], 16))):
                bad += 1
                print(f"FAILED {path.name}:{n}: {fn}{tuple(args)}")
    print(f"mpfr_ref --check: {rows} single-primitive class C rows, {bad} failed; {other} others (MPFR {VERSION})")
    return bad or not rows


def main(argv):
    self_checks()
    if argv[1:2] == ["--check"]:
        return 1 if check(argv[2] if len(argv) > 2 else ".") else 0
    if argv[1:]:
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    print(f"mpfr_ref: self-checks pass (MPFR {VERSION})")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
