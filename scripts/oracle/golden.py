"""Golden TSV, format 1: the token codec and the file writer, and Rust's and serde_json's text for floats of both widths.

    python3 -I -B scripts/oracle/golden.py                 # the self-checks

The format is the one every AGNOS port's harness reads (falak 2.0.0's scripts/oracle/golden.py, given binary32). One row
per call:

    fn <TAB> class <TAB> inputs <TAB> outputs <TAB> note

`inputs` and `outputs` are space-separated typed tokens (`-` when empty); `note` is for review only.

    f:<16 hex>   a binary64's bits           h:<8 hex>    a binary32's bits
    i:<decimal>  an integer (booleans 0 / 1) s:<pct>      percent-encoded bytes
    v:<len>      a sequence; its elements' tokens follow
    e:<E>.<V>    an enum variant by name     E:<Variant>  an error, by its NavError variant
    n:           None

Each row's outputs are the reference's (ADR 006), never an implementation's printed bits. Classes: port plan §6.1.
"""
import math
import sys
from fractions import Fraction
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import mpfr_ref as M  # noqa: E402

CLASSES = ("A", "B", "C", "S", "T", "V", "F")

# Of each width: bits, from_bits, the fraction's bit count, and serde_json's (zmij's) range of positional exponents.
_WIDTH = {64: (M.bits, M.from_bits, 52, (-5, 15)), 32: (M.bits32, M.from_bits32, 23, (-6, 12))}


# ── shortest round-trip digits, by exact search ─────────────────────────────────────────────────────────────────────

def shortest_digits(x, width=64, even=False):
    """(digits, k) with |x| = 0.d1d2… × 10^k: the fewest decimal digits that read back as x at that width, the nearest such
    value, and on a tie the larger one, which is core::fmt's rule (flt2dec's shortest mode), or with `even` the one ending
    in an even digit, which is zmij's, serde_json's formatter. x is finite and non-zero. The search is exact rational
    arithmetic, so it shares nothing with a printer it checks."""
    to_bits, of_bits, frac, _ = _WIDTH[width]
    x = abs(x)
    b = to_bits(x)
    v = Fraction(x)
    above = of_bits(b + 1)
    up = Fraction(above) - v if math.isfinite(above) else v - Fraction(of_bits(b - 1))
    down = v - Fraction(of_bits(b - 1))
    # flt2dec takes the narrow lower gap at every power of two, the smallest normal included (its gap is really `up`).
    if b >> frac and not b & ((1 << frac) - 1):
        down = up / 2
    lo, hi, closed = v - down / 2, v + up / 2, b % 2 == 0
    inside = (lambda q: lo <= q <= hi) if closed else (lambda q: lo < q < hi)
    k = decimal_exponent(v)
    for n in range(1, 25):
        unit = Fraction(10) ** (k - n)
        q = v // unit
        best = [c for c in (q, q + 1) if c > 0 and inside(c * unit)]
        if best:
            c = min(best, key=lambda c: (abs(c * unit - v), c % 2 if even else -c))
            text = str(c)
            return text.rstrip("0"), k + len(text) - n
    raise AssertionError(f"no short form of {x!r}")


def decimal_exponent(v):
    """The k with 10^(k-1) <= v < 10^k, for an exact v > 0."""
    k = len(str(v.numerator)) - len(str(v.denominator)) + 1
    while Fraction(10) ** k <= v:
        k += 1
    while Fraction(10) ** (k - 1) > v:
        k -= 1
    return k


def _sign_or_word(x):
    """(sign, None), or (sign, the whole word) for NaN, which has no sign, and the infinities."""
    if x != x:
        return "", "NaN"
    sign = "-" if math.copysign(1.0, x) < 0 else ""
    return sign, "inf" if math.isinf(x) else None


def rust_display(x, width=64):
    """Rust's `{}` of an f64 or f32: positional, never an exponent; NaN, inf, -inf. 1.1.0's one float message prints an f32."""
    sign, word = _sign_or_word(x)
    if word or x == 0:
        return sign + (word or "0")
    d, k = shortest_digits(x, width)
    if k <= 0:
        return f"{sign}0.{'0' * -k}{d}"
    return sign + (d + "0" * (k - len(d)) if k >= len(d) else f"{d[:k]}.{d[k:]}")


def serde_text(x, width=64):
    """serde_json's text of an f64 or f32: `null` unless finite; positional, always with a fraction, for decimal exponents
    -5 to 15 (an f32's -6 to 12); otherwise `1.5e-7`, `1.5e+16` (zmij 1.0.23; probe P3 checks both widths against
    serde_json's recorded output)."""
    sign, word = _sign_or_word(x)
    if word:
        return "null"
    if x == 0:
        return sign + "0.0"
    d, k = shortest_digits(x, width, even=True)
    lo, hi = _WIDTH[width][3]
    if not lo <= k - 1 <= hi:
        return f"{sign}{d[0]}{'.' + d[1:] if len(d) > 1 else ''}e{k - 1:+d}"
    if k <= 0:
        return f"{sign}0.{'0' * -k}{d}"
    return f"{sign}{d}{'0' * (k - len(d))}.0" if k >= len(d) else f"{sign}{d[:k]}.{d[k:]}"


# ── tokens and rows ─────────────────────────────────────────────────────────────────────────────────────────────────

def f(x): return f"f:{M.bits(float(x)):016x}"
def h(x): return f"h:{M.bits32(float(x)):08x}"              # refuses a value that is no binary32: round it first
def i(x): return f"i:{int(x)}"
def e(enum, variant): return f"e:{enum}.{variant}"
def err(variant): return f"E:{variant}"
def v(n): return f"v:{n}"
def s(text):
    raw = text if isinstance(text, bytes) else text.encode()
    return "s:" + "".join(chr(c) if 0x21 <= c <= 0x7E and c != 0x25 else f"%{c:02X}" for c in raw)


NONE = "n:"


def human(tok):
    kind, body = tok[0], tok[2:]
    if kind == "f":
        return repr(M.from_bits(int(body, 16)))
    if kind == "h":
        return rust_display(M.from_bits32(int(body, 16)), 32) + "f"
    return {"n": "None", "v": f"[{body}]"}.get(kind, body)


class Module:
    """The rows of one tests/golden/<name>.tsv, in emission order."""

    def __init__(self, name):
        self.name, self.rows = name, []

    def row(self, fn, cls, ins, outs, extra=""):
        if cls not in CLASSES:
            raise ValueError(f"class {cls}")
        ins, outs = list(ins), list(outs)                                              # an iterator can be read only once
        if not outs:
            raise ValueError(f"{fn}: a row without outputs")
        note = f"{fn}({', '.join(map(human, ins))}) -> {', '.join(map(human, outs))}" + (f" [{extra}]" if extra else "")
        if "\t" in note or "\n" in note:
            raise ValueError(f"{fn}: a tab or newline in the note")
        self.rows.append("\t".join((fn, cls, " ".join(ins) or "-", " ".join(outs) or "-", note)))

    def render(self):
        return "\n".join([
            f"# raasta golden corpus, format 1: {self.name}",
            "# reference: exact arithmetic and MPFR, rounded once; functional spec: raasta 1.1.0. Generated by",
            "# scripts/oracle/gen.py; never committed. Columns: fn, class, inputs, outputs, note (scripts/oracle/golden.py)",
            f"# rows: {len(self.rows)}", *self.rows]) + "\n"


def self_checks():
    nan, inf, f32 = math.nan, math.inf, M.from_decimal32
    for x, want in ((1e-7, "0.0000001"), (-0.0, "-0"), (0.0, "0"), (nan, "NaN"), (inf, "inf"), (-inf, "-inf"), (-1.0, "-1"),
                    (0.1 + 0.2, "0.30000000000000004"), (5e-324, "0." + "0" * 323 + "5"), (2.0 ** 53, "9007199254740992"),
                    (1.7976931348623157e308, "17976931348623157" + "0" * 292),
                    # 2^-44 is a power of two: …801 lies below its narrow lower gap (2^-98), …802 inside the upper.
                    (2.0 ** -44, "0.00000000000005684341886080802")):
        assert rust_display(x) == want, (x, rust_display(x))
    for x, want in ((f32("0.1"), "0.1"), (f32("-0.9"), "-0.9"), (2.0 ** 24, "16777216"), (f32("1e-5"), "0.00001"),
                    (2.0 ** -149, "0." + "0" * 44 + "1"), (f32("3.4028235e38"), "34028235" + "0" * 31), (nan, "NaN"),
                    (-1.0, "-1"), (0.30000001192092896, "0.3"), (2.0 ** -25, "0.000000029802322")):
        assert rust_display(x, 32) == want, (x, rust_display(x, 32))
    for x, want in ((1.0, "1.0"), (1e15, "1000000000000000.0"), (1e16, "1e+16"), (1.5e-5, "0.000015"), (1.5e-6, "1.5e-6"),
                    (-0.0, "-0.0"), (inf, "null"), (5e-324, "5e-324"), (1.7976931348623157e308, "1.7976931348623157e+308")):
        assert serde_text(x) == want, (x, serde_text(x))
    for x, want in ((1.0, "1.0"), (f32("0.9"), "0.9"), (f32("1e12"), "1000000000000.0"), (f32("1e13"), "1e+13"),
                    (f32("1.5e-6"), "0.0000015"), (f32("1.5e-7"), "1.5e-7"), (nan, "null"), (2.0 ** -149, "1e-45")):
        assert serde_text(x, 32) == want, (x, serde_text(x, 32))
    for x in (0.1, 1 / 3, 5e-324, 1.5e300, 2.0 ** -1022, 2.0 ** 60, 9.5e-7):      # every form reads back
        assert float(rust_display(x)) == x and M.from_decimal(serde_text(x)) == x, x
    for x in (0.1, 1 / 3, 2.0 ** -149, 1.5e30, 2.0 ** -126, 2.0 ** 60, 9.5e-7):
        x = M.f32(x)
        assert M.from_decimal32(rust_display(x, 32)) == x and M.from_decimal32(serde_text(x, 32)) == x, x
    for bad in (lambda: Module("m").row("f", "A", [], iter(())), lambda: Module("m").row("f", "Z", [], [i(1)]), lambda: h(0.1)):
        try:
            bad()
        except ValueError:
            continue
        raise AssertionError("a row without outputs, an unknown class or an unrounded f32 was accepted")


if __name__ == "__main__":
    self_checks()
    print("golden: self-checks pass")
