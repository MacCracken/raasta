"""The `model` lines of scripts/probes/p5_orient.cyr, computed here: its triples, and their signs in exact fractions.

    python3 -I -B scripts/probes/p5_model.py            # the lines
    python3 -I -B scripts/probes/p5_model.py --tiers    # and which tier of hisab's function decides how many of each kind

Fails when a tier decides fewer than 1,000 triples: the probe would not have tried it."""
import math
import struct
import sys
from collections import Counter
from fractions import Fraction

KINDS, COUNT, MASK = 8, 16384, (1 << 64) - 1
NAMES = ("within ±1024", "corners of cells", "put on a line, f32", "scales far apart, f32", "a far map", "beyond f32", "put on a line, f64",
         "products below f64")
TIERS = "filter", "certificate", "expansion", "integers"


def word(s):
    return (s * 6364136223846793005 + 1442695040888963407) & MASK


def whole(s):
    return float((s >> 40 & 0xFFFFFF) - 8388608)


def f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0]


def triple(i):
    kind, s, r = i % KINDS, word(word(i * 7919 + 20261224)), []
    for k in range(6):
        s = word(s) if k else s
        r.append(whole(s))
    p, q, u, v, w, _ = r
    if kind == 0:
        return tuple(x * 2.0 ** -13 for x in r)
    if kind == 1:
        ax, ay, bx, by = (math.floor(x * 2.0 ** -17) * 0.25 for x in r[:4])
        k = float((s >> 20) % 5) - 1.0
        return ax, ay, bx, by, ax + (bx - ax) * k, ay + (by - ay) * k
    if kind == 2:
        ax, ay, bx, by = (x * 2.0 ** -13 for x in r[:4])
        part = w * 2.0 ** -23
        return ax, ay, bx, by, f32(ax + (bx - ax) * part), f32(ay + (by - ay) * part)
    if kind == 3:
        bx, by = u * 0.125, v * 0.125
        return p * 2.0 ** -64, q * 2.0 ** -64, bx, by, -bx * 2.0, -by * 2.0
    if kind == 4:
        ax, ay, bx, by = (1048576.0 + float(s >> k & 63) * 0.125 for k in (16, 22, 28, 34))
        return ax, ay, bx, by, bx + (bx - ax), by + (by - ay) + float((s >> 40) % 3 - 1) * 0.125
    if kind == 5:
        bx, by = u * 2.0 ** 480, v * 2.0 ** 480
        return p * 2.0 ** -560, q * 2.0 ** -560, bx, by, -bx, -by
    small = 2.0 ** -522 if kind == 7 else 1.0
    a, b, c, d = ((x * 0.0001 + y * 1e-11) * small for x, y in ((p, q), (q, u), (u, v), (v, p)))
    part = w * 2.0 ** -23
    if kind == 7 and s >> 24 & 7 == 0:
        return a, b, a, d, a + 2.0 ** -565, b + (d - b) * part
    if kind == 7 and s >> 24 & 7 == 1:
        return a, b, c, b, a + (c - a) * part, b + 2.0 ** -565
    return a, b, c, d, a + (c - a) * part, b + (d - b) * part


def sign(t):
    ax, ay, bx, by, cx, cy = map(Fraction, t)
    det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
    return (det > 0) - (det < 0)


def tier(t):
    """The first tier of hisab's orient2d_sign that decides, by its own tests."""
    ax, ay, bx, by, cx, cy = t
    left, right = (bx - ax) * (cy - ay), (cx - ax) * (by - ay)
    det = left - right
    if abs(det) > 3.3306690738754716e-16 * (abs(left) + abs(right)) + sys.float_info.min:
        return 0
    if any(x and not 2.0 ** -480 <= abs(x) < 2.0 ** 510 for x in t):
        return 3
    f = tuple(map(Fraction, t))
    apart = [((bx, 2), (ax, 0)), ((cy, 5), (ay, 1)), ((cx, 4), (ax, 0)), ((by, 3), (ay, 1))]
    same = all(Fraction(x - y) == f[i] - f[j] for (x, i), (y, j) in apart)
    d = [x - y for (x, _), (y, _) in apart]
    return 1 if same and all(Fraction(x * y) == Fraction(x) * Fraction(y) for x, y in (d[:2], d[2:])) else 2


def mix(h, v):
    for k in range(0, 64, 8):
        h = ((h ^ (v >> k & 0xFF)) * 0x100000001B3) & MASK
    return h


points = signs = 0xCBF29CE484222325
decided, plain = Counter(), Counter()
for i in range(COUNT):
    t = triple(i)
    for x in t:
        points = mix(points, struct.unpack("<Q", struct.pack("<d", x))[0])
    signs = mix(signs, sign(t) + 1)
    decided[i % KINDS, tier(t)] += 1
    ax, ay, bx, by, cx, cy = t
    det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
    plain[i % KINDS] += (det > 0) - (det < 0) != sign(t)
print(f"model points {points:x}")
print(f"model signs {signs:x}")
print(f"model loops {signs:x}")
if "--tiers" in sys.argv:
    print(f"{'':22}" + "".join(f"{name:>13}" for name in TIERS) + "  a plain f64 is wrong")
    for kind, name in enumerate(NAMES):
        print(f"{name:22}" + "".join(f"{decided[kind, k]:>13,}" for k in range(4)) + f"{plain[kind]:>23,}")
few = [name for k, name in enumerate(TIERS) if sum(decided[kind, k] for kind in range(KINDS)) < 1000]
if few:
    sys.exit(f"FAIL: too few triples for {', '.join(few)}")
