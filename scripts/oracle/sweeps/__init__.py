"""Probe P4: `grid`, `mesh`, `radius`, `families` (meshes in space, in tiles and in layers), `motion`, `baking` (voxels too)
and `bridges`. Each module registers its sweeps here, and says which of them shows that a repair is needed (`UNDONE`, `BETTER`); `sweep.py` runs them."""
import math
import sys
from fractions import Fraction as F
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from truth.exact import Wrong  # noqa: E402

LIMIT = F(1, 2 ** 42)       # of the least cost (ADR 006). n steps summed in f64 are within n·2⁻⁵³ of their value; no path has 2¹¹
HAIR = 2.0 ** -48           # the bound of the closed forms (ADR 006): past half an ulp of f32, f64 may move one by this part of the size of the
#                             numbers that go in, times how far the answer turns on them. It is 32 roundings; a sum of n steps has n / 32 of it
SWEEPS = {}
UNDONE, BETTER = {}, {}     # {rule: the sweeps that must object without it}; BETTER where that only makes answers worse
NAN, INF = math.nan, math.inf


class Tally:
    """What one part of a sweep found, by label: cases, wrong answers, answers worse than the best, the worst of them, examples."""

    def __init__(self):
        self.of = {}

    def add(self, label, excess=0, limit=LIMIT, wrong="", says=""):
        c = self.of.setdefault(label, dict(cases=0, wrong=0, worse=0, worst=0.0, total=0.0, share=0.0, first=""))
        c["cases"] += 1
        if excess:
            c["worse"] += 1
            c["total"] += min(float(excess), 1e9)
            c["worst"] = max(c["worst"], float(excess))
        if not wrong and limit is not None and excess > limit:
            wrong = f"{float(excess):.3g} worse than the best"
        if wrong:
            c["wrong"] += 1
            c["first"] = c["first"] or f"{wrong} — {says}"

    def judge(self, label, says, fn, *args, limit=LIMIT):
        """`fn` returns an excess, or raises Wrong."""
        try:
            self.add(label, fn(*args), limit, says=says)
        except Wrong as why:
            self.add(label, wrong=str(why), says=says)

    def close(self, label, off, room, wrong="", says=""):
        """A closed form that is `off` from the exact value by this much past half an ulp of f32. `room`: HAIR of what the bound is of."""
        off, room = float(off), float(room)
        self.add(label, wrong="" if off <= room else f"{wrong}: {off:.3g} off, where {room:.3g} is allowed", says=says)
        c = self.of[label]
        c["share"] = max(c["share"], off / room if room else 0.0 if off <= 0 else INF)

    def join(self, other):
        for label, c in other.of.items():
            mine = self.of.setdefault(label, dict(cases=0, wrong=0, worse=0, worst=0.0, total=0.0, share=0.0, first=""))
            for k in ("cases", "wrong", "worse", "total"):
                mine[k] += c[k]
            mine["worst"], mine["share"] = max(mine["worst"], c["worst"]), max(mine["share"], c["share"])
            mine["first"] = mine["first"] or c["first"]


def sweep(parts):
    def add(fn):
        if fn.__name__ in SWEEPS:                               # the later one would silently take the place of the first
            raise ValueError(f"two sweeps are named {fn.__name__}")
        SWEEPS[fn.__name__] = (fn, parts)
        return fn
    return add


def needs(rule, names):
    """Without this rule, some of these sweeps must find a wrong answer."""
    UNDONE[rule] = f"{UNDONE.get(rule, '')} {names}".strip()
