"""Probe P4: `grid`, `mesh`, `radius`, `families` (meshes in space, in tiles and in layers) and `motion`. Each module registers its sweeps here,
and says which of them shows that a repair is needed (`UNDONE`, `BETTER`); `sweep.py` runs them."""
import math
import sys
from fractions import Fraction as F
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from truth.exact import Wrong  # noqa: E402

LIMIT = F(1, 2 ** 42)       # of the least cost (ADR 006). n steps summed in f64 are within n·2⁻⁵³ of their value; no path has 2¹¹
SWEEPS = {}
UNDONE, BETTER = {}, {}     # {rule: the sweeps that must object without it}; BETTER where that only makes answers worse
NAN, INF = math.nan, math.inf


class Tally:
    """What one part of a sweep found, by label: cases, wrong answers, answers worse than the best, the worst of them, examples."""

    def __init__(self):
        self.of = {}

    def add(self, label, excess=0, limit=LIMIT, wrong="", says=""):
        c = self.of.setdefault(label, dict(cases=0, wrong=0, worse=0, worst=0.0, total=0.0, first=""))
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

    def join(self, other):
        for label, c in other.of.items():
            mine = self.of.setdefault(label, dict(cases=0, wrong=0, worse=0, worst=0.0, total=0.0, first=""))
            for k in ("cases", "wrong", "worse", "total"):
                mine[k] += c[k]
            mine["worst"], mine["first"] = max(mine["worst"], c["worst"]), mine["first"] or c["first"]


def sweep(parts):
    def add(fn):
        SWEEPS[fn.__name__] = (fn, parts)
        return fn
    return add


def needs(rule, names):
    """Without this rule, some of these sweeps must find a wrong answer."""
    UNDONE[rule] = f"{UNDONE.get(rule, '')} {names}".strip()
