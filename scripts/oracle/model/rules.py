"""How the model computes. The defaults are the port's rules; each field is one repair of a finding in the audits of 1.1.0
(docs/audit/2026-12-20-accuracy-of-1.1.0/), and False is what 1.1.0 does there. `sweep.py --undo` takes the repairs away one at
a time, and the truth gate must object each time: a repair that nothing needs is no repair."""
import sys
from dataclasses import dataclass, fields, replace
from math import sqrt
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import mpfr_ref as M  # noqa: E402

EPSILON = 2.0 ** -23                                            # f32::EPSILON, wherever 1.1.0 names it
F32_MAX = M.from_bits32(0x7F7FFFFF)


@dataclass(frozen=True)
class Rules:
    f64: bool = True                # G4, G5, G10, G13 to G16: f64, and one rounding where a value is stored or returned
    whole_cells: bool = True        # G9: a position's cell by the sign of its distance to the cell's edges, not by the quotient alone
    nan_refused: bool = True        # G11: a NaN position is in no cell
    nearest: bool = True            # G7, G8: the nearest open cell by straight distance, over the whole map
    straight_theta: bool = True     # G6 (E8): a Theta* shortcut costs its straight-line length
    leg_by_cells: bool = True       # a Theta* leg over weighted ground is charged for the cells it runs through (P4)
    own_ids: bool = True            # a cell of infinite cost is a component of its own (P4)
    dstar_margin: bool = True       # G1: D* Lite stops early only past a margin that rounding cannot reach
    dstar_exact: bool = True        # G17: g and rhs agree only when they are equal
    dstar_absorbed: bool = True     # once a cost is too great for a step to show, D* Lite answers by A* (P4)
    hpa_scaled: bool = True         # G2: HPA*'s estimate allows for cells cheaper than 1
    hpa_walls: bool = True          # G3: a cell of infinite cost is a wall to HPA*'s borders
    hpa_cheapest: bool = True       # G3: an entrance is crossed where that costs least
    hpa_both_ways: bool = True      # G18: on weighted ground each direction inside a cluster has its own path
    hpa_none_checked: bool = True   # no route over the entrances is not yet no path: the grid is asked (P4)
    path_checked: bool = True       # a search spread over frames gives no path that has since been closed (P4)
    radius_checked: bool = True     # G12: a negative or NaN radius stamps nothing
    in_turn: bool = True            # ADR 008: equal requests first come first served; the active ones stay in order

    def e(self, x):
        """One operation's result, as the evaluation's own type holds it."""
        return x if self.f64 else M.f32(x)

    @property
    def root2(self):
        return sqrt(2.0) if self.f64 else M.f32(sqrt(2.0))


PORT = Rules()
RUST = Rules(**{f.name: False for f in fields(Rules)})          # as 1.1.0 computes


def without(name):
    return replace(PORT, **{name: False})
