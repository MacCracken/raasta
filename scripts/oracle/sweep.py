"""Probe P4, the conflict sweep: the port's own algorithms (model/) judged by the reference solvers (truth/), on random cases and
on the edges.

    python3 -I -B scripts/oracle/sweep.py                 # the port's rules: one to three minutes; exit 1 on a conflict
    python3 -I -B scripts/oracle/sweep.py --only clusters   # the sweeps whose family/name holds this: mesh/ is all of a family
    python3 -I -B scripts/oracle/sweep.py --undo           # takes each repair away in turn: the truth must object every time
    python3 -I -B scripts/oracle/sweep.py --undo tile      # those whose name holds this
    python3 -I -B scripts/oracle/sweep.py --undo --first   # the same verdicts, each at the first objection: what the gate runs
    python3 -I -B scripts/oracle/sweep.py --rust           # everything as 1.1.0 computes it, for the measured differences
    python3 -I -B scripts/oracle/sweep.py --seed 7         # other cases

An answer is wrong when the judge refuses it, or when it is worse than the best one by more than rounding can explain (LIMIT).
What the documentation calls approximate is refused only when it is illegal or breaks a stated bound; how far it is from the best
is measured. Seeds are fixed, so a conflict repeats.
"""
import argparse
import os
import random
import sys
import time
import traceback
from concurrent.futures import ProcessPoolExecutor
from dataclasses import fields
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from model.rules import PORT, RUST, without  # noqa: E402
from sweeps import BETTER, SWEEPS, UNDONE, Tally, baking, bridges, drawing, families, grid, mesh, motion, radius  # noqa: E402,F401


def run(job):
    name, part, rules, seed = job
    fn, _ = SWEEPS[name]
    t, began = Tally(), time.time()
    try:
        fn(random.Random(f"{name}/{part}/{seed}" if seed else f"{name}/{part}"), rules, t)
        return name, t, time.time() - began, ""
    except Exception:
        return name, t, time.time() - began, traceback.format_exc()


def run_all(pool, names, rules, seed=0):
    """({(sweep, label): what it found}, seconds by sweep, errors)."""
    found, spent, errors = {}, {}, []
    for name, t, seconds, error in pool.map(run, [(n, part, rules, seed) for n in names for part in range(SWEEPS[n][1])]):
        spent[name] = spent.get(name, 0) + seconds
        errors += [f"{name}: {error}"] if error else []
        found.setdefault(name, Tally()).join(t)
    return found, spent, errors


def report(found, spent, errors, examples):
    wrong = 0
    for name, t in found.items():
        print(f"{name}  ({spent[name]:.0f} s)")
        for label, c in t.of.items():
            wrong += c["wrong"]
            mean = f", mean {c['total'] / c['cases']:.3g}, worst {c['worst']:.3g}" if c["worse"] else ""
            much = f"at most {c['share']:.2f} of the bound" if c["share"] else f"{c['worse']:5,} not the best{mean}"
            print(f"  {label:42} {c['cases']:7,} cases  {c['wrong']:5,} wrong  {much}")
            if c["first"] and examples:
                print(f"      {c['first'][:330]}")
    for e in {e.split(":")[0]: e for e in errors}.values():    # one of each sweep's
        print("ERROR", e)
    return wrong


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--only", default="")
    a.add_argument("--jobs", type=int, default=max(1, min(12, (os.cpu_count() or 2) - 2)))
    a.add_argument("--seed", type=int, default=0)
    a.add_argument("--rust", action="store_true")
    a.add_argument("--undo", nargs="?", const="")
    a.add_argument("--first", action="store_true")
    a = a.parse_args()
    began = time.time()
    names = [n for n, (fn, _) in SWEEPS.items() if a.only in f"{fn.__module__.split('.')[-1]}/{n}"]
    if not names:
        print(f"sweep: none is named like {a.only!r}")
        return 2
    with ProcessPoolExecutor(a.jobs) as pool:
        if a.undo is not None:
            return undo(pool, names, a.undo, a.first)
        found, spent, errors = run_all(pool, names, RUST if a.rust else PORT, a.seed)
        wrong = report(found, spent, errors, True)
    cases = sum(c["cases"] for t in found.values() for c in t.of.values())
    print(f"sweep: {'as 1.1.0 computes, ' if a.rust else ''}{cases:,} cases, {wrong:,} wrong, {len(errors)} errors; {time.time() - began:.0f} s")
    return 1 if errors or wrong and not a.rust else 0


def objection(job):
    """The first sweep, case and error that a repair's absence brings up, in the order of the whole run; or None."""
    rule, names = job
    for name in names:
        for part in range(SWEEPS[name][1]):
            _, t, _, error = run((name, part, without(rule), 0))
            for label, c in t.of.items():
                if c["wrong"]:
                    return f"{name}, {label}: {c['first'][:200]}"
            if error:                                           # a sweep that breaks has judged nothing
                return None
    return None


def undo(pool, asked, held, first=False):
    missed = 0
    if {*UNDONE, *BETTER} != {f.name for f in fields(PORT)}:
        raise ValueError("each rule needs the sweep that shows it is needed")
    jobs = [(rule, names) for rule, text in [*UNDONE.items(), *BETTER.items()] if held in rule and (names := [n for n in text.split() if n in asked])]
    done = len(jobs)
    if first:                                                   # what is only better, and not right where 1.1.0 is wrong, takes the whole run
        quick = [j for j in jobs if j[0] not in BETTER]
        for (rule, _), said in zip(quick, pool.map(objection, quick)):
            missed += said is None
            print(f"without {rule}: {'the truth objects' if said else 'NOTHING OBJECTS'}\n    {said}", flush=True)
        jobs = [j for j in jobs if j[0] in BETTER]
    for rule, names in jobs:
        found, _, errors = run_all(pool, names, without(rule))
        lines, seen = [], False
        base = run_all(pool, names, PORT)[0] if rule in BETTER else None
        for name, t in found.items():
            for label, c in t.of.items():
                if c["wrong"]:
                    seen = True
                    lines.append(f"    {name}, {label}: {c['wrong']:,} of {c['cases']:,} wrong, worst {c['worst']:.3g}; {c['first'][:200]}")
                elif base and c["worse"]:
                    b = base[name].of[label]
                    seen = seen or c["total"] > b["total"]
                    lines.append(f"    {name}, {label}: mean excess {c['total'] / c['cases']:.4g}, with the repair {b['total'] / b['cases']:.4g}; "
                                 f"worst {c['worst']:.3g}, with it {b['worst']:.3g}")
        missed += not seen
        print(f"without {rule}: {'the truth objects' if seen else 'NOTHING OBJECTS'}{' ' + errors[0][-300:] if errors else ''}")
        print("\n".join(lines), flush=True)
    print(f"sweep --undo: {done - missed} of {done} repairs are needed")
    return 1 if missed or not done else 0


if __name__ == "__main__":
    sys.exit(main())
